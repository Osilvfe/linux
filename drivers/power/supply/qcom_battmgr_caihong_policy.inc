// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>
/*
 * Caihong/OnePlus private charger-firmware policy.
 *
 * This fragment is compiled in the qcom_battmgr translation unit because the
 * PMIC-Glink BATTMGR owner permits only one serialized response owner. Keep
 * device policy here; qcom_battmgr.c should contain only integration hooks.
 */

#include "qcom_battmgr_caihong_protocol.inc"

struct qcom_battmgr_oneplus_cp_run_ctx {
	struct completion done;
	struct power_supply *cp_psy;
	u32 run_ms;
	int result;
};

/* Read-only boot policy plus a run-owned gate shared with SC8547. */
bool qcom_battmgr_caihong_pps_high_current_active(void)
{
	return READ_ONCE(caihong_pps_high_current_active);
}
EXPORT_SYMBOL_GPL(qcom_battmgr_caihong_pps_high_current_active);

struct qcom_battmgr_oneplus_pps_profile {
	bool experimental;
	u32 target_ua;
	u32 ibus_max_ua;
	u32 soft_ibus_ua;
	u32 emergency_ibus_adc_ua;
	u32 source_max_mv;
	u32 boost_steps;
	u32 handoff_min_ua;
	u32 path_soft_uv;
};

static struct qcom_battmgr_oneplus_pps_profile
qcom_battmgr_oneplus_pps_profile(bool experimental)
{
	return (struct qcom_battmgr_oneplus_pps_profile) {
		.experimental = experimental,
		.target_ua = experimental ? 4500000 :
			BATTMGR_ONEPLUS_CP_DUAL_BOOST_TARGET_UA,
		.ibus_max_ua = experimental ? 2650000 :
			BATTMGR_ONEPLUS_CP_DUAL_IBUS_MAX_UA,
		.soft_ibus_ua = experimental ? 2450000 :
			BATTMGR_ONEPLUS_CP_DUAL_HOLD_SOFT_IBUS_UA,
		.emergency_ibus_adc_ua = experimental ? 2850000 :
			BATTMGR_ONEPLUS_CP_DUAL_EMERGENCY_IBUS_ADC_MAX_UA,
		.source_max_mv = experimental ? 10000 :
			BATTMGR_ONEPLUS_CP_2TO1_SOURCE_MAX_MV,
		.boost_steps = experimental ? 15 :
			BATTMGR_ONEPLUS_CP_DUAL_BOOST_STEPS,
		.handoff_min_ua = experimental ? 1800000 :
			BATTMGR_ONEPLUS_CP_DUAL_BOOST_HANDOFF_MIN_UA,
		.path_soft_uv = experimental ? 175000 :
			BATTMGR_ONEPLUS_CP_DUAL_PATH_TAPER_UV,
	};
}

/* The source contract covers both charge pumps and the parallel buck path.
 * Reserve the last fresh buck current, with a 500-mA floor. This is bounded
 * telemetry-based headroom, not a calibrated measurement of cable current.
 *
 * The USB current telemetry is sampled at the live port voltage, while the
 * pumps draw from the boosted PPS rail.  Convert the buck reserve to the
 * boost voltage before subtracting it; using the 5-V figure directly while
 * the rail is still at 5 V under-counts the source budget and rejects a
 * capable 3-A charger.
 */
static u32 qcom_battmgr_oneplus_scale_current(u32 ua, u32 from_uv, u32 to_uv)
{
	if (!from_uv || !to_uv)
		return ua;

	return DIV_ROUND_UP_ULL((u64)ua * from_uv, to_uv);
}

static u32 qcom_battmgr_oneplus_pps_target(
	const struct qcom_battmgr_oneplus_pps_profile *profile,
	u32 capacity, int temp_decic, u32 source_ua, u32 buck_ua,
	u32 buck_uv, u32 source_mv, u32 *ceiling_ua)
{
	u32 target = profile->target_ua;
	u32 reserve_ua;

	if (!profile->experimental)
		return target;
	if (capacity > 100 || !buck_ua || buck_ua > 5000000)
		return 0;
	if (temp_decic >= 380 || capacity >= 75)
		target = min_t(u32, target, 3000000);
	if (temp_decic < 200 || temp_decic >= 400 || capacity >= 85)
		target = min_t(u32, target, 2000000);
	reserve_ua = max_t(u32, 500000, buck_ua);
	reserve_ua = qcom_battmgr_oneplus_scale_current(reserve_ua, buck_uv,
							source_mv * 1000);
	if (source_ua <= reserve_ua)
		return 0;
	target = min(target, source_ua - reserve_ua);
	*ceiling_ua = min(*ceiling_ua, target);
	return *ceiling_ua;
}

static int qcom_battmgr_oneplus_pps_request(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oneplus_pps_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_ONEPLUS_PPS_READ_BUFFER),
		.data_size = cpu_to_le32(sizeof(battmgr->oneplus_pps.data)),
	};
	unsigned long left;
	int ret;

	if (!battmgr->service_up)
		return -ENOTCONN;

	mutex_lock(&battmgr->lock);
	reinit_completion(&battmgr->oneplus_pps_ack);
	battmgr->oneplus_pps_error = -EINPROGRESS;
	memset(&battmgr->oneplus_pps, 0, sizeof(battmgr->oneplus_pps));

	ret = pmic_glink_send(battmgr->client, &request, sizeof(request));
	if (ret < 0)
		goto out_unlock;

	left = wait_for_completion_timeout(&battmgr->oneplus_pps_ack,
					   msecs_to_jiffies(BATTMGR_ONEPLUS_PPS_TIMEOUT_MS));
	if (!left) {
		ret = -ETIMEDOUT;
		goto out_unlock;
	}

	ret = battmgr->oneplus_pps_error;

out_unlock:
	mutex_unlock(&battmgr->lock);
	return ret;
}

static ssize_t oneplus_pps_capabilities_show(struct device *dev,
					      struct device_attribute *attr,
					      char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	u32 data_size;
	u32 pdo_count;
	ssize_t len = 0;
	int ret;
	int i;

	mutex_lock(&battmgr->oneplus_lock);
	ret = qcom_battmgr_oneplus_pps_request(battmgr);
	if (ret)
		goto out_unlock;

	data_size = le32_to_cpu(battmgr->oneplus_pps.data_size);
	len += sysfs_emit_at(buf, len, "data_size=%u\n", data_size);
	len += sysfs_emit_at(buf, len, "imax_raw=%u\n",
			     le32_to_cpu(battmgr->oneplus_pps.data[0]));
	len += sysfs_emit_at(buf, len, "vmax_raw=%u\n",
			     le32_to_cpu(battmgr->oneplus_pps.data[1]));

	pdo_count = min_t(u32, data_size / sizeof(__le32) - 2,
			  BATTMGR_ONEPLUS_PPS_PDO_MAX);
	for (i = 0; i < pdo_count; i++) {
		u32 pdo = le32_to_cpu(battmgr->oneplus_pps.data[i + 2]);
		u32 type = pdo >> 30;

		len += sysfs_emit_at(buf, len, "pdo%d=0x%08x", i, pdo);
		if (type == 3)
			len += sysfs_emit_at(buf, len, " pps=%u-%umV %umA",
					     ((pdo >> 8) & 0xff) * 100,
					     ((pdo >> 17) & 0xff) * 100,
					     (pdo & 0x7f) * 50);
		else if (type == 0)
			len += sysfs_emit_at(buf, len, " fixed=%umV %umA",
					     ((pdo >> 10) & 0x3ff) * 50,
					     (pdo & 0x3ff) * 10);
		else
			len += sysfs_emit_at(buf, len, " type=%u", type);
		len += sysfs_emit_at(buf, len, "\n");
	}

out_unlock:
	mutex_unlock(&battmgr->oneplus_lock);
	return ret ? ret : len;
}
static DEVICE_ATTR_RO(oneplus_pps_capabilities);

static int qcom_battmgr_request_property(struct qcom_battmgr *battmgr,
					 int opcode, int property, u32 value);

static int qcom_battmgr_oneplus_request_property(
	struct qcom_battmgr *battmgr, int opcode, int property, u32 value)
{
	int ret;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, opcode, property, value);
	mutex_unlock(&battmgr->lock);

	return ret;
}

static bool qcom_battmgr_oneplus_has_fixed_5v(struct qcom_battmgr *battmgr)
{
	u32 data_size = le32_to_cpu(battmgr->oneplus_pps.data_size);
	u32 pdo_count;
	int i;

	if (data_size < 2 * sizeof(__le32))
		return 0;

	pdo_count = min_t(u32, data_size / sizeof(__le32) - 2,
			  BATTMGR_ONEPLUS_PPS_PDO_MAX);
	for (i = 0; i < pdo_count; i++) {
		u32 pdo = le32_to_cpu(battmgr->oneplus_pps.data[i + 2]);

		if ((pdo >> 30) == 0 &&
		    ((pdo >> 10) & 0x3ff) * 50 == BATTMGR_ONEPLUS_FIXED_5V_MV)
			return true;
	}

	return false;
}

static bool qcom_battmgr_oneplus_has_pps(struct qcom_battmgr *battmgr,
					 u32 voltage_mv, u32 current_ma)
{
	u32 data_size = le32_to_cpu(battmgr->oneplus_pps.data_size);
	u32 pdo_count;
	int i;

	if (data_size < 2 * sizeof(__le32))
		return false;

	pdo_count = min_t(u32, data_size / sizeof(__le32) - 2,
			  BATTMGR_ONEPLUS_PPS_PDO_MAX);
	for (i = 0; i < pdo_count; i++) {
		u32 pdo = le32_to_cpu(battmgr->oneplus_pps.data[i + 2]);
		u32 min_mv;
		u32 max_mv;
		u32 max_ma;

		/* Only the SPR programmable-power-supply APDO is supported. */
		if ((pdo >> 30) != 3 || ((pdo >> 28) & 0x3) != 0)
			continue;

		min_mv = ((pdo >> 8) & 0xff) * 100;
		max_mv = ((pdo >> 17) & 0xff) * 100;
		max_ma = (pdo & 0x7f) * 50;
		if (voltage_mv >= min_mv && voltage_mv <= max_mv &&
		    current_ma <= max_ma)
			return true;
	}

	return false;
}

/*
 * A PD contract alone does not make a source a PPS source: a VOOC adapter can
 * settle a plain fixed PD contract before it starts its own handshake.  Only
 * skip VOOC when the charger actually advertises a programmable APDO.
 */
int qcom_battmgr_caihong_source_has_pps(void)
{
	static const char * const names[] = {
		"qcom-battmgr-bat",
	};
	struct power_supply *psy;
	struct qcom_battmgr *battmgr;
	int ret;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		psy = power_supply_get_by_name(names[i]);
		if (!psy)
			continue;
		battmgr = power_supply_get_drvdata(psy);
		if (!battmgr) {
			power_supply_put(psy);
			continue;
		}
		mutex_lock(&battmgr->oneplus_lock);
		ret = qcom_battmgr_oneplus_pps_request(battmgr);
		if (!ret)
			ret = qcom_battmgr_oneplus_has_pps(battmgr,
				BATTMGR_ONEPLUS_DUAL_AUTO_PPS_READY_MV,
				BATTMGR_ONEPLUS_CP_DUAL_PPS_MA);
		mutex_unlock(&battmgr->oneplus_lock);
		power_supply_put(psy);
		return ret;
	}

	return -ENODEV;
}
EXPORT_SYMBOL_GPL(qcom_battmgr_caihong_source_has_pps);

int qcom_battmgr_caihong_source_present(void)
{
	struct power_supply *psy;
	struct qcom_battmgr *battmgr;
	int ret;

	psy = power_supply_get_by_name("qcom-battmgr-usb");
	if (!psy)
		return -ENODEV;
	battmgr = power_supply_get_drvdata(psy);
	if (!battmgr || !battmgr->oneplus_charge_control) {
		ret = -EOPNOTSUPP;
		goto out_put;
	}
	mutex_lock(&battmgr->oneplus_lock);
	ret = battmgr->service_up ? qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_USB_PROPERTY_GET, BATTMGR_ONEPLUS_USB_IN_STATUS, 0) : -EHOSTDOWN;
	if (!ret)
		ret = !!(battmgr->oneplus_usb_in_status & 0xff);
	mutex_unlock(&battmgr->oneplus_lock);
out_put:
	power_supply_put(psy);
	return ret;
}
EXPORT_SYMBOL_GPL(qcom_battmgr_caihong_source_present);

static u32 qcom_battmgr_oneplus_pps_current_limit(
	struct qcom_battmgr *battmgr, u32 voltage_mv, u32 policy_max_ma)
{
	u32 data_size = le32_to_cpu(battmgr->oneplus_pps.data_size);
	u32 selected_ma = 0;
	u32 pdo_count;
	int i;

	if (data_size < 2 * sizeof(__le32))
		return 0;

	pdo_count = min_t(u32, data_size / sizeof(__le32) - 2,
			  BATTMGR_ONEPLUS_PPS_PDO_MAX);
	for (i = 0; i < pdo_count; i++) {
		u32 pdo = le32_to_cpu(battmgr->oneplus_pps.data[i + 2]);
		u32 min_mv;
		u32 max_mv;
		u32 max_ma;

		if ((pdo >> 30) != 3 || ((pdo >> 28) & 0x3) != 0)
			continue;

		min_mv = ((pdo >> 8) & 0xff) * 100;
		max_mv = ((pdo >> 17) & 0xff) * 100;
		max_ma = (pdo & 0x7f) * 50;
		if (voltage_mv >= min_mv && voltage_mv <= max_mv)
			selected_ma = max(selected_ma,
					  min(max_ma, policy_max_ma));
	}

	return selected_ma;
}

static bool qcom_battmgr_oneplus_has_pps_range(struct qcom_battmgr *battmgr,
					       u32 min_voltage_mv,
					       u32 max_voltage_mv,
					       u32 current_ma)
{
	u32 data_size = le32_to_cpu(battmgr->oneplus_pps.data_size);
	u32 pdo_count;
	int i;

	if (data_size < 2 * sizeof(__le32))
		return false;

	pdo_count = min_t(u32, data_size / sizeof(__le32) - 2,
			  BATTMGR_ONEPLUS_PPS_PDO_MAX);
	for (i = 0; i < pdo_count; i++) {
		u32 pdo = le32_to_cpu(battmgr->oneplus_pps.data[i + 2]);
		u32 min_mv;
		u32 max_mv;
		u32 max_ma;

		if ((pdo >> 30) != 3 || ((pdo >> 28) & 0x3) != 0)
			continue;

		min_mv = ((pdo >> 8) & 0xff) * 100;
		max_mv = ((pdo >> 17) & 0xff) * 100;
		max_ma = (pdo & 0x7f) * 50;
		if (min_voltage_mv >= min_mv && max_voltage_mv <= max_mv &&
		    current_ma <= max_ma)
			return true;
	}

	return false;
}

static int qcom_battmgr_oneplus_property_set_locked(struct qcom_battmgr *battmgr,
						     u32 opcode, u32 property,
						     u32 value)
{
	int ret;

	if (!battmgr->service_up)
		return -ENOTCONN;

	if (opcode == BATTMGR_BAT_PROPERTY_SET && property == BATT_CHG_CTRL_EN &&
	    value && READ_ONCE(battmgr->oneplus_charge_inhibit))
		return -ECANCELED;

	battmgr->oneplus_ext_pending = true;
	battmgr->oneplus_ext_opcode = opcode;
	battmgr->oneplus_ext_property = property;

	ret = qcom_battmgr_oneplus_request_property(battmgr, opcode, property, value);

	battmgr->oneplus_ext_pending = false;
	battmgr->oneplus_ext_opcode = 0;
	battmgr->oneplus_ext_property = 0;

	return ret;
}

/*
 * Project 23926 enables the vendor UI-SOC smoother with a three-percent
 * reserve.  Keep the firmware SOC untouched for charging policy decisions;
 * this value is only the target shown through POWER_SUPPLY_PROP_CAPACITY.
 */
static u32 qcom_battmgr_oneplus_smooth_soc(u32 raw_soc)
{
	u32 smooth_soc = raw_soc;

	if (raw_soc >= 74)
		smooth_soc += BATTMGR_ONEPLUS_UI_SOC_RESERVE;
	else if (raw_soc >= 53)
		smooth_soc += 2;
	else if (raw_soc >= 29)
		smooth_soc += 1;

	return min(smooth_soc, 100U);
}

/*
 * Product charging policy must use the gauge value, while userspace sees the
 * smoothed UI value through POWER_SUPPLY_PROP_CAPACITY.  Keep this narrow API
 * on the Caihong boundary so an external charge-pump driver does not have to
 * infer raw SOC from the displayed percentage.
 */
int qcom_battmgr_caihong_get_raw_capacity(struct power_supply *psy)
{
	struct qcom_battmgr *battmgr;
	u32 raw_soc;

	if (!psy)
		return -EINVAL;

	battmgr = power_supply_get_drvdata(psy);
	if (!battmgr || psy != battmgr->bat_psy)
		return -EINVAL;
	if (!battmgr->oneplus_ui_soc_smoothing)
		return -EOPNOTSUPP;

	raw_soc = READ_ONCE(battmgr->status.percent);
	if (raw_soc > 100)
		return -ENODATA;

	return raw_soc;
}
EXPORT_SYMBOL_GPL(qcom_battmgr_caihong_get_raw_capacity);

static unsigned int qcom_battmgr_oneplus_soc_down_seconds(u32 ui_soc)
{
	if (ui_soc < 60)
		return 40;
	if (ui_soc < 95)
		return 60;
	if (ui_soc < 100)
		return 150;

	return 300;
}

static bool qcom_battmgr_oneplus_charge_pump_running(void)
{
	static const char * const names[] = {
		BATTMGR_ONEPLUS_PRIMARY_CP_NAME,
		BATTMGR_ONEPLUS_SECONDARY_CP_NAME,
	};
	union power_supply_propval val;
	struct power_supply *psy;
	int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		psy = power_supply_get_by_name(names[i]);
		if (!psy)
			continue;

		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_STATUS,
						&val);
		power_supply_put(psy);
		if (!ret && val.intval == POWER_SUPPLY_STATUS_CHARGING)
			return true;
	}

	return false;
}

static void qcom_battmgr_oneplus_ui_soc_backup_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(
		to_delayed_work(work), struct qcom_battmgr,
		oneplus_ui_soc_backup_work);
	u32 ui_soc;
	int ret;

	mutex_lock(&battmgr->oneplus_lock);
	if (!battmgr->oneplus_ui_soc_smoothing ||
	    !battmgr->oneplus_ui_soc_initialized || !battmgr->service_up) {
		mutex_unlock(&battmgr->oneplus_lock);
		return;
	}

	ui_soc = battmgr->oneplus_ui_soc;
	ret = qcom_battmgr_oneplus_property_set_locked(
		battmgr, BATTMGR_BAT_PROPERTY_SET,
		BATTMGR_ONEPLUS_BATT_RTC_SOC, ui_soc);
	if (!ret)
		battmgr->oneplus_ui_soc_rtc = ui_soc;
	battmgr->oneplus_ui_soc_rtc_rc = ret;
	mutex_unlock(&battmgr->oneplus_lock);

	if (ret)
		dev_warn_ratelimited(battmgr->dev,
			"failed to back up UI SOC %u: %d\n", ui_soc, ret);
}

static u32 qcom_battmgr_oneplus_get_ui_soc(struct qcom_battmgr *battmgr)
{
	unsigned long interval;
	u32 raw_soc = battmgr->status.percent;
	u32 target;
	u32 previous;
	u32 ui_soc;
	bool backup;
	bool charging;
	bool restored = false;
	int ret;

	if (!battmgr->oneplus_ui_soc_smoothing || raw_soc > 100)
		return raw_soc;

	target = qcom_battmgr_oneplus_smooth_soc(raw_soc);
	if (!battmgr->oneplus_ui_soc_initialized) {
		if (!mutex_trylock(&battmgr->oneplus_lock))
			return target;
		if (!battmgr->oneplus_ui_soc_initialized) {
			battmgr->oneplus_ui_soc_rtc = U32_MAX;
			ret = qcom_battmgr_oneplus_request_property(
				battmgr, BATTMGR_BAT_PROPERTY_GET,
				BATTMGR_ONEPLUS_BATT_RTC_SOC, 0);
			battmgr->oneplus_ui_soc_rtc_rc = ret;
			if (!ret && battmgr->oneplus_ui_soc_rtc > 0 &&
			    battmgr->oneplus_ui_soc_rtc <= 100 &&
			    abs((int)battmgr->oneplus_ui_soc_rtc -
				(int)raw_soc) <
				BATTMGR_ONEPLUS_UI_SOC_BOOT_GAP_MAX) {
				battmgr->oneplus_ui_soc =
					battmgr->oneplus_ui_soc_rtc;
				restored = true;
			} else {
				battmgr->oneplus_ui_soc = max(target, 1U);
			}
			battmgr->oneplus_ui_soc_target = target;
			battmgr->oneplus_ui_soc_updated_at = jiffies;
			battmgr->oneplus_ui_soc_initialized = true;
			dev_info(battmgr->dev,
				 "Caihong UI SOC: raw=%u target=%u rtc=%u ui=%u restored=%u rc=%d\n",
				 raw_soc, target, battmgr->oneplus_ui_soc_rtc,
				 battmgr->oneplus_ui_soc, restored, ret);
		}
		ui_soc = battmgr->oneplus_ui_soc;
		backup = ui_soc != battmgr->oneplus_ui_soc_rtc;
		mutex_unlock(&battmgr->oneplus_lock);

		if (backup)
			mod_delayed_work(system_dfl_wq,
					 &battmgr->oneplus_ui_soc_backup_work, 0);
		return ui_soc;
	}

	if (!mutex_trylock(&battmgr->oneplus_lock))
		return READ_ONCE(battmgr->oneplus_ui_soc);
	previous = battmgr->oneplus_ui_soc;
	battmgr->oneplus_ui_soc_target = target;
	charging = READ_ONCE(battmgr->oneplus_dual_running) ||
		qcom_battmgr_oneplus_charge_pump_running() ||
		battmgr->status.status == POWER_SUPPLY_STATUS_CHARGING ||
		battmgr->status.status == POWER_SUPPLY_STATUS_FULL;

	/* Let a stale shutdown SOC converge even when booted on external power. */
	if (charging && battmgr->oneplus_ui_soc < target)
		interval = BATTMGR_ONEPLUS_UI_SOC_UP_SECONDS * HZ;
	else if (battmgr->oneplus_ui_soc > target)
		interval = qcom_battmgr_oneplus_soc_down_seconds(
			battmgr->oneplus_ui_soc) * HZ;
	else
		interval = 0;

	if (interval && time_is_before_jiffies(
			battmgr->oneplus_ui_soc_updated_at + interval)) {
		if (battmgr->oneplus_ui_soc < target)
			battmgr->oneplus_ui_soc++;
		else
			battmgr->oneplus_ui_soc--;
		battmgr->oneplus_ui_soc_updated_at = jiffies;
	}

	ui_soc = battmgr->oneplus_ui_soc;
	backup = ui_soc != previous;
	mutex_unlock(&battmgr->oneplus_lock);

	if (backup)
		mod_delayed_work(system_dfl_wq,
				 &battmgr->oneplus_ui_soc_backup_work, 0);

	return ui_soc;
}

static int qcom_battmgr_oneplus_battery_status(
	struct qcom_battmgr *battmgr, int firmware_status)
{
	u32 display_soc = READ_ONCE(battmgr->status.percent);

	if (READ_ONCE(battmgr->oneplus_ui_soc_smoothing) &&
	    READ_ONCE(battmgr->oneplus_ui_soc_initialized))
		display_soc = READ_ONCE(battmgr->oneplus_ui_soc);

	if (READ_ONCE(battmgr->oneplus_ffc_full) &&
	    READ_ONCE(battmgr->usb.online))
		return POWER_SUPPLY_STATUS_FULL;

	/*
	 * After a completed charge, project-23926 firmware loses its FULL flag
	 * across an AP reboot and reports NOT_CHARGING while the adapter remains
	 * online. Match the status to the smoothed capacity exported to userspace;
	 * a real recharge still reports CHARGING and is left untouched.
	 */
	if (battmgr->oneplus_report_full_at_100 &&
	    firmware_status == POWER_SUPPLY_STATUS_NOT_CHARGING &&
	    READ_ONCE(battmgr->usb.online) &&
	    READ_ONCE(battmgr->status.voltage_now) >
			BATTMGR_ONEPLUS_RECHARGE_UV &&
	    READ_ONCE(battmgr->status.current_now) <=
			BATTMGR_ONEPLUS_FULL_IDLE_DISCHARGE_UA &&
	    display_soc >= 100)
		return POWER_SUPPLY_STATUS_FULL;

	if (READ_ONCE(battmgr->oneplus_dual_running) ||
	    qcom_battmgr_oneplus_charge_pump_running())
		return POWER_SUPPLY_STATUS_CHARGING;

	return firmware_status;
}

/*
 * The project-23926 firmware reports health=OVERHEAT while wired charging is
 * active, even with a normal battery temperature.  The stock stack derives
 * health from battery presence, over-voltage and its temperature region
 * instead of exposing that transient firmware value.
 */
static int qcom_battmgr_oneplus_battery_health(
	struct qcom_battmgr *battmgr, int firmware_health)
{
	if (!battmgr->oneplus_ui_soc_smoothing ||
	    firmware_health != POWER_SUPPLY_HEALTH_OVERHEAT)
		return firmware_health;

	if (battmgr->status.temperature >=
			BATTMGR_ONEPLUS_POLICY_TEMP_MIN_DECIC &&
	    battmgr->status.temperature <=
			BATTMGR_ONEPLUS_POLICY_TEMP_MAX_DECIC)
		return POWER_SUPPLY_HEALTH_GOOD;

	return firmware_health;
}

/*
 * The Caihong ADSP gauge uses the Android convention (negative while the
 * battery is charging).  Linux power_supply uses the opposite convention:
 * positive current charges the battery and negative current discharges it.
 * Convert only the value exported through CURRENT_NOW; charging policy and
 * FFC continue to consume the unmodified firmware sample in status.current_now.
 */
static int qcom_battmgr_oneplus_battery_current(
	struct qcom_battmgr *battmgr, int firmware_current)
{
	if (!battmgr->oneplus_battery_current_inverted ||
	    firmware_current == INT_MIN)
		return firmware_current;

	return -firmware_current;
}

static int qcom_battmgr_oneplus_ffc_refresh_locked(
	struct qcom_battmgr *battmgr)
{
	static const u8 bat_props[] = {
		BATT_STATUS,
		BATT_CAPACITY,
		BATT_VOLT_NOW,
		BATT_CURR_NOW,
		BATT_TEMP,
	};
	int ret;
	int i;

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_USB_PROPERTY_GET, USB_ONLINE, 0);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(bat_props); i++) {
		ret = qcom_battmgr_oneplus_request_property(battmgr,
			BATTMGR_BAT_PROPERTY_GET, bat_props[i], 0);
		if (ret)
			return ret;
	}

	battmgr->oneplus_ffc_vbat_uv = battmgr->status.voltage_now;
	battmgr->oneplus_ffc_ibat_ua = battmgr->status.current_now;
	battmgr->oneplus_ffc_temp_decic = battmgr->status.temperature;
	battmgr->oneplus_ffc_raw_soc = battmgr->status.percent;
	battmgr->oneplus_ffc_samples++;

	return 0;
}

static int qcom_battmgr_oneplus_ffc_set_limits_locked(
	struct qcom_battmgr *battmgr, u32 fv_mv, u32 fcc_ua)
{
	int ret;

	ret = qcom_battmgr_oneplus_property_set_locked(battmgr,
		BATTMGR_BAT_PROPERTY_SET, BATT_VOLT_MAX, fv_mv);
	if (ret)
		return ret;

	return qcom_battmgr_oneplus_property_set_locked(battmgr,
		BATTMGR_BAT_PROPERTY_SET, BATT_CHG_CTRL_LIM, fcc_ua);
}

static int qcom_battmgr_oneplus_ffc_restore_normal_locked(
	struct qcom_battmgr *battmgr)
{
	u32 fcc_ua = BATTMGR_ONEPLUS_NORMAL_FCC_UA;
	int ret;
	int fcc_ret;

	if (battmgr->oneplus_ffc_saved_fcc_valid)
		fcc_ua = battmgr->oneplus_ffc_saved_fcc_ua;

	ret = qcom_battmgr_oneplus_property_set_locked(battmgr,
		BATTMGR_BAT_PROPERTY_SET, BATT_VOLT_MAX,
		BATTMGR_ONEPLUS_NORMAL_FV_MV);
	fcc_ret = qcom_battmgr_oneplus_property_set_locked(battmgr,
		BATTMGR_BAT_PROPERTY_SET, BATT_CHG_CTRL_LIM, fcc_ua);

	return ret ? ret : fcc_ret;
}

static int qcom_battmgr_oneplus_ffc_set_full_locked(
	struct qcom_battmgr *battmgr, bool full)
{
	int ret;

	ret = qcom_battmgr_oneplus_property_set_locked(battmgr,
		BATTMGR_BAT_PROPERTY_SET, BATT_CHG_CTRL_EN, full ? 0 : 1);
	if (ret)
		return ret;

	ret = qcom_battmgr_oneplus_property_set_locked(battmgr,
		BATTMGR_BAT_PROPERTY_SET, BATTMGR_ONEPLUS_BATT_SET_FULL,
		full);
	if (ret) {
		if (full)
			qcom_battmgr_oneplus_property_set_locked(battmgr,
				BATTMGR_BAT_PROPERTY_SET, BATT_CHG_CTRL_EN, 1);
		return ret;
	}

	battmgr->oneplus_ffc_full = full;
	return 0;
}

static void qcom_battmgr_oneplus_ffc_reset_locked(
	struct qcom_battmgr *battmgr, enum qcom_battmgr_oneplus_ffc_state state,
	int result)
{
	battmgr->oneplus_ffc_requested = false;
	battmgr->oneplus_ffc_state = state;
	battmgr->oneplus_ffc_step = 0;
	battmgr->oneplus_ffc_fv_count = 0;
	battmgr->oneplus_ffc_fcc_count = 0;
	battmgr->oneplus_ffc_sw_full_count = 0;
	battmgr->oneplus_ffc_hw_full_count = 0;
	battmgr->oneplus_ffc_last_rc = result;
}

static int qcom_battmgr_oneplus_ffc_start_locked(
	struct qcom_battmgr *battmgr)
{
	u32 fcc_ua;
	int ret;

	/* Preserve the firmware-selected normal-path FCC for the CV handoff. */
	battmgr->oneplus_ffc_property_value = 0;
	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_CHG_CTRL_LIM, 0);
	if (!ret) {
		fcc_ua = battmgr->oneplus_ffc_property_value;
		if (fcc_ua >= BATTMGR_ONEPLUS_SW_FULL_ITERM_UA &&
		    fcc_ua <= 10000000) {
			battmgr->oneplus_ffc_saved_fcc_ua = fcc_ua;
			battmgr->oneplus_ffc_saved_fcc_valid = true;
		}
	}

	ret = qcom_battmgr_oneplus_ffc_set_limits_locked(battmgr,
		BATTMGR_ONEPLUS_FFC_FV_MV,
		BATTMGR_ONEPLUS_FFC_STEP0_FCC_UA);
	if (ret)
		return ret;

	battmgr->oneplus_ffc_state = BATTMGR_ONEPLUS_FFC_STEP0;
	battmgr->oneplus_ffc_step = 0;
	battmgr->oneplus_ffc_fv_count = 0;
	battmgr->oneplus_ffc_fcc_count = 0;
	battmgr->oneplus_ffc_sessions++;

	dev_info(battmgr->dev,
		 "Caihong FFC started: raw_soc=%u vbat=%u temp=%d fcc=%u\n",
		 battmgr->oneplus_ffc_raw_soc, battmgr->oneplus_ffc_vbat_uv,
		 battmgr->oneplus_ffc_temp_decic,
		 BATTMGR_ONEPLUS_FFC_STEP0_FCC_UA);

	return 0;
}

static void qcom_battmgr_oneplus_ffc_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(
		to_delayed_work(work), struct qcom_battmgr, oneplus_ffc_work);
	u32 cutoff_ua;
	u32 next_fcc_ua;
	u32 sw_full_counts = BATTMGR_ONEPLUS_SW_FULL_COUNTS;
	u32 delay_ms = BATTMGR_ONEPLUS_FFC_CHECK_MS;
	bool boot_full;
	bool cp_running;
	bool reschedule = false;
	int full_ret;
	int restore_ret;
	int ret;

	if (!READ_ONCE(battmgr->oneplus_ffc_policy) ||
	    !READ_ONCE(battmgr->service_up) ||
	    READ_ONCE(battmgr->oneplus_charge_inhibit))
		return;

	cp_running = qcom_battmgr_oneplus_charge_pump_running();

	mutex_lock(&battmgr->oneplus_lock);
	if (battmgr->oneplus_charge_inhibit)
		goto out_unlock;
	ret = qcom_battmgr_oneplus_ffc_refresh_locked(battmgr);
	if (ret) {
		battmgr->oneplus_ffc_last_rc = ret;
		reschedule = battmgr->oneplus_ffc_requested ||
			battmgr->oneplus_ffc_full;
		goto out_unlock;
	}

	if (!battmgr->usb.online) {
		if (battmgr->oneplus_ffc_full) {
			ret = qcom_battmgr_oneplus_ffc_set_full_locked(
				battmgr, false);
			if (ret) {
				battmgr->oneplus_ffc_last_rc = ret;
				reschedule = true;
				goto out_changed;
			}
		}
		qcom_battmgr_oneplus_ffc_reset_locked(battmgr,
			BATTMGR_ONEPLUS_FFC_IDLE, 0);
		battmgr->oneplus_ffc_saved_fcc_valid = false;
		goto out_changed;
	}

	if (battmgr->oneplus_ffc_boot_reconcile) {
		battmgr->oneplus_ffc_charge_enabled_valid = false;
		ret = qcom_battmgr_oneplus_request_property(battmgr,
			BATTMGR_BAT_PROPERTY_GET, BATT_CHG_CTRL_EN, 0);
		if (ret || !battmgr->oneplus_ffc_charge_enabled_valid) {
			battmgr->oneplus_ffc_last_rc = ret ? ret : -ENODATA;
			reschedule = true;
			goto out_changed;
		}
		battmgr->oneplus_ffc_firmware_full_valid = false;
		full_ret = qcom_battmgr_oneplus_request_property(battmgr,
			BATTMGR_BAT_PROPERTY_GET,
			BATTMGR_ONEPLUS_BATT_SET_FULL, 0);
		boot_full = !battmgr->oneplus_ffc_charge_enabled ||
			(!full_ret &&
			 battmgr->oneplus_ffc_firmware_full_valid &&
			 battmgr->oneplus_ffc_firmware_full) ||
			(battmgr->oneplus_ffc_raw_soc >= 90 &&
			 battmgr->oneplus_ffc_temp_decic >=
				BATTMGR_ONEPLUS_FFC_TEMP_MIN_DECIC &&
			 battmgr->oneplus_ffc_temp_decic <=
				BATTMGR_ONEPLUS_FFC_TEMP_MAX_DECIC &&
			 (battmgr->status.status ==
				POWER_SUPPLY_STATUS_NOT_CHARGING ||
			  (battmgr->oneplus_ffc_vbat_uv <=
				BATTMGR_ONEPLUS_RECHARGE_UV &&
			   battmgr->oneplus_ffc_ibat_ua >
				BATTMGR_ONEPLUS_FULL_IDLE_DISCHARGE_UA)));

		battmgr->oneplus_ffc_boot_reconcile = false;
		if (boot_full) {
			if (battmgr->oneplus_ffc_vbat_uv <=
					BATTMGR_ONEPLUS_RECHARGE_UV) {
				ret = qcom_battmgr_oneplus_ffc_set_full_locked(
					battmgr, false);
				if (!ret)
					ret = qcom_battmgr_oneplus_ffc_restore_normal_locked(
						battmgr);
				qcom_battmgr_oneplus_ffc_reset_locked(battmgr,
					ret ? BATTMGR_ONEPLUS_FFC_ERROR :
					BATTMGR_ONEPLUS_FFC_CV, ret);
				battmgr->oneplus_ffc_requested = !ret;
				reschedule = !ret;
				dev_info(battmgr->dev,
					 "Caihong boot recharge %s at vbat=%u: %d\n",
					 ret ? "failed" : "started",
					 battmgr->oneplus_ffc_vbat_uv, ret);
			} else {
				battmgr->oneplus_ffc_full = true;
				qcom_battmgr_oneplus_ffc_reset_locked(battmgr,
					BATTMGR_ONEPLUS_FFC_FULL, 0);
				reschedule = true;
				dev_info(battmgr->dev,
					 "Caihong boot full state restored at vbat=%u\n",
					 battmgr->oneplus_ffc_vbat_uv);
			}
			goto out_changed;
		}
	}

	if (battmgr->oneplus_ffc_full) {
		if (battmgr->oneplus_ffc_vbat_uv <=
				BATTMGR_ONEPLUS_RECHARGE_UV) {
			ret = qcom_battmgr_oneplus_ffc_set_full_locked(
				battmgr, false);
			if (!ret)
				ret = qcom_battmgr_oneplus_ffc_restore_normal_locked(
					battmgr);
			qcom_battmgr_oneplus_ffc_reset_locked(battmgr,
				ret ? BATTMGR_ONEPLUS_FFC_ERROR :
				BATTMGR_ONEPLUS_FFC_CV, ret);
			battmgr->oneplus_ffc_requested = !ret;
			dev_info(battmgr->dev,
				 "Caihong recharge %s at vbat=%u: %d\n",
				 ret ? "failed" : "started",
				 battmgr->oneplus_ffc_vbat_uv, ret);
		}
		reschedule = true;
		goto out_changed;
	}

	if (!battmgr->oneplus_ffc_requested)
		goto out_unlock;

	if (cp_running) {
		reschedule = true;
		goto out_unlock;
	}

	if (battmgr->oneplus_ffc_temp_decic <
			BATTMGR_ONEPLUS_FFC_TEMP_MIN_DECIC ||
	    battmgr->oneplus_ffc_temp_decic >
			BATTMGR_ONEPLUS_FFC_TEMP_MAX_DECIC) {
		ret = -ERANGE;
		goto abort_restore;
	}

	if (battmgr->oneplus_ffc_vbat_uv >= 4500000) {
		dev_warn(battmgr->dev,
			 "Caihong FFC hard-voltage guard at %u uV\n",
			 battmgr->oneplus_ffc_vbat_uv);
		ret = qcom_battmgr_oneplus_ffc_restore_normal_locked(battmgr);
		qcom_battmgr_oneplus_ffc_reset_locked(battmgr,
			ret ? BATTMGR_ONEPLUS_FFC_ERROR :
			BATTMGR_ONEPLUS_FFC_CV, ret);
		battmgr->oneplus_ffc_requested = !ret;
		reschedule = !ret;
		goto out_changed;
	}

	switch (battmgr->oneplus_ffc_state) {
	case BATTMGR_ONEPLUS_FFC_WAIT:
		/* Stock skips FFC when the raw gauge is already full above 4.435 V. */
		if (battmgr->oneplus_ffc_raw_soc >= 100 &&
		    battmgr->oneplus_ffc_vbat_uv >=
				BATTMGR_ONEPLUS_FULL_PRE_FFC_UV) {
			ret = qcom_battmgr_oneplus_ffc_restore_normal_locked(
				battmgr);
			if (!ret)
				ret = qcom_battmgr_oneplus_ffc_set_full_locked(
					battmgr, true);
			qcom_battmgr_oneplus_ffc_reset_locked(battmgr,
				ret ? BATTMGR_ONEPLUS_FFC_ERROR :
				BATTMGR_ONEPLUS_FFC_FULL, ret);
			dev_info(battmgr->dev,
				 "Caihong pre-FFC full decision: raw_soc=%u vbat=%u rc=%d\n",
				 battmgr->oneplus_ffc_raw_soc,
				 battmgr->oneplus_ffc_vbat_uv, ret);
			reschedule = !ret;
			goto out_changed;
		}
		ret = qcom_battmgr_oneplus_ffc_start_locked(battmgr);
		if (ret)
			goto abort_restore;
		reschedule = true;
		goto out_changed;
	case BATTMGR_ONEPLUS_FFC_STEP0:
		cutoff_ua = BATTMGR_ONEPLUS_FFC_STEP0_CUTOFF_UA;
		next_fcc_ua = BATTMGR_ONEPLUS_FFC_STEP1_FCC_UA;
		break;
	case BATTMGR_ONEPLUS_FFC_STEP1:
		cutoff_ua = BATTMGR_ONEPLUS_FFC_STEP1_CUTOFF_UA;
		next_fcc_ua = 0;
		break;
	case BATTMGR_ONEPLUS_FFC_CV:
		if (battmgr->oneplus_ffc_vbat_uv >
				BATTMGR_ONEPLUS_HW_FULL_FV_UV)
			battmgr->oneplus_ffc_hw_full_count++;
		else
			battmgr->oneplus_ffc_hw_full_count = 0;

		if (battmgr->oneplus_ffc_vbat_uv <=
				BATTMGR_ONEPLUS_SW_FULL_FV_UV) {
			battmgr->oneplus_ffc_sw_full_count = 0;
		} else if (battmgr->oneplus_ffc_ibat_ua < 0) {
			if (abs(battmgr->oneplus_ffc_ibat_ua) <=
					BATTMGR_ONEPLUS_SW_FULL_ITERM_UA)
				battmgr->oneplus_ffc_sw_full_count++;
			else
				battmgr->oneplus_ffc_sw_full_count = 0;
		} else {
			battmgr->oneplus_ffc_sw_full_count++;
			sw_full_counts = BATTMGR_ONEPLUS_SW_FULL_IDLE_COUNTS;
		}

		if (battmgr->oneplus_ffc_hw_full_count >=
				BATTMGR_ONEPLUS_HW_FULL_COUNTS ||
		    battmgr->oneplus_ffc_sw_full_count >=
				sw_full_counts) {
			bool hw_full = battmgr->oneplus_ffc_hw_full_count >=
				BATTMGR_ONEPLUS_HW_FULL_COUNTS;

			ret = qcom_battmgr_oneplus_ffc_set_full_locked(
				battmgr, true);
			qcom_battmgr_oneplus_ffc_reset_locked(battmgr,
				ret ? BATTMGR_ONEPLUS_FFC_ERROR :
				BATTMGR_ONEPLUS_FFC_FULL, ret);
			dev_info(battmgr->dev,
				 "Caihong charge complete (%s): raw_soc=%u vbat=%u ibat=%d rc=%d\n",
				 hw_full ? "hw-fv" : "sw-iterm",
				 battmgr->oneplus_ffc_raw_soc,
				 battmgr->oneplus_ffc_vbat_uv,
				 battmgr->oneplus_ffc_ibat_ua, ret);
			reschedule = !ret;
			goto out_changed;
		}
		reschedule = true;
		goto out_unlock;
	default:
		ret = -EINVAL;
		goto abort_restore;
	}

	if (battmgr->oneplus_ffc_vbat_uv >=
			BATTMGR_ONEPLUS_FFC_CUTOFF_MV * 1000)
		battmgr->oneplus_ffc_fv_count++;
	if (battmgr->oneplus_ffc_ibat_ua < 0 &&
	    abs(battmgr->oneplus_ffc_ibat_ua) < cutoff_ua)
		battmgr->oneplus_ffc_fcc_count++;
	else
		battmgr->oneplus_ffc_fcc_count = 0;

	if (battmgr->oneplus_ffc_fv_count <
			BATTMGR_ONEPLUS_FFC_VOLT_COUNTS &&
	    battmgr->oneplus_ffc_fcc_count <
			BATTMGR_ONEPLUS_FFC_CURRENT_COUNTS) {
		reschedule = true;
		goto out_unlock;
	}

	if (next_fcc_ua) {
		ret = qcom_battmgr_oneplus_ffc_set_limits_locked(battmgr,
			BATTMGR_ONEPLUS_FFC_FV_MV, next_fcc_ua);
		if (ret)
			goto abort_restore;
		battmgr->oneplus_ffc_state = BATTMGR_ONEPLUS_FFC_STEP1;
		battmgr->oneplus_ffc_step = 1;
		battmgr->oneplus_ffc_fv_count = 0;
		battmgr->oneplus_ffc_fcc_count = 0;
		dev_info(battmgr->dev,
			 "Caihong FFC advanced to step 1: vbat=%u ibat=%d\n",
			 battmgr->oneplus_ffc_vbat_uv,
			 battmgr->oneplus_ffc_ibat_ua);
	} else {
		ret = qcom_battmgr_oneplus_ffc_restore_normal_locked(battmgr);
		if (ret)
			goto abort_restore;
		battmgr->oneplus_ffc_state = BATTMGR_ONEPLUS_FFC_CV;
		battmgr->oneplus_ffc_step = 2;
		battmgr->oneplus_ffc_fv_count = 0;
		battmgr->oneplus_ffc_fcc_count = 0;
		battmgr->oneplus_ffc_sw_full_count = 0;
		battmgr->oneplus_ffc_hw_full_count = 0;
		dev_info(battmgr->dev,
			 "Caihong FFC complete; entering 4455-mV CV: vbat=%u ibat=%d\n",
			 battmgr->oneplus_ffc_vbat_uv,
			 battmgr->oneplus_ffc_ibat_ua);
	}
	reschedule = true;
	goto out_changed;

abort_restore:
	restore_ret = qcom_battmgr_oneplus_ffc_restore_normal_locked(battmgr);
	if (!ret)
		ret = restore_ret;
	qcom_battmgr_oneplus_ffc_reset_locked(battmgr,
		BATTMGR_ONEPLUS_FFC_ERROR, ret);
	dev_warn(battmgr->dev,
		 "Caihong FFC aborted: rc=%d restore=%d raw_soc=%u vbat=%u temp=%d\n",
		 ret, restore_ret, battmgr->oneplus_ffc_raw_soc,
		 battmgr->oneplus_ffc_vbat_uv,
		 battmgr->oneplus_ffc_temp_decic);

out_changed:
	power_supply_changed(battmgr->bat_psy);
out_unlock:
	mutex_unlock(&battmgr->oneplus_lock);

	if (reschedule)
		mod_delayed_work(system_long_wq, &battmgr->oneplus_ffc_work,
			msecs_to_jiffies(delay_ms));
}

int qcom_battmgr_caihong_notify_fastchg_complete(struct power_supply *psy)
{
	struct qcom_battmgr *battmgr;

	if (!psy)
		return -EINVAL;

	battmgr = power_supply_get_drvdata(psy);
	if (!battmgr || psy != battmgr->bat_psy)
		return -EINVAL;
	if (!battmgr->oneplus_ffc_policy)
		return -EOPNOTSUPP;

	mutex_lock(&battmgr->oneplus_lock);
	if (!battmgr->oneplus_ffc_full) {
		battmgr->oneplus_ffc_requested = true;
		battmgr->oneplus_ffc_state = BATTMGR_ONEPLUS_FFC_WAIT;
		battmgr->oneplus_ffc_step = 0;
		battmgr->oneplus_ffc_fv_count = 0;
		battmgr->oneplus_ffc_fcc_count = 0;
		battmgr->oneplus_ffc_sw_full_count = 0;
		battmgr->oneplus_ffc_hw_full_count = 0;
		battmgr->oneplus_ffc_last_rc = 0;
	}
	mutex_unlock(&battmgr->oneplus_lock);

	mod_delayed_work(system_long_wq, &battmgr->oneplus_ffc_work,
		msecs_to_jiffies(BATTMGR_ONEPLUS_FFC_START_DELAY_MS));

	return 0;
}
EXPORT_SYMBOL_GPL(qcom_battmgr_caihong_notify_fastchg_complete);

static ssize_t oneplus_ffc_status_show(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);

	return sysfs_emit(buf,
		"enabled=%u requested=%u full=%u state=%u step=%u sessions=%u "
		"samples=%u raw_soc=%u vbat_uv=%u ibat_ua=%d temp_decic=%d "
		"fv_count=%u fcc_count=%u full_count=%u hw_full_count=%u "
		"saved_fcc_ua=%u last_rc=%d\n",
		READ_ONCE(battmgr->oneplus_ffc_policy),
		READ_ONCE(battmgr->oneplus_ffc_requested),
		READ_ONCE(battmgr->oneplus_ffc_full),
		READ_ONCE(battmgr->oneplus_ffc_state),
		READ_ONCE(battmgr->oneplus_ffc_step),
		READ_ONCE(battmgr->oneplus_ffc_sessions),
		READ_ONCE(battmgr->oneplus_ffc_samples),
		READ_ONCE(battmgr->oneplus_ffc_raw_soc),
		READ_ONCE(battmgr->oneplus_ffc_vbat_uv),
		READ_ONCE(battmgr->oneplus_ffc_ibat_ua),
		READ_ONCE(battmgr->oneplus_ffc_temp_decic),
		READ_ONCE(battmgr->oneplus_ffc_fv_count),
		READ_ONCE(battmgr->oneplus_ffc_fcc_count),
		READ_ONCE(battmgr->oneplus_ffc_sw_full_count),
		READ_ONCE(battmgr->oneplus_ffc_hw_full_count),
		READ_ONCE(battmgr->oneplus_ffc_saved_fcc_ua),
		READ_ONCE(battmgr->oneplus_ffc_last_rc));
}
static DEVICE_ATTR_RO(oneplus_ffc_status);

static struct attribute *qcom_battmgr_oneplus_ffc_attrs[] = {
	&dev_attr_oneplus_ffc_status.attr,
	NULL,
};

static const struct attribute_group qcom_battmgr_oneplus_ffc_group = {
	.attrs = qcom_battmgr_oneplus_ffc_attrs,
};

static int qcom_battmgr_caihong_update_usb_property(
	struct qcom_battmgr *battmgr, enum power_supply_property psp)
{
	if (!battmgr->oneplus_charge_control ||
	    psp != POWER_SUPPLY_PROP_USB_TYPE)
		return -EOPNOTSUPP;

	return qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_USB_PROPERTY_GET, USB_ADAP_TYPE, 0);
}

static int qcom_battmgr_caihong_update_battery_property(
	struct qcom_battmgr *battmgr, enum power_supply_property psp)
{
	s64 derived_uw;
	int current_ua;
	int ret;

	if (!battmgr->oneplus_power_now_from_vi ||
	    psp != POWER_SUPPLY_PROP_POWER_NOW)
		return -EOPNOTSUPP;

	/*
	 * Product charging operations can deliberately retain the policy lock
	 * while coordinating both charge pumps.  A userspace POWER_NOW read must
	 * never wait behind that work because it would make the task unfreezable
	 * during suspend and unkillable during shutdown.  Fall back to the firmware
	 * POWER_NOW value when the derived-value path is busy.
	 */
	if (!mutex_trylock(&battmgr->oneplus_lock))
		return -EOPNOTSUPP;

	/* Keep the firmware value for comparison, but do not expose it directly. */
	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_POWER_NOW, 0);
	if (ret)
		goto out_unlock;
	battmgr->oneplus_power_raw_uw = battmgr->status.power_now;

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_VOLT_NOW, 0);
	if (ret)
		goto out_unlock;

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_CURR_NOW, 0);
	if (ret)
		goto out_unlock;

	current_ua = qcom_battmgr_oneplus_battery_current(
		battmgr, battmgr->status.current_now);
	derived_uw = div_s64((s64)battmgr->status.voltage_now * current_ua,
			       1000000);
	if (derived_uw > INT_MAX || derived_uw < INT_MIN) {
		ret = -ERANGE;
		goto out_unlock;
	}

	battmgr->oneplus_power_voltage_uv = battmgr->status.voltage_now;
	battmgr->oneplus_power_current_ua = current_ua;
	battmgr->oneplus_power_derived_uw = derived_uw;
	battmgr->status.power_now = derived_uw;
	battmgr->oneplus_power_samples++;

out_unlock:
	battmgr->oneplus_power_last_rc = ret;
	mutex_unlock(&battmgr->oneplus_lock);
	return ret;
}

static void qcom_battmgr_oneplus_otg_init_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(
		work, struct qcom_battmgr, oneplus_otg_init_work);
	int typec_rc;
	int ap_rc;

	mutex_lock(&battmgr->oneplus_lock);
	if (!battmgr->oneplus_otg_control || !battmgr->service_up) {
		mutex_unlock(&battmgr->oneplus_lock);
		return;
	}

	battmgr->oneplus_otg_init_attempts++;
	typec_rc = qcom_battmgr_oneplus_property_set_locked(
		battmgr, BATTMGR_USB_PROPERTY_SET,
		BATTMGR_ONEPLUS_USB_TYPEC_MODE,
		BATTMGR_ONEPLUS_TYPEC_ROLE_DRP);
	ap_rc = qcom_battmgr_oneplus_property_set_locked(
		battmgr, BATTMGR_USB_PROPERTY_SET,
		BATTMGR_ONEPLUS_USB_OTG_AP_ENABLE, 1);
	battmgr->oneplus_otg_typec_mode_rc = typec_rc;
	battmgr->oneplus_otg_ap_enable_rc = ap_rc;
	battmgr->oneplus_otg_initialized = !typec_rc && !ap_rc;
	mutex_unlock(&battmgr->oneplus_lock);

	dev_info(battmgr->dev,
		 "Caihong OTG firmware init: typec_drp=%d otg_ap_enable=%d\n",
		 typec_rc, ap_rc);
}

static void qcom_battmgr_oneplus_otg_event_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(
		to_delayed_work(work), struct qcom_battmgr,
		oneplus_otg_event_work);
	bool enable;
	int ret;

	enable = READ_ONCE(battmgr->oneplus_otg_vbus_requested);

	mutex_lock(&battmgr->oneplus_lock);
	if (!battmgr->oneplus_otg_control || !battmgr->service_up) {
		mutex_unlock(&battmgr->oneplus_lock);
		return;
	}

	ret = qcom_battmgr_oneplus_property_set_locked(
		battmgr, BATTMGR_USB_PROPERTY_SET,
		BATTMGR_ONEPLUS_USB_OTG_VBUS_ENABLE, enable);
	battmgr->oneplus_otg_vbus_rc = ret;
	mutex_unlock(&battmgr->oneplus_lock);

	dev_info(battmgr->dev, "Caihong OTG VBUS %s: %d\n",
		 enable ? "enable" : "disable", ret);
}

static ssize_t oneplus_otg_diagnostics_show(struct device *dev,
					     struct device_attribute *attr,
					     char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);

	return sysfs_emit(buf,
		"revision=otg-ap-init-v1 enabled=%u service_up=%u initialized=%u "
		"init_attempts=%u typec_mode_rc=%d otg_ap_enable_rc=%d "
		"vbus_requested=%u vbus_rc=%d last_notification=%#x "
		"otg_enable=%u otg_disable=%u typec_state=%u cid=%u\n",
		READ_ONCE(battmgr->oneplus_otg_control),
		READ_ONCE(battmgr->service_up),
		READ_ONCE(battmgr->oneplus_otg_initialized),
		READ_ONCE(battmgr->oneplus_otg_init_attempts),
		READ_ONCE(battmgr->oneplus_otg_typec_mode_rc),
		READ_ONCE(battmgr->oneplus_otg_ap_enable_rc),
		READ_ONCE(battmgr->oneplus_otg_vbus_requested),
		READ_ONCE(battmgr->oneplus_otg_vbus_rc),
		READ_ONCE(battmgr->oneplus_otg_last_notification),
		READ_ONCE(battmgr->oneplus_otg_enable_events),
		READ_ONCE(battmgr->oneplus_otg_disable_events),
		READ_ONCE(battmgr->oneplus_otg_typec_events),
		READ_ONCE(battmgr->oneplus_otg_cid_events));
}
static DEVICE_ATTR_RO(oneplus_otg_diagnostics);

static ssize_t oneplus_power_diagnostics_show(struct device *dev,
					       struct device_attribute *attr,
					       char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);

	return sysfs_emit(buf,
		"source=voltage-times-current enabled=%u samples=%u last_rc=%d "
		"raw_power_uw=%d derived_power_uw=%d voltage_uv=%u current_ua=%d\n",
		READ_ONCE(battmgr->oneplus_power_now_from_vi),
		READ_ONCE(battmgr->oneplus_power_samples),
		READ_ONCE(battmgr->oneplus_power_last_rc),
		READ_ONCE(battmgr->oneplus_power_raw_uw),
		READ_ONCE(battmgr->oneplus_power_derived_uw),
		READ_ONCE(battmgr->oneplus_power_voltage_uv),
		READ_ONCE(battmgr->oneplus_power_current_ua));
}
static DEVICE_ATTR_RO(oneplus_power_diagnostics);

static struct attribute *qcom_battmgr_oneplus_otg_attrs[] = {
	&dev_attr_oneplus_otg_diagnostics.attr,
	&dev_attr_oneplus_power_diagnostics.attr,
	&dev_attr_oneplus_fastchg_status.attr,
	NULL,
};

static const struct attribute_group qcom_battmgr_oneplus_otg_group = {
	.attrs = qcom_battmgr_oneplus_otg_attrs,
};

static int qcom_battmgr_oneplus_restore_buck_locked(
	struct qcom_battmgr *battmgr)
{
	int ret;

	ret = qcom_battmgr_oneplus_property_set_locked(
		battmgr, BATTMGR_USB_PROPERTY_SET, USB_INPUT_CURR_LIMIT,
		BATTMGR_ONEPLUS_USB_ICL_UNSUSPEND_UA);
	battmgr->oneplus_pps_buck_restore_rc = ret;
	if (!ret)
		battmgr->oneplus_pps_buck_suspended = false;

	return ret;
}

static int qcom_battmgr_oneplus_fixed_5v_locked(struct qcom_battmgr *battmgr)
{
	int ret;

	ret = qcom_battmgr_oneplus_property_set_locked(
		battmgr, BATTMGR_BAT_PROPERTY_SET,
		BATTMGR_ONEPLUS_BATT_SET_PDO, BATTMGR_ONEPLUS_FIXED_5V_MV);
	if (ret)
		return ret;
	battmgr->oneplus_pps_source_request_mv =
		BATTMGR_ONEPLUS_FIXED_5V_MV;

	/*
	 * The vendor PPS exit path first leaves PPS mode, then removes PPS_VOTER
	 * from the wired-input-suspend votable.  Its SM8650 ADSP backend maps that
	 * removal to USB_INPUT_CURR_LIMIT = U32_MAX.  Always send the restore here
	 * so a new test can recover a suspend left by an interrupted userspace run.
	 */
	return qcom_battmgr_oneplus_restore_buck_locked(battmgr);
}

static int __maybe_unused qcom_battmgr_oneplus_suspend_buck_locked(
	struct qcom_battmgr *battmgr)
{
	int ret;

	/* Match PPS_VOTER in the vendor PPS entry path. */
	ret = qcom_battmgr_oneplus_property_set_locked(
		battmgr, BATTMGR_USB_PROPERTY_SET, USB_INPUT_CURR_LIMIT,
		BATTMGR_ONEPLUS_USB_ICL_SUSPEND_UA);
	battmgr->oneplus_pps_buck_suspend_rc = ret;
	if (!ret)
		battmgr->oneplus_pps_buck_suspended = true;

	return ret;
}

static int qcom_battmgr_oneplus_set_pps_locked(struct qcom_battmgr *battmgr,
						       u32 voltage_mv, u32 current_ma)
{
	int ret;

	/* Match the vendor firmware ABI: program voltage before current. */
	ret = qcom_battmgr_oneplus_property_set_locked(
		battmgr, BATTMGR_USB_PROPERTY_SET,
		BATTMGR_ONEPLUS_USB_SET_PPS_VOLT, voltage_mv);
	if (ret)
		return ret;

	return qcom_battmgr_oneplus_property_set_locked(
		battmgr, BATTMGR_USB_PROPERTY_SET,
		BATTMGR_ONEPLUS_USB_SET_PPS_CURR, current_ma);
}

/*
 * Expose the same firmware ICL request used by the PPS entry/exit path
 * through the generic USB power-supply API. The USB descriptor historically
 * exposed this value as read-only, which left the standalone VOOC PHY unable
 * to perform the vendor WIRED_CHARGE_SUSPEND handoff. Keep this write path
 * gated by the Caihong PPS firmware extension so other battmgr variants do
 * not gain an unvalidated control.
 */
static int qcom_battmgr_usb_set_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 const union power_supply_propval *val)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	u32 request;
	int ret;

	if (psp != POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT ||
	    !battmgr->oneplus_pps_read_buffer)
		return -EINVAL;
	if (!battmgr->service_up)
		return -ENOTCONN;

	/* The vendor USB HAL uses a negative ICL to remove its suspend vote. */
	request = val->intval < 0 ? U32_MAX : (u32)val->intval;

	mutex_lock(&battmgr->oneplus_lock);
	ret = qcom_battmgr_oneplus_property_set_locked(
		battmgr, BATTMGR_USB_PROPERTY_SET, USB_INPUT_CURR_LIMIT,
		request);
	mutex_unlock(&battmgr->oneplus_lock);

	return ret;
}

static int qcom_battmgr_usb_property_is_writeable(
		struct power_supply *psy, enum power_supply_property psp)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);

	return psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT &&
	       battmgr->oneplus_pps_read_buffer;
}

static int qcom_battmgr_oneplus_read_cp_adc(struct power_supply *cp_psy,
					    bool use_vout,
					    u32 *vin_uv, u32 *output_uv)
{
	union power_supply_propval val;
	int ret;

	ret = power_supply_get_property(cp_psy,
					POWER_SUPPLY_PROP_VOLTAGE_NOW, &val);
	if (ret)
		return ret;
	if (val.intval <= 0)
		return -EAGAIN;
	*vin_uv = val.intval;

	ret = power_supply_get_property(cp_psy, use_vout ?
					POWER_SUPPLY_PROP_VOLTAGE_AVG :
					POWER_SUPPLY_PROP_VOLTAGE_OCV, &val);
	if (ret)
		return ret;
	if (val.intval <= 0)
		return -EAGAIN;
	*output_uv = val.intval;

	return 0;
}

static int qcom_battmgr_oneplus_read_cp_ibus(struct power_supply *cp_psy,
					     u32 *ibus_ua)
{
	union power_supply_propval val;
	int ret;

	ret = power_supply_get_property(cp_psy,
					POWER_SUPPLY_PROP_CURRENT_NOW, &val);
	if (ret)
		return ret;
	if (val.intval < 0)
		return -EAGAIN;
	*ibus_ua = val.intval;

	return 0;
}

static int qcom_battmgr_oneplus_read_cp_output(
	struct power_supply *cp_psy, bool use_vout, u32 *output_uv)
{
	union power_supply_propval val;
	int ret;

	ret = power_supply_get_property(cp_psy, use_vout ?
					POWER_SUPPLY_PROP_VOLTAGE_AVG :
					POWER_SUPPLY_PROP_VOLTAGE_OCV,
					&val);
	if (ret)
		return ret;
	if (val.intval <= 0)
		return -EAGAIN;

	*output_uv = val.intval;
	return 0;
}

static int qcom_battmgr_oneplus_set_cp_prepared(struct power_supply *cp_psy,
						 bool prepared)
{
	union power_supply_propval val = { .intval = prepared };
	int ret;

	ret = power_supply_set_property(cp_psy, POWER_SUPPLY_PROP_CALIBRATE,
					&val);
	if (ret)
		return ret;

	val.intval = !prepared;
	ret = power_supply_get_property(cp_psy, POWER_SUPPLY_PROP_CALIBRATE,
					&val);
	if (ret)
		return ret;

	return !!val.intval == prepared ? 0 : -EIO;
}

static int qcom_battmgr_oneplus_set_cp_start_target(
	struct power_supply *cp_psy, u32 target_uv)
{
	union power_supply_propval val = { .intval = target_uv };
	int ret;

	ret = power_supply_set_property(cp_psy,
					POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
					&val);
	if (ret)
		return ret;

	val.intval = -1;
	ret = power_supply_get_property(cp_psy,
					POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
					&val);
	if (ret)
		return ret;

	return val.intval == target_uv ? 0 : -EIO;
}

static int qcom_battmgr_oneplus_run_cp(struct power_supply *cp_psy,
				       u32 run_ms)
{
	union power_supply_propval val = { .intval = run_ms };

	return power_supply_set_property(cp_psy, POWER_SUPPLY_PROP_CALIBRATE,
					 &val);
}

static int qcom_battmgr_oneplus_cp_run_thread(void *data)
{
	struct qcom_battmgr_oneplus_cp_run_ctx *ctx = data;

	ctx->result = qcom_battmgr_oneplus_run_cp(ctx->cp_psy, ctx->run_ms);
	complete(&ctx->done);

	return 0;
}

static int qcom_battmgr_oneplus_require_cp_active(
	struct power_supply *cp_psy, u32 *ibus_ua)
{
	union power_supply_propval val;
	int ret;

	ret = power_supply_get_property(cp_psy, POWER_SUPPLY_PROP_ONLINE, &val);
	if (ret)
		return ret;
	if (!val.intval)
		return -EIO;

	ret = power_supply_get_property(cp_psy, POWER_SUPPLY_PROP_STATUS, &val);
	if (ret)
		return ret;
	if (val.intval != POWER_SUPPLY_STATUS_CHARGING)
		return -EIO;

	ret = qcom_battmgr_oneplus_read_cp_ibus(cp_psy, ibus_ua);
	if (ret)
		return ret;

	return *ibus_ua ? 0 : -ERANGE;
}

static int qcom_battmgr_oneplus_require_cp_active_bounded(
	struct power_supply *cp_psy, u32 *ibus_ua, u32 ibus_max_ua,
	u32 *range_rechecks, u32 *range_recoveries)
{
	unsigned int attempt;
	int ret;

	ret = qcom_battmgr_oneplus_require_cp_active(cp_psy, ibus_ua);
	/*
	 * ONLINE and STATUS are separate power-supply reads.  While a session is
	 * running, one of them can transiently report a stopped pump even though
	 * both keep delivering (measured mid-session at 63 s).  Confirm that edge
	 * for a few samples before treating it as a real shutdown; genuine
	 * removals stay low and are still fatal after the window.
	 */
	for (attempt = 0; attempt < BATTMGR_ONEPLUS_CP_DUAL_STATE_RECHECKS &&
			  ret == -EIO; attempt++) {
		msleep(BATTMGR_ONEPLUS_CP_DUAL_STATE_RECHECK_MS);
		(*range_rechecks)++;
		ret = qcom_battmgr_oneplus_require_cp_active(cp_psy, ibus_ua);
		if (!ret)
			(*range_recoveries)++;
	}
	if (ret && ret != -ERANGE)
		return ret;
	if (!ret && *ibus_ua <= ibus_max_ua)
		return 0;

	/*
	 * Mirror the physical driver's numeric-window confirmation.  A stopped
	 * pump, status fault or I/O error remains immediate; only a zero or
	 * over-limit ADC value is sampled twice more before it becomes fatal.
	 */
	for (attempt = 0;
	     attempt < BATTMGR_ONEPLUS_CP_DUAL_IBUS_RECHECKS; attempt++) {
		usleep_range(BATTMGR_ONEPLUS_CP_DUAL_IBUS_RECHECK_MIN_US,
			      BATTMGR_ONEPLUS_CP_DUAL_IBUS_RECHECK_MAX_US);
		(*range_rechecks)++;
		ret = qcom_battmgr_oneplus_require_cp_active(cp_psy, ibus_ua);
		if (ret && ret != -ERANGE)
			return ret;
		if (!ret && *ibus_ua <= ibus_max_ua) {
			(*range_recoveries)++;
			return 0;
		}
	}

	return ret ? ret : -ERANGE;
}

static int qcom_battmgr_oneplus_cancel_cp(struct power_supply *cp_psy)
{
	union power_supply_propval val = {
		.intval = BATTMGR_ONEPLUS_CP_POLICY_CANCEL,
	};

	return power_supply_set_property(cp_psy, POWER_SUPPLY_PROP_CALIBRATE,
					 &val);
}

static int qcom_battmgr_oneplus_kick_cp_watchdog(
	struct power_supply *cp_psy)
{
	union power_supply_propval val;

	if (!cp_psy)
		return 0;

	/* The board's downstream SC8547A watchdog-reset callback reads REG07. */
	return power_supply_get_property(cp_psy, POWER_SUPPLY_PROP_ONLINE, &val);
}

static int qcom_battmgr_oneplus_kick_cp_watchdogs(
	struct power_supply *first, struct power_supply *second)
{
	int ret;

	ret = qcom_battmgr_oneplus_kick_cp_watchdog(first);
	if (ret)
		return ret;

	return qcom_battmgr_oneplus_kick_cp_watchdog(second);
}

static int qcom_battmgr_oneplus_require_cp_off(const char *name)
{
	struct power_supply *cp_psy;
	union power_supply_propval val;
	int ret;

	cp_psy = power_supply_get_by_name(name);
	if (!cp_psy)
		return -ENODEV;

	ret = power_supply_get_property(cp_psy, POWER_SUPPLY_PROP_ONLINE, &val);
	if (ret)
		goto out_put;
	if (val.intval) {
		ret = -EBUSY;
		goto out_put;
	}

	ret = power_supply_get_property(cp_psy, POWER_SUPPLY_PROP_STATUS, &val);
	if (!ret && val.intval == POWER_SUPPLY_STATUS_CHARGING)
		ret = -EBUSY;

out_put:
	power_supply_put(cp_psy);
	return ret;
}

static u32 qcom_battmgr_oneplus_feedback_step_mv(u32 error_uv)
{
	if (error_uv >= 2000000)
		return 2000;
	if (error_uv >= 1000000)
		return 1000;
	if (error_uv >= 500000)
		return 500;
	if (error_uv >= 200000)
		return 200;

	return 100;
}

static void qcom_battmgr_oneplus_pps_fallback_locked(
	struct qcom_battmgr *battmgr, int request_ret);

static int qcom_battmgr_oneplus_ramp_pps_locked(
	struct qcom_battmgr *battmgr, u32 max_voltage_mv,
	u32 current_ma, struct power_supply *watchdog_psy,
	struct power_supply *second_watchdog_psy)
{
	u32 coarse_max_mv = min(max_voltage_mv,
				BATTMGR_ONEPLUS_RAMP_PPS_MAX_MV);
	u32 last_voltage_mv = 0;
	u32 voltage_mv;
	int ret;

	for (voltage_mv = BATTMGR_ONEPLUS_TEST_PPS_MV;
	     voltage_mv <= coarse_max_mv;
	     voltage_mv += BATTMGR_ONEPLUS_RAMP_PPS_STEP_MV) {
		ret = qcom_battmgr_oneplus_set_pps_locked(
			battmgr, voltage_mv, current_ma);
		if (ret)
			goto fallback;
		last_voltage_mv = voltage_mv;
		msleep(BATTMGR_ONEPLUS_RAMP_DELAY_MS);
		ret = qcom_battmgr_oneplus_kick_cp_watchdogs(
			watchdog_psy, second_watchdog_psy);
		if (ret)
			goto fallback;
	}

	for (voltage_mv = last_voltage_mv +
			  BATTMGR_ONEPLUS_RAMP_PPS_FINE_STEP_MV;
	     voltage_mv <= max_voltage_mv;
	     voltage_mv += BATTMGR_ONEPLUS_RAMP_PPS_FINE_STEP_MV) {
		ret = qcom_battmgr_oneplus_set_pps_locked(
			battmgr, voltage_mv, current_ma);
		if (ret)
			goto fallback;
		last_voltage_mv = voltage_mv;
		msleep(BATTMGR_ONEPLUS_RAMP_DELAY_MS);
		ret = qcom_battmgr_oneplus_kick_cp_watchdogs(
			watchdog_psy, second_watchdog_psy);
		if (ret)
			goto fallback;
	}

	/*
	 * A dynamic 2:1 target commonly ends in 50 mV. Do not silently stop at
	 * the preceding 100-mV ramp point: the downstream policy can issue an
	 * exact millivolt request, and the PPS transport performs any required
	 * source-step quantization.
	 */
	if (last_voltage_mv < max_voltage_mv) {
		ret = qcom_battmgr_oneplus_set_pps_locked(
			battmgr, max_voltage_mv, current_ma);
		if (ret)
			goto fallback;
		msleep(BATTMGR_ONEPLUS_RAMP_DELAY_MS);
		ret = qcom_battmgr_oneplus_kick_cp_watchdogs(
			watchdog_psy, second_watchdog_psy);
		if (ret)
			goto fallback;
	}

	return 0;

fallback:
	qcom_battmgr_oneplus_pps_fallback_locked(battmgr, ret);
	return ret;
}

static void qcom_battmgr_oneplus_pps_fallback_locked(
	struct qcom_battmgr *battmgr, int request_ret)
{
	int fallback_ret;

	fallback_ret = qcom_battmgr_oneplus_fixed_5v_locked(battmgr);
	if (fallback_ret)
		dev_err(battmgr->dev,
			"PPS request and fixed-5V fallback failed: %d, %d\n",
			request_ret, fallback_ret);
}

static ssize_t oneplus_fixed_5v_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	int ret;

	if (!sysfs_streq(buf, "5000"))
		return -EINVAL;

	mutex_lock(&battmgr->oneplus_lock);
	if (battmgr->oneplus_policy_running ||
	    battmgr->oneplus_pps_5m_running ||
	    battmgr->oneplus_secondary_running ||
	    battmgr->oneplus_dual_running) {
		ret = -EBUSY;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
					   USB_ONLINE, 0);
	if (ret)
		goto out_unlock;
	if (!battmgr->usb.online) {
		ret = -ENODEV;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_pps_request(battmgr);
	if (ret)
		goto out_unlock;
	if (!qcom_battmgr_oneplus_has_fixed_5v(battmgr)) {
		ret = -EOPNOTSUPP;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_fixed_5v_locked(battmgr);

out_unlock:
	mutex_unlock(&battmgr->oneplus_lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_WO(oneplus_fixed_5v);

static ssize_t oneplus_pps_5v5_1a_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	int ret;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;

	mutex_lock(&battmgr->oneplus_lock);
	if (battmgr->oneplus_policy_running ||
	    battmgr->oneplus_pps_5m_running ||
	    battmgr->oneplus_secondary_running ||
	    battmgr->oneplus_dual_running) {
		ret = -EBUSY;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
					   USB_ONLINE, 0);
	if (ret)
		goto out_unlock;
	if (!battmgr->usb.online) {
		ret = -ENODEV;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_pps_request(battmgr);
	if (ret)
		goto out_unlock;
	if (!qcom_battmgr_oneplus_has_fixed_5v(battmgr) ||
	    !qcom_battmgr_oneplus_has_pps(battmgr,
					 BATTMGR_ONEPLUS_TEST_PPS_MV,
					 BATTMGR_ONEPLUS_TEST_PPS_MA)) {
		ret = -EOPNOTSUPP;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_set_pps_locked(
		battmgr, BATTMGR_ONEPLUS_TEST_PPS_MV,
		BATTMGR_ONEPLUS_TEST_PPS_MA);
	if (ret)
		qcom_battmgr_oneplus_pps_fallback_locked(battmgr, ret);

out_unlock:
	mutex_unlock(&battmgr->oneplus_lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_WO(oneplus_pps_5v5_1a);

static ssize_t oneplus_pps_ramp_9v_1a_store(struct device *dev,
					     struct device_attribute *attr,
					     const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	int ret;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;

	mutex_lock(&battmgr->oneplus_lock);
	if (battmgr->oneplus_policy_running ||
	    battmgr->oneplus_pps_5m_running ||
	    battmgr->oneplus_secondary_running ||
	    battmgr->oneplus_dual_running) {
		ret = -EBUSY;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
					   USB_ONLINE, 0);
	if (ret)
		goto out_unlock;
	if (!battmgr->usb.online) {
		ret = -ENODEV;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_pps_request(battmgr);
	if (ret)
		goto out_unlock;
	if (!qcom_battmgr_oneplus_has_fixed_5v(battmgr) ||
	    !qcom_battmgr_oneplus_has_pps_range(
		    battmgr, BATTMGR_ONEPLUS_TEST_PPS_MV,
		    BATTMGR_ONEPLUS_RAMP_PPS_MAX_MV,
		    BATTMGR_ONEPLUS_TEST_PPS_MA)) {
		ret = -EOPNOTSUPP;
		goto out_unlock;
	}

	/*
	 * Keep both charge pumps off.  The vendor policy also starts at 5.5 V
	 * and raises VBUS in bounded steps before it attempts to start a pump.
	 * This development-only endpoint stops at 9 V and 1 A and never starts
	 * either pump; userspace must explicitly request the fixed-5-V fallback
	 * after collecting source/ADC telemetry.
	 */
	ret = qcom_battmgr_oneplus_ramp_pps_locked(
		battmgr, BATTMGR_ONEPLUS_RAMP_PPS_MAX_MV,
		BATTMGR_ONEPLUS_TEST_PPS_MA, NULL, NULL);

out_unlock:
	mutex_unlock(&battmgr->oneplus_lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_WO(oneplus_pps_ramp_9v_1a);

static ssize_t oneplus_pps_ramp_9v2_1a_store(struct device *dev,
					      struct device_attribute *attr,
					      const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	int ret;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;

	mutex_lock(&battmgr->oneplus_lock);
	if (battmgr->oneplus_policy_running ||
	    battmgr->oneplus_pps_5m_running ||
	    battmgr->oneplus_secondary_running ||
	    battmgr->oneplus_dual_running) {
		ret = -EBUSY;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
					   USB_ONLINE, 0);
	if (ret)
		goto out_unlock;
	if (!battmgr->usb.online) {
		ret = -ENODEV;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_pps_request(battmgr);
	if (ret)
		goto out_unlock;
	if (!qcom_battmgr_oneplus_has_fixed_5v(battmgr) ||
	    !qcom_battmgr_oneplus_has_pps_range(
		    battmgr, BATTMGR_ONEPLUS_TEST_PPS_MV,
		    BATTMGR_ONEPLUS_RAMP_PPS_9V2_MAX_MV,
		    BATTMGR_ONEPLUS_TEST_PPS_MA)) {
		ret = -EOPNOTSUPP;
		goto out_unlock;
	}

	/*
	 * Preserve the validated 5.5-V-to-9-V coarse ramp, then follow the
	 * vendor policy's near-target 100-mV steps to 9.2 V.  This endpoint
	 * never enables a charge pump and remains capped at 1 A.
	 */
	ret = qcom_battmgr_oneplus_ramp_pps_locked(
		battmgr, BATTMGR_ONEPLUS_RAMP_PPS_9V2_MAX_MV,
		BATTMGR_ONEPLUS_TEST_PPS_MA, NULL, NULL);

out_unlock:
	mutex_unlock(&battmgr->oneplus_lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_WO(oneplus_pps_ramp_9v2_1a);

static const char *qcom_battmgr_oneplus_2to1_stage_name(
	enum qcom_battmgr_oneplus_2to1_stage stage)
{
	switch (stage) {
	case BATTMGR_ONEPLUS_2TO1_IDLE:
		return "idle";
	case BATTMGR_ONEPLUS_2TO1_USB_ONLINE:
		return "usb_online";
	case BATTMGR_ONEPLUS_2TO1_VBAT:
		return "vbat";
	case BATTMGR_ONEPLUS_2TO1_CAPABILITIES:
		return "capabilities";
	case BATTMGR_ONEPLUS_2TO1_CP_PREPARE:
		return "cp_prepare";
	case BATTMGR_ONEPLUS_2TO1_BUCK_SUSPEND:
		return "buck_suspend";
	case BATTMGR_ONEPLUS_2TO1_BUCK_ACTIVE:
		return "buck_active";
	case BATTMGR_ONEPLUS_2TO1_RAMP:
		return "ramp";
	case BATTMGR_ONEPLUS_2TO1_FEEDBACK:
		return "feedback";
	case BATTMGR_ONEPLUS_2TO1_COMPLETE:
		return "complete";
	default:
		return "unknown";
	}
}

static ssize_t oneplus_pps_ramp_2to1_1a_show(struct device *dev,
					      struct device_attribute *attr,
					      char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	enum qcom_battmgr_oneplus_2to1_stage stage;
	u32 pump_target_mv;
	u32 source_request_mv;
	u32 current_ma;
	u32 feedback_request_mv[BATTMGR_ONEPLUS_CP_FEEDBACK_RECORDS];
	u32 feedback_vin_uv[BATTMGR_ONEPLUS_CP_FEEDBACK_RECORDS];
	u32 feedback_attempts;
	u32 feedback_stable_samples;
	u32 cp_vbat_uv;
	u32 cp_vin_uv;
	u32 cp_adc_attempts;
	bool cp_output_uses_vout;
	u32 companion_vin_uv;
	u32 companion_output_uv;
	u32 companion_adc_attempts;
	u32 attempts;
	u32 vbat_uv;
	bool cp_prepared;
	bool buck_suspended;
	bool from_cache;
	int cp_prepare_rc;
	int companion_prepare_rc;
	int cp_restore_rc;
	int buck_restore_rc;
	int buck_suspend_rc;
	int result;
	int len;
	unsigned int i;

	mutex_lock(&battmgr->oneplus_lock);
	result = battmgr->oneplus_pps_2to1_result;
	stage = battmgr->oneplus_pps_2to1_stage;
	vbat_uv = battmgr->oneplus_pps_vbat_uv;
	attempts = battmgr->oneplus_pps_vbat_attempts;
	from_cache = battmgr->oneplus_pps_vbat_from_cache;
	pump_target_mv = battmgr->oneplus_pps_pump_target_mv;
	source_request_mv = battmgr->oneplus_pps_source_request_mv;
	current_ma = battmgr->oneplus_pps_current_ma;
	cp_vbat_uv = battmgr->oneplus_pps_cp_vbat_uv;
	cp_vin_uv = battmgr->oneplus_pps_cp_vin_uv;
	cp_adc_attempts = battmgr->oneplus_pps_cp_adc_attempts;
	cp_output_uses_vout = battmgr->oneplus_pps_cp_output_uses_vout;
	companion_vin_uv = battmgr->oneplus_pps_companion_vin_uv;
	companion_output_uv = battmgr->oneplus_pps_companion_output_uv;
	companion_adc_attempts =
		battmgr->oneplus_pps_companion_adc_attempts;
	companion_prepare_rc = battmgr->oneplus_pps_companion_prepare_rc;
	feedback_attempts = min_t(u32,
		battmgr->oneplus_pps_feedback_attempts,
		BATTMGR_ONEPLUS_CP_FEEDBACK_RECORDS);
	feedback_stable_samples = battmgr->oneplus_pps_feedback_stable_samples;
	memcpy(feedback_request_mv, battmgr->oneplus_pps_feedback_request_mv,
	       sizeof(feedback_request_mv));
	memcpy(feedback_vin_uv, battmgr->oneplus_pps_feedback_vin_uv,
	       sizeof(feedback_vin_uv));
	cp_prepared = battmgr->oneplus_pps_cp_prepared;
	cp_prepare_rc = battmgr->oneplus_pps_cp_prepare_rc;
	cp_restore_rc = battmgr->oneplus_pps_cp_restore_rc;
	buck_suspended = battmgr->oneplus_pps_buck_suspended;
	buck_suspend_rc = battmgr->oneplus_pps_buck_suspend_rc;
	buck_restore_rc = battmgr->oneplus_pps_buck_restore_rc;
	mutex_unlock(&battmgr->oneplus_lock);

	len = sysfs_emit(buf,
		"rc=%d stage=%s vbat_uv=%u vbat_source=%s vbat_attempts=%u cp_output_source=%s cp_output_uv=%u pump_target_mv=%u source_request_mv=%u current_ma=%u cp_prepared=%u cp_prepare_rc=%d cp_restore_rc=%d buck_suspended=%u buck_suspend_rc=%d buck_restore_rc=%d feedback_attempts=%u feedback_stable_samples=%u\n",
		result, qcom_battmgr_oneplus_2to1_stage_name(stage),
		vbat_uv, from_cache ? "cache" : "live", attempts,
		cp_output_uses_vout ? "vout" : "vbat", cp_vbat_uv,
		pump_target_mv, source_request_mv,
		current_ma, cp_prepared, cp_prepare_rc,
		cp_restore_rc, buck_suspended,
		buck_suspend_rc, buck_restore_rc, feedback_attempts,
		feedback_stable_samples);
	len += sysfs_emit_at(buf, len,
		"adc=selected_vin_uv:%u/selected_output_uv:%u/selected_attempts:%u/companion_vin_uv:%u/companion_output_uv:%u/companion_attempts:%u/companion_prepare_rc:%d\n",
		cp_vin_uv, cp_vbat_uv, cp_adc_attempts, companion_vin_uv,
		companion_output_uv, companion_adc_attempts,
		companion_prepare_rc);
	len += sysfs_emit_at(buf, len, "feedback_trace=");
	for (i = 0; i < feedback_attempts; i++)
		len += sysfs_emit_at(buf, len, "%s%u/%u",
				     i ? "," : "",
				     feedback_request_mv[i], feedback_vin_uv[i]);
	len += sysfs_emit_at(buf, len, "\n");

	return len;
}

static int qcom_battmgr_oneplus_ramp_2to1_run(
	struct qcom_battmgr *battmgr, const char *cp_name, bool policy_owned,
	bool run_owned, bool secondary_owned, bool dual_owned, u32 current_ma)
{
	struct power_supply *cp_psy = NULL;
	struct power_supply *companion_psy = NULL;
	u32 pump_target_uv;
	u32 companion_output_uv = 0;
	u32 companion_vin_uv = 0;
	u32 cp_output_uv = 0;
	u32 cp_vin_uv = 0;
	u32 source_request_mv;
	u32 next_request_mv;
	u32 feedback_step_mv;
	u32 diagnostic_target_uv;
	u32 error_uv;
	u32 vbat_uv = 0;
	u32 stable_samples = 0;
	u32 stable_misses = 0;
	u32 stable_request_mv = 0;
	bool companion_prepared = false;
	unsigned int feedback_attempt_limit = dual_owned ?
		BATTMGR_ONEPLUS_CP_DUAL_FEEDBACK_ATTEMPTS :
		BATTMGR_ONEPLUS_CP_FEEDBACK_ATTEMPTS;
	unsigned int selected_adc_attempts;
	unsigned int attempt;
	int ret;

	mutex_lock(&battmgr->oneplus_lock);
	if ((battmgr->oneplus_policy_running && !policy_owned) ||
	    (battmgr->oneplus_pps_5m_running && !run_owned) ||
	    (battmgr->oneplus_secondary_running && !secondary_owned) ||
	    (battmgr->oneplus_dual_running && !dual_owned)) {
		ret = -EBUSY;
		goto out_unlock;
	}
	battmgr->oneplus_pps_2to1_result = -EINPROGRESS;
	battmgr->oneplus_pps_2to1_stage = BATTMGR_ONEPLUS_2TO1_USB_ONLINE;
	battmgr->oneplus_pps_vbat_uv = 0;
	battmgr->oneplus_pps_vbat_attempts = 0;
	battmgr->oneplus_pps_vbat_from_cache = false;
	battmgr->oneplus_pps_pump_target_mv = 0;
	battmgr->oneplus_pps_source_request_mv = 0;
	battmgr->oneplus_pps_current_ma = current_ma;
	battmgr->oneplus_pps_cp_vbat_uv = 0;
	battmgr->oneplus_pps_cp_vin_uv = 0;
	battmgr->oneplus_pps_cp_adc_attempts = 0;
	battmgr->oneplus_pps_cp_output_uses_vout = secondary_owned;
	battmgr->oneplus_pps_companion_vin_uv = 0;
	battmgr->oneplus_pps_companion_output_uv = 0;
	battmgr->oneplus_pps_companion_adc_attempts = 0;
	battmgr->oneplus_pps_companion_prepare_rc = 0;
	battmgr->oneplus_pps_feedback_attempts = 0;
	battmgr->oneplus_pps_feedback_stable_samples = 0;
	memset(battmgr->oneplus_pps_feedback_request_mv, 0,
	       sizeof(battmgr->oneplus_pps_feedback_request_mv));
	memset(battmgr->oneplus_pps_feedback_vin_uv, 0,
	       sizeof(battmgr->oneplus_pps_feedback_vin_uv));
	battmgr->oneplus_pps_cp_prepared = false;
	battmgr->oneplus_pps_cp_prepare_rc = 0;
	battmgr->oneplus_pps_cp_restore_rc = 0;
	battmgr->oneplus_pps_buck_suspend_rc = 0;
	battmgr->oneplus_pps_buck_restore_rc = 0;

	ret = qcom_battmgr_oneplus_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
					   USB_ONLINE, 0);
	if (ret)
		goto out_unlock;
	if (!battmgr->usb.online) {
		ret = -ENODEV;
		goto out_unlock;
	}

	battmgr->oneplus_pps_2to1_stage = BATTMGR_ONEPLUS_2TO1_VBAT;
	/*
	 * This firmware can acknowledge BATT_VOLT_NOW with a transient zero while
	 * its gauge cache is being refreshed. Allow up to 700 ms for a live value.
	 * If every response is zero, accept only a non-zero reading observed by this
	 * driver in the previous five seconds. The selected value still has to pass
	 * the strict charge-pump voltage window below.
	 */
	for (attempt = 0; attempt < BATTMGR_ONEPLUS_VBAT_ZERO_RETRIES;
	     attempt++) {
		ret = qcom_battmgr_oneplus_request_property(
			battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_VOLT_NOW, 0);
		if (ret)
			goto out_unlock;
		battmgr->oneplus_pps_vbat_attempts = attempt + 1;
		vbat_uv = battmgr->status.voltage_now;
		if (vbat_uv)
			break;
		if (attempt + 1 < BATTMGR_ONEPLUS_VBAT_ZERO_RETRIES)
			msleep(BATTMGR_ONEPLUS_VBAT_RETRY_MS);
	}
	if (!vbat_uv) {
		u32 cached_vbat_uv = READ_ONCE(battmgr->oneplus_pps_vbat_cache_uv);
		unsigned long cached_at =
			READ_ONCE(battmgr->oneplus_pps_vbat_cache_at);

		if (cached_vbat_uv &&
		    time_before(jiffies, cached_at +
			msecs_to_jiffies(BATTMGR_ONEPLUS_VBAT_CACHE_MAX_AGE_MS))) {
			vbat_uv = cached_vbat_uv;
			battmgr->oneplus_pps_vbat_from_cache = true;
		} else {
			ret = -EAGAIN;
			goto out_unlock;
		}
	}
	battmgr->oneplus_pps_vbat_uv = vbat_uv;
	if (vbat_uv < BATTMGR_ONEPLUS_CP_2TO1_VBAT_MIN_UV ||
	    vbat_uv > BATTMGR_ONEPLUS_CP_2TO1_VBAT_MAX_UV) {
		ret = -ERANGE;
		goto out_unlock;
	}

	/*
	 * The downstream 23926 device tree does not set
	 * oplus,lift_vbus_use_cpvout, so oplus_pps_charge_start() derives its
	 * 2:1 start target from GAUGE_ITEM_VOL_MAX.  BATT_VOLT_NOW is the matching
	 * PMIC-provided value here.  Keep using the primary pump ADC for the live
	 * VIN safety/feedback check, but do not substitute its lower local VBAT
	 * sample into the vendor target formula. The same formula is used for the
	 * explicitly selected physical pump during the independent role test.
	 */
	cp_psy = power_supply_get_by_name(cp_name);
	if (!cp_psy) {
		ret = -ENODEV;
		goto out_unlock;
	}

	/*
	 * Initialize the selected pump before its first local ADC read while the
	 * source is still in the checked low-voltage state. This is required for a
	 * cold dual-pump start as well as for the independent secondary path.
	 * Caihong's secondary uses VOUT because its local VBAT ADC reads 5 mV; the
	 * primary retains the hardware-tested VBAT reference.
	 */
	if (secondary_owned || dual_owned) {
		battmgr->oneplus_pps_2to1_stage =
			BATTMGR_ONEPLUS_2TO1_CP_PREPARE;
		ret = qcom_battmgr_oneplus_set_cp_prepared(cp_psy, false);
		battmgr->oneplus_pps_cp_prepare_rc = ret;
		if (ret)
			goto out_put;
	}
	if (dual_owned) {
		companion_psy = power_supply_get_by_name(
			BATTMGR_ONEPLUS_SECONDARY_CP_NAME);
		if (!companion_psy) {
			ret = -ENODEV;
			goto out_put;
		}
		battmgr->oneplus_pps_2to1_stage =
			BATTMGR_ONEPLUS_2TO1_CP_PREPARE;
		ret = qcom_battmgr_oneplus_set_cp_prepared(
			companion_psy, false);
		battmgr->oneplus_pps_companion_prepare_rc = ret;
		if (ret)
			goto out_put;
		for (attempt = 0;
		     attempt < BATTMGR_ONEPLUS_CP_ADC_READY_ATTEMPTS;
		     attempt++) {
			ret = qcom_battmgr_oneplus_read_cp_adc(
				companion_psy, true, &companion_vin_uv,
				&companion_output_uv);
			battmgr->oneplus_pps_companion_adc_attempts = attempt + 1;
			battmgr->oneplus_pps_companion_vin_uv = companion_vin_uv;
			battmgr->oneplus_pps_companion_output_uv =
				companion_output_uv;
			if (!ret &&
			    companion_output_uv >=
				BATTMGR_ONEPLUS_CP_2TO1_VBAT_MIN_UV &&
			    companion_output_uv <=
				BATTMGR_ONEPLUS_CP_2TO1_VBAT_MAX_UV)
				break;
			if (!ret)
				ret = -ERANGE;
			else if (ret != -EAGAIN)
				goto out_put;
			if (companion_output_uv >
			    BATTMGR_ONEPLUS_CP_2TO1_VBAT_MAX_UV)
				goto out_put;
			if (attempt + 1 ==
			    BATTMGR_ONEPLUS_CP_ADC_READY_ATTEMPTS)
				goto out_put;
			msleep(BATTMGR_ONEPLUS_CP_ADC_READY_DELAY_MS);
		}
	}

	/* A freshly initialized dual-path primary also needs ADC-ready retries. */
	selected_adc_attempts = secondary_owned || dual_owned ?
		BATTMGR_ONEPLUS_CP_ADC_READY_ATTEMPTS : 1;
	for (attempt = 0; attempt < selected_adc_attempts; attempt++) {
		ret = qcom_battmgr_oneplus_read_cp_adc(cp_psy, secondary_owned,
							&cp_vin_uv,
							&cp_output_uv);
		battmgr->oneplus_pps_cp_adc_attempts = attempt + 1;
		battmgr->oneplus_pps_cp_vin_uv = cp_vin_uv;
		if (!ret) {
			battmgr->oneplus_pps_cp_vbat_uv = cp_output_uv;
			if (cp_output_uv > BATTMGR_ONEPLUS_CP_2TO1_VBAT_MAX_UV) {
				ret = -ERANGE;
				goto out_put;
			}
			if (cp_output_uv >= BATTMGR_ONEPLUS_CP_2TO1_VBAT_MIN_UV)
				break;
			ret = -ERANGE;
		} else if (ret != -EAGAIN) {
			goto out_put;
		}

		if (attempt + 1 == selected_adc_attempts)
			goto out_put;
		msleep(BATTMGR_ONEPLUS_CP_ADC_READY_DELAY_MS);
	}
	if (cp_output_uv < BATTMGR_ONEPLUS_CP_2TO1_VBAT_MIN_UV ||
	    cp_output_uv > BATTMGR_ONEPLUS_CP_2TO1_VBAT_MAX_UV) {
		ret = -ERANGE;
		goto out_put;
	}

	pump_target_uv = vbat_uv * 2;
	pump_target_uv = pump_target_uv /
		BATTMGR_ONEPLUS_CP_2TO1_TARGET_STEP_UV *
		BATTMGR_ONEPLUS_CP_2TO1_TARGET_STEP_UV;
	pump_target_uv += BATTMGR_ONEPLUS_CP_2TO1_START_DELTA_UV;
	source_request_mv = pump_target_uv / 1000;
	battmgr->oneplus_pps_pump_target_mv = pump_target_uv / 1000;
	battmgr->oneplus_pps_source_request_mv = source_request_mv;

	battmgr->oneplus_pps_2to1_stage = BATTMGR_ONEPLUS_2TO1_CAPABILITIES;
	ret = qcom_battmgr_oneplus_pps_request(battmgr);
	if (ret)
		goto out_put;
	if (!qcom_battmgr_oneplus_has_fixed_5v(battmgr) ||
	    !qcom_battmgr_oneplus_has_pps_range(
		    battmgr, BATTMGR_ONEPLUS_TEST_PPS_MV,
		    BATTMGR_ONEPLUS_CP_2TO1_SOURCE_MAX_MV,
		    current_ma)) {
		ret = -EOPNOTSUPP;
		goto out_put;
	}

	/*
	 * Configure the pump while the source is still at its low PPS entry
	 * voltage.  Keep the normal buck path active for this bounded diagnostic:
	 * the historical Stage 4B pulse entered switching with that topology,
	 * whereas every later test that sent USB_INPUT_CURR_LIMIT = 0 was rejected
	 * immediately by the SC8547A hardware start interlock.  This is a
	 * single-variable comparison; current_ma is independently bounded by the
	 * caller and the advertised APDO capability check above, while
	 * all pump-side preflight limits remain enforced.
	 */
	battmgr->oneplus_pps_2to1_stage = BATTMGR_ONEPLUS_2TO1_CP_PREPARE;
	ret = qcom_battmgr_oneplus_set_cp_start_target(cp_psy,
						       pump_target_uv);
	if (ret)
		goto out_put;
	ret = qcom_battmgr_oneplus_set_cp_prepared(cp_psy, true);
	battmgr->oneplus_pps_cp_prepare_rc = ret;
	if (ret)
		goto target_fallback;
	battmgr->oneplus_pps_cp_prepared = true;
	if (dual_owned) {
		ret = qcom_battmgr_oneplus_set_cp_start_target(
			companion_psy, pump_target_uv);
		if (ret)
			goto prepared_fallback;
		ret = qcom_battmgr_oneplus_set_cp_prepared(
			companion_psy, true);
		battmgr->oneplus_pps_companion_prepare_rc = ret;
		if (ret)
			goto prepared_fallback;
		companion_prepared = true;
	}

	battmgr->oneplus_pps_2to1_stage = BATTMGR_ONEPLUS_2TO1_BUCK_ACTIVE;
	battmgr->oneplus_pps_buck_suspended = false;

	battmgr->oneplus_pps_2to1_stage = BATTMGR_ONEPLUS_2TO1_RAMP;
	ret = qcom_battmgr_oneplus_ramp_pps_locked(battmgr,
						   source_request_mv,
						   current_ma, cp_psy,
						   companion_psy);
	if (ret)
		goto prepared_fallback;

	/*
	 * Mirror the original OnePlus 2:1 start gate: target through
	 * target+200 mV.  Keep our additional settle proof, requiring two accepted
	 * readings at the same source request before handoff.  The physical driver
	 * independently rechecks the same vendor window immediately before enable
	 * and then confirms that the pump is switching.  Once the first strict
	 * reading is captured, tolerate up to two adjacent readings no more than
	 * 40 mV outside the strict band and resample without moving the source. A
	 * miss itself never counts as acceptance evidence.
	 */
	battmgr->oneplus_pps_2to1_stage = BATTMGR_ONEPLUS_2TO1_FEEDBACK;
	for (attempt = 0; attempt < feedback_attempt_limit;
	     attempt++) {
		ret = qcom_battmgr_oneplus_kick_cp_watchdog(cp_psy);
		if (ret)
			goto prepared_fallback;
		ret = qcom_battmgr_oneplus_kick_cp_watchdog(companion_psy);
		if (ret)
			goto prepared_fallback;
		ret = qcom_battmgr_oneplus_read_cp_adc(cp_psy, secondary_owned,
							&cp_vin_uv,
							&cp_output_uv);
		if (ret)
			goto prepared_fallback;
		battmgr->oneplus_pps_cp_vin_uv = cp_vin_uv;
		if (cp_output_uv < BATTMGR_ONEPLUS_CP_2TO1_VBAT_MIN_UV ||
		    cp_output_uv > BATTMGR_ONEPLUS_CP_2TO1_VBAT_MAX_UV) {
			ret = -ERANGE;
			goto prepared_fallback;
		}

		/* Keep the target source identical to the vendor default path. */
		pump_target_uv = vbat_uv * 2;
		pump_target_uv = pump_target_uv /
			BATTMGR_ONEPLUS_CP_2TO1_TARGET_STEP_UV *
			BATTMGR_ONEPLUS_CP_2TO1_TARGET_STEP_UV;
		pump_target_uv += BATTMGR_ONEPLUS_CP_2TO1_START_DELTA_UV;
		battmgr->oneplus_pps_cp_vbat_uv = cp_output_uv;
		battmgr->oneplus_pps_pump_target_mv = pump_target_uv / 1000;
		battmgr->oneplus_pps_feedback_request_mv[attempt] =
			source_request_mv;
		battmgr->oneplus_pps_feedback_vin_uv[attempt] = cp_vin_uv;
		battmgr->oneplus_pps_feedback_attempts = attempt + 1;

		if (cp_vin_uv >= pump_target_uv +
				 BATTMGR_ONEPLUS_CP_2TO1_START_MARGIN_MIN_UV &&
		    cp_vin_uv <= pump_target_uv +
				 BATTMGR_ONEPLUS_CP_2TO1_START_BAND_UV) {
			if (!stable_samples ||
			    stable_request_mv != source_request_mv) {
				stable_samples = 0;
				stable_misses = 0;
				stable_request_mv = source_request_mv;
			}
			stable_samples++;
			battmgr->oneplus_pps_feedback_stable_samples =
				stable_samples;
			if (stable_samples >=
			    BATTMGR_ONEPLUS_CP_FEEDBACK_STABLE_SAMPLES) {
				battmgr->oneplus_pps_2to1_stage =
					BATTMGR_ONEPLUS_2TO1_COMPLETE;
				ret = 0;
				goto out_put;
			}

			msleep(BATTMGR_ONEPLUS_RAMP_DELAY_MS);
			continue;
		}
		if (stable_samples && stable_request_mv == source_request_mv &&
		    stable_misses <
			BATTMGR_ONEPLUS_CP_FEEDBACK_CONFIRM_MISSES &&
		    cp_vin_uv >= pump_target_uv +
			BATTMGR_ONEPLUS_CP_2TO1_START_MARGIN_MIN_UV -
			BATTMGR_ONEPLUS_CP_FEEDBACK_CONFIRM_TOLERANCE_UV &&
		    cp_vin_uv <= pump_target_uv +
			BATTMGR_ONEPLUS_CP_2TO1_START_BAND_UV +
			BATTMGR_ONEPLUS_CP_FEEDBACK_CONFIRM_TOLERANCE_UV) {
			stable_misses++;
			msleep(BATTMGR_ONEPLUS_RAMP_DELAY_MS);
			continue;
		}
		stable_samples = 0;
		stable_misses = 0;
		stable_request_mv = 0;
		battmgr->oneplus_pps_feedback_stable_samples = 0;

		diagnostic_target_uv = pump_target_uv +
			BATTMGR_ONEPLUS_CP_2TO1_DIAG_MARGIN_TARGET_UV;
		error_uv = cp_vin_uv < diagnostic_target_uv ?
			diagnostic_target_uv - cp_vin_uv :
			cp_vin_uv - diagnostic_target_uv;
		if (error_uv < BATTMGR_ONEPLUS_CP_2TO1_START_BAND_UV) {
			feedback_step_mv = max_t(u32,
				DIV_ROUND_CLOSEST(error_uv,
					BATTMGR_ONEPLUS_CP_2TO1_DIAG_FINE_STEP_UV) *
				(BATTMGR_ONEPLUS_CP_2TO1_DIAG_FINE_STEP_UV / 1000),
				BATTMGR_ONEPLUS_CP_2TO1_DIAG_FINE_STEP_UV / 1000);
		} else {
			feedback_step_mv =
				qcom_battmgr_oneplus_feedback_step_mv(error_uv);
		}
		if (cp_vin_uv < diagnostic_target_uv)
			next_request_mv = source_request_mv + feedback_step_mv;
		else if (source_request_mv > feedback_step_mv)
			next_request_mv = source_request_mv - feedback_step_mv;
		else
			next_request_mv = 0;

		if (next_request_mv < BATTMGR_ONEPLUS_TEST_PPS_MV ||
		    next_request_mv > BATTMGR_ONEPLUS_CP_2TO1_SOURCE_MAX_MV ||
		    next_request_mv == source_request_mv) {
			ret = -ERANGE;
			goto prepared_fallback;
		}

		ret = qcom_battmgr_oneplus_set_pps_locked(
			battmgr, next_request_mv, current_ma);
		if (ret)
			goto prepared_fallback;
		source_request_mv = next_request_mv;
		battmgr->oneplus_pps_source_request_mv = source_request_mv;
		msleep(BATTMGR_ONEPLUS_RAMP_DELAY_MS);
	}

	ret = -ERANGE;

prepared_fallback:
	if (companion_prepared) {
		qcom_battmgr_oneplus_set_cp_prepared(companion_psy, false);
		companion_prepared = false;
	}
	if (battmgr->oneplus_pps_cp_prepared) {
		battmgr->oneplus_pps_cp_restore_rc =
			qcom_battmgr_oneplus_set_cp_prepared(cp_psy, false);
		if (!battmgr->oneplus_pps_cp_restore_rc)
			battmgr->oneplus_pps_cp_prepared = false;
	}
target_fallback:
	if (companion_psy)
		qcom_battmgr_oneplus_set_cp_start_target(companion_psy, 0);
	qcom_battmgr_oneplus_set_cp_start_target(cp_psy, 0);
	qcom_battmgr_oneplus_pps_fallback_locked(battmgr, ret);

out_put:
	if (companion_psy)
		power_supply_put(companion_psy);
	power_supply_put(cp_psy);

out_unlock:
	battmgr->oneplus_pps_2to1_result = ret;
	mutex_unlock(&battmgr->oneplus_lock);

	return ret;
}

static ssize_t oneplus_pps_ramp_2to1_1a_store(struct device *dev,
					       struct device_attribute *attr,
					       const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	int ret;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;

	ret = qcom_battmgr_oneplus_ramp_2to1_run(
		battmgr, BATTMGR_ONEPLUS_PRIMARY_CP_NAME, false, false, false,
		false,
		BATTMGR_ONEPLUS_TEST_PPS_MA);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(oneplus_pps_ramp_2to1_1a);

static ssize_t oneplus_pps_run_2to1_5m_show(struct device *dev,
					    struct device_attribute *attr,
					    char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	bool running;
	int result;
	int ramp_rc;
	int cp_run_rc;
	int cp_cleanup_rc;
	int source_restore_rc;
	bool valid;

	mutex_lock(&battmgr->oneplus_lock);
	running = battmgr->oneplus_pps_5m_running;
	valid = battmgr->oneplus_pps_5m_valid;
	result = battmgr->oneplus_pps_5m_result;
	ramp_rc = battmgr->oneplus_pps_5m_ramp_rc;
	cp_run_rc = battmgr->oneplus_pps_5m_cp_run_rc;
	cp_cleanup_rc = battmgr->oneplus_pps_5m_cp_cleanup_rc;
	source_restore_rc = battmgr->oneplus_pps_5m_source_restore_rc;
	mutex_unlock(&battmgr->oneplus_lock);
	if (!running && !valid)
		return sysfs_emit(buf, "not_run\n");

	return sysfs_emit(buf,
		"revision=%s rc=%d running=%u ramp_rc=%d cp_run_ms=%u cp_run_rc=%d cp_cleanup_rc=%d source_restore_rc=%d\n",
		BATTMGR_ONEPLUS_POLICY_REVISION,
		result, running, ramp_rc, BATTMGR_ONEPLUS_CP_RUN_5M_MS,
		cp_run_rc, cp_cleanup_rc, source_restore_rc);
}

static ssize_t oneplus_pps_run_2to1_5m_store(struct device *dev,
					     struct device_attribute *attr,
					     const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct power_supply *cp_psy = NULL;
	int source_restore_rc;
	int cp_cleanup_rc = -ECANCELED;
	int cp_run_rc = -ECANCELED;
	int ramp_rc;
	int ret;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;

	mutex_lock(&battmgr->oneplus_lock);
	if (battmgr->oneplus_pps_5m_running ||
	    battmgr->oneplus_policy_running ||
	    battmgr->oneplus_secondary_running ||
	    battmgr->oneplus_dual_running) {
		mutex_unlock(&battmgr->oneplus_lock);
		return -EBUSY;
	}
	battmgr->oneplus_pps_5m_running = true;
	battmgr->oneplus_pps_5m_valid = false;
	battmgr->oneplus_pps_5m_result = -EINPROGRESS;
	battmgr->oneplus_pps_5m_ramp_rc = -EINPROGRESS;
	battmgr->oneplus_pps_5m_cp_run_rc = -EINPROGRESS;
	battmgr->oneplus_pps_5m_cp_cleanup_rc = 0;
	battmgr->oneplus_pps_5m_source_restore_rc = -EINPROGRESS;
	mutex_unlock(&battmgr->oneplus_lock);

	/*
	 * Reuse the validated gauge-derived PPS loop, then enter the pump through
	 * its power-supply callback before returning to userspace.  qcom_battmgr is
	 * built in while the SC8547 driver is a module, so this callback preserves
	 * module lifetime without a built-in-to-module symbol dependency.
	 */
	ramp_rc = qcom_battmgr_oneplus_ramp_2to1_run(
		battmgr, BATTMGR_ONEPLUS_PRIMARY_CP_NAME, false, true, false,
		false,
		BATTMGR_ONEPLUS_TEST_PPS_MA);
	if (ramp_rc) {
		ret = ramp_rc;
		goto restore_source;
	}

	cp_psy = power_supply_get_by_name(BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	if (!cp_psy) {
		ret = -ENODEV;
		goto restore_source;
	}

	/* This call blocks only the invoking test task, not battmgr->oneplus_lock. */
	cp_run_rc = qcom_battmgr_oneplus_run_cp(
		cp_psy, BATTMGR_ONEPLUS_CP_RUN_5M_MS);
	ret = cp_run_rc;

	/* Idempotent cleanup also covers a pump-side preflight rejection. */
	cp_cleanup_rc = qcom_battmgr_oneplus_set_cp_prepared(cp_psy, false);
	qcom_battmgr_oneplus_set_cp_start_target(cp_psy, 0);
	if (!ret && cp_cleanup_rc)
		ret = cp_cleanup_rc;

restore_source:
	if (cp_psy)
		power_supply_put(cp_psy);

	mutex_lock(&battmgr->oneplus_lock);
	source_restore_rc = qcom_battmgr_oneplus_fixed_5v_locked(battmgr);
	if (cp_psy && !cp_cleanup_rc)
		battmgr->oneplus_pps_cp_prepared = false;
	if (!ret && source_restore_rc)
		ret = source_restore_rc;
	battmgr->oneplus_pps_5m_ramp_rc = ramp_rc;
	battmgr->oneplus_pps_5m_cp_run_rc = cp_run_rc;
	battmgr->oneplus_pps_5m_cp_cleanup_rc = cp_cleanup_rc;
	battmgr->oneplus_pps_5m_source_restore_rc = source_restore_rc;
	battmgr->oneplus_pps_5m_result = ret;
	battmgr->oneplus_pps_5m_running = false;
	battmgr->oneplus_pps_5m_valid = true;
	mutex_unlock(&battmgr->oneplus_lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(oneplus_pps_run_2to1_5m);

static ssize_t oneplus_pps_secondary_500ms_show(struct device *dev,
						 struct device_attribute *attr,
						 char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	bool running;
	bool valid;
	int result;
	int ramp_rc;
	int cp_run_rc;
	int cp_cleanup_rc;
	int source_restore_rc;
	int pre_primary_off_rc;
	int pre_secondary_off_rc;
	int handoff_primary_off_rc;
	int final_primary_off_rc;
	int final_secondary_off_rc;

	mutex_lock(&battmgr->oneplus_lock);
	running = battmgr->oneplus_secondary_running;
	valid = battmgr->oneplus_secondary_valid;
	result = battmgr->oneplus_secondary_result;
	ramp_rc = battmgr->oneplus_secondary_ramp_rc;
	cp_run_rc = battmgr->oneplus_secondary_cp_run_rc;
	cp_cleanup_rc = battmgr->oneplus_secondary_cp_cleanup_rc;
	source_restore_rc = battmgr->oneplus_secondary_source_restore_rc;
	pre_primary_off_rc = battmgr->oneplus_secondary_pre_primary_off_rc;
	pre_secondary_off_rc =
		battmgr->oneplus_secondary_pre_secondary_off_rc;
	handoff_primary_off_rc =
		battmgr->oneplus_secondary_handoff_primary_off_rc;
	final_primary_off_rc = battmgr->oneplus_secondary_final_primary_off_rc;
	final_secondary_off_rc =
		battmgr->oneplus_secondary_final_secondary_off_rc;
	mutex_unlock(&battmgr->oneplus_lock);

	if (!running && !valid)
		return sysfs_emit(buf, "not_run\n");

	return sysfs_emit(buf,
		"revision=%s role=secondary state=%s running=%u rc=%d run_ms=%u current_ma=%u ramp_rc=%d cp_run_rc=%d\n"
		"guards=pre_primary_off_rc:%d/pre_secondary_off_rc:%d/handoff_primary_off_rc:%d/final_primary_off_rc:%d/final_secondary_off_rc:%d\n"
		"cleanup=cp_rc:%d/source_5v_rc:%d\n",
		BATTMGR_ONEPLUS_POLICY_REVISION,
		running ? "active" : (result ? "failed" : "complete"),
		running, result, BATTMGR_ONEPLUS_CP_SECONDARY_TEST_MS,
		BATTMGR_ONEPLUS_TEST_PPS_MA, ramp_rc, cp_run_rc,
		pre_primary_off_rc, pre_secondary_off_rc,
		handoff_primary_off_rc, final_primary_off_rc,
		final_secondary_off_rc, cp_cleanup_rc, source_restore_rc);
}

static ssize_t oneplus_pps_secondary_500ms_store(struct device *dev,
						  struct device_attribute *attr,
						  const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct power_supply *cp_psy = NULL;
	int source_restore_rc;
	int cp_cleanup_rc = 0;
	int cp_run_rc = -ECANCELED;
	int ramp_rc = -ECANCELED;
	int pre_primary_off_rc;
	int pre_secondary_off_rc;
	int handoff_primary_off_rc = -ECANCELED;
	int final_primary_off_rc;
	int final_secondary_off_rc;
	int cleanup_ret;
	int ret;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;

	mutex_lock(&battmgr->oneplus_lock);
	if (battmgr->oneplus_secondary_running ||
	    battmgr->oneplus_policy_running ||
	    battmgr->oneplus_pps_5m_running ||
	    battmgr->oneplus_dual_running) {
		mutex_unlock(&battmgr->oneplus_lock);
		return -EBUSY;
	}
	battmgr->oneplus_secondary_running = true;
	battmgr->oneplus_secondary_valid = false;
	battmgr->oneplus_secondary_result = -EINPROGRESS;
	battmgr->oneplus_secondary_ramp_rc = -EINPROGRESS;
	battmgr->oneplus_secondary_cp_run_rc = -EINPROGRESS;
	battmgr->oneplus_secondary_cp_cleanup_rc = -EINPROGRESS;
	battmgr->oneplus_secondary_source_restore_rc = -EINPROGRESS;
	battmgr->oneplus_secondary_pre_primary_off_rc = -EINPROGRESS;
	battmgr->oneplus_secondary_pre_secondary_off_rc = -EINPROGRESS;
	battmgr->oneplus_secondary_handoff_primary_off_rc = -EINPROGRESS;
	battmgr->oneplus_secondary_final_primary_off_rc = -EINPROGRESS;
	battmgr->oneplus_secondary_final_secondary_off_rc = -EINPROGRESS;
	mutex_unlock(&battmgr->oneplus_lock);

	/* Refuse to alter the source unless both physical pumps begin off. */
	pre_primary_off_rc = qcom_battmgr_oneplus_require_cp_off(
		BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	pre_secondary_off_rc = qcom_battmgr_oneplus_require_cp_off(
		BATTMGR_ONEPLUS_SECONDARY_CP_NAME);
	if (pre_primary_off_rc) {
		ret = pre_primary_off_rc;
		goto restore_source;
	}
	if (pre_secondary_off_rc) {
		ret = pre_secondary_off_rc;
		goto restore_source;
	}

	ramp_rc = qcom_battmgr_oneplus_ramp_2to1_run(
		battmgr, BATTMGR_ONEPLUS_SECONDARY_CP_NAME, false, false, true,
		false,
		BATTMGR_ONEPLUS_TEST_PPS_MA);
	if (ramp_rc) {
		ret = ramp_rc;
		goto restore_source;
	}

	/* Recheck the primary after PPS reaches the secondary handoff window. */
	handoff_primary_off_rc = qcom_battmgr_oneplus_require_cp_off(
		BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	if (handoff_primary_off_rc) {
		ret = handoff_primary_off_rc;
		goto cleanup_cp;
	}

	cp_psy = power_supply_get_by_name(BATTMGR_ONEPLUS_SECONDARY_CP_NAME);
	if (!cp_psy) {
		ret = -ENODEV;
		goto cleanup_cp;
	}

	/* The pump callback contains the 500-ms active safety sample and restore. */
	cp_run_rc = qcom_battmgr_oneplus_run_cp(
		cp_psy, BATTMGR_ONEPLUS_CP_SECONDARY_TEST_MS);
	ret = cp_run_rc;

cleanup_cp:
	if (!cp_psy)
		cp_psy = power_supply_get_by_name(
			BATTMGR_ONEPLUS_SECONDARY_CP_NAME);
	if (cp_psy) {
		cp_cleanup_rc = qcom_battmgr_oneplus_set_cp_prepared(cp_psy,
			false);
		cleanup_ret = qcom_battmgr_oneplus_set_cp_start_target(cp_psy, 0);
		if (!cp_cleanup_rc)
			cp_cleanup_rc = cleanup_ret;
		power_supply_put(cp_psy);
		cp_psy = NULL;
		if (!ret && cp_cleanup_rc)
			ret = cp_cleanup_rc;
	} else if (!ret) {
		cp_cleanup_rc = -ENODEV;
		ret = cp_cleanup_rc;
	}

restore_source:
	mutex_lock(&battmgr->oneplus_lock);
	source_restore_rc = qcom_battmgr_oneplus_fixed_5v_locked(battmgr);
	if (!cp_cleanup_rc)
		battmgr->oneplus_pps_cp_prepared = false;
	mutex_unlock(&battmgr->oneplus_lock);
	if (!ret && source_restore_rc)
		ret = source_restore_rc;

	/* A successful result requires both pumps to be observably off at exit. */
	final_primary_off_rc = qcom_battmgr_oneplus_require_cp_off(
		BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	final_secondary_off_rc = qcom_battmgr_oneplus_require_cp_off(
		BATTMGR_ONEPLUS_SECONDARY_CP_NAME);
	if (!ret && final_primary_off_rc)
		ret = final_primary_off_rc;
	if (!ret && final_secondary_off_rc)
		ret = final_secondary_off_rc;

	mutex_lock(&battmgr->oneplus_lock);
	battmgr->oneplus_secondary_ramp_rc = ramp_rc;
	battmgr->oneplus_secondary_cp_run_rc = cp_run_rc;
	battmgr->oneplus_secondary_cp_cleanup_rc = cp_cleanup_rc;
	battmgr->oneplus_secondary_source_restore_rc = source_restore_rc;
	battmgr->oneplus_secondary_pre_primary_off_rc = pre_primary_off_rc;
	battmgr->oneplus_secondary_pre_secondary_off_rc = pre_secondary_off_rc;
	battmgr->oneplus_secondary_handoff_primary_off_rc =
		handoff_primary_off_rc;
	battmgr->oneplus_secondary_final_primary_off_rc =
		final_primary_off_rc;
	battmgr->oneplus_secondary_final_secondary_off_rc =
		final_secondary_off_rc;
	battmgr->oneplus_secondary_result = ret;
	battmgr->oneplus_secondary_running = false;
	battmgr->oneplus_secondary_valid = true;
	mutex_unlock(&battmgr->oneplus_lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(oneplus_pps_secondary_500ms);

static ssize_t oneplus_pps_dual_500ms_show(struct device *dev,
					    struct device_attribute *attr,
					    char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	enum qcom_battmgr_oneplus_2to1_stage ramp_stage;
	bool running;
	bool valid;
	bool continuous_run;
	bool ramp_vbat_from_cache;
	bool hold_full_confirmed;
	bool hold_vnow_cv_active;
	bool hold_output_limited;
	bool hold_output_taper_active;
	bool boost_low_handoff;
	int result;
	int ramp_rc;
	int precondition_5v_rc;
	int entry_derate_rc;
	int ramp_primary_prepare_rc;
	int ramp_secondary_prepare_rc;
	int primary_entry_rc;
	int primary_pre_rc;
	int primary_post_rc;
	int secondary_post_rc;
	int primary_run_rc;
	int primary_cancel_rc;
	int secondary_cancel_rc;
	int source_step_rc;
	int primary_boost_pre_rc;
	int secondary_boost_pre_rc;
	int source_boost_rc;
	int primary_boost_post_rc;
	int secondary_boost_post_rc;
	int hold_rc;
	int source_reduce_rc;
	int secondary_loaded_check_rc;
	int secondary_target_rc;
	int secondary_run_rc;
	int primary_cleanup_rc;
	int secondary_cleanup_rc;
	int source_restore_rc;
	int pre_primary_off_rc;
	int pre_secondary_off_rc;
	int final_primary_off_rc;
	int final_secondary_off_rc;
	u32 primary_pre_ibus_ua;
	u32 primary_post_ibus_ua;
	u32 secondary_post_ibus_ua;
	u32 primary_entry_ibus_ua;
	u32 primary_boost_pre_ibus_ua;
	u32 secondary_boost_pre_ibus_ua;
	u32 primary_boost_post_ibus_ua;
	u32 secondary_boost_post_ibus_ua;
	u32 boost_pps_ma;
	u32 boost_step_limit;
	u32 boost_attempts;
	u32 boost_request_mv[BATTMGR_ONEPLUS_CP_DUAL_BOOST_STORAGE_STEPS];
	u32 boost_primary_ibus_ua[BATTMGR_ONEPLUS_CP_DUAL_BOOST_STORAGE_STEPS];
	u32 boost_secondary_ibus_ua[BATTMGR_ONEPLUS_CP_DUAL_BOOST_STORAGE_STEPS];
	u32 hold_samples;
	u32 hold_full_checks;
	u32 hold_vnow_cv_adjustments;
	u32 hold_adjustments;
	u32 hold_adjustments_up;
	u32 hold_adjustments_down;
	u32 hold_low_ibus_checks;
	u32 hold_emergency_adjustments;
	u32 hold_emergency_recoveries;
	u32 hold_emergency_steps;
	u32 hold_emergency_max_steps;
	u32 hold_output_taper_adjustments;
	u32 hold_primary_output_uv;
	u32 hold_secondary_output_uv;
	u32 hold_primary_output_max_uv;
	u32 hold_secondary_output_max_uv;
	u32 hold_path_drop_uv;
	u32 hold_path_drop_max_uv;
	u32 hold_records;
	u32 hold_max_request_mv;
	u32 monitor_checks;
	u32 monitor_vbat_uv;
	u32 monitor_vbat_ocv_uv;
	u32 monitor_source_request_mv;
	u32 monitor_primary_output_uv;
	u32 monitor_secondary_output_uv;
	u32 monitor_capacity;
	u32 monitor_usb_online;
	u32 post_stop_vbat_uv;
	u32 post_stop_vbat_ocv_uv;
	u32 ibus_rechecks;
	u32 ibus_recoveries;
	u32 hold_sample_no[BATTMGR_ONEPLUS_CP_DUAL_HOLD_RECORDS];
	u32 hold_request_mv[BATTMGR_ONEPLUS_CP_DUAL_HOLD_RECORDS];
	u32 hold_primary_ibus_ua[BATTMGR_ONEPLUS_CP_DUAL_HOLD_RECORDS];
	u32 hold_secondary_ibus_ua[BATTMGR_ONEPLUS_CP_DUAL_HOLD_RECORDS];
	u32 source_from_mv;
	u32 source_to_mv;
	u32 entry_derate_from_mv;
	u32 entry_derate_to_mv;
	u32 secondary_loaded_vbus_uv;
	u32 secondary_loaded_output_uv;
	u32 secondary_loaded_target_uv;
	u32 ramp_vbat_uv;
	u32 ramp_vbat_attempts;
	u32 ramp_primary_vin_uv;
	u32 ramp_primary_output_uv;
	u32 ramp_primary_adc_attempts;
	u32 ramp_secondary_vin_uv;
	u32 ramp_secondary_output_uv;
	u32 ramp_secondary_adc_attempts;
	u32 ramp_pump_target_mv;
	u32 ramp_source_request_mv;
	u32 ramp_feedback_attempts;
	u32 ramp_feedback_stable_samples;
	u32 ramp_feedback_request_mv[BATTMGR_ONEPLUS_CP_FEEDBACK_RECORDS];
	u32 ramp_feedback_vin_uv[BATTMGR_ONEPLUS_CP_FEEDBACK_RECORDS];
	unsigned int i;
	int monitor_temp_decic;
	int monitor_ibat_ua;
	int monitor_rc;
	int post_stop_ibat_ua;
	int post_stop_rc;
	bool voltage_snapshot_valid;
	bool voltage_relax_valid;
	s64 terminal_minus_ocv_uv;
	s64 primary_minus_terminal_uv;
	s64 secondary_minus_terminal_uv;
	s64 source_minus_2x_terminal_uv;
	s64 source_minus_2x_primary_uv;
	s64 post_stop_relax_uv;
	int len;

	mutex_lock(&battmgr->oneplus_lock);
	running = battmgr->oneplus_dual_running;
	valid = battmgr->oneplus_dual_valid;
	continuous_run = battmgr->oneplus_dual_continuous_run;
	result = battmgr->oneplus_dual_result;
	ramp_rc = battmgr->oneplus_dual_ramp_rc;
	precondition_5v_rc = battmgr->oneplus_dual_precondition_5v_rc;
	entry_derate_rc = battmgr->oneplus_dual_entry_derate_rc;
	ramp_stage = battmgr->oneplus_pps_2to1_stage;
	ramp_vbat_uv = battmgr->oneplus_pps_vbat_uv;
	ramp_vbat_attempts = battmgr->oneplus_pps_vbat_attempts;
	ramp_vbat_from_cache = battmgr->oneplus_pps_vbat_from_cache;
	ramp_primary_vin_uv = battmgr->oneplus_pps_cp_vin_uv;
	ramp_primary_output_uv = battmgr->oneplus_pps_cp_vbat_uv;
	ramp_primary_adc_attempts = battmgr->oneplus_pps_cp_adc_attempts;
	ramp_primary_prepare_rc = battmgr->oneplus_pps_cp_prepare_rc;
	ramp_secondary_vin_uv = battmgr->oneplus_pps_companion_vin_uv;
	ramp_secondary_output_uv =
		battmgr->oneplus_pps_companion_output_uv;
	ramp_secondary_adc_attempts =
		battmgr->oneplus_pps_companion_adc_attempts;
	ramp_secondary_prepare_rc =
		battmgr->oneplus_pps_companion_prepare_rc;
	ramp_pump_target_mv = battmgr->oneplus_pps_pump_target_mv;
	ramp_source_request_mv = battmgr->oneplus_pps_source_request_mv;
	ramp_feedback_attempts = battmgr->oneplus_pps_feedback_attempts;
	ramp_feedback_stable_samples =
		battmgr->oneplus_pps_feedback_stable_samples;
	memcpy(ramp_feedback_request_mv,
	       battmgr->oneplus_pps_feedback_request_mv,
	       sizeof(ramp_feedback_request_mv));
	memcpy(ramp_feedback_vin_uv,
	       battmgr->oneplus_pps_feedback_vin_uv,
	       sizeof(ramp_feedback_vin_uv));
	primary_entry_rc = battmgr->oneplus_dual_primary_entry_rc;
	primary_pre_rc = battmgr->oneplus_dual_primary_pre_rc;
	primary_post_rc = battmgr->oneplus_dual_primary_post_rc;
	secondary_post_rc = battmgr->oneplus_dual_secondary_post_rc;
	primary_run_rc = battmgr->oneplus_dual_primary_run_rc;
	primary_cancel_rc = battmgr->oneplus_dual_primary_cancel_rc;
	secondary_cancel_rc = battmgr->oneplus_dual_secondary_cancel_rc;
	source_step_rc = battmgr->oneplus_dual_source_step_rc;
	primary_boost_pre_rc = battmgr->oneplus_dual_primary_boost_pre_rc;
	secondary_boost_pre_rc = battmgr->oneplus_dual_secondary_boost_pre_rc;
	source_boost_rc = battmgr->oneplus_dual_source_boost_rc;
	primary_boost_post_rc = battmgr->oneplus_dual_primary_boost_post_rc;
	secondary_boost_post_rc =
		battmgr->oneplus_dual_secondary_boost_post_rc;
	hold_rc = battmgr->oneplus_dual_hold_rc;
	source_reduce_rc = battmgr->oneplus_dual_source_reduce_rc;
	secondary_loaded_check_rc =
		battmgr->oneplus_dual_secondary_loaded_check_rc;
	secondary_target_rc = battmgr->oneplus_dual_secondary_target_rc;
	secondary_run_rc = battmgr->oneplus_dual_secondary_run_rc;
	primary_cleanup_rc = battmgr->oneplus_dual_primary_cleanup_rc;
	secondary_cleanup_rc = battmgr->oneplus_dual_secondary_cleanup_rc;
	source_restore_rc = battmgr->oneplus_dual_source_restore_rc;
	pre_primary_off_rc = battmgr->oneplus_dual_pre_primary_off_rc;
	pre_secondary_off_rc = battmgr->oneplus_dual_pre_secondary_off_rc;
	final_primary_off_rc = battmgr->oneplus_dual_final_primary_off_rc;
	final_secondary_off_rc =
		battmgr->oneplus_dual_final_secondary_off_rc;
	primary_pre_ibus_ua = battmgr->oneplus_dual_primary_pre_ibus_ua;
	primary_post_ibus_ua = battmgr->oneplus_dual_primary_post_ibus_ua;
	secondary_post_ibus_ua =
		battmgr->oneplus_dual_secondary_post_ibus_ua;
	primary_entry_ibus_ua = battmgr->oneplus_dual_primary_entry_ibus_ua;
	primary_boost_pre_ibus_ua =
		battmgr->oneplus_dual_primary_boost_pre_ibus_ua;
	secondary_boost_pre_ibus_ua =
		battmgr->oneplus_dual_secondary_boost_pre_ibus_ua;
	primary_boost_post_ibus_ua =
		battmgr->oneplus_dual_primary_boost_post_ibus_ua;
	secondary_boost_post_ibus_ua =
		battmgr->oneplus_dual_secondary_boost_post_ibus_ua;
	boost_pps_ma = battmgr->oneplus_dual_boost_pps_ma;
	boost_step_limit = battmgr->oneplus_dual_boost_step_limit;
	boost_attempts = battmgr->oneplus_dual_boost_attempts;
	memcpy(boost_request_mv, battmgr->oneplus_dual_boost_request_mv,
	       sizeof(boost_request_mv));
	memcpy(boost_primary_ibus_ua,
	       battmgr->oneplus_dual_boost_primary_ibus_ua,
	       sizeof(boost_primary_ibus_ua));
	memcpy(boost_secondary_ibus_ua,
	       battmgr->oneplus_dual_boost_secondary_ibus_ua,
	       sizeof(boost_secondary_ibus_ua));
	hold_samples = battmgr->oneplus_dual_hold_samples;
	hold_full_confirmed = battmgr->oneplus_dual_hold_full_confirmed;
	hold_full_checks = battmgr->oneplus_dual_hold_full_checks;
	hold_vnow_cv_active = battmgr->oneplus_dual_hold_vnow_cv_active;
	hold_vnow_cv_adjustments =
		battmgr->oneplus_dual_hold_vnow_cv_adjustments;
	hold_adjustments = battmgr->oneplus_dual_hold_adjustments;
	hold_adjustments_up = battmgr->oneplus_dual_hold_adjustments_up;
	hold_adjustments_down = battmgr->oneplus_dual_hold_adjustments_down;
	hold_low_ibus_checks = battmgr->oneplus_dual_hold_low_ibus_checks;
	hold_emergency_adjustments =
		battmgr->oneplus_dual_hold_emergency_adjustments;
	hold_emergency_recoveries =
		battmgr->oneplus_dual_hold_emergency_recoveries;
	hold_emergency_steps = battmgr->oneplus_dual_hold_emergency_steps;
	hold_emergency_max_steps =
		battmgr->oneplus_dual_hold_emergency_max_steps;
	hold_output_limited = battmgr->oneplus_dual_hold_output_limited;
	hold_output_taper_active =
		battmgr->oneplus_dual_hold_output_taper_active;
	hold_output_taper_adjustments =
		battmgr->oneplus_dual_hold_output_taper_adjustments;
	hold_primary_output_uv = battmgr->oneplus_dual_hold_primary_output_uv;
	hold_secondary_output_uv =
		battmgr->oneplus_dual_hold_secondary_output_uv;
	hold_primary_output_max_uv =
		battmgr->oneplus_dual_hold_primary_output_max_uv;
	hold_secondary_output_max_uv =
		battmgr->oneplus_dual_hold_secondary_output_max_uv;
	hold_path_drop_uv = battmgr->oneplus_dual_hold_path_drop_uv;
	hold_path_drop_max_uv =
		battmgr->oneplus_dual_hold_path_drop_max_uv;
	hold_records = battmgr->oneplus_dual_hold_records;
	monitor_checks = battmgr->oneplus_dual_monitor_checks;
	monitor_vbat_uv = battmgr->oneplus_dual_monitor_vbat_uv;
	monitor_vbat_ocv_uv = battmgr->oneplus_dual_monitor_vbat_ocv_uv;
	monitor_source_request_mv =
		battmgr->oneplus_dual_monitor_source_request_mv;
	monitor_primary_output_uv =
		battmgr->oneplus_dual_monitor_primary_output_uv;
	monitor_secondary_output_uv =
		battmgr->oneplus_dual_monitor_secondary_output_uv;
	monitor_capacity = battmgr->oneplus_dual_monitor_capacity;
	monitor_usb_online = battmgr->oneplus_dual_monitor_usb_online;
	monitor_ibat_ua = battmgr->oneplus_dual_monitor_ibat_ua;
	monitor_temp_decic = battmgr->oneplus_dual_monitor_temp_decic;
	monitor_rc = battmgr->oneplus_dual_monitor_rc;
	post_stop_vbat_uv = battmgr->oneplus_dual_post_stop_vbat_uv;
	post_stop_vbat_ocv_uv = battmgr->oneplus_dual_post_stop_vbat_ocv_uv;
	post_stop_ibat_ua = battmgr->oneplus_dual_post_stop_ibat_ua;
	post_stop_rc = battmgr->oneplus_dual_post_stop_rc;
	ibus_rechecks = battmgr->oneplus_dual_ibus_rechecks;
	ibus_recoveries = battmgr->oneplus_dual_ibus_recoveries;
	memcpy(hold_sample_no, battmgr->oneplus_dual_hold_sample_no,
	       sizeof(hold_sample_no));
	memcpy(hold_request_mv, battmgr->oneplus_dual_hold_request_mv,
	       sizeof(hold_request_mv));
	memcpy(hold_primary_ibus_ua,
	       battmgr->oneplus_dual_hold_primary_ibus_ua,
	       sizeof(hold_primary_ibus_ua));
	memcpy(hold_secondary_ibus_ua,
	       battmgr->oneplus_dual_hold_secondary_ibus_ua,
	       sizeof(hold_secondary_ibus_ua));
	source_from_mv = battmgr->oneplus_dual_source_from_mv;
	source_to_mv = battmgr->oneplus_dual_source_to_mv;
	hold_max_request_mv = BATTMGR_ONEPLUS_CP_2TO1_SOURCE_MAX_MV;
	entry_derate_from_mv = battmgr->oneplus_dual_entry_derate_from_mv;
	entry_derate_to_mv = battmgr->oneplus_dual_entry_derate_to_mv;
	secondary_loaded_vbus_uv =
		battmgr->oneplus_dual_secondary_loaded_vbus_uv;
	secondary_loaded_output_uv =
		battmgr->oneplus_dual_secondary_loaded_output_uv;
	secondary_loaded_target_uv =
		battmgr->oneplus_dual_secondary_loaded_target_uv;
	mutex_unlock(&battmgr->oneplus_lock);
	voltage_snapshot_valid = monitor_checks && !monitor_rc &&
		monitor_source_request_mv && monitor_vbat_uv &&
		monitor_primary_output_uv && monitor_secondary_output_uv;
	voltage_relax_valid = monitor_checks && !monitor_rc &&
		!post_stop_rc && monitor_vbat_uv && post_stop_vbat_uv;
	terminal_minus_ocv_uv = (s64)monitor_vbat_uv - monitor_vbat_ocv_uv;
	primary_minus_terminal_uv = voltage_snapshot_valid ?
		(s64)monitor_primary_output_uv - monitor_vbat_uv : 0;
	secondary_minus_terminal_uv = voltage_snapshot_valid ?
		(s64)monitor_secondary_output_uv - monitor_vbat_uv : 0;
	source_minus_2x_terminal_uv = voltage_snapshot_valid ?
		(s64)monitor_source_request_mv * 1000 -
			(s64)monitor_vbat_uv * 2 : 0;
	source_minus_2x_primary_uv = voltage_snapshot_valid ?
		(s64)monitor_source_request_mv * 1000 -
			(s64)monitor_primary_output_uv * 2 : 0;
	post_stop_relax_uv = (s64)monitor_vbat_uv - post_stop_vbat_uv;
	boost_low_handoff =
		boost_step_limit && boost_attempts == boost_step_limit &&
		primary_boost_post_ibus_ua >=
			BATTMGR_ONEPLUS_CP_DUAL_BOOST_HANDOFF_PUMP_MIN_UA &&
		secondary_boost_post_ibus_ua >=
			BATTMGR_ONEPLUS_CP_DUAL_BOOST_HANDOFF_PUMP_MIN_UA &&
		primary_boost_post_ibus_ua + secondary_boost_post_ibus_ua >=
			BATTMGR_ONEPLUS_CP_DUAL_BOOST_HANDOFF_MIN_UA &&
		primary_boost_post_ibus_ua + secondary_boost_post_ibus_ua <
			BATTMGR_ONEPLUS_CP_DUAL_BOOST_TARGET_UA -
			BATTMGR_ONEPLUS_CP_DUAL_BOOST_DEADBAND_UA;

	if (!running && !valid)
		return sysfs_emit(buf, "not_run\n");

	len = sysfs_emit(buf,
		"revision=%s state=%s mode=%s running=%u rc=%d current_ma=%u boost_ma=%u boost_max_ma=%u boost_max_mv=%u source_max_mv=%u boost_ms=%u boost_step_mv=%u boost_steps=%u boost_steps_max=%u boost_target_ua=%u primary_run_ms=%u secondary_run_ms=%u primary_settle_ms=%u idle_settle_ms=%u precondition_5v_rc=%d ramp_rc=%d\n"
		"ramp_diag=stage:%s/vbat_uv:%u/vbat_attempts:%u/vbat_cache:%u/primary_vin_uv:%u/primary_output_uv:%u/primary_adc_attempts:%u/primary_prepare_rc:%d/secondary_vin_uv:%u/secondary_output_uv:%u/secondary_adc_attempts:%u/secondary_prepare_rc:%d/pump_target_mv:%u/source_request_mv:%u/feedback_attempts:%u/feedback_stable_samples:%u\n"
		"entry_center=rc:%d/from_mv:%u/to_mv:%u/step_mv:%u/settle_ms:%u\n"
		"handoff=primary_entry_rc:%d/primary_entry_ibus_ua:%u/source_step_rc:%d/source_from_mv:%u/source_to_mv:%u/loaded_check_rc:%d/secondary_vbus_uv:%u/secondary_output_uv:%u/secondary_target_uv:%u/secondary_target_rc:%d\n"
		"boost=primary_pre_rc:%d/primary_pre_ibus_ua:%u/secondary_pre_rc:%d/secondary_pre_ibus_ua:%u/source_rc:%d/primary_post_rc:%d/primary_post_ibus_ua:%u/secondary_post_rc:%d/secondary_post_ibus_ua:%u/reduce_rc:%d/handoff_low:%u/handoff_min_ua:%u/handoff_pump_min_ua:%u\n"
		"overlap=stop_mode:%s/primary_pre_rc:%d/primary_pre_ibus_ua:%u/primary_post_rc:%d/primary_post_ibus_ua:%u/secondary_post_rc:%d/secondary_post_ibus_ua:%u/primary_run_rc:%d/secondary_run_rc:%d/primary_cancel_rc:%d/secondary_cancel_rc:%d\n"
		"guards=pre_primary_off_rc:%d/pre_secondary_off_rc:%d/final_primary_off_rc:%d/final_secondary_off_rc:%d\n"
		"cleanup=primary_rc:%d/secondary_rc:%d/source_5v_rc:%d\n",
		BATTMGR_ONEPLUS_POLICY_REVISION,
		running ? "active" : (result ? "failed" : "complete"),
		continuous_run ? "continuous" : "bounded",
		running, result, BATTMGR_ONEPLUS_CP_DUAL_PPS_MA,
		boost_pps_ma, BATTMGR_ONEPLUS_CP_DUAL_VENDOR_PPS_MAX_MA,
		BATTMGR_ONEPLUS_CP_DUAL_VENDOR_PPS_MAX_MV,
		BATTMGR_ONEPLUS_CP_2TO1_SOURCE_MAX_MV,
		BATTMGR_ONEPLUS_CP_DUAL_BOOST_MS,
		BATTMGR_ONEPLUS_CP_DUAL_BOOST_STEP_MV,
		boost_step_limit,
		BATTMGR_ONEPLUS_CP_DUAL_BOOST_STEPS,
		BATTMGR_ONEPLUS_CP_DUAL_BOOST_TARGET_UA,
		continuous_run ? 0 : BATTMGR_ONEPLUS_CP_DUAL_PRIMARY_RUN_MS,
		continuous_run ? 0 : BATTMGR_ONEPLUS_CP_DUAL_SECONDARY_RUN_MS,
		BATTMGR_ONEPLUS_CP_DUAL_PRIMARY_SETTLE_MS,
		BATTMGR_ONEPLUS_CP_DUAL_IDLE_SETTLE_MS,
		precondition_5v_rc, ramp_rc,
		qcom_battmgr_oneplus_2to1_stage_name(ramp_stage),
		ramp_vbat_uv, ramp_vbat_attempts, ramp_vbat_from_cache,
		ramp_primary_vin_uv, ramp_primary_output_uv,
		ramp_primary_adc_attempts, ramp_primary_prepare_rc,
		ramp_secondary_vin_uv, ramp_secondary_output_uv,
		ramp_secondary_adc_attempts, ramp_secondary_prepare_rc,
		ramp_pump_target_mv, ramp_source_request_mv,
		ramp_feedback_attempts, ramp_feedback_stable_samples,
		entry_derate_rc, entry_derate_from_mv, entry_derate_to_mv,
		BATTMGR_ONEPLUS_CP_DUAL_ENTRY_ADJUST_STEP_MV,
		BATTMGR_ONEPLUS_CP_DUAL_ENTRY_SETTLE_MS,
		primary_entry_rc, primary_entry_ibus_ua, source_step_rc,
		source_from_mv, source_to_mv, secondary_loaded_check_rc,
		secondary_loaded_vbus_uv, secondary_loaded_output_uv,
		secondary_loaded_target_uv, secondary_target_rc,
		primary_boost_pre_rc, primary_boost_pre_ibus_ua,
		secondary_boost_pre_rc, secondary_boost_pre_ibus_ua,
		source_boost_rc, primary_boost_post_rc,
		primary_boost_post_ibus_ua, secondary_boost_post_rc,
		secondary_boost_post_ibus_ua, source_reduce_rc,
		boost_low_handoff,
		BATTMGR_ONEPLUS_CP_DUAL_BOOST_HANDOFF_MIN_UA,
		BATTMGR_ONEPLUS_CP_DUAL_BOOST_HANDOFF_PUMP_MIN_UA,
		hold_full_confirmed ? "vnow-full-immediate" :
			(hold_output_limited ? "output-limit-immediate" :
			 "validated"),
		primary_pre_rc, primary_pre_ibus_ua, primary_post_rc,
		primary_post_ibus_ua, secondary_post_rc,
		secondary_post_ibus_ua, primary_run_rc, secondary_run_rc,
		primary_cancel_rc, secondary_cancel_rc, pre_primary_off_rc,
		pre_secondary_off_rc,
		final_primary_off_rc, final_secondary_off_rc,
		primary_cleanup_rc, secondary_cleanup_rc, source_restore_rc);
	len += sysfs_emit_at(buf, len,
		"hold=rc:%d/duration_ms:%u/sample_ms:%u/samples:%u/records:%u/adjustments:%u/up:%u/down:%u/up_pending:%u/up_required:%u/low_enter_ua:%u/up_step_mv:%u/down_step_mv:%u/emergency:%u/emergency_recovered:%u/emergency_streak:%u/emergency_streak_max:%u/emergency_streak_limit:%u/full_confirmed:%u/full_checks:%u/full_vnow_uv:%u/full_ibat_max_ua:%u/full_capacity_min:%u/full_required:%u/vnow_cv_active:%u/vnow_cv_steps:%u/vnow_cv_enter_uv:%u/vnow_cv_release_uv:%u/vnow_cv_step_mv:%u/output_taper:%u/output_taper_steps:%u/soft_ibus_ua:%u/emergency_max_ua:%u/emergency_step_mv:%u/max_mv:%u/output_limited:%u\n",
		hold_rc, continuous_run ? 0 : BATTMGR_ONEPLUS_CP_DUAL_HOLD_MS,
		BATTMGR_ONEPLUS_CP_DUAL_HOLD_SAMPLE_MS, hold_samples,
		hold_records, hold_adjustments, hold_adjustments_up,
		hold_adjustments_down, hold_low_ibus_checks,
		BATTMGR_ONEPLUS_CP_DUAL_LOW_IBUS_CONFIRM_SAMPLES,
		BATTMGR_ONEPLUS_CP_DUAL_LOW_IBUS_UA,
		BATTMGR_ONEPLUS_CP_DUAL_LOW_IBUS_STEP_MV,
		BATTMGR_ONEPLUS_CP_DUAL_BOOST_STEP_MV,
		hold_emergency_adjustments,
		hold_emergency_recoveries, hold_emergency_steps,
		hold_emergency_max_steps,
		BATTMGR_ONEPLUS_CP_DUAL_EMERGENCY_MAX_STEPS,
		hold_full_confirmed, hold_full_checks,
		BATTMGR_ONEPLUS_CP_DUAL_FULL_VBAT_UV,
		BATTMGR_ONEPLUS_CP_DUAL_FULL_IBAT_MAX_UA,
		BATTMGR_ONEPLUS_CP_DUAL_FULL_CAPACITY_MIN,
		BATTMGR_ONEPLUS_CP_DUAL_FULL_CHECKS,
		hold_vnow_cv_active, hold_vnow_cv_adjustments,
		BATTMGR_ONEPLUS_CP_DUAL_VNOW_CV_ENTER_UV,
		BATTMGR_ONEPLUS_CP_DUAL_VNOW_CV_RELEASE_UV,
		BATTMGR_ONEPLUS_CP_DUAL_VNOW_CV_STEP_MV,
		hold_output_taper_active, hold_output_taper_adjustments,
		BATTMGR_ONEPLUS_CP_DUAL_HOLD_SOFT_IBUS_UA,
		BATTMGR_ONEPLUS_CP_DUAL_EMERGENCY_IBUS_MAX_UA,
		BATTMGR_ONEPLUS_CP_DUAL_EMERGENCY_STEP_MV,
		hold_max_request_mv, hold_output_limited);
	len += sysfs_emit_at(buf, len,
		"output_guard=primary_soft_uv:%u/primary_hard_uv:%u/secondary_soft_uv:%u/secondary_hard_uv:%u/path_soft_uv:%u/path_hard_uv:%u/primary_uv:%u/secondary_uv:%u/path_uv:%u/primary_max_uv:%u/secondary_max_uv:%u/path_max_uv:%u\n",
		BATTMGR_ONEPLUS_CP_DUAL_PRIMARY_TAPER_UV,
		BATTMGR_ONEPLUS_CP_2TO1_VBAT_MAX_UV,
		BATTMGR_ONEPLUS_CP_DUAL_SECONDARY_TAPER_UV,
		BATTMGR_ONEPLUS_CP_DUAL_SECONDARY_MAX_UV,
		BATTMGR_ONEPLUS_CP_DUAL_PATH_TAPER_UV,
		BATTMGR_ONEPLUS_CP_DUAL_PATH_MAX_UV,
		hold_primary_output_uv, hold_secondary_output_uv,
		hold_path_drop_uv, hold_primary_output_max_uv,
		hold_secondary_output_max_uv, hold_path_drop_max_uv);
	len += sysfs_emit_at(buf, len,
		"ibus_guard=max_ua:%u/physical_max_ua:%u/adc_ceiling_ua:%u/rechecks:%u/recoveries:%u\n",
		BATTMGR_ONEPLUS_CP_DUAL_IBUS_MAX_UA,
		BATTMGR_ONEPLUS_CP_DUAL_EMERGENCY_IBUS_MAX_UA,
		BATTMGR_ONEPLUS_CP_DUAL_EMERGENCY_IBUS_ADC_MAX_UA,
		ibus_rechecks, ibus_recoveries);
	len += sysfs_emit_at(buf, len,
		"monitor=checks:%u/rc:%d/usb_online:%u/vbat_terminal_uv:%u/vbat_ocv_est_uv:%u/ibat_ua:%d/capacity:%u/vnow_start_max_uv:%u/vnow_hard_max_uv:%u/temp_decic:%d/temp_min_decic:%d/temp_max_decic:%d\n",
		monitor_checks, monitor_rc, monitor_usb_online,
		monitor_vbat_uv, monitor_vbat_ocv_uv, monitor_ibat_ua,
		monitor_capacity, BATTMGR_ONEPLUS_POLICY_VBAT_MAX_UV,
		BATTMGR_ONEPLUS_CP_2TO1_VBAT_MAX_UV,
		monitor_temp_decic, BATTMGR_ONEPLUS_POLICY_TEMP_MIN_DECIC,
		BATTMGR_ONEPLUS_POLICY_TEMP_MAX_DECIC);
	len += sysfs_emit_at(buf, len,
		"post_stop=rc:%d/settle_ms:%u/vbat_terminal_uv:%u/vbat_ocv_est_uv:%u/ibat_ua:%d\n",
		post_stop_rc, BATTMGR_ONEPLUS_CP_DUAL_POST_STOP_SETTLE_MS,
		post_stop_vbat_uv, post_stop_vbat_ocv_uv,
		post_stop_ibat_ua);
	len += sysfs_emit_at(buf, len,
		"voltage_sources=policy:gauge-vnow/full:gauge-vnow/ocv:gauge-ocv-diagnostic/primary:sc8547-vbat/secondary:sc8547-vout\n");
	len += sysfs_emit_at(buf, len,
		"voltage_snapshot=valid:%u/source_request_mv:%u/terminal_uv:%u/ocv_est_uv:%u/terminal_minus_ocv_uv:%lld/primary_uv:%u/primary_minus_terminal_uv:%lld/secondary_uv:%u/secondary_minus_terminal_uv:%lld/source_minus_2x_terminal_uv:%lld/source_minus_2x_primary_uv:%lld\n",
		voltage_snapshot_valid, monitor_source_request_mv,
		monitor_vbat_uv, monitor_vbat_ocv_uv,
		terminal_minus_ocv_uv, monitor_primary_output_uv,
		primary_minus_terminal_uv, monitor_secondary_output_uv,
		secondary_minus_terminal_uv, source_minus_2x_terminal_uv,
		source_minus_2x_primary_uv);
	len += sysfs_emit_at(buf, len,
		"voltage_relax=valid:%u/loaded_terminal_uv:%u/post_stop_terminal_uv:%u/relax_uv:%lld/loaded_ibat_ua:%d/post_stop_ibat_ua:%d\n",
		voltage_relax_valid, monitor_vbat_uv, post_stop_vbat_uv,
		post_stop_relax_uv, monitor_ibat_ua, post_stop_ibat_ua);
	len += sysfs_emit_at(buf, len, "ramp_trace=");
	for (i = 0; i < min_t(u32, ramp_feedback_attempts,
				     BATTMGR_ONEPLUS_CP_FEEDBACK_RECORDS); i++)
		len += sysfs_emit_at(buf, len, "%s%u/%u", i ? "," : "",
				     ramp_feedback_request_mv[i],
				     ramp_feedback_vin_uv[i]);
	len += sysfs_emit_at(buf, len, "\n");
	len += sysfs_emit_at(buf, len, "boost_trace=");
	for (i = 0; i < min_t(u32, boost_attempts,
				     BATTMGR_ONEPLUS_CP_DUAL_BOOST_STORAGE_STEPS); i++)
		len += sysfs_emit_at(buf, len, "%s%u/%u/%u", i ? "," : "",
				     boost_request_mv[i],
				     boost_primary_ibus_ua[i],
				     boost_secondary_ibus_ua[i]);
	len += sysfs_emit_at(buf, len, "\n");
	len += sysfs_emit_at(buf, len, "hold_trace=");
	for (i = 0; i < min_t(u32, hold_records,
				     BATTMGR_ONEPLUS_CP_DUAL_HOLD_RECORDS); i++) {
		len += sysfs_emit_at(buf, len, "%s%u:%u/%u/%u",
				     i ? "," : "", hold_sample_no[i],
				     hold_request_mv[i],
				     hold_primary_ibus_ua[i],
				     hold_secondary_ibus_ua[i]);
	}
	len += sysfs_emit_at(buf, len, "\n");

	len += sysfs_emit_at(buf, len,
		"experimental_profile=%u effective_target_ua=%u limits_above=default-profile\n",
		READ_ONCE(battmgr->oneplus_dual_experimental_high_current),
		READ_ONCE(battmgr->oneplus_dual_effective_target_ua));
	return len;
}

static int qcom_battmgr_oneplus_dual_system_check(
	struct qcom_battmgr *battmgr, u32 *usb_online, u32 *vbat_uv,
	u32 *vbat_ocv_uv, int *ibat_ua, u32 *capacity, int *temp_decic)
{
	struct power_supply *cp_psy;
	union power_supply_propval val;
	bool cp_present = false;
	int cp_ret;
	int ret;

	mutex_lock(&battmgr->oneplus_lock);
	if (!battmgr->service_up) {
		ret = -ENOTCONN;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_USB_PROPERTY_GET, USB_ONLINE, 0);
	if (ret)
		goto out_unlock;
	*usb_online = battmgr->usb.online;
	if (!*usb_online) {
		/*
		 * The vendor VOOC recovery path suspends the USB input for about
		 * 1.5 s and gives a physical unplug several seconds to settle.
		 * During that hand-off the firmware reports USB offline even
		 * though the source is still attached, which used to abort an
		 * otherwise healthy automatic PPS session.  Confirm the physical
		 * input through the charge pump the same way the attach watcher
		 * does, and keep genuine removal as a hard failure.
		 */
		cp_psy = power_supply_get_by_name(
			BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
		if (cp_psy) {
			cp_ret = power_supply_get_property(cp_psy,
				POWER_SUPPLY_PROP_PRESENT, &val);
			if (!cp_ret && val.intval) {
				cp_ret = power_supply_get_property(cp_psy,
					POWER_SUPPLY_PROP_VOLTAGE_NOW, &val);
				if (!cp_ret && val.intval >=
					    BATTMGR_ONEPLUS_DUAL_AUTO_VBUS_MIN_UV)
					cp_present = true;
			}
			power_supply_put(cp_psy);
		}
		if (!cp_present) {
			ret = -ENODEV;
			goto out_unlock;
		}
	}

	if (READ_ONCE(caihong_pps_high_current_active)) {
		/* The buck reserve must be converted at the live port voltage:
		 * once PPS ramps, the same telemetry is reported at 9 V. */
		ret = qcom_battmgr_oneplus_request_property(battmgr,
			BATTMGR_USB_PROPERTY_GET, USB_VOLT_NOW, 0);
		if (ret)
			goto out_unlock;
		ret = qcom_battmgr_oneplus_request_property(battmgr,
			BATTMGR_USB_PROPERTY_GET, USB_CURR_NOW, 0);
		if (ret)
			goto out_unlock;
		if (!battmgr->usb.current_now || battmgr->usb.current_now > 5000000) {
			ret = -ERANGE;
			goto out_unlock;
		}
	}

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_VOLT_NOW, 0);
	if (ret)
		goto out_unlock;
	*vbat_uv = battmgr->status.voltage_now;
	if (!*vbat_uv) {
		ret = -EAGAIN;
		goto out_unlock;
	}
	if (*vbat_uv > BATTMGR_ONEPLUS_CP_2TO1_VBAT_MAX_UV) {
		ret = -ERANGE;
		goto out_unlock;
	}

	/*
	 * The original OnePlus charging stack uses the gauge VOLTAGE_NOW path
	 * for charge-state decisions. Keep OCV best-effort and diagnostic only:
	 * on this target it can track a modelled charging value and must never
	 * block or complete an active PPS run.
	 */
	*vbat_ocv_uv = 0;
	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_VOLT_OCV, 0);
	if (!ret)
		*vbat_ocv_uv = battmgr->status.voltage_ocv;

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_CURR_NOW, 0);
	if (ret)
		goto out_unlock;
	*ibat_ua = battmgr->status.current_now;
	if (READ_ONCE(caihong_pps_high_current_active) &&
	    *ibat_ua < -10000000) {
		ret = -ERANGE;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_CAPACITY, 0);
	if (ret)
		goto out_unlock;
	*capacity = battmgr->status.percent;

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_TEMP, 0);
	if (ret)
		goto out_unlock;
	*temp_decic = battmgr->status.temperature;
	if (*temp_decic < BATTMGR_ONEPLUS_POLICY_TEMP_MIN_DECIC ||
	    *temp_decic > BATTMGR_ONEPLUS_POLICY_TEMP_MAX_DECIC)
		ret = -ERANGE;

out_unlock:
	mutex_unlock(&battmgr->oneplus_lock);
	return ret;
}

static int qcom_battmgr_oneplus_dual_battery_sample(
	struct qcom_battmgr *battmgr, u32 *vbat_uv, u32 *vbat_ocv_uv,
	int *ibat_ua)
{
	int ret;

	mutex_lock(&battmgr->oneplus_lock);
	if (!battmgr->service_up) {
		ret = -ENOTCONN;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_VOLT_NOW, 0);
	if (ret)
		goto out_unlock;
	*vbat_uv = battmgr->status.voltage_now;
	if (!*vbat_uv) {
		ret = -EAGAIN;
		goto out_unlock;
	}

	/* OCV remains best-effort and diagnostic only. */
	*vbat_ocv_uv = 0;
	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_VOLT_OCV, 0);
	if (!ret)
		*vbat_ocv_uv = battmgr->status.voltage_ocv;

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_CURR_NOW, 0);
	if (ret)
		goto out_unlock;
	*ibat_ua = battmgr->status.current_now;

out_unlock:
	mutex_unlock(&battmgr->oneplus_lock);
	return ret;
}

static bool qcom_battmgr_oneplus_dual_full_check(
	u32 vbat_uv, int ibat_ua, u32 capacity, u32 *checks)
{
	/* CURRENT_NOW is negative while this platform is charging. */
	if (vbat_uv >= BATTMGR_ONEPLUS_CP_DUAL_FULL_VBAT_UV &&
	    ibat_ua <= 0 &&
	    ibat_ua >= -BATTMGR_ONEPLUS_CP_DUAL_FULL_IBAT_MAX_UA &&
	    capacity >= BATTMGR_ONEPLUS_CP_DUAL_FULL_CAPACITY_MIN)
		(*checks)++;
	else
		*checks = 0;

	return *checks >= BATTMGR_ONEPLUS_CP_DUAL_FULL_CHECKS;
}

static bool qcom_battmgr_oneplus_dual_request_stop(
	struct qcom_battmgr *battmgr)
{
	struct power_supply *primary_psy;
	struct power_supply *secondary_psy;
	bool running;

	mutex_lock(&battmgr->oneplus_lock);
	running = battmgr->oneplus_dual_running;
	if (running)
		battmgr->oneplus_dual_stop_requested = true;
	mutex_unlock(&battmgr->oneplus_lock);
	if (!running)
		return false;

	primary_psy = power_supply_get_by_name(
		BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	secondary_psy = power_supply_get_by_name(
		BATTMGR_ONEPLUS_SECONDARY_CP_NAME);
	if (primary_psy) {
		qcom_battmgr_oneplus_cancel_cp(primary_psy);
		power_supply_put(primary_psy);
	}
	if (secondary_psy) {
		qcom_battmgr_oneplus_cancel_cp(secondary_psy);
		power_supply_put(secondary_psy);
	}

	return true;
}

/*
 * A pack that is already at the charge end threshold and not actively
 * charging must not start a 2:1 session: the pumps reject the start and the
 * automatic watcher would otherwise retry for as long as the cable stays in.
 * The cached capacity in battmgr->status may be stale (even 0 at boot), so
 * request both properties before deciding.
 */
static bool qcom_battmgr_oneplus_dual_auto_pack_satisfied(
	struct qcom_battmgr *battmgr)
{
	int ret;

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_CAPACITY, 0);
	if (ret)
		return false;
	if (battmgr->status.percent >= 100)
		return true;
	if (battmgr->status.percent <
	    BATTMGR_ONEPLUS_CP_DUAL_FULL_CAPACITY_MIN)
		return false;

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_STATUS, 0);
	if (ret)
		return false;

	return battmgr->status.status != POWER_SUPPLY_STATUS_CHARGING;
}

static bool qcom_battmgr_oneplus_source_cleanup_safe_locked(
	struct qcom_battmgr *battmgr, int restore_rc)
{
	int ret;

	if (!restore_rc)
		return true;
	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_USB_PROPERTY_GET, BATTMGR_ONEPLUS_USB_IN_STATUS, 0);
	if (ret || (battmgr->oneplus_usb_in_status & 0xff))
		return false;
	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_USB_PROPERTY_GET, USB_VOLT_NOW, 0);
	return !ret && battmgr->usb.voltage_now < 1000000;
}

static ssize_t qcom_battmgr_oneplus_dual_run(struct qcom_battmgr *battmgr,
					      size_t count, bool automatic)
{
	struct qcom_battmgr_oneplus_cp_run_ctx primary_ctx;
	struct qcom_battmgr_oneplus_cp_run_ctx secondary_ctx;
	struct power_supply *primary_psy = NULL;
	struct power_supply *secondary_psy = NULL;
	struct task_struct *primary_task;
	struct task_struct *secondary_task;
	bool primary_started = false;
	bool secondary_started = false;
	int primary_cancel_rc = 0;
	int secondary_cancel_rc = 0;
	int primary_cleanup_rc = 0;
	int secondary_cleanup_rc = 0;
	int primary_entry_rc = -ECANCELED;
	int primary_run_rc = -ECANCELED;
	int secondary_run_rc = -ECANCELED;
	int primary_pre_rc = -ECANCELED;
	int primary_post_rc = -ECANCELED;
	int secondary_post_rc = -ECANCELED;
	int source_step_rc = -ECANCELED;
	int primary_boost_pre_rc = -ECANCELED;
	int secondary_boost_pre_rc = -ECANCELED;
	int source_boost_rc = -ECANCELED;
	int primary_boost_post_rc = -ECANCELED;
	int secondary_boost_post_rc = -ECANCELED;
	int hold_rc = -ECANCELED;
	int primary_hold_check_rc = -ECANCELED;
	int secondary_hold_check_rc = -ECANCELED;
	int source_reduce_rc = -ECANCELED;
	int secondary_loaded_check_rc = -ECANCELED;
	int secondary_target_rc = -ECANCELED;
	int source_restore_rc;
	int precondition_5v_rc = -ECANCELED;
	int ramp_rc = -ECANCELED;
	int entry_derate_rc = -ECANCELED;
	int pre_primary_off_rc;
	int pre_secondary_off_rc;
	int final_primary_off_rc;
	int final_secondary_off_rc;
	u32 primary_pre_ibus_ua = 0;
	u32 primary_post_ibus_ua = 0;
	u32 secondary_post_ibus_ua = 0;
	u32 primary_entry_ibus_ua = 0;
	u32 primary_boost_pre_ibus_ua = 0;
	u32 secondary_boost_pre_ibus_ua = 0;
	u32 primary_boost_post_ibus_ua = 0;
	u32 secondary_boost_post_ibus_ua = 0;
	u32 boost_pps_ma = 0;
	u32 boost_step_limit = 0;
	u32 boost_attempts = 0;
	u32 boost_request_mv[BATTMGR_ONEPLUS_CP_DUAL_BOOST_STORAGE_STEPS] = { 0 };
	u32 boost_primary_ibus_ua[BATTMGR_ONEPLUS_CP_DUAL_BOOST_STORAGE_STEPS] = { 0 };
	u32 boost_secondary_ibus_ua[BATTMGR_ONEPLUS_CP_DUAL_BOOST_STORAGE_STEPS] = { 0 };
	u32 aggregate_boost_ibus_ua = 0;
	u32 hold_samples = 0;
	u32 hold_full_checks = 0;
	u32 hold_vnow_cv_adjustments = 0;
	u32 hold_adjustments = 0;
	u32 hold_adjustments_up = 0;
	u32 hold_adjustments_down = 0;
	u32 hold_low_ibus_checks = 0;
	u32 hold_emergency_adjustments = 0;
	u32 hold_emergency_recoveries = 0;
	u32 hold_emergency_steps = 0;
	u32 hold_emergency_max_steps = 0;
	u32 hold_output_taper_adjustments = 0;
	u32 hold_primary_output_uv = 0;
	u32 hold_secondary_output_uv = 0;
	u32 hold_primary_output_max_uv = 0;
	u32 hold_secondary_output_max_uv = 0;
	u32 hold_path_drop_uv = 0;
	u32 hold_path_drop_max_uv = 0;
	u32 hold_records = 0;
	u32 monitor_checks = 0;
	u32 monitor_vbat_uv = 0;
	u32 monitor_vbat_ocv_uv = 0;
	u32 monitor_source_request_mv = 0;
	u32 monitor_primary_output_uv = 0;
	u32 monitor_secondary_output_uv = 0;
	u32 monitor_capacity = 0;
	u32 monitor_usb_online = 0;
	u32 post_stop_vbat_uv = 0;
	u32 post_stop_vbat_ocv_uv = 0;
	u32 ibus_rechecks = 0;
	u32 ibus_recoveries = 0;
	u32 hold_sample_no[BATTMGR_ONEPLUS_CP_DUAL_HOLD_RECORDS] = { 0 };
	u32 hold_request_mv[BATTMGR_ONEPLUS_CP_DUAL_HOLD_RECORDS] = { 0 };
	u32 hold_primary_ibus_ua[BATTMGR_ONEPLUS_CP_DUAL_HOLD_RECORDS] = { 0 };
	u32 hold_secondary_ibus_ua[BATTMGR_ONEPLUS_CP_DUAL_HOLD_RECORDS] = { 0 };
	u32 primary_hold_ibus_ua = 0;
	u32 secondary_hold_ibus_ua = 0;
	u32 aggregate_hold_ibus_ua;
	u32 hold_active_request_mv = 0;
	u32 hold_sample_request_mv = 0;
	u32 hold_max_request_mv = 0;
	u32 hold_next_request_mv;
	u32 source_from_mv = 0;
	u32 source_to_mv = 0;
	u32 source_boost_mv = 0;
	u32 entry_derate_from_mv = 0;
	u32 entry_derate_to_mv = 0;
	u32 entry_target_uv = 0;
	u32 entry_vin_uv = 0;
	u32 entry_desired_uv = 0;
	u32 entry_delta_uv = 0;
	u32 entry_adjust_mv = 0;
	u32 secondary_loaded_vbus_uv = 0;
	u32 secondary_loaded_output_uv = 0;
	u32 secondary_loaded_target_uv = 0;
	u32 secondary_loaded_ratio_error_uv;
	bool primary_emergency;
	bool secondary_emergency;
	bool hold_full_confirmed = false;
	bool hold_vnow_cv_active = false;
	bool vnow_cv_reduce_pending = false;
	bool hold_output_limited = false;
	bool hold_output_taper_active = false;
	bool continuous;
	struct qcom_battmgr_oneplus_pps_profile profile =
		qcom_battmgr_oneplus_pps_profile(false);
	u32 target_ua = BATTMGR_ONEPLUS_CP_DUAL_BOOST_TARGET_UA;
	u32 target_ceiling_ua = 4500000;
	u32 buck_reserve_ua = 0;
	u32 buck_reserve_uv = 0;
	u32 protocol_generation;

	unsigned int i;
	int cleanup_ret;
	int monitor_temp_decic = 0;
	int monitor_ibat_ua = 0;
	int monitor_rc = 0;
	int post_stop_ibat_ua = 0;
	int post_stop_rc = -EINPROGRESS;
	int ret = 0;

	mutex_lock(&battmgr->oneplus_lock);
	continuous = automatic && battmgr->oneplus_dual_auto_continuous;
	if ((automatic && (!battmgr->oneplus_dual_auto_enabled ||
			   !battmgr->oneplus_dual_auto_run)) ||
	    (!automatic && battmgr->oneplus_dual_auto_run)) {
		mutex_unlock(&battmgr->oneplus_lock);
		return -ECANCELED;
	}
	if (battmgr->oneplus_dual_running ||
	    battmgr->oneplus_secondary_running ||
	    battmgr->oneplus_policy_running ||
	    battmgr->oneplus_pps_5m_running) {
		mutex_unlock(&battmgr->oneplus_lock);
		return -EBUSY;
	}
	profile = qcom_battmgr_oneplus_pps_profile(automatic && continuous &&
		caihong_pps_high_current && battmgr->oneplus_pps_read_buffer &&
		of_machine_is_compatible("oneplus,caihong"));
	ret = qcom_battmgr_caihong_protocol_claim(CAIHONG_CHARGE_PPS,
						&protocol_generation);
	if (ret) {
		mutex_unlock(&battmgr->oneplus_lock);
		return ret;
	}
	WRITE_ONCE(caihong_pps_high_current_active, profile.experimental);
	if (automatic)
		dev_info(battmgr->dev,
			 "automatic PPS dual session start (continuous=%u)\n",
			 continuous);
	battmgr->oneplus_dual_experimental_high_current = profile.experimental;
	battmgr->oneplus_dual_effective_target_ua = profile.target_ua;
	battmgr->oneplus_dual_running = true;
	battmgr->oneplus_dual_valid = false;
	battmgr->oneplus_dual_stop_requested = false;
	battmgr->oneplus_dual_continuous_run = continuous;
	battmgr->oneplus_dual_hold_full_confirmed = false;
	battmgr->oneplus_dual_hold_vnow_cv_active = false;
	battmgr->oneplus_dual_hold_output_limited = false;
	battmgr->oneplus_dual_hold_output_taper_active = false;
	battmgr->oneplus_dual_result = -EINPROGRESS;
	battmgr->oneplus_dual_ramp_rc = -EINPROGRESS;
	battmgr->oneplus_dual_precondition_5v_rc = -EINPROGRESS;
	battmgr->oneplus_dual_entry_derate_rc = -EINPROGRESS;
	battmgr->oneplus_dual_primary_entry_rc = -EINPROGRESS;
	battmgr->oneplus_dual_primary_pre_rc = -EINPROGRESS;
	battmgr->oneplus_dual_primary_post_rc = -EINPROGRESS;
	battmgr->oneplus_dual_secondary_post_rc = -EINPROGRESS;
	battmgr->oneplus_dual_primary_run_rc = -EINPROGRESS;
	battmgr->oneplus_dual_primary_cancel_rc = 0;
	battmgr->oneplus_dual_secondary_cancel_rc = 0;
	battmgr->oneplus_dual_source_step_rc = -EINPROGRESS;
	battmgr->oneplus_dual_primary_boost_pre_rc = -EINPROGRESS;
	battmgr->oneplus_dual_secondary_boost_pre_rc = -EINPROGRESS;
	battmgr->oneplus_dual_source_boost_rc = -EINPROGRESS;
	battmgr->oneplus_dual_primary_boost_post_rc = -EINPROGRESS;
	battmgr->oneplus_dual_secondary_boost_post_rc = -EINPROGRESS;
	battmgr->oneplus_dual_hold_rc = -EINPROGRESS;
	battmgr->oneplus_dual_source_reduce_rc = -EINPROGRESS;
	battmgr->oneplus_dual_secondary_loaded_check_rc = -EINPROGRESS;
	battmgr->oneplus_dual_secondary_target_rc = -EINPROGRESS;
	battmgr->oneplus_dual_secondary_run_rc = -EINPROGRESS;
	battmgr->oneplus_dual_primary_cleanup_rc = -EINPROGRESS;
	battmgr->oneplus_dual_secondary_cleanup_rc = -EINPROGRESS;
	battmgr->oneplus_dual_source_restore_rc = -EINPROGRESS;
	battmgr->oneplus_dual_pre_primary_off_rc = -EINPROGRESS;
	battmgr->oneplus_dual_pre_secondary_off_rc = -EINPROGRESS;
	battmgr->oneplus_dual_final_primary_off_rc = -EINPROGRESS;
	battmgr->oneplus_dual_final_secondary_off_rc = -EINPROGRESS;
	battmgr->oneplus_dual_primary_pre_ibus_ua = 0;
	battmgr->oneplus_dual_primary_post_ibus_ua = 0;
	battmgr->oneplus_dual_secondary_post_ibus_ua = 0;
	battmgr->oneplus_dual_primary_entry_ibus_ua = 0;
	battmgr->oneplus_dual_primary_boost_pre_ibus_ua = 0;
	battmgr->oneplus_dual_secondary_boost_pre_ibus_ua = 0;
	battmgr->oneplus_dual_primary_boost_post_ibus_ua = 0;
	battmgr->oneplus_dual_secondary_boost_post_ibus_ua = 0;
	battmgr->oneplus_dual_boost_pps_ma = 0;
	battmgr->oneplus_dual_boost_step_limit = 0;
	battmgr->oneplus_dual_boost_attempts = 0;
	memset(battmgr->oneplus_dual_boost_request_mv, 0,
	       sizeof(battmgr->oneplus_dual_boost_request_mv));
	memset(battmgr->oneplus_dual_boost_primary_ibus_ua, 0,
	       sizeof(battmgr->oneplus_dual_boost_primary_ibus_ua));
	memset(battmgr->oneplus_dual_boost_secondary_ibus_ua, 0,
	       sizeof(battmgr->oneplus_dual_boost_secondary_ibus_ua));
	battmgr->oneplus_dual_hold_samples = 0;
	battmgr->oneplus_dual_hold_full_checks = 0;
	battmgr->oneplus_dual_hold_vnow_cv_adjustments = 0;
	battmgr->oneplus_dual_hold_adjustments = 0;
	battmgr->oneplus_dual_hold_adjustments_up = 0;
	battmgr->oneplus_dual_hold_adjustments_down = 0;
	battmgr->oneplus_dual_hold_low_ibus_checks = 0;
	battmgr->oneplus_dual_hold_emergency_adjustments = 0;
	battmgr->oneplus_dual_hold_emergency_recoveries = 0;
	battmgr->oneplus_dual_hold_emergency_steps = 0;
	battmgr->oneplus_dual_hold_emergency_max_steps = 0;
	battmgr->oneplus_dual_hold_output_taper_adjustments = 0;
	battmgr->oneplus_dual_hold_primary_output_uv = 0;
	battmgr->oneplus_dual_hold_secondary_output_uv = 0;
	battmgr->oneplus_dual_hold_primary_output_max_uv = 0;
	battmgr->oneplus_dual_hold_secondary_output_max_uv = 0;
	battmgr->oneplus_dual_hold_path_drop_uv = 0;
	battmgr->oneplus_dual_hold_path_drop_max_uv = 0;
	battmgr->oneplus_dual_hold_records = 0;
	battmgr->oneplus_dual_monitor_checks = 0;
	battmgr->oneplus_dual_monitor_vbat_uv = 0;
	battmgr->oneplus_dual_monitor_vbat_ocv_uv = 0;
	battmgr->oneplus_dual_monitor_source_request_mv = 0;
	battmgr->oneplus_dual_monitor_primary_output_uv = 0;
	battmgr->oneplus_dual_monitor_secondary_output_uv = 0;
	battmgr->oneplus_dual_monitor_capacity = 0;
	battmgr->oneplus_dual_monitor_usb_online = 0;
	battmgr->oneplus_dual_monitor_ibat_ua = 0;
	battmgr->oneplus_dual_monitor_temp_decic = 0;
	battmgr->oneplus_dual_monitor_rc = -EINPROGRESS;
	battmgr->oneplus_dual_post_stop_vbat_uv = 0;
	battmgr->oneplus_dual_post_stop_vbat_ocv_uv = 0;
	battmgr->oneplus_dual_post_stop_ibat_ua = 0;
	battmgr->oneplus_dual_post_stop_rc = -EINPROGRESS;
	battmgr->oneplus_dual_ibus_rechecks = 0;
	battmgr->oneplus_dual_ibus_recoveries = 0;
	memset(battmgr->oneplus_dual_hold_sample_no, 0,
	       sizeof(battmgr->oneplus_dual_hold_sample_no));
	memset(battmgr->oneplus_dual_hold_request_mv, 0,
	       sizeof(battmgr->oneplus_dual_hold_request_mv));
	memset(battmgr->oneplus_dual_hold_primary_ibus_ua, 0,
	       sizeof(battmgr->oneplus_dual_hold_primary_ibus_ua));
	memset(battmgr->oneplus_dual_hold_secondary_ibus_ua, 0,
	       sizeof(battmgr->oneplus_dual_hold_secondary_ibus_ua));
	battmgr->oneplus_dual_source_from_mv = 0;
	battmgr->oneplus_dual_source_to_mv = 0;
	battmgr->oneplus_dual_entry_derate_from_mv = 0;
	battmgr->oneplus_dual_entry_derate_to_mv = 0;
	battmgr->oneplus_dual_secondary_loaded_vbus_uv = 0;
	battmgr->oneplus_dual_secondary_loaded_output_uv = 0;
	battmgr->oneplus_dual_secondary_loaded_target_uv = 0;
	mutex_unlock(&battmgr->oneplus_lock);

	/* Both pumps must be observably off before any source transition. */
	pre_primary_off_rc = qcom_battmgr_oneplus_require_cp_off(
		BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	pre_secondary_off_rc = qcom_battmgr_oneplus_require_cp_off(
		BATTMGR_ONEPLUS_SECONDARY_CP_NAME);
	if (pre_primary_off_rc) {
		ret = pre_primary_off_rc;
		goto cleanup_cp;
	}
	if (pre_secondary_off_rc) {
		ret = pre_secondary_off_rc;
		goto cleanup_cp;
	}

	/* Make cold boots and immediate retries begin from one settled baseline. */
	mutex_lock(&battmgr->oneplus_lock);
	precondition_5v_rc = qcom_battmgr_oneplus_fixed_5v_locked(battmgr);
	mutex_unlock(&battmgr->oneplus_lock);
	if (precondition_5v_rc) {
		ret = precondition_5v_rc;
		goto cleanup_cp;
	}
	msleep(BATTMGR_ONEPLUS_CP_DUAL_IDLE_SETTLE_MS);
	pre_primary_off_rc = qcom_battmgr_oneplus_require_cp_off(
		BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	pre_secondary_off_rc = qcom_battmgr_oneplus_require_cp_off(
		BATTMGR_ONEPLUS_SECONDARY_CP_NAME);
	if (pre_primary_off_rc || pre_secondary_off_rc) {
		ret = pre_primary_off_rc ? pre_primary_off_rc :
			pre_secondary_off_rc;
		goto cleanup_cp;
	}
	if (READ_ONCE(battmgr->oneplus_dual_stop_requested)) {
		ret = -ECANCELED;
		goto cleanup_cp;
	}

	/* Reject an unsafe battery/system state before raising the source. */
	monitor_checks++;
	monitor_rc = qcom_battmgr_oneplus_dual_system_check(
		battmgr, &monitor_usb_online, &monitor_vbat_uv,
		&monitor_vbat_ocv_uv, &monitor_ibat_ua, &monitor_capacity,
		&monitor_temp_decic);
	if (monitor_rc) {
		ret = monitor_rc;
		goto cleanup_cp;
	}
	if (monitor_vbat_uv > BATTMGR_ONEPLUS_POLICY_VBAT_MAX_UV) {
		ret = -ERANGE;
		goto cleanup_cp;
	}

	/*
	 * Latch the buck-only port load for the whole session.  Both pumps are
	 * proven off above and the source is still on fixed 5 V, so this is the
	 * only point where USB_CURR_NOW reports the parallel buck alone.
	 * Sampling it later would charge the two pumps against the APDO budget a
	 * second time: during a hold the port reads 1.7-1.8 A with the same
	 * current already present as aggregate pump IBUS, which is what drove the
	 * recomputed target below the 1.8-A floor on a healthy 3-A source.
	 */
	buck_reserve_ua = READ_ONCE(battmgr->usb.current_now);
	buck_reserve_uv = READ_ONCE(battmgr->usb.voltage_now);
	if (!buck_reserve_ua || buck_reserve_ua > 5000000 ||
	    !buck_reserve_uv) {
		buck_reserve_ua = BATTMGR_ONEPLUS_CP_DUAL_RESERVE_FLOOR_UA;
		buck_reserve_uv = BATTMGR_ONEPLUS_CP_DUAL_RESERVE_FALLBACK_UV;
	}

	/* Prepare both pumps at low voltage, then perform one shared PPS ramp. */
	ramp_rc = qcom_battmgr_oneplus_ramp_2to1_run(
		battmgr, BATTMGR_ONEPLUS_PRIMARY_CP_NAME, false, false, false,
		true, BATTMGR_ONEPLUS_CP_DUAL_PPS_MA);
	if (ramp_rc) {
		ret = ramp_rc;
		goto cleanup_cp;
	}
	if (READ_ONCE(battmgr->oneplus_dual_stop_requested)) {
		ret = -ECANCELED;
		goto cleanup_cp;
	}

	/*
	 * Center the live ramp result in the vendor's target-through-target+200-mV
	 * start window. A fixed request adjustment is not stable across target
	 * boundaries: this adapter needed a higher request at 8.25 V, while the
	 * same adjustment could overshoot after the next 100-mV target step. The
	 * ramp has already proved the live VBUS; move its measured headroom toward
	 * 100 mV in native 20-mV PPS steps. The physical driver still rechecks the
	 * original unmodified window immediately before CHG_EN.
	 */
	mutex_lock(&battmgr->oneplus_lock);
	entry_derate_rc = 0;
	entry_derate_from_mv = battmgr->oneplus_pps_source_request_mv;
	entry_derate_to_mv = entry_derate_from_mv;
	entry_target_uv = battmgr->oneplus_pps_pump_target_mv * 1000;
	entry_vin_uv = battmgr->oneplus_pps_cp_vin_uv;
	if (!entry_derate_from_mv || !entry_target_uv || !entry_vin_uv ||
	    entry_vin_uv < entry_target_uv ||
	    entry_vin_uv > entry_target_uv +
			   BATTMGR_ONEPLUS_CP_2TO1_START_BAND_UV) {
		entry_derate_rc = -ERANGE;
	} else {
		entry_desired_uv = entry_target_uv +
			BATTMGR_ONEPLUS_CP_DUAL_ENTRY_HEADROOM_UV;
		entry_delta_uv = entry_vin_uv < entry_desired_uv ?
			entry_desired_uv - entry_vin_uv :
			entry_vin_uv - entry_desired_uv;
		entry_adjust_mv = DIV_ROUND_CLOSEST(entry_delta_uv,
			BATTMGR_ONEPLUS_CP_DUAL_ENTRY_ADJUST_STEP_MV * 1000) *
			BATTMGR_ONEPLUS_CP_DUAL_ENTRY_ADJUST_STEP_MV;
		if (entry_vin_uv < entry_desired_uv) {
			if (entry_derate_from_mv >
			    BATTMGR_ONEPLUS_CP_2TO1_SOURCE_MAX_MV -
						 entry_adjust_mv)
				entry_derate_rc = -ERANGE;
			else
				entry_derate_to_mv += entry_adjust_mv;
		} else if (entry_derate_from_mv < entry_adjust_mv) {
			entry_derate_rc = -ERANGE;
		} else {
			entry_derate_to_mv -= entry_adjust_mv;
		}
	}
	if (!entry_derate_rc &&
	    !qcom_battmgr_oneplus_has_pps(
		battmgr, entry_derate_to_mv,
		BATTMGR_ONEPLUS_CP_DUAL_PPS_MA)) {
		entry_derate_rc = -EOPNOTSUPP;
	} else if (!entry_derate_rc) {
		entry_derate_rc = qcom_battmgr_oneplus_set_pps_locked(
			battmgr, entry_derate_to_mv,
			BATTMGR_ONEPLUS_CP_DUAL_PPS_MA);
		if (!entry_derate_rc)
			battmgr->oneplus_pps_source_request_mv =
				entry_derate_to_mv;
	}
	mutex_unlock(&battmgr->oneplus_lock);
	if (entry_derate_rc) {
		ret = entry_derate_rc;
		goto cleanup_cp;
	}
	msleep(BATTMGR_ONEPLUS_CP_DUAL_ENTRY_SETTLE_MS);
	pre_primary_off_rc = qcom_battmgr_oneplus_require_cp_off(
		BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	pre_secondary_off_rc = qcom_battmgr_oneplus_require_cp_off(
		BATTMGR_ONEPLUS_SECONDARY_CP_NAME);
	if (pre_primary_off_rc || pre_secondary_off_rc) {
		ret = pre_primary_off_rc ? pre_primary_off_rc :
			pre_secondary_off_rc;
		goto cleanup_cp;
	}

	primary_psy = power_supply_get_by_name(
		BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	secondary_psy = power_supply_get_by_name(
		BATTMGR_ONEPLUS_SECONDARY_CP_NAME);
	if (!primary_psy || !secondary_psy) {
		ret = -ENODEV;
		goto cleanup_cp;
	}

	init_completion(&primary_ctx.done);
	primary_ctx.cp_psy = primary_psy;
	primary_ctx.run_ms = continuous ?
		BATTMGR_ONEPLUS_CP_POLICY_CONTINUOUS :
		BATTMGR_ONEPLUS_CP_DUAL_PRIMARY_RUN_MS;
	primary_ctx.result = -EINPROGRESS;
	primary_task = kthread_run(qcom_battmgr_oneplus_cp_run_thread,
		&primary_ctx, "oneplus-pps-primary");
	if (IS_ERR(primary_task)) {
		primary_run_rc = PTR_ERR(primary_task);
		ret = primary_run_rc;
		goto cleanup_cp;
	}
	primary_started = true;

	msleep(BATTMGR_ONEPLUS_CP_DUAL_PRIMARY_SETTLE_MS);
	primary_entry_rc = qcom_battmgr_oneplus_require_cp_active_bounded(
		primary_psy, &primary_entry_ibus_ua,
		profile.ibus_max_ua,
		&ibus_rechecks, &ibus_recoveries);
	if (primary_entry_rc) {
		ret = primary_entry_rc;
		goto cancel_primary;
	}

	/*
	 * Stage 7B0 showed that starting the primary moves the shared bus from the
	 * unloaded vendor-start window into the normal 2:1 active window. Give the
	 * already-active primary one previously validated +20-mV source step, then
	 * characterize the secondary's loaded VBUS/VOUT pair. This does not raise
	 * the 1.75-A source-current cap.
	 */
	mutex_lock(&battmgr->oneplus_lock);
	source_from_mv = battmgr->oneplus_pps_source_request_mv;
	if (!source_from_mv ||
	    source_from_mv > BATTMGR_ONEPLUS_CP_2TO1_SOURCE_MAX_MV -
			     BATTMGR_ONEPLUS_CP_DUAL_SOURCE_STEP_MV) {
		source_step_rc = -ERANGE;
	} else {
		source_to_mv = source_from_mv +
			BATTMGR_ONEPLUS_CP_DUAL_SOURCE_STEP_MV;
		source_step_rc = qcom_battmgr_oneplus_set_pps_locked(
			battmgr, source_to_mv, BATTMGR_ONEPLUS_CP_DUAL_PPS_MA);
		if (!source_step_rc)
			battmgr->oneplus_pps_source_request_mv = source_to_mv;
	}
	mutex_unlock(&battmgr->oneplus_lock);
	if (source_step_rc) {
		ret = source_step_rc;
		goto cancel_primary;
	}

	msleep(BATTMGR_ONEPLUS_CP_DUAL_SOURCE_SETTLE_MS);
	primary_pre_rc = qcom_battmgr_oneplus_require_cp_active_bounded(
		primary_psy, &primary_pre_ibus_ua,
		profile.ibus_max_ua,
		&ibus_rechecks, &ibus_recoveries);
	if (primary_pre_rc) {
		ret = primary_pre_rc;
		goto cancel_primary;
	}

	secondary_loaded_check_rc = qcom_battmgr_oneplus_read_cp_adc(
		secondary_psy, true, &secondary_loaded_vbus_uv,
		&secondary_loaded_output_uv);
	if (secondary_loaded_check_rc) {
		ret = secondary_loaded_check_rc;
		goto cancel_primary;
	}
	secondary_loaded_ratio_error_uv =
		secondary_loaded_vbus_uv >= secondary_loaded_output_uv * 2 ?
		secondary_loaded_vbus_uv - secondary_loaded_output_uv * 2 :
		secondary_loaded_output_uv * 2 - secondary_loaded_vbus_uv;
	if (secondary_loaded_vbus_uv <
			BATTMGR_ONEPLUS_CP_PREFLIGHT_VBUS_MIN_UV ||
	    secondary_loaded_vbus_uv > BATTMGR_ONEPLUS_CP_2TO1_SOURCE_MAX_MV *
					 1000 ||
	    secondary_loaded_output_uv < BATTMGR_ONEPLUS_CP_2TO1_VBAT_MIN_UV ||
	    secondary_loaded_output_uv > BATTMGR_ONEPLUS_CP_2TO1_VBAT_MAX_UV ||
	    secondary_loaded_ratio_error_uv >
			BATTMGR_ONEPLUS_CP_2TO1_START_BAND_UV) {
		secondary_loaded_check_rc = -ERANGE;
		ret = secondary_loaded_check_rc;
		goto cancel_primary;
	}

	/*
	 * The first pump already proved the unloaded vendor-start condition. The
	 * follower receives a narrow target 50 mV below its measured loaded VBUS;
	 * the physical driver still enforces the absolute 7.65-V preflight floor,
	 * 200-mV target window and its independent active 2:1 ratio limit.
	 */
	secondary_loaded_target_uv = max_t(u32,
		secondary_loaded_vbus_uv -
			BATTMGR_ONEPLUS_CP_LOADED_TARGET_MARGIN_UV,
		BATTMGR_ONEPLUS_CP_PREFLIGHT_VBUS_MIN_UV);
	secondary_target_rc = qcom_battmgr_oneplus_set_cp_start_target(
		secondary_psy, secondary_loaded_target_uv);
	if (secondary_target_rc) {
		ret = secondary_target_rc;
		goto cancel_primary;
	}

	/* Run both callbacks across the aggregate-IBUS control window. */
	init_completion(&secondary_ctx.done);
	secondary_ctx.cp_psy = secondary_psy;
	secondary_ctx.run_ms = continuous ?
		BATTMGR_ONEPLUS_CP_POLICY_CONTINUOUS :
		BATTMGR_ONEPLUS_CP_DUAL_SECONDARY_RUN_MS;
	secondary_ctx.result = -EINPROGRESS;
	secondary_task = kthread_run(qcom_battmgr_oneplus_cp_run_thread,
		&secondary_ctx, "oneplus-pps-secondary");
	if (IS_ERR(secondary_task)) {
		secondary_run_rc = PTR_ERR(secondary_task);
		ret = secondary_run_rc;
		goto cancel_primary;
	}
	secondary_started = true;

	msleep(BATTMGR_ONEPLUS_CP_DUAL_SECONDARY_SETTLE_MS);
	primary_boost_pre_rc =
		qcom_battmgr_oneplus_require_cp_active_bounded(
			primary_psy, &primary_boost_pre_ibus_ua,
			profile.ibus_max_ua,
			&ibus_rechecks, &ibus_recoveries);
	secondary_boost_pre_rc =
		qcom_battmgr_oneplus_require_cp_active_bounded(
			secondary_psy, &secondary_boost_pre_ibus_ua,
			profile.ibus_max_ua,
			&ibus_rechecks, &ibus_recoveries);
	if (primary_boost_pre_rc || secondary_boost_pre_rc) {
		ret = primary_boost_pre_rc ? primary_boost_pre_rc :
			secondary_boost_pre_rc;
		goto cancel_dual;
	}

	if (!source_to_mv ||
	    source_to_mv > profile.source_max_mv -
			   BATTMGR_ONEPLUS_CP_DUAL_BOOST_STEP_MV) {
		ret = -ERANGE;
		goto cancel_dual;
	}
	boost_step_limit = min_t(u32, profile.boost_steps,
		(profile.source_max_mv - source_to_mv) /
			BATTMGR_ONEPLUS_CP_DUAL_BOOST_STEP_MV);
	mutex_lock(&battmgr->oneplus_lock);
	boost_pps_ma = qcom_battmgr_oneplus_pps_current_limit(
		battmgr, source_to_mv,
		BATTMGR_ONEPLUS_CP_DUAL_VENDOR_PPS_MAX_MA);
	battmgr->oneplus_dual_boost_pps_ma = boost_pps_ma;
	battmgr->oneplus_dual_buck_reserve_ua = buck_reserve_ua;
	battmgr->oneplus_dual_buck_reserve_uv = buck_reserve_uv;
	mutex_unlock(&battmgr->oneplus_lock);
	if (boost_pps_ma < BATTMGR_ONEPLUS_CP_DUAL_PPS_MA) {
		dev_info(battmgr->dev,
			 "automatic PPS refused: PPS limit %u mA below %u mA at %u mV\n",
			 boost_pps_ma, BATTMGR_ONEPLUS_CP_DUAL_PPS_MA,
			 source_to_mv);
		ret = -EOPNOTSUPP;
		goto cancel_dual;
	}
	if (profile.experimental) {
		/* The preceding sample was taken before PPS/pump startup. */
		monitor_rc = qcom_battmgr_oneplus_dual_system_check(battmgr,
			&monitor_usb_online, &monitor_vbat_uv, &monitor_vbat_ocv_uv,
			&monitor_ibat_ua, &monitor_capacity, &monitor_temp_decic);
		if (monitor_rc) {
			ret = monitor_rc;
			goto cancel_dual;
		}
	}
	target_ua = qcom_battmgr_oneplus_pps_target(&profile, monitor_capacity,
		monitor_temp_decic, boost_pps_ma * 1000,
		buck_reserve_ua, buck_reserve_uv, source_to_mv,
		&target_ceiling_ua);
	if (profile.experimental && target_ua < profile.handoff_min_ua) {
		dev_info(battmgr->dev,
			 "automatic PPS refused: target %u uA below handoff %u uA (pps=%u mA buck=%u uA at %u uV source=%u mV cap=%u temp=%d)\n",
			 target_ua, profile.handoff_min_ua, boost_pps_ma,
			 buck_reserve_ua, buck_reserve_uv, source_to_mv,
			 monitor_capacity, monitor_temp_decic);
		ret = -EOPNOTSUPP;
		goto cancel_dual;
	}
	WRITE_ONCE(battmgr->oneplus_dual_effective_target_ua, target_ua);

	/*
	 * Follow the vendor third-party PPS policy shape with 40-mV increments
	 * against aggregate CP IBUS. The default retains ten acquisition samples,
	 * a 2-A aggregate target and independent 1.45-A normal pump limits.
	 * The explicit experimental profile selects its own bounded step count,
	 * loaded source-request ceiling, derated target and software current limits;
	 * SC8547 still checks the unchanged measured 9.4-V input window.
	 * Select the highest advertised APDO current up to the vendor's 5-A
	 * limit; that contract is only a source ceiling, while the voltage loop
	 * below controls the selected aggregate target and leaves headroom for the
	 * parallel buck path. If both pumps remain balanced and finish narrowly
	 * below the target window, let the slower hold controller complete
	 * acquisition instead of
	 * treating the bounded acquisition limit as an electrical failure.
	 */
	for (i = 0; i < boost_step_limit; i++) {
		if (READ_ONCE(battmgr->oneplus_dual_stop_requested)) {
			ret = -ECANCELED;
			break;
		}
		source_boost_mv = source_to_mv +
			(i + 1) * BATTMGR_ONEPLUS_CP_DUAL_BOOST_STEP_MV;
		mutex_lock(&battmgr->oneplus_lock);
		if (!qcom_battmgr_oneplus_has_pps(
		    battmgr, source_boost_mv,
		    boost_pps_ma))
			source_boost_rc = -EOPNOTSUPP;
		else
			source_boost_rc = qcom_battmgr_oneplus_set_pps_locked(
				battmgr, source_boost_mv,
				boost_pps_ma);
		mutex_unlock(&battmgr->oneplus_lock);
		if (source_boost_rc) {
			ret = source_boost_rc;
			break;
		}

		msleep(BATTMGR_ONEPLUS_CP_DUAL_BOOST_MS);
		primary_boost_post_rc =
			qcom_battmgr_oneplus_require_cp_active_bounded(
				primary_psy, &primary_boost_post_ibus_ua,
				profile.ibus_max_ua,
				&ibus_rechecks, &ibus_recoveries);
		secondary_boost_post_rc =
			qcom_battmgr_oneplus_require_cp_active_bounded(
				secondary_psy, &secondary_boost_post_ibus_ua,
				profile.ibus_max_ua,
				&ibus_rechecks, &ibus_recoveries);

		boost_request_mv[i] = source_boost_mv;
		boost_primary_ibus_ua[i] = primary_boost_post_ibus_ua;
		boost_secondary_ibus_ua[i] = secondary_boost_post_ibus_ua;
		boost_attempts = i + 1;
		if (primary_boost_post_rc || secondary_boost_post_rc) {
			ret = primary_boost_post_rc ? primary_boost_post_rc :
				secondary_boost_post_rc;
			break;
		}

		if (profile.experimental) {
			monitor_rc = qcom_battmgr_oneplus_dual_system_check(battmgr,
				&monitor_usb_online, &monitor_vbat_uv, &monitor_vbat_ocv_uv,
				&monitor_ibat_ua, &monitor_capacity, &monitor_temp_decic);
			if (monitor_rc) {
				ret = monitor_rc;
				break;
			}
			target_ua = qcom_battmgr_oneplus_pps_target(&profile,
				monitor_capacity, monitor_temp_decic,
				boost_pps_ma * 1000, buck_reserve_ua,
				buck_reserve_uv, source_boost_mv,
				&target_ceiling_ua);
			if (target_ua < profile.handoff_min_ua) {
				ret = -EOPNOTSUPP;
				break;
			}
			WRITE_ONCE(battmgr->oneplus_dual_effective_target_ua, target_ua);
		}

		aggregate_boost_ibus_ua = primary_boost_post_ibus_ua +
			secondary_boost_post_ibus_ua;
		if (aggregate_boost_ibus_ua >=
		    target_ua -
		    BATTMGR_ONEPLUS_CP_DUAL_BOOST_DEADBAND_UA)
			break;
	}
	if (!ret && aggregate_boost_ibus_ua <
	    target_ua -
	    BATTMGR_ONEPLUS_CP_DUAL_BOOST_DEADBAND_UA &&
	    (aggregate_boost_ibus_ua <
		profile.handoff_min_ua ||
	     primary_boost_post_ibus_ua <
		BATTMGR_ONEPLUS_CP_DUAL_BOOST_HANDOFF_PUMP_MIN_UA ||
	     secondary_boost_post_ibus_ua <
		BATTMGR_ONEPLUS_CP_DUAL_BOOST_HANDOFF_PUMP_MIN_UA))
		ret = -ERANGE;

	/*
	 * The historical numeric examples below describe the default profile.
	 * The opt-in path uses the selected profile and source-budgeted target;
	 * the same error, voltage/CV, full and cancellation paths remain in charge.
	 * B29 completed 116 hold samples before slow current drift put one pump only
	 * 3.75 mA above the independent 1.2-A stop.  Match both arms of the vendor
	 * third-party current loop, but avoid using its full 40-mV target-voltage
	 * step as an instantaneous low-current correction.  After a sustained low
	 * indication below the low-side hysteresis, raise only 20 mV; lower 40 mV
	 * above the aggregate deadband. The wider low side avoids repeating a
	 * measured 1.9-to-2.3-A discontinuity at this adapter's 9-V operating point.
	 * A 1.35-A per-pump soft edge requests the downward step before either
	 * physical worker reaches its 1.45-A normal stop. If the coordinator
	 * nevertheless confirms 1.45--1.65 A while the pump is
	 * still active, issue the vendor over-current branch's immediate 100-mV
	 * reduction.  Permit at most three consecutive reductions while every
	 * over-current sample remains inside that narrow recovery envelope; this
	 * matches the vendor policy's bounded multi-sample response without
	 * weakening the physical ceiling.  The 1.65-A edge is rounded only to the
	 * next representable 1.875-mA ADC code; that code remains an emergency
	 * reduction, while the following code is immediately fatal.
	 * Vendor-current physical runs use the same quantized terminal comparison
	 * so they do not turn one pump off before this branch can reduce the source;
	 * the coordinator still reacts at 1.2 A, and anything outside the narrow
	 * recovery envelope remains fatal.  The bounded run also checks each pump's
		 * role-correct local output every 500 ms.  Primary VBAT retains the
		 * 4.40/4.45-V cell limits.  Secondary VOUT is upstream of the measured path
	 * drop, so it uses 4.45/4.50-V limits plus an independent 150/200-mV delta
	 * check against primary VBAT.  A soft crossing latches voltage-taper mode,
	 * lowers PPS by 100 mV and no longer permits the normal low-current arm to
	 * raise PPS again. USB presence, vendor gauge VOLTAGE_NOW, battery current,
	 * SOC and temperature are checked every two seconds. OCV is sampled only as
	 * diagnostic telemetry. At 4.30 V, the loaded terminal enters a hysteretic
	 * constant-voltage phase: 40-mV source reductions continue while at or above
	 * that edge, and the normal upward arm remains disabled until terminal
	 * voltage falls to 4.275 V. This regulates rather than declares full. Like
	 * the original low-current-full path, completion requires voltage and low
	 * charging current for consecutive checks; the SOC floor substitutes for the
	 * original stack's final-gear state. Every adjustment must be confirmed by a
	 * later sample; an uncorrectable sample or system guard fails closed.
	 */
	if (!ret) {
		hold_rc = 0;
		hold_active_request_mv = source_boost_mv;
		/*
		 * The vendor third-party loop's independent voltage target uses 40-mV
		 * steps as battery voltage rises, while its low-current branch holds.
		 * Our constrained experiment keeps the validated current target but uses
		 * a finer low-current step. Retain the advertised-APDO check on every
		 * write and the physical 9.4-V cap; the vendor strategy capability remains
		 * 11 V / 5 A and is reported separately.
		 */
		hold_max_request_mv = profile.source_max_mv;
		for (i = 0;
		     continuous || i < BATTMGR_ONEPLUS_CP_DUAL_HOLD_SAMPLES;
		     i++) {
			vnow_cv_reduce_pending = false;
			if (READ_ONCE(battmgr->oneplus_dual_stop_requested)) {
				hold_rc = -ECANCELED;
				ret = hold_rc;
				break;
			}

			hold_sample_request_mv = hold_active_request_mv;
			msleep(BATTMGR_ONEPLUS_CP_DUAL_HOLD_SAMPLE_MS);
			/*
			 * The stop store sets this flag before cancelling both physical
			 * pumps.  Recheck after sleeping so an intentional cancellation
			 * is not observed first as a pump-active -EIO failure.
			 */
			if (READ_ONCE(battmgr->oneplus_dual_stop_requested)) {
				hold_rc = -ECANCELED;
				ret = hold_rc;
				break;
			}
			primary_hold_check_rc =
				qcom_battmgr_oneplus_require_cp_active_bounded(
					primary_psy, &primary_hold_ibus_ua,
					profile.ibus_max_ua,
					&ibus_rechecks, &ibus_recoveries);
			secondary_hold_check_rc =
				qcom_battmgr_oneplus_require_cp_active_bounded(
					secondary_psy, &secondary_hold_ibus_ua,
					profile.ibus_max_ua,
					&ibus_rechecks, &ibus_recoveries);

			hold_samples = i + 1;
			primary_emergency = primary_hold_check_rc == -ERANGE &&
				primary_hold_ibus_ua >
					profile.ibus_max_ua &&
				primary_hold_ibus_ua <=
					profile.emergency_ibus_adc_ua;
			secondary_emergency = secondary_hold_check_rc == -ERANGE &&
				secondary_hold_ibus_ua >
					profile.ibus_max_ua &&
				secondary_hold_ibus_ua <=
					profile.emergency_ibus_adc_ua;
			if (primary_hold_check_rc || secondary_hold_check_rc) {
				/*
				 * Near full, the adapter terminates and removes VBUS;
				 * both pumps then read offline.  That is a normal end of
				 * the fast-charge window, not an electrical fault, so
				 * finish cleanly and let the watcher stay idle until a
				 * real detach.  Mid-charge the same -EIO keeps failing
				 * closed as before.
				 */
				if ((primary_hold_check_rc == -EIO ||
				     secondary_hold_check_rc == -EIO) &&
				    qcom_battmgr_oneplus_dual_auto_pack_satisfied(
					    battmgr)) {
					hold_full_confirmed = true;
					hold_rc = 0;
					ret = 0;
					goto record_hold_sample;
				}
				if (!(primary_emergency || !primary_hold_check_rc) ||
				    !(secondary_emergency || !secondary_hold_check_rc) ||
				    !(primary_emergency || secondary_emergency) ||
				    hold_emergency_steps >=
					BATTMGR_ONEPLUS_CP_DUAL_EMERGENCY_MAX_STEPS) {
					hold_rc = primary_hold_check_rc ?
						primary_hold_check_rc :
						secondary_hold_check_rc;
					ret = hold_rc;
					goto record_hold_sample;
				}
				if ((!continuous &&
				     i + 1 == BATTMGR_ONEPLUS_CP_DUAL_HOLD_SAMPLES) ||
				    hold_active_request_mv < source_to_mv +
					BATTMGR_ONEPLUS_CP_DUAL_EMERGENCY_STEP_MV) {
					hold_rc = -ERANGE;
					ret = hold_rc;
					goto record_hold_sample;
				}

				hold_low_ibus_checks = 0;
				hold_next_request_mv = hold_active_request_mv -
					BATTMGR_ONEPLUS_CP_DUAL_EMERGENCY_STEP_MV;
				mutex_lock(&battmgr->oneplus_lock);
				if (!qcom_battmgr_oneplus_has_pps(
				    battmgr, hold_next_request_mv,
				    boost_pps_ma))
					hold_rc = -EOPNOTSUPP;
				else
					hold_rc =
						qcom_battmgr_oneplus_set_pps_locked(
							battmgr,
							hold_next_request_mv,
							boost_pps_ma);
				mutex_unlock(&battmgr->oneplus_lock);
				if (hold_rc) {
					ret = hold_rc;
					goto record_hold_sample;
				}
				hold_active_request_mv = hold_next_request_mv;
				hold_adjustments++;
				hold_adjustments_down++;
				hold_emergency_adjustments++;
				hold_emergency_steps++;
				hold_emergency_max_steps = max(
					hold_emergency_max_steps,
					hold_emergency_steps);
				if (!(i %
				      BATTMGR_ONEPLUS_CP_DUAL_MONITOR_STRIDE)) {
					monitor_checks++;
					monitor_rc =
						qcom_battmgr_oneplus_dual_system_check(
							battmgr,
							&monitor_usb_online,
							&monitor_vbat_uv,
							&monitor_vbat_ocv_uv,
							&monitor_ibat_ua,
							&monitor_capacity,
							&monitor_temp_decic);
					if (monitor_rc) {
						hold_rc = monitor_rc;
						ret = hold_rc;
					} else {
						/*
						 * The emergency write precedes this gauge sample,
						 * while the local-output values belong to the
						 * previous request.  Do not publish them as one
						 * synchronized voltage snapshot.
						 */
						monitor_source_request_mv = 0;
						monitor_primary_output_uv = 0;
						monitor_secondary_output_uv = 0;
						if (qcom_battmgr_oneplus_dual_full_check(
						    monitor_vbat_uv, monitor_ibat_ua,
						    monitor_capacity,
						    &hold_full_checks))
							hold_full_confirmed = true;
						if (monitor_vbat_uv >=
						    BATTMGR_ONEPLUS_CP_DUAL_VNOW_CV_ENTER_UV)
							hold_vnow_cv_active = true;
						else if (monitor_vbat_uv <=
							 BATTMGR_ONEPLUS_CP_DUAL_VNOW_CV_RELEASE_UV)
							hold_vnow_cv_active = false;
					}
				}
				goto record_hold_sample;
			}
			if (hold_emergency_steps) {
				hold_emergency_recoveries++;
				hold_emergency_steps = 0;
			}

			hold_rc = qcom_battmgr_oneplus_read_cp_output(
				primary_psy, false, &hold_primary_output_uv);
			if (!hold_rc)
				hold_rc = qcom_battmgr_oneplus_read_cp_output(
					secondary_psy, true,
					&hold_secondary_output_uv);
			if (hold_rc) {
				ret = hold_rc;
				goto record_hold_sample;
			}
			hold_primary_output_max_uv = max(hold_primary_output_max_uv,
							 hold_primary_output_uv);
			hold_secondary_output_max_uv = max(
				hold_secondary_output_max_uv,
				hold_secondary_output_uv);
			hold_path_drop_uv = hold_secondary_output_uv >
				hold_primary_output_uv ?
				hold_secondary_output_uv - hold_primary_output_uv : 0;
			hold_path_drop_max_uv = max(hold_path_drop_max_uv,
						 hold_path_drop_uv);
			if (hold_primary_output_uv >
					BATTMGR_ONEPLUS_CP_2TO1_VBAT_MAX_UV ||
			    hold_secondary_output_uv >
					BATTMGR_ONEPLUS_CP_DUAL_SECONDARY_MAX_UV ||
			    hold_path_drop_uv >
					BATTMGR_ONEPLUS_CP_DUAL_PATH_MAX_UV) {
				hold_rc = -ERANGE;
				ret = hold_rc;
				goto record_hold_sample;
			}

			if (!(i % BATTMGR_ONEPLUS_CP_DUAL_MONITOR_STRIDE)) {
				monitor_checks++;
				monitor_rc = qcom_battmgr_oneplus_dual_system_check(
					battmgr, &monitor_usb_online,
					&monitor_vbat_uv, &monitor_vbat_ocv_uv,
					&monitor_ibat_ua, &monitor_capacity,
					&monitor_temp_decic);
				if (monitor_rc) {
					hold_rc = monitor_rc;
					ret = hold_rc;
					goto record_hold_sample;
				}
				/*
				 * These five values belong to the same settled
				 * control iteration.  Preserve their provenance so
				 * loaded gauge voltage is not mistaken for either a
				 * charge-pump ADC or the best-effort OCV estimate.
				 */
				monitor_source_request_mv = hold_sample_request_mv;
				monitor_primary_output_uv = hold_primary_output_uv;
				monitor_secondary_output_uv =
					hold_secondary_output_uv;
				if (qcom_battmgr_oneplus_dual_full_check(
				    monitor_vbat_uv, monitor_ibat_ua,
				    monitor_capacity, &hold_full_checks)) {
					hold_full_confirmed = true;
					goto record_hold_sample;
				}
				if (monitor_vbat_uv >=
				    BATTMGR_ONEPLUS_CP_DUAL_VNOW_CV_ENTER_UV)
					hold_vnow_cv_active = true;
				else if (monitor_vbat_uv <=
					 BATTMGR_ONEPLUS_CP_DUAL_VNOW_CV_RELEASE_UV)
					hold_vnow_cv_active = false;
				vnow_cv_reduce_pending = hold_vnow_cv_active &&
					monitor_vbat_uv >=
					BATTMGR_ONEPLUS_CP_DUAL_VNOW_CV_ENTER_UV &&
					!hold_full_checks;
			}

			target_ua = qcom_battmgr_oneplus_pps_target(&profile,
				monitor_capacity, monitor_temp_decic,
				boost_pps_ma * 1000, buck_reserve_ua,
				buck_reserve_uv, hold_sample_request_mv,
				&target_ceiling_ua);
			if (profile.experimental && target_ua < profile.handoff_min_ua) {
				/*
				 * The budget subtracts the parallel buck current from the
				 * APDO limit.  That sample is taken while the pumps are
				 * already drawing their startup surge, so it reports a
				 * transient several times the steady reserve - measured
				 * 1.8 A at the port while the buck settled at 0.6-1.0 A -
				 * and the recomputed target falls below the hand-off floor
				 * even on a healthy session.  Terminating here turned a
				 * working 3 A fast charge into a three-second session.
				 *
				 * Keep running at the floor instead: the APDO contract still
				 * bounds the source, both pumps enforce their own IBUS stop,
				 * and the VBUS window and four-sample input-loss monitor
				 * remain armed for a genuinely overloaded adapter.
				 */
				dev_info_ratelimited(battmgr->dev,
						     "hold budget below handoff: target=%u uA floor=%u uA pps=%u mA buck=%u uA at %u uV req=%u mV\n",
						     target_ua, profile.handoff_min_ua,
						     boost_pps_ma, buck_reserve_ua,
						     buck_reserve_uv,
						     hold_sample_request_mv);
				target_ua = profile.handoff_min_ua;
			}
			WRITE_ONCE(battmgr->oneplus_dual_effective_target_ua, target_ua);
			aggregate_hold_ibus_ua = primary_hold_ibus_ua +
				secondary_hold_ibus_ua;
			if (hold_primary_output_uv >=
					BATTMGR_ONEPLUS_CP_DUAL_PRIMARY_TAPER_UV ||
			    hold_secondary_output_uv >=
					BATTMGR_ONEPLUS_CP_DUAL_SECONDARY_TAPER_UV ||
			    hold_path_drop_uv >=
					profile.path_soft_uv) {
				hold_output_taper_active = true;
				hold_low_ibus_checks = 0;
				if ((!continuous &&
				     i + 1 == BATTMGR_ONEPLUS_CP_DUAL_HOLD_SAMPLES) ||
				    hold_active_request_mv < source_to_mv +
					BATTMGR_ONEPLUS_CP_DUAL_OUTPUT_TAPER_STEP_MV) {
					hold_output_limited = true;
					goto record_hold_sample;
				}

				hold_next_request_mv = hold_active_request_mv -
					BATTMGR_ONEPLUS_CP_DUAL_OUTPUT_TAPER_STEP_MV;
				mutex_lock(&battmgr->oneplus_lock);
				if (!qcom_battmgr_oneplus_has_pps(
				    battmgr, hold_next_request_mv,
				    boost_pps_ma))
					hold_rc = -EOPNOTSUPP;
				else
					hold_rc =
						qcom_battmgr_oneplus_set_pps_locked(
							battmgr,
							hold_next_request_mv,
							boost_pps_ma);
				mutex_unlock(&battmgr->oneplus_lock);
				if (hold_rc) {
					ret = hold_rc;
					goto record_hold_sample;
				}
				hold_active_request_mv = hold_next_request_mv;
				hold_adjustments++;
				hold_adjustments_down++;
				hold_output_taper_adjustments++;
				goto record_hold_sample;
			}
			if (vnow_cv_reduce_pending) {
				hold_low_ibus_checks = 0;
				if (!continuous &&
				    i + 1 == BATTMGR_ONEPLUS_CP_DUAL_HOLD_SAMPLES)
					goto record_hold_sample;
				if (hold_active_request_mv < source_to_mv +
				    BATTMGR_ONEPLUS_CP_DUAL_VNOW_CV_STEP_MV) {
					hold_output_limited = true;
					goto record_hold_sample;
				}

				hold_next_request_mv = hold_active_request_mv -
					BATTMGR_ONEPLUS_CP_DUAL_VNOW_CV_STEP_MV;
				mutex_lock(&battmgr->oneplus_lock);
				if (!qcom_battmgr_oneplus_has_pps(
				    battmgr, hold_next_request_mv,
				    boost_pps_ma))
					hold_rc = -EOPNOTSUPP;
				else
					hold_rc =
						qcom_battmgr_oneplus_set_pps_locked(
							battmgr,
							hold_next_request_mv,
							boost_pps_ma);
				mutex_unlock(&battmgr->oneplus_lock);
				if (hold_rc) {
					ret = hold_rc;
					goto record_hold_sample;
				}
				hold_active_request_mv = hold_next_request_mv;
				hold_adjustments++;
				hold_adjustments_down++;
				hold_vnow_cv_adjustments++;
				goto record_hold_sample;
			}
			if (primary_hold_ibus_ua >=
				    profile.soft_ibus_ua ||
			    secondary_hold_ibus_ua >=
				    profile.soft_ibus_ua ||
			    aggregate_hold_ibus_ua >
				    target_ua +
				    BATTMGR_ONEPLUS_CP_DUAL_BOOST_DEADBAND_UA) {
				hold_low_ibus_checks = 0;
				if (!continuous &&
				    i + 1 == BATTMGR_ONEPLUS_CP_DUAL_HOLD_SAMPLES)
					goto record_hold_sample;
				if (hold_active_request_mv < source_to_mv +
					BATTMGR_ONEPLUS_CP_DUAL_BOOST_STEP_MV) {
					hold_rc = -ERANGE;
					ret = hold_rc;
					goto record_hold_sample;
				}

				hold_next_request_mv = hold_active_request_mv -
					BATTMGR_ONEPLUS_CP_DUAL_BOOST_STEP_MV;
				mutex_lock(&battmgr->oneplus_lock);
				if (!qcom_battmgr_oneplus_has_pps(
				    battmgr, hold_next_request_mv,
				    boost_pps_ma))
					hold_rc = -EOPNOTSUPP;
				else
					hold_rc =
						qcom_battmgr_oneplus_set_pps_locked(
							battmgr,
							hold_next_request_mv,
							boost_pps_ma);
				mutex_unlock(&battmgr->oneplus_lock);
				if (hold_rc) {
					ret = hold_rc;
					goto record_hold_sample;
				}
				hold_active_request_mv = hold_next_request_mv;
				hold_adjustments++;
				hold_adjustments_down++;
				goto record_hold_sample;
			}
			if (!hold_output_taper_active &&
			    !hold_vnow_cv_active &&
			    aggregate_hold_ibus_ua <
			    (profile.experimental ? target_ua - 200000 :
			     BATTMGR_ONEPLUS_CP_DUAL_LOW_IBUS_UA)) {
				hold_low_ibus_checks++;
				if ((!continuous &&
				     i + 1 == BATTMGR_ONEPLUS_CP_DUAL_HOLD_SAMPLES) ||
				    hold_low_ibus_checks <
				    BATTMGR_ONEPLUS_CP_DUAL_LOW_IBUS_CONFIRM_SAMPLES)
					goto record_hold_sample;
				hold_low_ibus_checks = 0;
				if (hold_active_request_mv >= hold_max_request_mv)
					goto record_hold_sample;

				hold_next_request_mv = min(
					hold_active_request_mv +
						BATTMGR_ONEPLUS_CP_DUAL_LOW_IBUS_STEP_MV,
					hold_max_request_mv);
				mutex_lock(&battmgr->oneplus_lock);
				if (!qcom_battmgr_oneplus_has_pps(
				    battmgr, hold_next_request_mv,
				    boost_pps_ma))
					hold_rc = -EOPNOTSUPP;
				else
					hold_rc =
						qcom_battmgr_oneplus_set_pps_locked(
							battmgr,
							hold_next_request_mv,
							boost_pps_ma);
				mutex_unlock(&battmgr->oneplus_lock);
				if (hold_rc) {
					ret = hold_rc;
					goto record_hold_sample;
				}
				hold_active_request_mv = hold_next_request_mv;
				hold_adjustments++;
				hold_adjustments_up++;
			} else {
				hold_low_ibus_checks = 0;
			}

record_hold_sample:
			if (!i ||
			    (!continuous &&
			     i + 1 == BATTMGR_ONEPLUS_CP_DUAL_HOLD_SAMPLES) ||
			    !((i + 1) %
			      BATTMGR_ONEPLUS_CP_DUAL_HOLD_TRACE_STRIDE) || ret ||
			    hold_output_limited || hold_full_confirmed) {
				if (hold_records ==
				    BATTMGR_ONEPLUS_CP_DUAL_HOLD_RECORDS) {
					memmove(&hold_sample_no[0], &hold_sample_no[1],
						(BATTMGR_ONEPLUS_CP_DUAL_HOLD_RECORDS - 1) *
						sizeof(hold_sample_no[0]));
					memmove(&hold_request_mv[0], &hold_request_mv[1],
						(BATTMGR_ONEPLUS_CP_DUAL_HOLD_RECORDS - 1) *
						sizeof(hold_request_mv[0]));
					memmove(&hold_primary_ibus_ua[0],
						&hold_primary_ibus_ua[1],
						(BATTMGR_ONEPLUS_CP_DUAL_HOLD_RECORDS - 1) *
						sizeof(hold_primary_ibus_ua[0]));
					memmove(&hold_secondary_ibus_ua[0],
						&hold_secondary_ibus_ua[1],
						(BATTMGR_ONEPLUS_CP_DUAL_HOLD_RECORDS - 1) *
						sizeof(hold_secondary_ibus_ua[0]));
					hold_records--;
				}
				hold_sample_no[hold_records] = i + 1;
				hold_request_mv[hold_records] =
					hold_sample_request_mv;
				hold_primary_ibus_ua[hold_records] =
					primary_hold_ibus_ua;
				hold_secondary_ibus_ua[hold_records] =
					secondary_hold_ibus_ua;
				hold_records++;
			}
			if (ret || hold_output_limited || hold_full_confirmed)
				break;
		}
	}

	if (ret)
		goto cancel_dual;
	source_reduce_rc = 0;

	/*
	 * Keep the last stable source request while stopping both pumps.  On normal
	 * duration completion, prove both pumps healthy before arming cancellation.
	 * If local-output taper exhausted the safe source floor, or the gauge NOW /
	 * low-current / SOC confirmation completed, do not spend two more serial ADC
	 * transactions near the voltage boundary: arm both cancellation flags
	 * immediately. Each worker performs its normal fail-closed disable and
	 * profile restore; only after both return may cleanup request fixed 5 V.
	 */
	if (hold_output_limited || hold_full_confirmed) {
		primary_post_rc = 0;
		secondary_post_rc = 0;
	} else {
		primary_post_rc = qcom_battmgr_oneplus_require_cp_active_bounded(
			primary_psy, &primary_post_ibus_ua,
			profile.ibus_max_ua,
			&ibus_rechecks, &ibus_recoveries);
		secondary_post_rc = qcom_battmgr_oneplus_require_cp_active_bounded(
			secondary_psy, &secondary_post_ibus_ua,
			profile.ibus_max_ua,
			&ibus_rechecks, &ibus_recoveries);
		if (primary_post_rc || secondary_post_rc) {
			ret = primary_post_rc ? primary_post_rc : secondary_post_rc;
			goto cancel_dual;
		}
	}

	primary_cancel_rc = qcom_battmgr_oneplus_cancel_cp(primary_psy);
	secondary_cancel_rc = qcom_battmgr_oneplus_cancel_cp(secondary_psy);
	wait_for_completion(&primary_ctx.done);
	wait_for_completion(&secondary_ctx.done);
	primary_started = false;
	secondary_started = false;
	primary_run_rc = primary_ctx.result;
	secondary_run_rc = secondary_ctx.result;
	if (!primary_cancel_rc && primary_run_rc == -ECANCELED)
		primary_run_rc = 0;
	if (!secondary_cancel_rc && secondary_run_rc == -ECANCELED)
		secondary_run_rc = 0;
	if (primary_cancel_rc)
		ret = primary_cancel_rc;
	else if (secondary_cancel_rc)
		ret = secondary_cancel_rc;
	else if (primary_run_rc)
		ret = primary_run_rc;
	else
		ret = secondary_run_rc;
	goto cleanup_cp;

cancel_dual:
cancel_primary:
	/* Preserve the same simultaneous-stop ordering on every failure path. */
	if (primary_started)
		primary_cancel_rc = qcom_battmgr_oneplus_cancel_cp(primary_psy);
	if (secondary_started)
		secondary_cancel_rc = qcom_battmgr_oneplus_cancel_cp(
			secondary_psy);
	if (primary_started) {
		wait_for_completion(&primary_ctx.done);
		primary_started = false;
		primary_run_rc = primary_ctx.result;
		if (!ret && primary_cancel_rc)
			ret = primary_cancel_rc;
	}
	if (secondary_started) {
		wait_for_completion(&secondary_ctx.done);
		secondary_started = false;
		secondary_run_rc = secondary_ctx.result;
		if (!ret && secondary_cancel_rc)
			ret = secondary_cancel_rc;
	}

cleanup_cp:
	/*
	 * A manual stop may race any in-flight pump/status transaction after the
	 * stop store has already cancelled both workers.  Preserve phase-specific
	 * cleanup diagnostics, but attribute the requested interruption itself to
	 * -ECANCELED instead of whichever transaction first observed the teardown.
	 */
	if (READ_ONCE(battmgr->oneplus_dual_stop_requested)) {
		if ((continuous ||
		     hold_samples < BATTMGR_ONEPLUS_CP_DUAL_HOLD_SAMPLES) &&
		    !hold_output_limited && !hold_full_confirmed)
			hold_rc = -ECANCELED;
		ret = -ECANCELED;
	}

	/* A started task owns its power_supply until the callback returns. */
	if (secondary_started) {
		secondary_cancel_rc = qcom_battmgr_oneplus_cancel_cp(
			secondary_psy);
		wait_for_completion(&secondary_ctx.done);
		secondary_run_rc = secondary_ctx.result;
		secondary_started = false;
		if (!ret && secondary_cancel_rc)
			ret = secondary_cancel_rc;
	}
	if (primary_started) {
		primary_cancel_rc = qcom_battmgr_oneplus_cancel_cp(primary_psy);
		wait_for_completion(&primary_ctx.done);
		primary_run_rc = primary_ctx.result;
		primary_started = false;
		if (!ret && primary_cancel_rc)
			ret = primary_cancel_rc;
	}

	if (!secondary_psy)
		secondary_psy = power_supply_get_by_name(
			BATTMGR_ONEPLUS_SECONDARY_CP_NAME);
	if (secondary_psy) {
		secondary_cleanup_rc = qcom_battmgr_oneplus_set_cp_prepared(
			secondary_psy, false);
		cleanup_ret = qcom_battmgr_oneplus_set_cp_start_target(
			secondary_psy, 0);
		if (!secondary_cleanup_rc)
			secondary_cleanup_rc = cleanup_ret;
		if (!ret && secondary_cleanup_rc)
			ret = secondary_cleanup_rc;
	} else {
		secondary_cleanup_rc = -ENODEV;
		if (!ret)
			ret = secondary_cleanup_rc;
	}

	if (!primary_psy)
		primary_psy = power_supply_get_by_name(
			BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	if (primary_psy) {
		primary_cleanup_rc = qcom_battmgr_oneplus_set_cp_prepared(
			primary_psy, false);
		cleanup_ret = qcom_battmgr_oneplus_set_cp_start_target(
			primary_psy, 0);
		if (!primary_cleanup_rc)
			primary_cleanup_rc = cleanup_ret;
		if (!ret && primary_cleanup_rc)
			ret = primary_cleanup_rc;
	} else {
		primary_cleanup_rc = -ENODEV;
		if (!ret)
			ret = primary_cleanup_rc;
	}

	if (secondary_psy)
		power_supply_put(secondary_psy);
	if (primary_psy)
		power_supply_put(primary_psy);

	mutex_lock(&battmgr->oneplus_lock);
	source_restore_rc = qcom_battmgr_oneplus_fixed_5v_locked(battmgr);
	if (!primary_cleanup_rc)
		battmgr->oneplus_pps_cp_prepared = false;
	mutex_unlock(&battmgr->oneplus_lock);
	if (!ret && source_restore_rc)
		ret = source_restore_rc;

	/* Success also requires both physical pumps to be off after fallback. */
	final_primary_off_rc = qcom_battmgr_oneplus_require_cp_off(
		BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	final_secondary_off_rc = qcom_battmgr_oneplus_require_cp_off(
		BATTMGR_ONEPLUS_SECONDARY_CP_NAME);
	if (!ret && final_primary_off_rc)
		ret = final_primary_off_rc;
	if (!ret && final_secondary_off_rc)
		ret = final_secondary_off_rc;

	/*
	 * Capture one non-CP sample after fixed-5-V fallback. This remains
	 * diagnostic and never changes the completed run result. Read the battery
	 * directly because USB may already be offline during fixed-5-V fallback.
	 */
	if (!source_restore_rc && !final_primary_off_rc &&
	    !final_secondary_off_rc) {
		msleep(BATTMGR_ONEPLUS_CP_DUAL_POST_STOP_SETTLE_MS);
		post_stop_rc = qcom_battmgr_oneplus_dual_battery_sample(
			battmgr, &post_stop_vbat_uv, &post_stop_vbat_ocv_uv,
			&post_stop_ibat_ua);
	}

	mutex_lock(&battmgr->oneplus_lock);
	battmgr->oneplus_dual_ramp_rc = ramp_rc;
	battmgr->oneplus_dual_precondition_5v_rc = precondition_5v_rc;
	battmgr->oneplus_dual_entry_derate_rc = entry_derate_rc;
	battmgr->oneplus_dual_primary_entry_rc = primary_entry_rc;
	battmgr->oneplus_dual_primary_pre_rc = primary_pre_rc;
	battmgr->oneplus_dual_primary_post_rc = primary_post_rc;
	battmgr->oneplus_dual_secondary_post_rc = secondary_post_rc;
	battmgr->oneplus_dual_primary_run_rc = primary_run_rc;
	battmgr->oneplus_dual_primary_cancel_rc = primary_cancel_rc;
	battmgr->oneplus_dual_secondary_cancel_rc = secondary_cancel_rc;
	battmgr->oneplus_dual_source_step_rc = source_step_rc;
	battmgr->oneplus_dual_primary_boost_pre_rc = primary_boost_pre_rc;
	battmgr->oneplus_dual_secondary_boost_pre_rc = secondary_boost_pre_rc;
	battmgr->oneplus_dual_source_boost_rc = source_boost_rc;
	battmgr->oneplus_dual_primary_boost_post_rc = primary_boost_post_rc;
	battmgr->oneplus_dual_secondary_boost_post_rc =
		secondary_boost_post_rc;
	battmgr->oneplus_dual_hold_rc = hold_rc;
	battmgr->oneplus_dual_source_reduce_rc = source_reduce_rc;
	battmgr->oneplus_dual_secondary_loaded_check_rc =
		secondary_loaded_check_rc;
	battmgr->oneplus_dual_secondary_target_rc = secondary_target_rc;
	battmgr->oneplus_dual_secondary_run_rc = secondary_run_rc;
	battmgr->oneplus_dual_primary_cleanup_rc = primary_cleanup_rc;
	battmgr->oneplus_dual_secondary_cleanup_rc = secondary_cleanup_rc;
	battmgr->oneplus_dual_source_restore_rc = source_restore_rc;
	battmgr->oneplus_dual_pre_primary_off_rc = pre_primary_off_rc;
	battmgr->oneplus_dual_pre_secondary_off_rc = pre_secondary_off_rc;
	battmgr->oneplus_dual_final_primary_off_rc = final_primary_off_rc;
	battmgr->oneplus_dual_final_secondary_off_rc =
		final_secondary_off_rc;
	battmgr->oneplus_dual_primary_pre_ibus_ua = primary_pre_ibus_ua;
	battmgr->oneplus_dual_primary_post_ibus_ua = primary_post_ibus_ua;
	battmgr->oneplus_dual_secondary_post_ibus_ua =
		secondary_post_ibus_ua;
	battmgr->oneplus_dual_primary_entry_ibus_ua = primary_entry_ibus_ua;
	battmgr->oneplus_dual_primary_boost_pre_ibus_ua =
		primary_boost_pre_ibus_ua;
	battmgr->oneplus_dual_secondary_boost_pre_ibus_ua =
		secondary_boost_pre_ibus_ua;
	battmgr->oneplus_dual_primary_boost_post_ibus_ua =
		primary_boost_post_ibus_ua;
	battmgr->oneplus_dual_secondary_boost_post_ibus_ua =
		secondary_boost_post_ibus_ua;
	battmgr->oneplus_dual_boost_step_limit = boost_step_limit;
	battmgr->oneplus_dual_boost_attempts = boost_attempts;
	memcpy(battmgr->oneplus_dual_boost_request_mv, boost_request_mv,
	       sizeof(boost_request_mv));
	memcpy(battmgr->oneplus_dual_boost_primary_ibus_ua,
	       boost_primary_ibus_ua, sizeof(boost_primary_ibus_ua));
	memcpy(battmgr->oneplus_dual_boost_secondary_ibus_ua,
	       boost_secondary_ibus_ua, sizeof(boost_secondary_ibus_ua));
	battmgr->oneplus_dual_hold_samples = hold_samples;
	battmgr->oneplus_dual_hold_full_confirmed = hold_full_confirmed;
	battmgr->oneplus_dual_hold_full_checks = hold_full_checks;
	battmgr->oneplus_dual_hold_vnow_cv_active = hold_vnow_cv_active;
	battmgr->oneplus_dual_hold_vnow_cv_adjustments =
		hold_vnow_cv_adjustments;
	battmgr->oneplus_dual_hold_adjustments = hold_adjustments;
	battmgr->oneplus_dual_hold_adjustments_up = hold_adjustments_up;
	battmgr->oneplus_dual_hold_adjustments_down = hold_adjustments_down;
	battmgr->oneplus_dual_hold_low_ibus_checks = hold_low_ibus_checks;
	battmgr->oneplus_dual_hold_emergency_adjustments =
		hold_emergency_adjustments;
	battmgr->oneplus_dual_hold_emergency_recoveries =
		hold_emergency_recoveries;
	battmgr->oneplus_dual_hold_emergency_steps = hold_emergency_steps;
	battmgr->oneplus_dual_hold_emergency_max_steps =
		hold_emergency_max_steps;
	battmgr->oneplus_dual_hold_output_limited = hold_output_limited;
	battmgr->oneplus_dual_hold_output_taper_active =
		hold_output_taper_active;
	battmgr->oneplus_dual_hold_output_taper_adjustments =
		hold_output_taper_adjustments;
	battmgr->oneplus_dual_hold_primary_output_uv = hold_primary_output_uv;
	battmgr->oneplus_dual_hold_secondary_output_uv =
		hold_secondary_output_uv;
	battmgr->oneplus_dual_hold_primary_output_max_uv =
		hold_primary_output_max_uv;
	battmgr->oneplus_dual_hold_secondary_output_max_uv =
		hold_secondary_output_max_uv;
	battmgr->oneplus_dual_hold_path_drop_uv = hold_path_drop_uv;
	battmgr->oneplus_dual_hold_path_drop_max_uv = hold_path_drop_max_uv;
	battmgr->oneplus_dual_hold_records = hold_records;
	battmgr->oneplus_dual_monitor_checks = monitor_checks;
	battmgr->oneplus_dual_monitor_vbat_uv = monitor_vbat_uv;
	battmgr->oneplus_dual_monitor_vbat_ocv_uv = monitor_vbat_ocv_uv;
	battmgr->oneplus_dual_monitor_source_request_mv =
		monitor_source_request_mv;
	battmgr->oneplus_dual_monitor_primary_output_uv =
		monitor_primary_output_uv;
	battmgr->oneplus_dual_monitor_secondary_output_uv =
		monitor_secondary_output_uv;
	battmgr->oneplus_dual_monitor_capacity = monitor_capacity;
	battmgr->oneplus_dual_monitor_usb_online = monitor_usb_online;
	battmgr->oneplus_dual_monitor_ibat_ua = monitor_ibat_ua;
	battmgr->oneplus_dual_monitor_temp_decic = monitor_temp_decic;
	battmgr->oneplus_dual_monitor_rc = monitor_rc;
	battmgr->oneplus_dual_post_stop_vbat_uv = post_stop_vbat_uv;
	battmgr->oneplus_dual_post_stop_vbat_ocv_uv = post_stop_vbat_ocv_uv;
	battmgr->oneplus_dual_post_stop_ibat_ua = post_stop_ibat_ua;
	battmgr->oneplus_dual_post_stop_rc = post_stop_rc;
	battmgr->oneplus_dual_ibus_rechecks = ibus_rechecks;
	battmgr->oneplus_dual_ibus_recoveries = ibus_recoveries;
	memcpy(battmgr->oneplus_dual_hold_sample_no, hold_sample_no,
	       sizeof(hold_sample_no));
	memcpy(battmgr->oneplus_dual_hold_request_mv, hold_request_mv,
	       sizeof(hold_request_mv));
	memcpy(battmgr->oneplus_dual_hold_primary_ibus_ua,
	       hold_primary_ibus_ua, sizeof(hold_primary_ibus_ua));
	memcpy(battmgr->oneplus_dual_hold_secondary_ibus_ua,
	       hold_secondary_ibus_ua, sizeof(hold_secondary_ibus_ua));
	battmgr->oneplus_dual_source_from_mv = source_from_mv;
	battmgr->oneplus_dual_source_to_mv = source_to_mv;
	battmgr->oneplus_dual_entry_derate_from_mv = entry_derate_from_mv;
	battmgr->oneplus_dual_entry_derate_to_mv = entry_derate_to_mv;
	battmgr->oneplus_dual_secondary_loaded_vbus_uv =
		secondary_loaded_vbus_uv;
	battmgr->oneplus_dual_secondary_loaded_output_uv =
		secondary_loaded_output_uv;
	battmgr->oneplus_dual_secondary_loaded_target_uv =
		secondary_loaded_target_uv;
	battmgr->oneplus_dual_result = ret;
	dev_info(battmgr->dev,
		 "automatic PPS dual diagnostics: rc=%d ramp=%d entry=%d entry_ibs=%u pre=%d boost=%d post=%d/%d hold=%d source=%d/%d cleanup=%d/%d restore=%d off=%d/%d steps=%u boost_ma=%u pps_ma=%u source_mv=%u/%u req=%u\n",
		 ret, ramp_rc, primary_entry_rc, primary_entry_ibus_ua,
		 primary_pre_rc, source_boost_rc,
		 primary_boost_post_rc, secondary_boost_post_rc, hold_rc,
		 primary_run_rc, secondary_run_rc, primary_cleanup_rc,
		 secondary_cleanup_rc, source_restore_rc,
		 final_primary_off_rc, final_secondary_off_rc,
		 boost_attempts, boost_pps_ma,
		 BATTMGR_ONEPLUS_CP_DUAL_PPS_MA, source_from_mv, source_to_mv,
		 hold_sample_request_mv);
	WRITE_ONCE(caihong_pps_high_current_active, false);
	battmgr->oneplus_dual_running = false;
	battmgr->oneplus_dual_valid = true;
	battmgr->oneplus_dual_stop_requested = false;
	qcom_battmgr_caihong_protocol_release(CAIHONG_CHARGE_PPS,
		protocol_generation, false,
		!primary_cleanup_rc && !secondary_cleanup_rc &&
		!final_primary_off_rc && !final_secondary_off_rc &&
		qcom_battmgr_oneplus_source_cleanup_safe_locked(battmgr, source_restore_rc));
	mutex_unlock(&battmgr->oneplus_lock);

	return ret ? ret : count;
}

static ssize_t oneplus_pps_dual_500ms_store(struct device *dev,
					     struct device_attribute *attr,
					     const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;
	if (!enable) {
		mutex_lock(&battmgr->oneplus_lock);
		if (battmgr->oneplus_dual_auto_run)
			battmgr->oneplus_dual_auto_cancel_requested = true;
		mutex_unlock(&battmgr->oneplus_lock);
		qcom_battmgr_oneplus_dual_request_stop(battmgr);
		return count;
	}

	return qcom_battmgr_oneplus_dual_run(battmgr, count, false);
}
static DEVICE_ATTR_RW(oneplus_pps_dual_500ms);

static const char *qcom_battmgr_oneplus_policy_stage_name(
	enum qcom_battmgr_oneplus_policy_stage stage)
{
	switch (stage) {
	case BATTMGR_ONEPLUS_POLICY_IDLE:
		return "idle";
	case BATTMGR_ONEPLUS_POLICY_RAMP:
		return "ramp";
	case BATTMGR_ONEPLUS_POLICY_START:
		return "start";
	case BATTMGR_ONEPLUS_POLICY_ACTIVE:
		return "active";
	case BATTMGR_ONEPLUS_POLICY_STOPPING:
		return "stopping";
	case BATTMGR_ONEPLUS_POLICY_COMPLETE:
		return "complete";
	case BATTMGR_ONEPLUS_POLICY_FAILED:
		return "failed";
	default:
		return "unknown";
	}
}

static const char *qcom_battmgr_oneplus_policy_reason_name(
	enum qcom_battmgr_oneplus_policy_stop_reason reason)
{
	switch (reason) {
	case BATTMGR_ONEPLUS_POLICY_STOP_NONE:
		return "none";
	case BATTMGR_ONEPLUS_POLICY_STOP_USER:
		return "user";
	case BATTMGR_ONEPLUS_POLICY_STOP_DURATION:
		return "duration";
	case BATTMGR_ONEPLUS_POLICY_STOP_VBAT_HIGH:
		return "vbat-high";
	case BATTMGR_ONEPLUS_POLICY_STOP_TEMP:
		return "temperature";
	case BATTMGR_ONEPLUS_POLICY_STOP_USB_DETACH:
		return "usb-detach";
	case BATTMGR_ONEPLUS_POLICY_STOP_INPUT_LOSS:
		return "input-loss";
	case BATTMGR_ONEPLUS_POLICY_STOP_SERVICE:
		return "service-down";
	case BATTMGR_ONEPLUS_POLICY_STOP_SOURCE_RETARGET:
		return "source-retarget";
	case BATTMGR_ONEPLUS_POLICY_STOP_CP:
		return "charge-pump";
	case BATTMGR_ONEPLUS_POLICY_STOP_STARTUP:
		return "startup";
	case BATTMGR_ONEPLUS_POLICY_STOP_REMOVE:
		return "driver-remove";
	default:
		return "unknown";
	}
}

static int qcom_battmgr_oneplus_policy_cancel_cp(
	struct qcom_battmgr *battmgr)
{
	struct power_supply *cp_psy;
	int ret;

	cp_psy = power_supply_get_by_name(BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	if (!cp_psy) {
		ret = -ENODEV;
	} else {
		ret = qcom_battmgr_oneplus_cancel_cp(cp_psy);
		power_supply_put(cp_psy);
	}

	mutex_lock(&battmgr->oneplus_lock);
	battmgr->oneplus_policy_cp_cancel_rc = ret;
	mutex_unlock(&battmgr->oneplus_lock);

	return ret;
}

static void qcom_battmgr_oneplus_policy_stop_locked(
	struct qcom_battmgr *battmgr,
	enum qcom_battmgr_oneplus_policy_stop_reason reason, int monitor_rc)
{
	if (!battmgr->oneplus_policy_stop_requested) {
		battmgr->oneplus_policy_stop_requested = true;
		battmgr->oneplus_policy_stop_reason = reason;
		battmgr->oneplus_policy_monitor_rc = monitor_rc;
	}
	battmgr->oneplus_policy_stage = BATTMGR_ONEPLUS_POLICY_STOPPING;
}

static int qcom_battmgr_oneplus_policy_start_locked(
	struct qcom_battmgr *battmgr, bool automatic)
{
	bool queued;

	if (battmgr->oneplus_policy_running ||
	    battmgr->oneplus_pps_5m_running ||
	    battmgr->oneplus_secondary_running ||
	    battmgr->oneplus_dual_running)
		return -EBUSY;

	battmgr->oneplus_policy_running = true;
	battmgr->oneplus_policy_valid = false;
	battmgr->oneplus_policy_stop_requested = false;
	battmgr->oneplus_policy_auto_run = automatic;
	if (!automatic)
		battmgr->oneplus_policy_auto_armed = false;
	battmgr->oneplus_policy_stage = BATTMGR_ONEPLUS_POLICY_RAMP;
	battmgr->oneplus_policy_stop_reason =
		BATTMGR_ONEPLUS_POLICY_STOP_NONE;
	battmgr->oneplus_policy_result = -EINPROGRESS;
	battmgr->oneplus_policy_ramp_rc = -EINPROGRESS;
	battmgr->oneplus_policy_cp_run_rc = -EINPROGRESS;
	battmgr->oneplus_policy_cp_cancel_rc = 0;
	battmgr->oneplus_policy_cp_cleanup_rc = -EINPROGRESS;
	battmgr->oneplus_policy_source_restore_rc = -EINPROGRESS;
	battmgr->oneplus_policy_monitor_rc = 0;
	battmgr->oneplus_policy_monitor_checks = 0;
	battmgr->oneplus_policy_elapsed_ms = 0;
	battmgr->oneplus_policy_vbat_uv = 0;
	battmgr->oneplus_policy_ibus_ua = 0;
	battmgr->oneplus_policy_ibus_low_checks = 0;
	battmgr->oneplus_policy_temp_decic = 0;
	battmgr->oneplus_policy_feedback_decisions = 0;
	battmgr->oneplus_policy_feedback_up = 0;
	battmgr->oneplus_policy_feedback_down = 0;
	battmgr->oneplus_policy_feedback_hold = 0;
	battmgr->oneplus_policy_feedback_last_ibus_ua = 0;
	battmgr->oneplus_policy_feedback_last_delta_mv = 0;
	battmgr->oneplus_policy_retarget_attempts = 0;
	battmgr->oneplus_policy_retarget_completed = 0;
	battmgr->oneplus_policy_retarget_first_from_mv = 0;
	battmgr->oneplus_policy_retarget_last_to_mv = 0;
	battmgr->oneplus_policy_retarget_last_pre_vbus_uv = 0;
	battmgr->oneplus_policy_retarget_last_post_vbus_uv = 0;
	battmgr->oneplus_policy_retarget_rc = -EINPROGRESS;
	battmgr->oneplus_policy_started_at = 0;

	queued = queue_work(system_long_wq, &battmgr->oneplus_policy_work);
	if (queued)
		return 0;

	battmgr->oneplus_policy_running = false;
	battmgr->oneplus_policy_valid = true;
	battmgr->oneplus_policy_auto_run = false;
	battmgr->oneplus_policy_stage = BATTMGR_ONEPLUS_POLICY_FAILED;
	battmgr->oneplus_policy_stop_reason =
		BATTMGR_ONEPLUS_POLICY_STOP_STARTUP;
	battmgr->oneplus_policy_result = -EBUSY;
	return -EBUSY;
}

static int qcom_battmgr_oneplus_policy_feedback_locked(
	struct qcom_battmgr *battmgr)
{
	struct power_supply *cp_psy;
	union power_supply_propval val;
	u32 cp_vbat_uv;
	u32 ibus_ua;
	u32 target_mv;
	int delta_mv = 0;
	int ret;

	cp_psy = power_supply_get_by_name(BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	if (!cp_psy)
		return -ENODEV;

	ret = qcom_battmgr_oneplus_read_cp_adc(
		cp_psy, false,
		&battmgr->oneplus_policy_retarget_last_pre_vbus_uv,
		&cp_vbat_uv);
	if (ret)
		goto out_put;
	ret = qcom_battmgr_oneplus_read_cp_ibus(cp_psy, &ibus_ua);
	if (ret)
		goto out_put;

	if (!battmgr->oneplus_policy_feedback_decisions)
		battmgr->oneplus_policy_retarget_first_from_mv =
			battmgr->oneplus_pps_source_request_mv;
	battmgr->oneplus_policy_feedback_decisions++;
	battmgr->oneplus_policy_feedback_last_ibus_ua = ibus_ua;
	if (ibus_ua < BATTMGR_ONEPLUS_POLICY_FEEDBACK_TARGET_IBUS_UA -
			      BATTMGR_ONEPLUS_POLICY_FEEDBACK_DEADBAND_UA) {
		delta_mv = BATTMGR_ONEPLUS_POLICY_FEEDBACK_STEP_MV;
		battmgr->oneplus_policy_feedback_up++;
	} else if (ibus_ua >
		   BATTMGR_ONEPLUS_POLICY_FEEDBACK_TARGET_IBUS_UA +
			   BATTMGR_ONEPLUS_POLICY_FEEDBACK_DEADBAND_UA) {
		delta_mv = -BATTMGR_ONEPLUS_POLICY_FEEDBACK_STEP_MV;
		battmgr->oneplus_policy_feedback_down++;
	} else {
		battmgr->oneplus_policy_feedback_hold++;
	}
	battmgr->oneplus_policy_feedback_last_delta_mv = delta_mv;

	target_mv = battmgr->oneplus_pps_source_request_mv;
	if (delta_mv > 0) {
		if (target_mv > BATTMGR_ONEPLUS_CP_2TO1_SOURCE_MAX_MV -
				BATTMGR_ONEPLUS_POLICY_FEEDBACK_STEP_MV) {
			ret = -ERANGE;
			goto out_put;
		}
		target_mv += BATTMGR_ONEPLUS_POLICY_FEEDBACK_STEP_MV;
	} else if (delta_mv < 0) {
		if (target_mv < BATTMGR_ONEPLUS_TEST_PPS_MV +
				BATTMGR_ONEPLUS_POLICY_FEEDBACK_STEP_MV) {
			ret = -ERANGE;
			goto out_put;
		}
		target_mv -= BATTMGR_ONEPLUS_POLICY_FEEDBACK_STEP_MV;
	}
	battmgr->oneplus_policy_retarget_last_to_mv = target_mv;

	if (delta_mv &&
	    !qcom_battmgr_oneplus_has_pps(battmgr, target_mv,
					 BATTMGR_ONEPLUS_POLICY_PPS_MA)) {
		ret = -ERANGE;
		goto out_put;
	}

	if (!delta_mv) {
		battmgr->oneplus_policy_retarget_last_post_vbus_uv =
			battmgr->oneplus_policy_retarget_last_pre_vbus_uv;
		goto verify_active;
	}

	battmgr->oneplus_policy_retarget_attempts++;

	ret = qcom_battmgr_oneplus_set_pps_locked(
		battmgr, target_mv, BATTMGR_ONEPLUS_POLICY_PPS_MA);
	if (ret)
		goto out_put;
	battmgr->oneplus_pps_source_request_mv = target_mv;

	msleep(BATTMGR_ONEPLUS_POLICY_FEEDBACK_SETTLE_MS);
	ret = qcom_battmgr_oneplus_read_cp_adc(
		cp_psy, false,
		&battmgr->oneplus_policy_retarget_last_post_vbus_uv,
		&cp_vbat_uv);
	if (ret)
		goto out_put;

verify_active:
	ret = power_supply_get_property(cp_psy, POWER_SUPPLY_PROP_ONLINE,
					&val);
	if (ret)
		goto out_put;
	if (!val.intval) {
		ret = -EIO;
		goto out_put;
	}
	ret = power_supply_get_property(cp_psy, POWER_SUPPLY_PROP_STATUS,
					&val);
	if (!ret && val.intval != POWER_SUPPLY_STATUS_CHARGING)
		ret = -EIO;
	if (!ret && delta_mv)
		battmgr->oneplus_policy_retarget_completed++;

out_put:
	power_supply_put(cp_psy);
	return ret;
}

static void qcom_battmgr_oneplus_policy_monitor_worker(
	struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(
		to_delayed_work(work), struct qcom_battmgr,
		oneplus_policy_monitor_work);
	bool cancel_cp = false;
	bool reschedule = false;
	struct power_supply *cp_psy;
	u32 ibus_ua;
	u32 vbat_uv;
	int temp_decic;
	int ret;

	mutex_lock(&battmgr->oneplus_lock);
	if (!battmgr->oneplus_policy_running ||
	    battmgr->oneplus_policy_stage != BATTMGR_ONEPLUS_POLICY_ACTIVE)
		goto out_unlock;

	battmgr->oneplus_policy_elapsed_ms = jiffies_to_msecs(
		jiffies - battmgr->oneplus_policy_started_at);
	battmgr->oneplus_policy_monitor_checks++;
	if (battmgr->oneplus_policy_stop_requested) {
		cancel_cp = true;
		goto out_unlock;
	}

	if (!battmgr->service_up) {
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr, BATTMGR_ONEPLUS_POLICY_STOP_SERVICE,
			-ENOTCONN);
		cancel_cp = true;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_USB_PROPERTY_GET, USB_ONLINE, 0);
	if (ret || !battmgr->usb.online) {
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr,
			ret ? BATTMGR_ONEPLUS_POLICY_STOP_SERVICE :
			      BATTMGR_ONEPLUS_POLICY_STOP_USB_DETACH,
			ret ?: -ENODEV);
		cancel_cp = true;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_VOLT_NOW, 0);
	if (ret) {
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr, BATTMGR_ONEPLUS_POLICY_STOP_SERVICE, ret);
		cancel_cp = true;
		goto out_unlock;
	}
	vbat_uv = battmgr->status.voltage_now;
	if (vbat_uv)
		battmgr->oneplus_policy_vbat_uv = vbat_uv;
	if (vbat_uv > BATTMGR_ONEPLUS_POLICY_VBAT_MAX_UV) {
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr, BATTMGR_ONEPLUS_POLICY_STOP_VBAT_HIGH, 0);
		cancel_cp = true;
		goto out_unlock;
	}

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_TEMP, 0);
	if (ret) {
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr, BATTMGR_ONEPLUS_POLICY_STOP_SERVICE, ret);
		cancel_cp = true;
		goto out_unlock;
	}
	temp_decic = battmgr->status.temperature;
	battmgr->oneplus_policy_temp_decic = temp_decic;
	if (temp_decic < BATTMGR_ONEPLUS_POLICY_TEMP_MIN_DECIC ||
	    temp_decic > BATTMGR_ONEPLUS_POLICY_TEMP_MAX_DECIC) {
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr, BATTMGR_ONEPLUS_POLICY_STOP_TEMP, -ERANGE);
		cancel_cp = true;
		goto out_unlock;
	}

	cp_psy = power_supply_get_by_name(BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	if (!cp_psy) {
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr, BATTMGR_ONEPLUS_POLICY_STOP_CP, -ENODEV);
		cancel_cp = true;
		goto out_unlock;
	}
	ret = qcom_battmgr_oneplus_read_cp_ibus(cp_psy, &ibus_ua);
	power_supply_put(cp_psy);
	if (ret) {
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr, BATTMGR_ONEPLUS_POLICY_STOP_CP, ret);
		cancel_cp = true;
		goto out_unlock;
	}
	battmgr->oneplus_policy_ibus_ua = ibus_ua;
	if (ibus_ua < BATTMGR_ONEPLUS_POLICY_IBUS_MIN_UA) {
		battmgr->oneplus_policy_ibus_low_checks++;
		if (battmgr->oneplus_policy_ibus_low_checks >=
		    BATTMGR_ONEPLUS_POLICY_IBUS_LOW_CHECKS) {
			qcom_battmgr_oneplus_policy_stop_locked(
				battmgr, BATTMGR_ONEPLUS_POLICY_STOP_INPUT_LOSS,
				-ENOLINK);
			cancel_cp = true;
			goto out_unlock;
		}
	} else {
		battmgr->oneplus_policy_ibus_low_checks = 0;
	}

	if (battmgr->oneplus_policy_feedback_decisions <
		    BATTMGR_ONEPLUS_POLICY_FEEDBACK_DECISIONS &&
	    battmgr->oneplus_policy_monitor_checks >=
		    BATTMGR_ONEPLUS_POLICY_FEEDBACK_FIRST_CHECK +
		    battmgr->oneplus_policy_feedback_decisions *
		    BATTMGR_ONEPLUS_POLICY_FEEDBACK_INTERVAL_CHECKS) {
		ret = qcom_battmgr_oneplus_policy_feedback_locked(battmgr);
		battmgr->oneplus_policy_retarget_rc = ret;
		if (ret) {
			qcom_battmgr_oneplus_policy_stop_locked(
				battmgr,
				BATTMGR_ONEPLUS_POLICY_STOP_SOURCE_RETARGET,
				ret);
			cancel_cp = true;
			goto out_unlock;
		}
	}

	battmgr->oneplus_policy_monitor_rc = 0;
	reschedule = true;

out_unlock:
	mutex_unlock(&battmgr->oneplus_lock);

	if (cancel_cp)
		qcom_battmgr_oneplus_policy_cancel_cp(battmgr);
	else if (reschedule)
		queue_delayed_work(system_long_wq,
			&battmgr->oneplus_policy_monitor_work,
			msecs_to_jiffies(BATTMGR_ONEPLUS_POLICY_CHECK_MS));
}

static int qcom_battmgr_oneplus_policy_source_connected_locked(
	struct qcom_battmgr *battmgr, bool *connected)
{
	struct power_supply *cp_psy;
	union power_supply_propval val;
	int ret;

	*connected = false;
	cp_psy = power_supply_get_by_name(BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	if (!cp_psy)
		return -ENODEV;

	ret = power_supply_get_property(cp_psy, POWER_SUPPLY_PROP_PRESENT,
					&val);
	if (ret)
		goto out_put;
	if (!val.intval)
		goto out_ok;

	ret = power_supply_get_property(cp_psy,
					POWER_SUPPLY_PROP_VOLTAGE_NOW, &val);
	if (ret)
		goto out_put;
	if (val.intval < BATTMGR_ONEPLUS_POLICY_AUTO_VBUS_MIN_UV)
		goto out_ok;

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_USB_PROPERTY_GET, USB_ONLINE, 0);
	if (ret)
		goto out_put;
	*connected = battmgr->usb.online;

out_ok:
	ret = 0;
out_put:
	power_supply_put(cp_psy);
	return ret;
}

static void qcom_battmgr_oneplus_policy_auto_worker(
	struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(
		to_delayed_work(work), struct qcom_battmgr,
		oneplus_policy_auto_work);
	bool connected;
	u32 vbat_uv;
	int temp_decic;
	int ret;

	mutex_lock(&battmgr->oneplus_lock);
	if (!battmgr->oneplus_policy_auto_start || battmgr->oneplus_charge_inhibit)
		goto out_unlock;
	if (!battmgr->service_up || battmgr->oneplus_policy_running ||
	    battmgr->oneplus_pps_5m_running ||
	    battmgr->oneplus_secondary_running ||
	    battmgr->oneplus_dual_running)
		goto out_unlock;

	ret = qcom_battmgr_oneplus_policy_source_connected_locked(
		battmgr, &connected);
	battmgr->oneplus_policy_auto_last_rc = ret;
	if (ret)
		goto out_unlock;
	if (!connected) {
		battmgr->oneplus_policy_auto_armed = true;
		battmgr->oneplus_policy_auto_attempts = 0;
		goto out_unlock;
	}
	if (!battmgr->oneplus_policy_auto_armed ||
	    battmgr->oneplus_policy_auto_attempts >=
		BATTMGR_ONEPLUS_POLICY_AUTO_RETRIES)
		goto out_unlock;

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_VOLT_NOW, 0);
	if (ret)
		goto record_error;
	vbat_uv = battmgr->status.voltage_now;
	if (!vbat_uv) {
		ret = -EAGAIN;
		goto record_error;
	}
	if (vbat_uv > BATTMGR_ONEPLUS_POLICY_AUTO_VBAT_MAX_UV) {
		ret = -ERANGE;
		goto record_error;
	}

	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_TEMP, 0);
	if (ret)
		goto record_error;
	temp_decic = battmgr->status.temperature;
	if (temp_decic < BATTMGR_ONEPLUS_POLICY_TEMP_MIN_DECIC ||
	    temp_decic > BATTMGR_ONEPLUS_POLICY_TEMP_MAX_DECIC) {
		ret = -ERANGE;
		goto record_error;
	}

	battmgr->oneplus_policy_auto_attempts++;
	ret = qcom_battmgr_oneplus_policy_start_locked(battmgr, true);
record_error:
	battmgr->oneplus_policy_auto_last_rc = ret;

out_unlock:
	mutex_unlock(&battmgr->oneplus_lock);
	if (READ_ONCE(battmgr->oneplus_policy_auto_start))
		queue_delayed_work(system_long_wq,
			&battmgr->oneplus_policy_auto_work,
			msecs_to_jiffies(
				BATTMGR_ONEPLUS_POLICY_AUTO_CHECK_MS));
}

static int qcom_battmgr_oneplus_dual_auto_connected_locked(
	struct qcom_battmgr *battmgr, bool *connected)
{
	int ret;

	*connected = false;
	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_USB_PROPERTY_GET, BATTMGR_ONEPLUS_USB_IN_STATUS, 0);
	if (ret)
		return ret;
	*connected = !!(battmgr->oneplus_usb_in_status & 0xff);

	return 0;
}

static int qcom_battmgr_oneplus_dual_auto_pps_ready_locked(
	struct qcom_battmgr *battmgr)
{
	u32 limit_ma;
	int ret;

	if (!battmgr->service_up)
		return -EHOSTDOWN;

	ret = qcom_battmgr_oneplus_pps_request(battmgr);
	if (ret)
		return ret;

	limit_ma = qcom_battmgr_oneplus_pps_current_limit(
		battmgr, BATTMGR_ONEPLUS_DUAL_AUTO_PPS_READY_MV,
		BATTMGR_ONEPLUS_CP_DUAL_VENDOR_PPS_MAX_MA);
	return limit_ma >= BATTMGR_ONEPLUS_CP_DUAL_PPS_MA;
}

static int qcom_battmgr_oneplus_dual_auto_wait_pps_ready(
	struct qcom_battmgr *battmgr)
{
	unsigned int check;
	unsigned int stable = 0;
	int ret = -EAGAIN;

	for (check = 0; check < BATTMGR_ONEPLUS_DUAL_AUTO_PPS_READY_CHECKS;
	     check++) {
		mutex_lock(&battmgr->oneplus_lock);
		if (!battmgr->oneplus_dual_auto_enabled ||
		    !battmgr->oneplus_dual_auto_run ||
		    battmgr->oneplus_dual_auto_cancel_requested) {
			mutex_unlock(&battmgr->oneplus_lock);
			return -ECANCELED;
		}
		ret = qcom_battmgr_oneplus_dual_auto_pps_ready_locked(battmgr);
		mutex_unlock(&battmgr->oneplus_lock);
		if (ret > 0) {
			if (++stable >=
			    BATTMGR_ONEPLUS_DUAL_AUTO_PPS_READY_STABLE_CHECKS)
				return 0;
		} else {
			stable = 0;
		}
		msleep(BATTMGR_ONEPLUS_DUAL_AUTO_PPS_READY_MS);
	}

	return ret < 0 ? ret : -EOPNOTSUPP;
}

static int qcom_battmgr_oneplus_dual_auto_wait_connected(
	struct qcom_battmgr *battmgr)
{
	bool connected;
	unsigned int check;
	int ret;

	for (check = 0;
	     check < BATTMGR_ONEPLUS_DUAL_AUTO_OFFLINE_CHECKS;
	     check++) {
		msleep(BATTMGR_ONEPLUS_DUAL_AUTO_CHECK_MS);

		mutex_lock(&battmgr->oneplus_lock);
		if (!battmgr->oneplus_dual_auto_enabled ||
		    !battmgr->oneplus_dual_auto_run ||
		    battmgr->oneplus_dual_auto_cancel_requested ||
		    battmgr->oneplus_charge_inhibit) {
			ret = -ECANCELED;
		} else if (!battmgr->service_up) {
			ret = -EHOSTDOWN;
		} else {
			ret = qcom_battmgr_oneplus_dual_auto_connected_locked(
				battmgr, &connected);
			if (!ret && connected) {
				mutex_unlock(&battmgr->oneplus_lock);
				return 0;
			}
		}
		mutex_unlock(&battmgr->oneplus_lock);
		if (ret)
			return ret;
	}

	return -ENODEV;
}

static void qcom_battmgr_oneplus_dual_auto_run_worker(
	struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(work,
		struct qcom_battmgr, oneplus_dual_auto_run_work);
	bool continuous;
	bool full_confirmed;
	ssize_t ret = -ECANCELED;
	int connected_ret;

	for (;;) {
		mutex_lock(&battmgr->oneplus_lock);
		continuous = battmgr->oneplus_dual_auto_continuous;
		if (!battmgr->oneplus_dual_auto_enabled ||
		    !battmgr->oneplus_dual_auto_run ||
		    battmgr->oneplus_dual_auto_cancel_requested) {
			ret = -ECANCELED;
			mutex_unlock(&battmgr->oneplus_lock);
			break;
		}
		if (!continuous &&
		    battmgr->oneplus_dual_auto_windows_started >=
			BATTMGR_ONEPLUS_DUAL_AUTO_WINDOW_LIMIT) {
			ret = 0;
			mutex_unlock(&battmgr->oneplus_lock);
			break;
		}
		battmgr->oneplus_dual_auto_windows_started++;
		mutex_unlock(&battmgr->oneplus_lock);

		if (continuous && caihong_pps_high_current &&
		    battmgr->oneplus_pps_read_buffer &&
		    of_machine_is_compatible("oneplus,caihong")) {
			ret = qcom_battmgr_oneplus_dual_auto_wait_pps_ready(battmgr);
			if (ret) {
				dev_info(battmgr->dev,
					 "automatic PPS dual skipped: capability rc=%zd\n",
					 ret);
				break;
			}
		}

		/*
		 * The watcher may queue a start before the gauge has answered at
		 * boot, in which case the capacity check there saw nothing and
		 * let a full pack raise PPS to ~9.3 V before the pumps refused
		 * it.  Re-check with live properties immediately before the run.
		 */
		if (qcom_battmgr_oneplus_dual_auto_pack_satisfied(battmgr)) {
			mutex_lock(&battmgr->oneplus_lock);
			battmgr->oneplus_dual_auto_full_stop = true;
			battmgr->oneplus_dual_auto_last_rc = 0;
			mutex_unlock(&battmgr->oneplus_lock);
			ret = 0;
			dev_info(battmgr->dev,
				 "automatic PPS dual skipped: pack at charge end\n");
			break;
		}

		ret = qcom_battmgr_oneplus_dual_run(battmgr, 1, true);
		dev_info(battmgr->dev,
			 "automatic PPS dual session end rc=%zd\n", ret);

		mutex_lock(&battmgr->oneplus_lock);
		if (ret >= 0)
			battmgr->oneplus_dual_auto_windows_completed++;
		if ((ret == -EIO || ret == -ECANCELED) &&
		    battmgr->oneplus_dual_auto_enabled &&
		    !battmgr->oneplus_dual_auto_cancel_requested &&
		    !battmgr->oneplus_charge_inhibit) {
			if (battmgr->oneplus_dual_auto_retries <
			    BATTMGR_ONEPLUS_DUAL_AUTO_RETRY_LIMIT) {
				battmgr->oneplus_dual_auto_retries++;
				mutex_unlock(&battmgr->oneplus_lock);
				dev_info(battmgr->dev,
					 "automatic PPS dual retry %u/%u after rc=%zd\n",
					 battmgr->oneplus_dual_auto_retries,
					 BATTMGR_ONEPLUS_DUAL_AUTO_RETRY_LIMIT,
					 ret);
				msleep(BATTMGR_ONEPLUS_DUAL_AUTO_RETRY_MS);
				continue;
			}
		}
		if (ret >= 0)
			battmgr->oneplus_dual_auto_retries = 0;
		full_confirmed = battmgr->oneplus_dual_hold_full_confirmed;
		if (full_confirmed)
			battmgr->oneplus_dual_auto_full_stop = true;
		/*
		 * A continuous call returns only for a terminal condition; never
		 * translate that return into another pump/PPS startup on the same
		 * physical attachment.  The attach watcher rearms after a real detach.
		 */
		if (continuous || ret < 0 || full_confirmed ||
		    !battmgr->oneplus_dual_auto_enabled ||
		    !battmgr->oneplus_dual_auto_run ||
		    battmgr->oneplus_dual_auto_cancel_requested ||
		    (!continuous &&
		     battmgr->oneplus_dual_auto_windows_completed >=
			BATTMGR_ONEPLUS_DUAL_AUTO_WINDOW_LIMIT)) {
			mutex_unlock(&battmgr->oneplus_lock);
			break;
		}

		mutex_unlock(&battmgr->oneplus_lock);

		connected_ret = qcom_battmgr_oneplus_dual_auto_wait_connected(
			battmgr);
		if (connected_ret) {
			ret = connected_ret;
			mutex_lock(&battmgr->oneplus_lock);
			battmgr->oneplus_dual_auto_cancel_requested = true;
			mutex_unlock(&battmgr->oneplus_lock);
			break;
		}
	}

	mutex_lock(&battmgr->oneplus_lock);
	battmgr->oneplus_dual_auto_last_rc = ret < 0 ? ret : 0;
	battmgr->oneplus_dual_auto_run = false;
	if (ret == -EBUSY || ret == -EAGAIN) {
		battmgr->oneplus_dual_auto_armed = true;
		battmgr->oneplus_dual_auto_connected = false;
	}
	mutex_unlock(&battmgr->oneplus_lock);
}

static void qcom_battmgr_oneplus_dual_auto_watch_worker(
	struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
		struct qcom_battmgr, oneplus_dual_auto_watch_work);
	bool connected;
	bool stop = false;
	bool reschedule = false;
	bool service_recovered = false;
	bool deferred = false;
	bool queued;
	bool source_changed = false;
	u32 generation;
	int ret;

	mutex_lock(&battmgr->oneplus_lock);
	if (!battmgr->oneplus_dual_auto_enabled)
		goto out_unlock;
	reschedule = true;

	if (battmgr->oneplus_charge_inhibit)
		goto out_unlock;

	if (!READ_ONCE(battmgr->service_up)) {
		/*
		 * A missed or late PDR-up notification must not permanently blind
		 * plug detection.  Probe the already serialized PMIC-GLINK path with
		 * a read-only property request.  A real reply proves the endpoint is
		 * usable; a failed request retains the fail-closed service-loss path.
		 */
		ret = qcom_battmgr_oneplus_request_property(battmgr,
			BATTMGR_USB_PROPERTY_GET, USB_ONLINE, 0);
		if (ret) {
			battmgr->oneplus_dual_auto_last_rc = -EHOSTDOWN;
			if (battmgr->oneplus_dual_auto_run)
				battmgr->oneplus_dual_auto_cancel_requested = true;
			if (battmgr->oneplus_dual_auto_run &&
			    battmgr->oneplus_dual_running &&
			    !battmgr->oneplus_dual_stop_requested) {
				battmgr->oneplus_dual_stop_requested = true;
				battmgr->oneplus_dual_auto_stops++;
				stop = true;
			}
			goto out_unlock;
		}

		WRITE_ONCE(battmgr->service_up, true);
		service_recovered = true;
	}

	ret = qcom_battmgr_oneplus_dual_auto_connected_locked(
		battmgr, &connected);
	if (ret) {
		battmgr->oneplus_dual_auto_last_rc = ret;
		goto out_unlock;
	}
	generation = qcom_battmgr_caihong_source_generation();
	if (generation != battmgr->oneplus_dual_auto_source_generation) {
		battmgr->oneplus_dual_auto_source_generation = generation;
		battmgr->oneplus_dual_auto_cap_known = false;
		battmgr->oneplus_dual_auto_pps_available = false;
		battmgr->oneplus_dual_auto_connected = false;
		if (battmgr->oneplus_dual_auto_run) {
			battmgr->oneplus_dual_auto_cancel_requested = true;
			if (battmgr->oneplus_dual_running &&
			    !battmgr->oneplus_dual_stop_requested) {
				battmgr->oneplus_dual_stop_requested = true;
				battmgr->oneplus_dual_auto_stops++;
				stop = true;
			}
		}
		battmgr->oneplus_dual_auto_armed = true;
		source_changed = true;
	}
	if (!battmgr->oneplus_dual_auto_run &&
	    (battmgr->oneplus_dual_auto_last_rc == -EHOSTDOWN ||
	     battmgr->oneplus_dual_auto_last_rc == -EINPROGRESS))
		battmgr->oneplus_dual_auto_last_rc = 0;

	if (!connected) {
		if (battmgr->oneplus_dual_auto_offline_checks <
		    BATTMGR_ONEPLUS_DUAL_AUTO_OFFLINE_CHECKS)
			battmgr->oneplus_dual_auto_offline_checks++;
		if (battmgr->oneplus_dual_auto_offline_checks <
		    BATTMGR_ONEPLUS_DUAL_AUTO_OFFLINE_CHECKS)
			goto out_unlock;

		battmgr->oneplus_dual_auto_connected = false;
		/*
		 * Arm the idle case here.  A running session is armed later by the
		 * attach edge once its teardown has cleared auto_run; arming it
		 * now would make the watcher retry "controller busy" every second
		 * while the old session is still unwinding.
		 */
		if (!battmgr->oneplus_dual_auto_run)
			battmgr->oneplus_dual_auto_armed = true;
		else {
			battmgr->oneplus_dual_auto_cancel_requested = true;
			dev_info(battmgr->dev,
				 "automatic PPS dual run cancelled: input offline\n");
			if (battmgr->oneplus_dual_running &&
			    !battmgr->oneplus_dual_stop_requested) {
				battmgr->oneplus_dual_stop_requested = true;
				battmgr->oneplus_dual_auto_stops++;
				stop = true;
			}
		}
		goto out_unlock;
	}
	battmgr->oneplus_dual_auto_offline_checks = 0;
	if (!battmgr->oneplus_dual_auto_run &&
	    !battmgr->oneplus_dual_running &&
	    !battmgr->oneplus_secondary_running &&
	    !battmgr->oneplus_policy_running &&
	    !battmgr->oneplus_pps_5m_running) {
		ret = qcom_battmgr_oneplus_dual_auto_pps_ready_locked(battmgr);
		if (ret >= 0) {
			if (battmgr->oneplus_dual_auto_cap_known &&
			    battmgr->oneplus_dual_auto_pps_available != !!ret) {
				battmgr->oneplus_dual_auto_connected = false;
				battmgr->oneplus_dual_auto_armed = true;
				source_changed = true;
				dev_info(battmgr->dev,
					 "charger capability changed: PPS %u -> %u; rearming protocol selection\n",
					 battmgr->oneplus_dual_auto_pps_available, !!ret);
			}
			battmgr->oneplus_dual_auto_cap_known = true;
			battmgr->oneplus_dual_auto_pps_available = !!ret;
		}
	}
	if (!battmgr->oneplus_dual_auto_connected &&
	    battmgr->oneplus_dual_auto_armed) {
		battmgr->oneplus_dual_auto_armed = false;
		if (battmgr->oneplus_dual_auto_run ||
		    battmgr->oneplus_dual_running ||
		    battmgr->oneplus_secondary_running ||
		    battmgr->oneplus_policy_running ||
		    battmgr->oneplus_pps_5m_running) {
			/* A VOOC probe or another one-shot policy can own the
			 * controller at plug-in.  Keep the request armed so the
			 * next watcher tick can start PPS once it is free. */
			battmgr->oneplus_dual_auto_armed = true;
			deferred = true;
			if (battmgr->oneplus_dual_auto_last_rc != -EBUSY)
				dev_info(battmgr->dev,
					 "automatic PPS dual start deferred: controller busy\n");
			battmgr->oneplus_dual_auto_last_rc = -EBUSY;
		} else if (!battmgr->oneplus_dual_auto_pps_available ||
			   !qcom_battmgr_caihong_pps_allowed()) {
			battmgr->oneplus_dual_auto_armed = true;
			deferred = true;
		} else if (qcom_battmgr_oneplus_dual_auto_pack_satisfied(battmgr)) {
			/*
			 * At a full or charge-terminated pack the pumps refuse the
			 * start and the watcher used to re-arm every tick, hammering
			 * the controller with rc=-ERANGE sessions.  Stay idle; the
			 * charge-control worker arms a fresh attempt when charging
			 * resumes below the start threshold.
			 */
			battmgr->oneplus_dual_auto_last_rc = 0;
			battmgr->oneplus_dual_auto_armed = false;
			deferred = false;
		} else {
			battmgr->oneplus_dual_auto_attempts++;
			battmgr->oneplus_dual_auto_run = true;
			battmgr->oneplus_dual_auto_cancel_requested = false;
			battmgr->oneplus_dual_auto_windows_started = 0;
			battmgr->oneplus_dual_auto_windows_completed = 0;
			battmgr->oneplus_dual_auto_retries = 0;
			battmgr->oneplus_dual_auto_full_stop = false;
			queued = queue_work(system_long_wq,
				&battmgr->oneplus_dual_auto_run_work);
			if (queued) {
				battmgr->oneplus_dual_auto_starts++;
				battmgr->oneplus_dual_auto_last_rc =
					-EINPROGRESS;
				dev_info(battmgr->dev,
					 "automatic PPS dual start queued\n");
			} else {
				battmgr->oneplus_dual_auto_run = false;
				battmgr->oneplus_dual_auto_last_rc = -EBUSY;
			}
		}
	}
	if (!deferred)
		battmgr->oneplus_dual_auto_connected = true;

out_unlock:
	mutex_unlock(&battmgr->oneplus_lock);
	if (service_recovered)
		schedule_work(&battmgr->enable_work);
	if (source_changed)
		power_supply_changed(battmgr->usb_psy);
	if (stop)
		qcom_battmgr_oneplus_dual_request_stop(battmgr);
	if (reschedule && READ_ONCE(battmgr->oneplus_dual_auto_enabled))
		mod_delayed_work(system_freezable_wq,
			&battmgr->oneplus_dual_auto_watch_work,
			msecs_to_jiffies(BATTMGR_ONEPLUS_DUAL_AUTO_CHECK_MS));
}

static ssize_t oneplus_pps_dual_auto_once_show(struct device *dev,
					       struct device_attribute *attr,
					       char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	bool enabled;
	bool armed;
	bool connected;
	bool auto_run;
	bool cancel_requested;
	bool continuous;
	bool full_stop;
	bool dual_running;
	bool service_up;
	u32 attempts;
	u32 starts;
	u32 stops;
	u32 offline_checks;
	u32 windows_started;
	u32 windows_completed;
	u32 window_limit;
	int last_rc;

	mutex_lock(&battmgr->oneplus_lock);
	enabled = battmgr->oneplus_dual_auto_enabled;
	armed = battmgr->oneplus_dual_auto_armed;
	connected = battmgr->oneplus_dual_auto_connected;
	auto_run = battmgr->oneplus_dual_auto_run;
	cancel_requested = battmgr->oneplus_dual_auto_cancel_requested;
	continuous = battmgr->oneplus_dual_auto_continuous;
	full_stop = battmgr->oneplus_dual_auto_full_stop;
	dual_running = battmgr->oneplus_dual_running;
	service_up = READ_ONCE(battmgr->service_up);
	attempts = battmgr->oneplus_dual_auto_attempts;
	starts = battmgr->oneplus_dual_auto_starts;
	stops = battmgr->oneplus_dual_auto_stops;
	offline_checks = battmgr->oneplus_dual_auto_offline_checks;
	windows_started = battmgr->oneplus_dual_auto_windows_started;
	windows_completed = battmgr->oneplus_dual_auto_windows_completed;
	window_limit = continuous ? 0 :
		BATTMGR_ONEPLUS_DUAL_AUTO_WINDOW_LIMIT;
	last_rc = battmgr->oneplus_dual_auto_last_rc;
	mutex_unlock(&battmgr->oneplus_lock);

	return sysfs_emit(buf,
		"revision=%s mode=%s service_up=%u enabled=%u armed=%u connected=%u auto_run=%u dual_running=%u cancel=%u full_stop=%u attempts=%u starts=%u stops=%u offline=%u/%u window_limit=%u window_starts=%u window_completes=%u last_rc=%d\n",
		BATTMGR_ONEPLUS_POLICY_REVISION,
		continuous ? "continuous" : "bounded",
		service_up, enabled, armed, connected, auto_run, dual_running,
		cancel_requested, full_stop, attempts, starts, stops,
		offline_checks, BATTMGR_ONEPLUS_DUAL_AUTO_OFFLINE_CHECKS,
		window_limit, windows_started, windows_completed, last_rc);
}

static ssize_t qcom_battmgr_oneplus_dual_auto_store(
	struct qcom_battmgr *battmgr, bool enable, bool continuous,
	size_t count)
{
	bool connected = false;
	bool auto_run;
	int ret = 0;

	if (enable) {
		mutex_lock(&battmgr->oneplus_lock);
		if (battmgr->oneplus_dual_auto_enabled &&
		    battmgr->oneplus_dual_auto_continuous != continuous) {
			mutex_unlock(&battmgr->oneplus_lock);
			return -EBUSY;
		}
		if (!battmgr->oneplus_dual_auto_enabled) {
			battmgr->oneplus_dual_auto_enabled = true;
			battmgr->oneplus_dual_auto_continuous = continuous;
			battmgr->oneplus_dual_auto_armed = true;
			battmgr->oneplus_dual_auto_connected = false;
			battmgr->oneplus_dual_auto_cancel_requested = false;
			battmgr->oneplus_dual_auto_full_stop = false;
			battmgr->oneplus_dual_auto_attempts = 0;
			battmgr->oneplus_dual_auto_starts = 0;
			battmgr->oneplus_dual_auto_stops = 0;
			battmgr->oneplus_dual_auto_offline_checks = 0;
			battmgr->oneplus_dual_auto_windows_started = 0;
			battmgr->oneplus_dual_auto_windows_completed = 0;
			battmgr->oneplus_dual_auto_retries = 0;
			if (battmgr->service_up)
				ret = qcom_battmgr_oneplus_dual_auto_connected_locked(
					battmgr, &connected);
			else
				ret = -EHOSTDOWN;
			battmgr->oneplus_dual_auto_last_rc = ret;
		}
		mutex_unlock(&battmgr->oneplus_lock);
		mod_delayed_work(system_freezable_wq,
			&battmgr->oneplus_dual_auto_watch_work, 0);
		return count;
	}

	mutex_lock(&battmgr->oneplus_lock);
	battmgr->oneplus_dual_auto_enabled = false;
	battmgr->oneplus_dual_auto_armed = false;
	battmgr->oneplus_dual_auto_cancel_requested = true;
	battmgr->oneplus_dual_auto_offline_checks = 0;
	auto_run = battmgr->oneplus_dual_auto_run;
	mutex_unlock(&battmgr->oneplus_lock);

	cancel_delayed_work_sync(&battmgr->oneplus_dual_auto_watch_work);
	if (auto_run)
		qcom_battmgr_oneplus_dual_request_stop(battmgr);
	cancel_work_sync(&battmgr->oneplus_dual_auto_run_work);

	mutex_lock(&battmgr->oneplus_lock);
	battmgr->oneplus_dual_auto_run = false;
	mutex_unlock(&battmgr->oneplus_lock);

	return count;
}

static ssize_t oneplus_pps_dual_auto_once_store(struct device *dev,
						struct device_attribute *attr,
						const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	return qcom_battmgr_oneplus_dual_auto_store(
		battmgr, enable, false, count);
}
static DEVICE_ATTR_RW(oneplus_pps_dual_auto_once);

static ssize_t oneplus_pps_dual_auto_continuous_show(
	struct device *dev, struct device_attribute *attr, char *buf)
{
	return oneplus_pps_dual_auto_once_show(dev, attr, buf);
}

static ssize_t oneplus_pps_dual_auto_continuous_store(
	struct device *dev, struct device_attribute *attr,
	const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	return qcom_battmgr_oneplus_dual_auto_store(
		battmgr, enable, true, count);
}
static DEVICE_ATTR_RW(oneplus_pps_dual_auto_continuous);

#include "qcom_battmgr_caihong_pd.inc"

static void qcom_battmgr_oneplus_policy_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(
		work, struct qcom_battmgr, oneplus_policy_work);
	struct power_supply *cp_psy = NULL;
	enum qcom_battmgr_oneplus_policy_stop_reason reason;
	int source_restore_rc;
	int cp_cleanup_rc = -ECANCELED;
	int cp_run_rc = -ECANCELED;
	int ramp_rc;
	int ret = 0;

	/* Stage 6C13 is strictly single-primary; neither pump may pre-exist on. */
	ret = qcom_battmgr_oneplus_require_cp_off(
		BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	if (!ret)
		ret = qcom_battmgr_oneplus_require_cp_off(
			BATTMGR_ONEPLUS_SECONDARY_CP_NAME);
	if (ret) {
		ramp_rc = ret;
		mutex_lock(&battmgr->oneplus_lock);
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr, BATTMGR_ONEPLUS_POLICY_STOP_STARTUP, ret);
		mutex_unlock(&battmgr->oneplus_lock);
		goto restore_source;
	}

	ramp_rc = qcom_battmgr_oneplus_ramp_2to1_run(
		battmgr, BATTMGR_ONEPLUS_PRIMARY_CP_NAME, true, false, false,
		false,
		BATTMGR_ONEPLUS_POLICY_PPS_MA);
	if (ramp_rc) {
		ret = ramp_rc;
		mutex_lock(&battmgr->oneplus_lock);
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr, BATTMGR_ONEPLUS_POLICY_STOP_STARTUP, ramp_rc);
		mutex_unlock(&battmgr->oneplus_lock);
		goto restore_source;
	}

	mutex_lock(&battmgr->oneplus_lock);
	battmgr->oneplus_policy_ramp_rc = ramp_rc;
	battmgr->oneplus_policy_vbat_uv = battmgr->oneplus_pps_vbat_uv;
	if (battmgr->oneplus_policy_stop_requested) {
		ret = -ECANCELED;
		mutex_unlock(&battmgr->oneplus_lock);
		goto cleanup_cp;
	}
	if (battmgr->oneplus_policy_vbat_uv >
	    BATTMGR_ONEPLUS_POLICY_VBAT_MAX_UV) {
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr, BATTMGR_ONEPLUS_POLICY_STOP_VBAT_HIGH, 0);
		mutex_unlock(&battmgr->oneplus_lock);
		goto cleanup_cp;
	}
	ret = qcom_battmgr_oneplus_request_property(battmgr,
		BATTMGR_BAT_PROPERTY_GET, BATT_TEMP, 0);
	if (ret) {
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr, BATTMGR_ONEPLUS_POLICY_STOP_STARTUP, ret);
		mutex_unlock(&battmgr->oneplus_lock);
		goto cleanup_cp;
	}
	battmgr->oneplus_policy_temp_decic = battmgr->status.temperature;
	if (battmgr->oneplus_policy_temp_decic <
			BATTMGR_ONEPLUS_POLICY_TEMP_MIN_DECIC ||
	    battmgr->oneplus_policy_temp_decic >
			BATTMGR_ONEPLUS_POLICY_TEMP_MAX_DECIC) {
		ret = -ERANGE;
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr, BATTMGR_ONEPLUS_POLICY_STOP_TEMP, ret);
		mutex_unlock(&battmgr->oneplus_lock);
		goto cleanup_cp;
	}
	battmgr->oneplus_policy_stage = BATTMGR_ONEPLUS_POLICY_START;
	mutex_unlock(&battmgr->oneplus_lock);

	cp_psy = power_supply_get_by_name(BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	if (!cp_psy) {
		ret = -ENODEV;
		mutex_lock(&battmgr->oneplus_lock);
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr, BATTMGR_ONEPLUS_POLICY_STOP_STARTUP, ret);
		mutex_unlock(&battmgr->oneplus_lock);
		goto restore_source;
	}

	mutex_lock(&battmgr->oneplus_lock);
	if (battmgr->oneplus_policy_stop_requested) {
		ret = -ECANCELED;
		mutex_unlock(&battmgr->oneplus_lock);
		goto cleanup_cp;
	}
	battmgr->oneplus_policy_stage = BATTMGR_ONEPLUS_POLICY_ACTIVE;
	battmgr->oneplus_policy_started_at = jiffies;
	if (battmgr->oneplus_policy_auto_run) {
		battmgr->oneplus_policy_auto_armed = false;
		battmgr->oneplus_policy_auto_starts++;
		battmgr->oneplus_policy_auto_last_rc = 0;
	}
	mutex_unlock(&battmgr->oneplus_lock);
	queue_delayed_work(system_long_wq,
		&battmgr->oneplus_policy_monitor_work,
		msecs_to_jiffies(BATTMGR_ONEPLUS_POLICY_CHECK_MS));

	cp_run_rc = qcom_battmgr_oneplus_run_cp(
		cp_psy, BATTMGR_ONEPLUS_CP_POLICY_RUN_MS);
	ret = cp_run_rc;
	/* Expose the physical return before potentially blocking monitor cleanup. */
	mutex_lock(&battmgr->oneplus_lock);
	battmgr->oneplus_policy_cp_run_rc = cp_run_rc;
	if (battmgr->oneplus_policy_stage == BATTMGR_ONEPLUS_POLICY_ACTIVE)
		battmgr->oneplus_policy_stage = BATTMGR_ONEPLUS_POLICY_STOPPING;
	mutex_unlock(&battmgr->oneplus_lock);
	cancel_delayed_work_sync(&battmgr->oneplus_policy_monitor_work);

cleanup_cp:
	if (!cp_psy)
		cp_psy = power_supply_get_by_name(
			BATTMGR_ONEPLUS_PRIMARY_CP_NAME);
	if (cp_psy) {
		cp_cleanup_rc = qcom_battmgr_oneplus_set_cp_prepared(cp_psy,
			false);
		qcom_battmgr_oneplus_set_cp_start_target(cp_psy, 0);
		power_supply_put(cp_psy);
		cp_psy = NULL;
		if (!ret && cp_cleanup_rc)
			ret = cp_cleanup_rc;
	}

restore_source:
	mutex_lock(&battmgr->oneplus_lock);
	reason = battmgr->oneplus_policy_stop_reason;
	if (!cp_run_rc && reason == BATTMGR_ONEPLUS_POLICY_STOP_NONE) {
		reason = BATTMGR_ONEPLUS_POLICY_STOP_DURATION;
		battmgr->oneplus_policy_stop_reason = reason;
	} else if (cp_run_rc && cp_run_rc != -ECANCELED &&
		   reason == BATTMGR_ONEPLUS_POLICY_STOP_NONE) {
		reason = BATTMGR_ONEPLUS_POLICY_STOP_CP;
		battmgr->oneplus_policy_stop_reason = reason;
	}
	if (cp_run_rc == -ECANCELED &&
	    (reason == BATTMGR_ONEPLUS_POLICY_STOP_USER ||
	     reason == BATTMGR_ONEPLUS_POLICY_STOP_VBAT_HIGH))
		ret = 0;
	else if (cp_run_rc == -ECANCELED &&
		 battmgr->oneplus_policy_monitor_rc)
		ret = battmgr->oneplus_policy_monitor_rc;

	/* Pump cleanup is complete before this source-contract fallback. */
	source_restore_rc = qcom_battmgr_oneplus_fixed_5v_locked(battmgr);
	if (!ret && source_restore_rc)
		ret = source_restore_rc;
	if (battmgr->oneplus_policy_started_at)
		battmgr->oneplus_policy_elapsed_ms = jiffies_to_msecs(
			jiffies - battmgr->oneplus_policy_started_at);
	battmgr->oneplus_policy_ramp_rc = ramp_rc;
	battmgr->oneplus_policy_cp_run_rc = cp_run_rc;
	battmgr->oneplus_policy_cp_cleanup_rc = cp_cleanup_rc;
	battmgr->oneplus_policy_source_restore_rc = source_restore_rc;
	battmgr->oneplus_policy_result = ret;
	battmgr->oneplus_policy_running = false;
	battmgr->oneplus_policy_valid = true;
	battmgr->oneplus_policy_auto_run = false;
	battmgr->oneplus_policy_stage = ret ?
		BATTMGR_ONEPLUS_POLICY_FAILED :
		BATTMGR_ONEPLUS_POLICY_COMPLETE;
	mutex_unlock(&battmgr->oneplus_lock);
}

static ssize_t oneplus_pps_policy_2to1_1a_show(struct device *dev,
					       struct device_attribute *attr,
					       char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	enum qcom_battmgr_oneplus_policy_stop_reason reason;
	enum qcom_battmgr_oneplus_policy_stage stage;
	u32 source_request_mv;
	u32 feedback_decisions;
	u32 feedback_up;
	u32 feedback_down;
	u32 feedback_hold;
	u32 feedback_last_ibus_ua;
	u32 retarget_attempts;
	u32 retarget_completed;
	u32 retarget_first_from_mv;
	u32 retarget_last_to_mv;
	u32 retarget_last_pre_vbus_uv;
	u32 retarget_last_post_vbus_uv;
	u32 monitor_checks;
	u32 elapsed_ms;
	u32 vbat_uv;
	u32 ibus_ua;
	u32 ibus_low_checks;
	u32 auto_attempts;
	u32 auto_starts;
	bool auto_enabled;
	bool auto_armed;
	bool running;
	bool valid;
	int source_restore_rc;
	int cp_cleanup_rc;
	int cp_cancel_rc;
	int cp_run_rc;
	int monitor_rc;
	int temp_decic;
	int feedback_last_delta_mv;
	int retarget_rc;
	int auto_last_rc;
	int ramp_rc;
	int result;
	size_t len = 0;

	mutex_lock(&battmgr->oneplus_lock);
	running = battmgr->oneplus_policy_running;
	valid = battmgr->oneplus_policy_valid;
	stage = battmgr->oneplus_policy_stage;
	reason = battmgr->oneplus_policy_stop_reason;
	result = battmgr->oneplus_policy_result;
	ramp_rc = battmgr->oneplus_policy_ramp_rc;
	cp_run_rc = battmgr->oneplus_policy_cp_run_rc;
	cp_cancel_rc = battmgr->oneplus_policy_cp_cancel_rc;
	cp_cleanup_rc = battmgr->oneplus_policy_cp_cleanup_rc;
	source_restore_rc = battmgr->oneplus_policy_source_restore_rc;
	monitor_rc = battmgr->oneplus_policy_monitor_rc;
	monitor_checks = battmgr->oneplus_policy_monitor_checks;
	elapsed_ms = battmgr->oneplus_policy_elapsed_ms;
	vbat_uv = battmgr->oneplus_policy_vbat_uv;
	ibus_ua = battmgr->oneplus_policy_ibus_ua;
	ibus_low_checks = battmgr->oneplus_policy_ibus_low_checks;
	auto_enabled = battmgr->oneplus_policy_auto_start;
	auto_armed = battmgr->oneplus_policy_auto_armed;
	auto_attempts = battmgr->oneplus_policy_auto_attempts;
	auto_starts = battmgr->oneplus_policy_auto_starts;
	auto_last_rc = battmgr->oneplus_policy_auto_last_rc;
	temp_decic = battmgr->oneplus_policy_temp_decic;
	source_request_mv = battmgr->oneplus_pps_source_request_mv;
	feedback_decisions = battmgr->oneplus_policy_feedback_decisions;
	feedback_up = battmgr->oneplus_policy_feedback_up;
	feedback_down = battmgr->oneplus_policy_feedback_down;
	feedback_hold = battmgr->oneplus_policy_feedback_hold;
	feedback_last_ibus_ua =
		battmgr->oneplus_policy_feedback_last_ibus_ua;
	feedback_last_delta_mv =
		battmgr->oneplus_policy_feedback_last_delta_mv;
	retarget_attempts = battmgr->oneplus_policy_retarget_attempts;
	retarget_completed = battmgr->oneplus_policy_retarget_completed;
	retarget_first_from_mv =
		battmgr->oneplus_policy_retarget_first_from_mv;
	retarget_last_to_mv = battmgr->oneplus_policy_retarget_last_to_mv;
	retarget_last_pre_vbus_uv =
		battmgr->oneplus_policy_retarget_last_pre_vbus_uv;
	retarget_last_post_vbus_uv =
		battmgr->oneplus_policy_retarget_last_post_vbus_uv;
	retarget_rc = battmgr->oneplus_policy_retarget_rc;
	if (running && battmgr->oneplus_policy_started_at)
		elapsed_ms = max_t(u32, elapsed_ms, jiffies_to_msecs(
			jiffies - battmgr->oneplus_policy_started_at));
	mutex_unlock(&battmgr->oneplus_lock);

	if (!running && !valid) {
		if (!auto_enabled)
			return sysfs_emit(buf, "not_run\n");
		return sysfs_emit(buf,
			"revision=%s state=idle running=0 rc=0 reason=none elapsed_ms=0\n"
			"auto=enabled:1/armed:%u/attempts:%u/starts:%u/last_rc:%d\n",
			BATTMGR_ONEPLUS_POLICY_REVISION, auto_armed,
			auto_attempts, auto_starts, auto_last_rc);
	}

	len += sysfs_emit_at(buf, len,
		"revision=%s state=%s running=%u rc=%d reason=%s elapsed_ms=%u\n",
		BATTMGR_ONEPLUS_POLICY_REVISION,
		qcom_battmgr_oneplus_policy_stage_name(stage), running,
		result, qcom_battmgr_oneplus_policy_reason_name(reason),
		elapsed_ms);
	len += sysfs_emit_at(buf, len,
		"auto=enabled:%u/armed:%u/attempts:%u/starts:%u/last_rc:%d\n",
		auto_enabled, auto_armed, auto_attempts, auto_starts,
		auto_last_rc);
	len += sysfs_emit_at(buf, len,
		"limits=2to1/1750mA/900000ms monitor_ms=%u vbat_stop_uv=%u temp_decic=%d..%d secondary=off\n",
		BATTMGR_ONEPLUS_POLICY_CHECK_MS,
		BATTMGR_ONEPLUS_POLICY_VBAT_MAX_UV,
		BATTMGR_ONEPLUS_POLICY_TEMP_MIN_DECIC,
		BATTMGR_ONEPLUS_POLICY_TEMP_MAX_DECIC);
	len += sysfs_emit_at(buf, len,
		"telemetry=checks:%u/vbat_uv:%u/temp_decic:%d/source_mv:%u monitor_rc=%d\n",
		monitor_checks, vbat_uv, temp_decic, source_request_mv,
		monitor_rc);
	len += sysfs_emit_at(buf, len,
		"input_guard=ibus_ua:%u/low_checks:%u/limit:%u/min_ua:%u\n",
		ibus_ua, ibus_low_checks,
		BATTMGR_ONEPLUS_POLICY_IBUS_LOW_CHECKS,
		BATTMGR_ONEPLUS_POLICY_IBUS_MIN_UA);
	len += sysfs_emit_at(buf, len,
		"feedback=decisions:%u/limit:%u/up:%u/down:%u/hold:%u/target_ua:%u/deadband_ua:%u/last_ibus_ua:%u/last_delta_mv:%d\n",
		feedback_decisions, BATTMGR_ONEPLUS_POLICY_FEEDBACK_DECISIONS,
		feedback_up, feedback_down, feedback_hold,
		BATTMGR_ONEPLUS_POLICY_FEEDBACK_TARGET_IBUS_UA,
		BATTMGR_ONEPLUS_POLICY_FEEDBACK_DEADBAND_UA,
		feedback_last_ibus_ua, feedback_last_delta_mv);
	len += sysfs_emit_at(buf, len,
		"requests=attempts:%u/completed:%u/from_mv:%u/to_mv:%u/pre_vbus_uv:%u/post_vbus_uv:%u/rc:%d\n",
		retarget_attempts, retarget_completed,
		retarget_first_from_mv, retarget_last_to_mv,
		retarget_last_pre_vbus_uv, retarget_last_post_vbus_uv,
		retarget_rc);
	len += sysfs_emit_at(buf, len,
		"cleanup=ramp_rc:%d/cp_run_rc:%d/cp_cancel_rc:%d/cp_cleanup_rc:%d/source_5v_rc:%d\n",
		ramp_rc, cp_run_rc, cp_cancel_rc, cp_cleanup_rc,
		source_restore_rc);

	return len;
}

static ssize_t oneplus_pps_policy_2to1_1a_store(struct device *dev,
						struct device_attribute *attr,
						const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	mutex_lock(&battmgr->oneplus_lock);
	if (!enable) {
		/* A user stop suppresses restart until a real detach rearms it. */
		battmgr->oneplus_policy_auto_armed = false;
		if (!battmgr->oneplus_policy_running) {
			mutex_unlock(&battmgr->oneplus_lock);
			return count;
		}
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr, BATTMGR_ONEPLUS_POLICY_STOP_USER, 0);
		mutex_unlock(&battmgr->oneplus_lock);
		qcom_battmgr_oneplus_policy_cancel_cp(battmgr);
		return count;
	}

	ret = qcom_battmgr_oneplus_policy_start_locked(battmgr, false);
	mutex_unlock(&battmgr->oneplus_lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(oneplus_pps_policy_2to1_1a);

static struct attribute *qcom_battmgr_oneplus_attrs[] = {
	&dev_attr_oneplus_pps_capabilities.attr,
	NULL,
};

static const struct attribute_group qcom_battmgr_oneplus_group = {
	.attrs = qcom_battmgr_oneplus_attrs,
};

static struct attribute *qcom_battmgr_oneplus_fixed_5v_attrs[] = {
	&dev_attr_oneplus_fixed_5v.attr,
	NULL,
};

static const struct attribute_group qcom_battmgr_oneplus_fixed_5v_group = {
	.attrs = qcom_battmgr_oneplus_fixed_5v_attrs,
};

static struct attribute *qcom_battmgr_oneplus_pps_test_attrs[] = {
	&dev_attr_oneplus_pps_5v5_1a.attr,
	NULL,
};

static const struct attribute_group qcom_battmgr_oneplus_pps_test_group = {
	.attrs = qcom_battmgr_oneplus_pps_test_attrs,
};

static struct attribute *qcom_battmgr_oneplus_pps_ramp_test_attrs[] = {
	&dev_attr_oneplus_pps_ramp_9v_1a.attr,
	NULL,
};

static const struct attribute_group qcom_battmgr_oneplus_pps_ramp_test_group = {
	.attrs = qcom_battmgr_oneplus_pps_ramp_test_attrs,
};

static struct attribute *qcom_battmgr_oneplus_pps_ramp_9v2_test_attrs[] = {
	&dev_attr_oneplus_pps_ramp_9v2_1a.attr,
	NULL,
};

static const struct attribute_group qcom_battmgr_oneplus_pps_ramp_9v2_test_group = {
	.attrs = qcom_battmgr_oneplus_pps_ramp_9v2_test_attrs,
};

static struct attribute *qcom_battmgr_oneplus_pps_ramp_2to1_test_attrs[] = {
	&dev_attr_oneplus_pps_ramp_2to1_1a.attr,
	NULL,
};

static const struct attribute_group qcom_battmgr_oneplus_pps_ramp_2to1_test_group = {
	.attrs = qcom_battmgr_oneplus_pps_ramp_2to1_test_attrs,
};

static struct attribute *qcom_battmgr_oneplus_pps_run_2to1_test_attrs[] = {
	&dev_attr_oneplus_pps_run_2to1_5m.attr,
	NULL,
};

static const struct attribute_group qcom_battmgr_oneplus_pps_run_2to1_test_group = {
	.attrs = qcom_battmgr_oneplus_pps_run_2to1_test_attrs,
};

static struct attribute *qcom_battmgr_oneplus_pps_secondary_test_attrs[] = {
	&dev_attr_oneplus_pps_secondary_500ms.attr,
	NULL,
};

static const struct attribute_group qcom_battmgr_oneplus_pps_secondary_test_group = {
	.attrs = qcom_battmgr_oneplus_pps_secondary_test_attrs,
};

static struct attribute *qcom_battmgr_oneplus_pps_dual_test_attrs[] = {
	&dev_attr_oneplus_pps_dual_500ms.attr,
	&dev_attr_oneplus_pps_dual_auto_once.attr,
	&dev_attr_oneplus_pps_dual_auto_continuous.attr,
	NULL,
};

static const struct attribute_group qcom_battmgr_oneplus_pps_dual_test_group = {
	.attrs = qcom_battmgr_oneplus_pps_dual_test_attrs,
};

static struct attribute *qcom_battmgr_oneplus_pps_policy_attrs[] = {
	&dev_attr_oneplus_pps_policy_2to1_1a.attr,
	NULL,
};

static const struct attribute_group qcom_battmgr_oneplus_pps_policy_group = {
	.attrs = qcom_battmgr_oneplus_pps_policy_attrs,
};

static void qcom_battmgr_caihong_cache_vbat(struct qcom_battmgr *battmgr,
					     u32 vbat_uv)
{
	if (!vbat_uv)
		return;

	WRITE_ONCE(battmgr->oneplus_pps_vbat_cache_uv, vbat_uv);
	WRITE_ONCE(battmgr->oneplus_pps_vbat_cache_at, jiffies);
}

static bool qcom_battmgr_caihong_battery_property_received(
	struct qcom_battmgr *battmgr, u32 property, u32 value)
{
	switch (property) {
	case BATT_CHG_CTRL_EN:
		battmgr->oneplus_ffc_charge_enabled = value;
		battmgr->oneplus_ffc_charge_enabled_valid = true;
		return true;
	case BATTMGR_ONEPLUS_BATT_SET_FULL:
		battmgr->oneplus_ffc_firmware_full = value;
		battmgr->oneplus_ffc_firmware_full_valid = true;
		return true;
	case BATT_CHG_CTRL_LIM:
		battmgr->oneplus_ffc_property_value = value;
		return true;
	case BATTMGR_ONEPLUS_BATT_RTC_SOC:
		battmgr->oneplus_ui_soc_rtc = value;
		return true;
	default:
		return false;
	}
}

static void qcom_battmgr_caihong_pps_callback(struct qcom_battmgr *battmgr,
					       const void *data, size_t len)
{
	const struct qcom_battmgr_oneplus_pps_response *resp = data;
	u32 data_size;

	if (len != sizeof(*resp)) {
		dev_warn(battmgr->dev,
			 "invalid OnePlus PPS response length: %zu (expected %zu)\n",
			 len, sizeof(*resp));
		battmgr->oneplus_pps_error = -EMSGSIZE;
		goto out_complete;
	}

	data_size = le32_to_cpu(resp->data_size);
	if (data_size < 2 * sizeof(__le32) ||
	    data_size > sizeof(resp->data) ||
	    data_size % sizeof(__le32)) {
		dev_warn(battmgr->dev,
			 "invalid OnePlus PPS data length: %u\n", data_size);
		battmgr->oneplus_pps_error = -ENODATA;
		goto out_complete;
	}

	memcpy(&battmgr->oneplus_pps, resp, sizeof(*resp));
	battmgr->oneplus_pps_error = 0;

out_complete:
	complete(&battmgr->oneplus_pps_ack);
}

static bool qcom_battmgr_caihong_handle_response(struct qcom_battmgr *battmgr,
						  const void *data, size_t len)
{
	const struct qcom_battmgr_message *resp = data;
	u32 opcode;
	u32 notification;
	u32 property;
	u32 result;
	size_t payload_len;

	if (len < sizeof(resp->hdr))
		return false;
	opcode = le32_to_cpu(resp->hdr.opcode);

	if (opcode == BATTMGR_USB_PROPERTY_GET &&
	    battmgr->oneplus_charge_control &&
	    len >= sizeof(resp->hdr) + sizeof(resp->intval.property) &&
	    (le32_to_cpu(resp->intval.property) == USB_ADAP_TYPE ||
	     le32_to_cpu(resp->intval.property) == BATTMGR_ONEPLUS_USB_IN_STATUS)) {
		payload_len = len - sizeof(resp->hdr);
		if (payload_len != sizeof(resp->intval)) {
			battmgr->error = -EMSGSIZE;
		} else if (le32_to_cpu(resp->intval.result)) {
			battmgr->error = -EREMOTEIO;
		} else {
			if (le32_to_cpu(resp->intval.property) == USB_ADAP_TYPE) {
				battmgr->usb.usb_type = qcom_battmgr_map_usb_type(
					le32_to_cpu(resp->intval.value));
			} else {
				battmgr->oneplus_usb_in_status = le32_to_cpu(resp->intval.value);
				caihong_protocol_input(!!(battmgr->oneplus_usb_in_status & 0xff));
			}
			battmgr->error = 0;
		}
		goto out_complete;
	}

	if (opcode == BATTMGR_ONEPLUS_PPS_READ_BUFFER &&
	    battmgr->oneplus_pps_read_buffer) {
		qcom_battmgr_caihong_pps_callback(battmgr, data, len);
		return true;
	}

	if (opcode == BATTMGR_NOTIFICATION && battmgr->oneplus_charge_control &&
	    len == sizeof(resp->hdr) + sizeof(resp->notification) &&
	    le32_to_cpu(resp->notification) == BATTMGR_ONEPLUS_NOTIFY_PD_SVOOC) {
		caihong_protocol_pd_svooc();
		dev_info(battmgr->dev, "PD-SVOOC adapter identified by firmware\n");
		power_supply_changed(battmgr->usb_psy);
		return true;
	}

	if (opcode == BATTMGR_NOTIFICATION && battmgr->oneplus_otg_control) {
		payload_len = len - sizeof(struct pmic_glink_hdr);
		if (payload_len != sizeof(resp->notification))
			return false;

		notification = le32_to_cpu(resp->notification) & 0xff;
		switch (notification) {
		case BATTMGR_ONEPLUS_NOTIFY_OTG_ENABLE:
			caihong_protocol_reset(true);
			battmgr->oneplus_otg_enable_events++;
			WRITE_ONCE(battmgr->oneplus_otg_vbus_requested, true);
			mod_delayed_work(system_wq,
					 &battmgr->oneplus_otg_event_work, 0);
			break;
		case BATTMGR_ONEPLUS_NOTIFY_OTG_DISABLE:
			caihong_protocol_reset(false);
			battmgr->oneplus_otg_disable_events++;
			WRITE_ONCE(battmgr->oneplus_otg_vbus_requested, false);
			mod_delayed_work(system_wq,
					 &battmgr->oneplus_otg_event_work, 0);
			break;
		case BATTMGR_ONEPLUS_NOTIFY_TYPEC_STATE:
			battmgr->oneplus_otg_typec_events++;
			break;
		case BATTMGR_ONEPLUS_NOTIFY_CID_DETECT:
			battmgr->oneplus_otg_cid_events++;
			break;
		default:
			return false;
		}

		battmgr->oneplus_otg_last_notification = notification;
		dev_info(battmgr->dev,
			 "Caihong charger firmware notification: %#x\n",
			 notification);
		power_supply_changed(battmgr->usb_psy);
		return true;
	}

	if (opcode != BATTMGR_BAT_PROPERTY_SET &&
	    opcode != BATTMGR_USB_PROPERTY_SET)
		return false;

	payload_len = len - sizeof(struct pmic_glink_hdr);
	if (payload_len != sizeof(resp->intval)) {
		dev_warn(battmgr->dev,
			 "invalid OnePlus SET response length for %#x: %zd\n",
			 opcode, payload_len);
		battmgr->error = -EMSGSIZE;
		goto out_complete;
	}
	property = le32_to_cpu(resp->intval.property);

	if (!battmgr->oneplus_ext_pending ||
	    opcode != battmgr->oneplus_ext_opcode ||
	    property != battmgr->oneplus_ext_property) {
		dev_warn(battmgr->dev,
			 "unexpected OnePlus SET response %#x property %#x\n",
			 opcode, property);
		battmgr->error = -EPROTO;
		goto out_complete;
	}

	result = le32_to_cpu(resp->intval.result);
	if (result) {
		dev_warn(battmgr->dev,
			 "OnePlus SET %#x property %#x failed: %#x\n",
			 opcode, battmgr->oneplus_ext_property, result);
		battmgr->error = -EREMOTEIO;
	} else {
		battmgr->error = 0;
	}

out_complete:
	complete(&battmgr->ack);
	return true;
}

static void qcom_battmgr_caihong_notifications_ready(
	struct qcom_battmgr *battmgr)
{
	if (battmgr->oneplus_otg_control)
		schedule_work(&battmgr->oneplus_otg_init_work);
}

static void qcom_battmgr_caihong_service_event(struct qcom_battmgr *battmgr,
						bool service_up)
{
	if (!service_up && READ_ONCE(battmgr->oneplus_charge_control))
		caihong_protocol_reset(false);
	if (READ_ONCE(battmgr->oneplus_charge_control)) {
		WRITE_ONCE(battmgr->oneplus_charge_dirty, true);
		mod_delayed_work(system_freezable_wq, &battmgr->oneplus_charge_work, 0);
	}

	if (service_up && READ_ONCE(battmgr->oneplus_ffc_policy) &&
	    (READ_ONCE(battmgr->oneplus_ffc_boot_reconcile) ||
	     READ_ONCE(battmgr->oneplus_ffc_requested) ||
	     READ_ONCE(battmgr->oneplus_ffc_full)))
		mod_delayed_work(system_long_wq, &battmgr->oneplus_ffc_work, 0);

	if (READ_ONCE(battmgr->oneplus_dual_auto_enabled))
		mod_delayed_work(system_freezable_wq,
				 &battmgr->oneplus_dual_auto_watch_work, 0);

	if (service_up && READ_ONCE(battmgr->oneplus_policy_auto_start))
		mod_delayed_work(system_long_wq,
				 &battmgr->oneplus_policy_auto_work,
				 msecs_to_jiffies(
					 BATTMGR_ONEPLUS_POLICY_AUTO_CHECK_MS));
	else if (!service_up && READ_ONCE(battmgr->oneplus_policy_running))
		mod_delayed_work(system_long_wq,
				 &battmgr->oneplus_policy_monitor_work, 0);
}

#include "qcom_battmgr_caihong_control.inc"

static int qcom_battmgr_caihong_init(struct qcom_battmgr *battmgr)
{
	struct device *dev = battmgr->dev;

	mutex_init(&battmgr->oneplus_lock);
	mutex_init(&battmgr->oneplus_charge_lock);
	INIT_DELAYED_WORK(&battmgr->oneplus_charge_work, qcom_battmgr_caihong_charge_worker);
	battmgr->oneplus_charge_control = of_machine_is_compatible("oneplus,caihong");
	if (battmgr->oneplus_charge_control) {
		battmgr->info.charge_ctrl_start = 95;
		battmgr->info.charge_ctrl_end = 100;
		battmgr->unit = QCOM_BATTMGR_UNIT_mAh;
	}
	dev_set_drvdata(dev, battmgr);
	INIT_WORK(&battmgr->oneplus_dual_auto_run_work,
		  qcom_battmgr_oneplus_dual_auto_run_worker);
	INIT_DELAYED_WORK(&battmgr->oneplus_dual_auto_watch_work,
			  qcom_battmgr_oneplus_dual_auto_watch_worker);
	INIT_WORK(&battmgr->oneplus_policy_work,
		  qcom_battmgr_oneplus_policy_worker);
	INIT_DELAYED_WORK(&battmgr->oneplus_policy_monitor_work,
			  qcom_battmgr_oneplus_policy_monitor_worker);
	INIT_DELAYED_WORK(&battmgr->oneplus_policy_auto_work,
			  qcom_battmgr_oneplus_policy_auto_worker);
	INIT_WORK(&battmgr->oneplus_otg_init_work,
		  qcom_battmgr_oneplus_otg_init_worker);
	INIT_DELAYED_WORK(&battmgr->oneplus_otg_event_work,
			  qcom_battmgr_oneplus_otg_event_worker);
	INIT_DELAYED_WORK(&battmgr->oneplus_ui_soc_backup_work,
			  qcom_battmgr_oneplus_ui_soc_backup_worker);
	INIT_DELAYED_WORK(&battmgr->oneplus_ffc_work,
			  qcom_battmgr_oneplus_ffc_worker);
	init_completion(&battmgr->oneplus_pps_ack);
	battmgr->oneplus_otg_typec_mode_rc = -EINPROGRESS;
	battmgr->oneplus_otg_ap_enable_rc = -EINPROGRESS;
	battmgr->oneplus_otg_vbus_rc = -EINPROGRESS;
	battmgr->oneplus_power_last_rc = -EINPROGRESS;

	battmgr->oneplus_pps_read_buffer =
		device_property_read_bool(dev->parent, "oneplus,pps-read-buffer");
	battmgr->oneplus_pps_fixed_5v =
		device_property_read_bool(dev->parent, "oneplus,pps-fixed-5v");
	battmgr->oneplus_pps_5v5_1a =
		device_property_read_bool(dev->parent, "oneplus,pps-5v5-1a");
	battmgr->oneplus_pps_ramp_9v_1a =
		device_property_read_bool(dev->parent, "oneplus,pps-ramp-9v-1a");
	battmgr->oneplus_pps_ramp_9v2_1a =
		device_property_read_bool(dev->parent, "oneplus,pps-ramp-9v2-1a");
	battmgr->oneplus_pps_ramp_2to1_1a =
		device_property_read_bool(dev->parent, "oneplus,pps-ramp-2to1-1a");
	battmgr->oneplus_pps_run_2to1_5m =
		device_property_read_bool(dev->parent, "oneplus,pps-run-2to1-5m");
	battmgr->oneplus_pps_policy_2to1_1a =
		device_property_read_bool(dev->parent, "oneplus,pps-policy-2to1-1a");
	battmgr->oneplus_pps_secondary_500ms =
		device_property_read_bool(dev->parent, "oneplus,pps-secondary-500ms");
	battmgr->oneplus_pps_dual_500ms =
		device_property_read_bool(dev->parent, "oneplus,pps-dual-500ms");
	battmgr->oneplus_policy_auto_start =
		device_property_read_bool(dev->parent, "oneplus,pps-policy-auto-start");
	battmgr->oneplus_policy_auto_armed = battmgr->oneplus_policy_auto_start;
	battmgr->oneplus_otg_control =
		device_property_read_bool(dev->parent,
					  "oneplus,otg-ap-control");
	battmgr->oneplus_battery_current_inverted =
		device_property_read_bool(dev->parent,
					  "oneplus,battery-current-inverted");
	battmgr->oneplus_report_full_at_100 =
		device_property_read_bool(dev->parent,
					  "oneplus,report-full-at-100");
	battmgr->oneplus_power_now_from_vi =
		device_property_read_bool(dev->parent,
					  "oneplus,power-now-from-vi");
	battmgr->oneplus_ui_soc_smoothing =
		device_property_read_bool(dev->parent,
					  "oneplus,ui-soc-smoothing");
	battmgr->oneplus_ffc_policy =
		device_property_read_bool(dev->parent, "oneplus,ffc-policy");
	battmgr->oneplus_ffc_boot_reconcile = battmgr->oneplus_ffc_policy;
	battmgr->oneplus_ffc_state = BATTMGR_ONEPLUS_FFC_IDLE;
	battmgr->oneplus_ffc_last_rc = -EINPROGRESS;
	battmgr->oneplus_ui_soc_rtc = U32_MAX;
	battmgr->oneplus_ui_soc_rtc_rc = -EINPROGRESS;

	battmgr->oneplus_dual_auto_enabled =
		device_property_read_bool(dev->parent,
					  "oneplus,pps-auto-start");
	battmgr->oneplus_dual_auto_continuous =
		battmgr->oneplus_dual_auto_enabled;
	battmgr->oneplus_dual_auto_armed = battmgr->oneplus_dual_auto_enabled;
	battmgr->oneplus_dual_auto_connected = false;
	battmgr->oneplus_dual_auto_last_rc = -EINPROGRESS;

	if (battmgr->oneplus_pps_fixed_5v && !battmgr->oneplus_pps_read_buffer)
		return dev_err_probe(dev, -EINVAL,
				     "fixed-5V support requires PPS capability reads\n");
	if (battmgr->oneplus_pps_5v5_1a && !battmgr->oneplus_pps_fixed_5v)
		return dev_err_probe(dev, -EINVAL,
				     "PPS test support requires fixed-5V fallback\n");
	if (battmgr->oneplus_pps_ramp_9v_1a && !battmgr->oneplus_pps_5v5_1a)
		return dev_err_probe(dev, -EINVAL,
				     "PPS ramp test requires the 5.5-V test gate\n");
	if (battmgr->oneplus_pps_ramp_9v2_1a &&
	    !battmgr->oneplus_pps_ramp_9v_1a)
		return dev_err_probe(dev, -EINVAL,
				     "9.2-V PPS test requires the 9-V ramp gate\n");
	if (battmgr->oneplus_pps_ramp_2to1_1a &&
	    !battmgr->oneplus_pps_ramp_9v_1a)
		return dev_err_probe(dev, -EINVAL,
				     "2:1 PPS test requires the 9-V ramp gate\n");
	if (battmgr->oneplus_pps_run_2to1_5m &&
	    !battmgr->oneplus_pps_ramp_2to1_1a)
		return dev_err_probe(dev, -EINVAL,
				     "2:1 five-minute run requires the 2:1 PPS ramp gate\n");
	if (battmgr->oneplus_pps_policy_2to1_1a &&
	    !battmgr->oneplus_pps_run_2to1_5m)
		return dev_err_probe(dev, -EINVAL,
				     "2:1 policy requires the five-minute run gate\n");
	if (battmgr->oneplus_pps_secondary_500ms &&
	    !battmgr->oneplus_pps_ramp_2to1_1a)
		return dev_err_probe(dev, -EINVAL,
				     "secondary pulse requires the 2:1 PPS ramp gate\n");
	if (battmgr->oneplus_pps_dual_500ms &&
	    !battmgr->oneplus_pps_secondary_500ms)
		return dev_err_probe(dev, -EINVAL,
				     "dual pulse requires the secondary pulse gate\n");
	if (battmgr->oneplus_policy_auto_start &&
	    !battmgr->oneplus_pps_policy_2to1_1a)
		return dev_err_probe(dev, -EINVAL,
				     "policy auto-start requires the 2:1 policy gate\n");

	return 0;
}

static int qcom_battmgr_caihong_register(struct qcom_battmgr *battmgr)
{
	struct device *dev = battmgr->dev;
	int ret;

	if (battmgr->oneplus_charge_control) {
		ret = devm_add_action_or_reset(dev, qcom_battmgr_caihong_charge_unregister,
					       battmgr);
		if (ret)
			return ret;
	}

#define CAIHONG_ADD_GROUP(_enabled, _group, _description) do { \
	if (_enabled) { \
		ret = devm_device_add_group(dev, _group); \
		if (ret) \
			return dev_err_probe(dev, ret, \
				"failed to add " _description " attribute group\n"); \
	} \
} while (0)

	CAIHONG_ADD_GROUP(battmgr->oneplus_pps_read_buffer,
			  &qcom_battmgr_oneplus_group, "OnePlus PPS");
	CAIHONG_ADD_GROUP(battmgr->oneplus_pps_fixed_5v,
			  &qcom_battmgr_oneplus_fixed_5v_group,
			  "OnePlus fixed-5V");
	CAIHONG_ADD_GROUP(battmgr->oneplus_pps_5v5_1a,
			  &qcom_battmgr_oneplus_pps_test_group,
			  "OnePlus PPS test");
	CAIHONG_ADD_GROUP(battmgr->oneplus_pps_ramp_9v_1a,
			  &qcom_battmgr_oneplus_pps_ramp_test_group,
			  "OnePlus PPS ramp test");
	CAIHONG_ADD_GROUP(battmgr->oneplus_pps_ramp_9v2_1a,
			  &qcom_battmgr_oneplus_pps_ramp_9v2_test_group,
			  "OnePlus 9.2-V PPS test");
	CAIHONG_ADD_GROUP(battmgr->oneplus_pps_ramp_2to1_1a,
			  &qcom_battmgr_oneplus_pps_ramp_2to1_test_group,
			  "OnePlus 2:1 PPS test");
	CAIHONG_ADD_GROUP(battmgr->oneplus_pps_run_2to1_5m,
			  &qcom_battmgr_oneplus_pps_run_2to1_test_group,
			  "OnePlus 2:1 five-minute run");
	CAIHONG_ADD_GROUP(battmgr->oneplus_pps_secondary_500ms,
			  &qcom_battmgr_oneplus_pps_secondary_test_group,
			  "OnePlus secondary-pump test");
	CAIHONG_ADD_GROUP(battmgr->oneplus_pps_dual_500ms,
			  &qcom_battmgr_oneplus_pps_dual_test_group,
			  "OnePlus dual-pump test");
	CAIHONG_ADD_GROUP(battmgr->oneplus_pps_policy_2to1_1a,
			  &qcom_battmgr_oneplus_pps_policy_group,
			  "OnePlus 2:1 policy");
	CAIHONG_ADD_GROUP(battmgr->oneplus_otg_control ||
			  battmgr->oneplus_power_now_from_vi,
			  &qcom_battmgr_oneplus_otg_group,
			  "OnePlus USB/power diagnostics");
	CAIHONG_ADD_GROUP(battmgr->oneplus_ffc_policy,
			  &qcom_battmgr_oneplus_ffc_group,
			  "OnePlus FFC policy");
	CAIHONG_ADD_GROUP(battmgr->oneplus_charge_control &&
			  battmgr->oneplus_pps_read_buffer && caihong_pd_fixed_test,
			  &qcom_battmgr_oneplus_pd_fixed_test_group,
			  "OnePlus fixed PD test");

#undef CAIHONG_ADD_GROUP

	if (battmgr->oneplus_charge_control) {
		ret = qcom_battmgr_caihong_charge_register(battmgr);
		if (ret)
			return ret;
	}

	if (battmgr->oneplus_policy_auto_start)
		queue_delayed_work(system_long_wq,
				   &battmgr->oneplus_policy_auto_work,
				   msecs_to_jiffies(
					   BATTMGR_ONEPLUS_POLICY_AUTO_CHECK_MS));
	if (battmgr->oneplus_dual_auto_enabled)
		queue_delayed_work(system_freezable_wq,
				   &battmgr->oneplus_dual_auto_watch_work, 0);
	if (battmgr->oneplus_ffc_policy)
		mod_delayed_work(system_long_wq, &battmgr->oneplus_ffc_work,
			msecs_to_jiffies(BATTMGR_ONEPLUS_POLICY_AUTO_CHECK_MS));

	return 0;
}

static void qcom_battmgr_caihong_remove(struct qcom_battmgr *battmgr)
{
	bool dual_auto_run;
	bool cancel_cp = false;

	qcom_battmgr_caihong_charge_unregister(battmgr);

	WRITE_ONCE(battmgr->oneplus_otg_control, false);
	cancel_work_sync(&battmgr->oneplus_otg_init_work);
	cancel_delayed_work_sync(&battmgr->oneplus_otg_event_work);
	cancel_delayed_work_sync(&battmgr->oneplus_ui_soc_backup_work);
	WRITE_ONCE(battmgr->oneplus_ffc_policy, false);
	cancel_delayed_work_sync(&battmgr->oneplus_ffc_work);

	WRITE_ONCE(battmgr->oneplus_dual_auto_enabled, false);
	cancel_delayed_work_sync(&battmgr->oneplus_dual_auto_watch_work);
	mutex_lock(&battmgr->oneplus_lock);
	battmgr->oneplus_dual_auto_armed = false;
	battmgr->oneplus_dual_auto_cancel_requested = true;
	dual_auto_run = battmgr->oneplus_dual_auto_run;
	mutex_unlock(&battmgr->oneplus_lock);
	if (dual_auto_run)
		qcom_battmgr_oneplus_dual_request_stop(battmgr);
	cancel_work_sync(&battmgr->oneplus_dual_auto_run_work);

	WRITE_ONCE(battmgr->oneplus_policy_auto_start, false);
	cancel_delayed_work_sync(&battmgr->oneplus_policy_auto_work);
	mutex_lock(&battmgr->oneplus_lock);
	if (battmgr->oneplus_policy_running) {
		qcom_battmgr_oneplus_policy_stop_locked(
			battmgr, BATTMGR_ONEPLUS_POLICY_STOP_REMOVE, -ESHUTDOWN);
		cancel_cp = true;
	}
	mutex_unlock(&battmgr->oneplus_lock);
	if (cancel_cp)
		qcom_battmgr_oneplus_policy_cancel_cp(battmgr);
	cancel_delayed_work_sync(&battmgr->oneplus_policy_monitor_work);
	cancel_work_sync(&battmgr->oneplus_policy_work);
}
