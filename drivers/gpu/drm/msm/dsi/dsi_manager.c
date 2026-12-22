// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015, The Linux Foundation. All rights reserved.
 */

#include "drm/drm_bridge_connector.h"
#include <drm/drm_panel.h>

#include "msm_kms.h"
#include "dsi.h"

#define DSI_CLOCK_MASTER	DSI_0
#define DSI_CLOCK_SLAVE		DSI_1

#define DSI_LEFT		DSI_0
#define DSI_RIGHT		DSI_1

/* According to the current drm framework sequence, take the encoder of
 * DSI_1 as master encoder
 */
#define DSI_ENCODER_MASTER	DSI_1
#define DSI_ENCODER_SLAVE	DSI_0

struct msm_dsi_manager {
	struct msm_dsi *dsi[DSI_MAX];

	bool is_bonded_dsi;
	bool is_sync_needed;
	int master_dsi_link_id;
};

static struct msm_dsi_manager msm_dsim_glb;

#define IS_BONDED_DSI()		(msm_dsim_glb.is_bonded_dsi)
#define IS_SYNC_NEEDED()	(msm_dsim_glb.is_sync_needed)
#define IS_MASTER_DSI_LINK(id)	(msm_dsim_glb.master_dsi_link_id == id)

static inline struct msm_dsi *dsi_mgr_get_dsi(int id)
{
	return msm_dsim_glb.dsi[id];
}

static inline struct msm_dsi *dsi_mgr_get_other_dsi(int id)
{
	return msm_dsim_glb.dsi[(id + 1) % DSI_MAX];
}

static int dsi_mgr_parse_of(struct device_node *np, int id)
{
	struct msm_dsi_manager *msm_dsim = &msm_dsim_glb;

	/* We assume 2 dsi nodes have the same information of bonded dsi and
	 * sync-mode, and only one node specifies master in case of bonded mode.
	 */
	if (!msm_dsim->is_bonded_dsi)
		msm_dsim->is_bonded_dsi = of_property_read_bool(np, "qcom,dual-dsi-mode");

	if (msm_dsim->is_bonded_dsi) {
		if (of_property_read_bool(np, "qcom,master-dsi"))
			msm_dsim->master_dsi_link_id = id;
		if (!msm_dsim->is_sync_needed)
			msm_dsim->is_sync_needed = of_property_read_bool(
					np, "qcom,sync-dual-dsi");
	}

	return 0;
}

static int dsi_mgr_setup_components(int id)
{
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *other_dsi = dsi_mgr_get_other_dsi(id);
	struct msm_dsi *clk_master_dsi = dsi_mgr_get_dsi(DSI_CLOCK_MASTER);
	struct msm_dsi *clk_slave_dsi = dsi_mgr_get_dsi(DSI_CLOCK_SLAVE);
	int ret;

	if (!IS_BONDED_DSI()) {
		/*
		 * Set the usecase before calling msm_dsi_host_register(), which would
		 * already program the PLL source mux based on a default usecase.
		 */
		msm_dsi_phy_set_usecase(msm_dsi->phy, MSM_DSI_PHY_STANDALONE);
		msm_dsi_host_set_phy_mode(msm_dsi->host, msm_dsi->phy);

		ret = msm_dsi_host_register(msm_dsi->host);
		if (ret)
			return ret;
	} else if (other_dsi) {
		struct msm_dsi *master_link_dsi = IS_MASTER_DSI_LINK(id) ?
							msm_dsi : other_dsi;
		struct msm_dsi *slave_link_dsi = IS_MASTER_DSI_LINK(id) ?
							other_dsi : msm_dsi;

		/*
		 * PLL0 is to drive both DSI link clocks in bonded DSI mode.
		 *
		 * Set the usecase before calling msm_dsi_host_register(), which would
		 * already program the PLL source mux based on a default usecase.
		 */
		msm_dsi_phy_set_usecase(clk_master_dsi->phy,
					MSM_DSI_PHY_MASTER);
		msm_dsi_phy_set_usecase(clk_slave_dsi->phy,
					MSM_DSI_PHY_SLAVE);
		msm_dsi_host_set_phy_mode(msm_dsi->host, msm_dsi->phy);
		msm_dsi_host_set_phy_mode(other_dsi->host, other_dsi->phy);

		/* Register slave host first, so that slave DSI device
		 * has a chance to probe, and do not block the master
		 * DSI device's probe.
		 * Also, do not check defer for the slave host,
		 * because only master DSI device adds the panel to global
		 * panel list. The panel's device is the master DSI device.
		 */
		ret = msm_dsi_host_register(slave_link_dsi->host);
		if (ret)
			return ret;
		ret = msm_dsi_host_register(master_link_dsi->host);
		if (ret)
			return ret;
	}

	return 0;
}

static int enable_phy(struct msm_dsi *msm_dsi,
		      struct msm_dsi_phy_shared_timings *shared_timings)
{
	struct msm_dsi_phy_clk_request clk_req;
	bool is_bonded_dsi = IS_BONDED_DSI();

	msm_dsi_host_get_phy_clk_req(msm_dsi->host, &clk_req, is_bonded_dsi);

	return msm_dsi_phy_enable(msm_dsi->phy, &clk_req, shared_timings);
}

static int
dsi_mgr_phy_enable(int id,
		   struct msm_dsi_phy_shared_timings shared_timings[DSI_MAX])
{
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *mdsi = dsi_mgr_get_dsi(DSI_CLOCK_MASTER);
	struct msm_dsi *sdsi = dsi_mgr_get_dsi(DSI_CLOCK_SLAVE);
	int ret;

	/* In case of bonded DSI, some registers in PHY1 have been programmed
	 * during PLL0 clock's set_rate. The PHY1 reset called by host1 here
	 * will silently reset those PHY1 registers. Therefore we need to reset
	 * and enable both PHYs before any PLL clock operation.
	 */
	if (IS_BONDED_DSI() && mdsi && sdsi) {
		if (!mdsi->phy_enabled && !sdsi->phy_enabled) {
			msm_dsi_host_reset_phy(mdsi->host);
			msm_dsi_host_reset_phy(sdsi->host);

			ret = enable_phy(mdsi,
					 &shared_timings[DSI_CLOCK_MASTER]);
			if (ret)
				return ret;
			ret = enable_phy(sdsi,
					 &shared_timings[DSI_CLOCK_SLAVE]);
			if (ret) {
				msm_dsi_phy_disable(mdsi->phy);
				return ret;
			}
		}
	} else {
		msm_dsi_host_reset_phy(msm_dsi->host);
		ret = enable_phy(msm_dsi, &shared_timings[id]);
		if (ret)
			return ret;
	}

	msm_dsi->phy_enabled = true;

	return 0;
}

static void dsi_mgr_phy_disable(int id)
{
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *mdsi = dsi_mgr_get_dsi(DSI_CLOCK_MASTER);
	struct msm_dsi *sdsi = dsi_mgr_get_dsi(DSI_CLOCK_SLAVE);

	/* disable DSI phy
	 * In bonded dsi configuration, the phy should be disabled for the
	 * first controller only when the second controller is disabled.
	 */
	msm_dsi->phy_enabled = false;
	if (IS_BONDED_DSI() && mdsi && sdsi) {
		if (!mdsi->phy_enabled && !sdsi->phy_enabled) {
			msm_dsi_phy_disable(sdsi->phy);
			msm_dsi_phy_disable(mdsi->phy);
		}
	} else {
		msm_dsi_phy_disable(msm_dsi->phy);
	}
}

struct dsi_bridge {
	struct drm_bridge base;
	struct drm_connector *connector;
	struct drm_display_mode *fixed_modes;
	unsigned int num_fixed_modes;
	int id;
	bool mode_switch_failed;
	bool panel_scaling;
};

#define to_dsi_bridge(x) container_of(x, struct dsi_bridge, base)

static int dsi_mgr_bridge_get_id(struct drm_bridge *bridge)
{
	struct dsi_bridge *dsi_bridge = to_dsi_bridge(bridge);
	return dsi_bridge->id;
}

static int dsi_mgr_bridge_power_on(struct drm_bridge *bridge)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *msm_dsi1 = dsi_mgr_get_dsi(DSI_1);
	struct mipi_dsi_host *host = msm_dsi->host;
	struct msm_dsi_phy_shared_timings phy_shared_timings[DSI_MAX];
	bool is_bonded_dsi = IS_BONDED_DSI();
	int ret;

	DBG("id=%d", id);

	ret = dsi_mgr_phy_enable(id, phy_shared_timings);
	if (ret)
		goto phy_en_fail;

	ret = msm_dsi_host_power_on(host, &phy_shared_timings[id], is_bonded_dsi, msm_dsi->phy);
	if (ret) {
		pr_err("%s: power on host %d failed, %d\n", __func__, id, ret);
		goto host_on_fail;
	}

	if (is_bonded_dsi && msm_dsi1) {
		ret = msm_dsi_host_power_on(msm_dsi1->host,
				&phy_shared_timings[DSI_1], is_bonded_dsi, msm_dsi1->phy);
		if (ret) {
			pr_err("%s: power on host1 failed, %d\n",
							__func__, ret);
			goto host1_on_fail;
		}
	}

	/*
	 * Enable before preparing the panel, disable after unpreparing, so
	 * that the panel can communicate over the DSI link.
	 */
	msm_dsi_host_enable_irq(host);
	if (is_bonded_dsi && msm_dsi1)
		msm_dsi_host_enable_irq(msm_dsi1->host);

	return 0;

host1_on_fail:
	msm_dsi_host_power_off(host);
host_on_fail:
	dsi_mgr_phy_disable(id);
phy_en_fail:
	return ret;
}

static void dsi_mgr_bridge_power_off(struct drm_bridge *bridge)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *msm_dsi1 = dsi_mgr_get_dsi(DSI_1);
	struct mipi_dsi_host *host = msm_dsi->host;
	bool is_bonded_dsi = IS_BONDED_DSI();

	msm_dsi_host_disable_irq(host);
	if (is_bonded_dsi && msm_dsi1) {
		msm_dsi_host_disable_irq(msm_dsi1->host);
		msm_dsi_host_power_off(msm_dsi1->host);
	}
	msm_dsi_host_power_off(host);
	dsi_mgr_phy_disable(id);
}

static void dsi_mgr_bridge_pre_enable(struct drm_bridge *bridge,
				      struct drm_atomic_commit *commit)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *msm_dsi1 = dsi_mgr_get_dsi(DSI_1);
	struct mipi_dsi_host *host = msm_dsi->host;
	bool is_bonded_dsi = IS_BONDED_DSI();
	int ret;

	DBG("id=%d", id);

	/* Do nothing with the host if it is slave-DSI in case of bonded DSI */
	if (is_bonded_dsi && !IS_MASTER_DSI_LINK(id))
		return;

	ret = dsi_mgr_bridge_power_on(bridge);
	if (ret) {
		dev_err(&msm_dsi->pdev->dev, "Power on failed: %d\n", ret);
		return;
	}

	ret = msm_dsi_host_enable(host);
	if (ret) {
		pr_err("%s: enable host %d failed, %d\n", __func__, id, ret);
		goto host_en_fail;
	}

	if (is_bonded_dsi && msm_dsi1) {
		ret = msm_dsi_host_enable(msm_dsi1->host);
		if (ret) {
			pr_err("%s: enable host1 failed, %d\n", __func__, ret);
			goto host1_en_fail;
		}
	}

	return;

host1_en_fail:
	msm_dsi_host_disable(host);
host_en_fail:
	dsi_mgr_bridge_power_off(bridge);
}

void msm_dsi_manager_tpg_enable(void)
{
	struct msm_dsi *m_dsi = dsi_mgr_get_dsi(DSI_0);
	struct msm_dsi *s_dsi = dsi_mgr_get_dsi(DSI_1);

	/* if dual dsi, trigger tpg on master first then slave */
	if (m_dsi) {
		msm_dsi_host_test_pattern_en(m_dsi->host);
		if (IS_BONDED_DSI() && s_dsi)
			msm_dsi_host_test_pattern_en(s_dsi->host);
	}
}

static void dsi_mgr_bridge_post_disable(struct drm_bridge *bridge,
					struct drm_atomic_commit *commit)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *msm_dsi1 = dsi_mgr_get_dsi(DSI_1);
	struct mipi_dsi_host *host = msm_dsi->host;
	bool is_bonded_dsi = IS_BONDED_DSI();
	int ret;

	DBG("id=%d", id);

	/*
	 * Do nothing with the host if it is slave-DSI in case of bonded DSI.
	 * It is safe to call dsi_mgr_phy_disable() here because a single PHY
	 * won't be diabled until both PHYs request disable.
	 */
	if (is_bonded_dsi && !IS_MASTER_DSI_LINK(id))
		goto disable_phy;

	ret = msm_dsi_host_disable(host);
	if (ret)
		pr_err("%s: host %d disable failed, %d\n", __func__, id, ret);

	if (is_bonded_dsi && msm_dsi1) {
		ret = msm_dsi_host_disable(msm_dsi1->host);
		if (ret)
			pr_err("%s: host1 disable failed, %d\n", __func__, ret);
	}

	msm_dsi_host_disable_irq(host);
	if (is_bonded_dsi && msm_dsi1)
		msm_dsi_host_disable_irq(msm_dsi1->host);

	/* Save PHY status if it is a clock source */
	msm_dsi_phy_pll_save_state(msm_dsi->phy);

	ret = msm_dsi_host_power_off(host);
	if (ret)
		pr_err("%s: host %d power off failed,%d\n", __func__, id, ret);

	if (is_bonded_dsi && msm_dsi1) {
		ret = msm_dsi_host_power_off(msm_dsi1->host);
		if (ret)
			pr_err("%s: host1 power off failed, %d\n",
								__func__, ret);
	}

disable_phy:
	dsi_mgr_phy_disable(id);
}

static void dsi_mgr_bridge_mode_set(struct drm_bridge *bridge,
		const struct drm_display_mode *mode,
		const struct drm_display_mode *adjusted_mode)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *other_dsi = dsi_mgr_get_other_dsi(id);
	struct mipi_dsi_host *host = msm_dsi->host;
	struct drm_display_mode old_mode;
	bool is_bonded_dsi = IS_BONDED_DSI();
	bool seamless;
	int ret;

	DBG("set mode: " DRM_MODE_FMT, DRM_MODE_ARG(mode));
	to_dsi_bridge(bridge)->mode_switch_failed = false;

	if (is_bonded_dsi && !IS_MASTER_DSI_LINK(id))
		return;

	seamless = msm_dsi_manager_is_seamless_mode_switch(bridge->encoder,
							    NULL,
							    adjusted_mode);
	if (seamless && msm_dsi_host_get_display_mode(host, &old_mode))
		seamless = false;

	if (seamless) {
		ret = drm_panel_bridge_mode_switch(msm_dsi->next_bridge,
						   &old_mode, adjusted_mode);
		if (ret) {
			dev_err(&msm_dsi->pdev->dev,
				"failed to switch panel mode: %d\n", ret);
			goto failed;
		}
	}

	ret = msm_dsi_host_set_display_mode(host, adjusted_mode);
	if (ret) {
		dev_err(&msm_dsi->pdev->dev,
			"failed to set DSI mode: %d\n", ret);
		goto failed;
	}

	if (is_bonded_dsi && other_dsi) {
		ret = msm_dsi_host_set_display_mode(other_dsi->host,
						    adjusted_mode);
		if (ret) {
			dev_err(&other_dsi->pdev->dev,
				"failed to set DSI mode: %d\n", ret);
			goto failed;
		}
	}

	if (!seamless)
		return;

	ret = msm_dsi_host_update_timing(host, is_bonded_dsi);
	if (ret)
		dev_err(&msm_dsi->pdev->dev,
			"failed to update DSI timing: %d\n", ret);
	if (ret)
		goto failed;

	if (is_bonded_dsi && other_dsi) {
		ret = msm_dsi_host_update_timing(other_dsi->host,
						 is_bonded_dsi);
		if (ret)
			dev_err(&other_dsi->pdev->dev,
				"failed to update DSI timing: %d\n", ret);
	}
	if (ret)
		goto failed;

	return;

failed:
	if (!seamless)
		return;

	msm_dsi_host_disable_timing_db(host);
	if (is_bonded_dsi && other_dsi)
		msm_dsi_host_disable_timing_db(other_dsi->host);
	to_dsi_bridge(bridge)->mode_switch_failed = true;
}

static unsigned int dsi_mgr_copy_fixed_modes(struct list_head *modes,
					    const struct drm_display_mode *preferred,
					    struct drm_display_mode *target)
{
	const struct drm_display_mode *mode;
	unsigned int count = 0;

	list_for_each_entry(mode, modes, head) {
		if ((mode->type & DRM_MODE_TYPE_DRIVER) &&
		    mode->hdisplay == preferred->hdisplay &&
		    mode->vdisplay == preferred->vdisplay) {
			if (target)
				drm_mode_copy(&target[count], mode);
			count++;
		}
	}

	return count;
}

static int dsi_mgr_bridge_cache_fixed_modes(struct drm_bridge *bridge)
{
	struct dsi_bridge *dsi_bridge = to_dsi_bridge(bridge);
	struct drm_connector *connector = dsi_bridge->connector;
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(dsi_mgr_bridge_get_id(bridge));
	const struct drm_display_mode *mode, *preferred = NULL;
	struct drm_display_mode *fixed_modes;
	unsigned int count, copied;

	list_for_each_entry(mode, &connector->modes, head) {
		if ((mode->type & DRM_MODE_TYPE_DRIVER) &&
		    (!preferred || (u64)mode->hdisplay * mode->vdisplay >
				   (u64)preferred->hdisplay * preferred->vdisplay))
			preferred = mode;
	}
	list_for_each_entry(mode, &connector->probed_modes, head) {
		if ((mode->type & DRM_MODE_TYPE_DRIVER) &&
		    (!preferred || (u64)mode->hdisplay * mode->vdisplay >
				   (u64)preferred->hdisplay * preferred->vdisplay))
			preferred = mode;
	}

	if (!preferred)
		return -EINVAL;

	count = dsi_mgr_copy_fixed_modes(&connector->modes, preferred, NULL);
	count += dsi_mgr_copy_fixed_modes(&connector->probed_modes, preferred, NULL);
	fixed_modes = devm_kcalloc(msm_dsi->dev->dev, count, sizeof(*fixed_modes), GFP_KERNEL);
	if (!fixed_modes)
		return -ENOMEM;

	copied = dsi_mgr_copy_fixed_modes(&connector->modes, preferred, fixed_modes);
	dsi_mgr_copy_fixed_modes(&connector->probed_modes, preferred, fixed_modes + copied);
	dsi_bridge->fixed_modes = fixed_modes;
	dsi_bridge->num_fixed_modes = count;

	return 0;
}

static const struct drm_display_mode *
dsi_mgr_bridge_fixed_mode(struct drm_bridge *bridge,
			  const struct drm_display_mode *requested)
{
	struct dsi_bridge *dsi_bridge = to_dsi_bridge(bridge);
	struct drm_connector *connector = dsi_bridge->connector;
	unsigned int index;
	int ret;

	if (!connector || !dsi_bridge->panel_scaling)
		return NULL;
	if (!dsi_bridge->fixed_modes) {
		ret = dsi_mgr_bridge_cache_fixed_modes(bridge);
		if (ret)
			return ERR_PTR(ret);
	}

	if (requested->hdisplay <= 0 || requested->vdisplay <= 0 ||
	    requested->hdisplay > dsi_bridge->fixed_modes[0].hdisplay ||
	    requested->vdisplay > dsi_bridge->fixed_modes[0].vdisplay || requested->vscan > 1 ||
	    requested->flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_DBLSCAN |
				DRM_MODE_FLAG_3D_MASK))
		return ERR_PTR(-EINVAL);

	for (index = 0; index < dsi_bridge->num_fixed_modes; index++) {
		if (drm_mode_vrefresh(&dsi_bridge->fixed_modes[index]) ==
		    drm_mode_vrefresh(requested))
			return &dsi_bridge->fixed_modes[index];
	}

	return ERR_PTR(-EINVAL);
}

static int dsi_mgr_bridge_atomic_check(struct drm_bridge *bridge,
				       struct drm_bridge_state *bridge_state,
				       struct drm_crtc_state *crtc_state,
				       struct drm_connector_state *conn_state)
{
	const struct drm_display_mode *fixed_mode;

	fixed_mode = dsi_mgr_bridge_fixed_mode(bridge, &crtc_state->mode);
	if (IS_ERR(fixed_mode))
		return PTR_ERR(fixed_mode);
	if (!fixed_mode)
		return 0;

	drm_mode_copy(&crtc_state->adjusted_mode, fixed_mode);
	drm_mode_set_crtcinfo(&crtc_state->adjusted_mode, CRTC_INTERLACE_HALVE_V);

	return 0;
}

static enum drm_mode_status dsi_mgr_bridge_mode_valid(struct drm_bridge *bridge,
						      const struct drm_display_info *info,
						      const struct drm_display_mode *mode)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct mipi_dsi_host *host = msm_dsi->host;
	struct platform_device *pdev = msm_dsi->pdev;
	struct dev_pm_opp *opp;
	const struct drm_display_mode *fixed_mode;
	unsigned long byte_clk_rate;

	fixed_mode = dsi_mgr_bridge_fixed_mode(bridge, mode);
	if (IS_ERR(fixed_mode))
		return MODE_BAD;
	if (fixed_mode)
		mode = fixed_mode;

	byte_clk_rate = dsi_byte_clk_get_rate(host, IS_BONDED_DSI(), mode);

	opp = dev_pm_opp_find_freq_ceil(&pdev->dev, &byte_clk_rate);
	if (!IS_ERR(opp)) {
		dev_pm_opp_put(opp);
	} else if (PTR_ERR(opp) == -ERANGE) {
		/*
		 * An empty table is created by devm_pm_opp_set_clkname() even
		 * if there is none. Thus find_freq_ceil will still return
		 * -ERANGE in such case.
		 */
		if (dev_pm_opp_get_opp_count(&pdev->dev) != 0)
			return MODE_CLOCK_RANGE;
	} else {
		return MODE_ERROR;
	}

	return msm_dsi_host_check_dsc(host, mode);
}

static int dsi_mgr_bridge_attach(struct drm_bridge *bridge,
				 struct drm_encoder *encoder,
				 enum drm_bridge_attach_flags flags)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);

	return drm_bridge_attach(encoder, msm_dsi->next_bridge,
				 bridge, flags);
}

static const struct drm_bridge_funcs dsi_mgr_bridge_funcs = {
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.attach = dsi_mgr_bridge_attach,
	.atomic_pre_enable = dsi_mgr_bridge_pre_enable,
	.atomic_post_disable = dsi_mgr_bridge_post_disable,
	.mode_set = dsi_mgr_bridge_mode_set,
	.mode_valid = dsi_mgr_bridge_mode_valid,
	.atomic_check = dsi_mgr_bridge_atomic_check,
};

static bool dsi_mgr_bridge_can_keep_timing(struct drm_bridge *bridge,
					 const struct drm_display_mode *old_mode,
					 const struct drm_display_mode *new_mode)
{
	return old_mode && new_mode && to_dsi_bridge(bridge)->panel_scaling &&
		drm_mode_equal(old_mode, new_mode);
}

bool msm_dsi_manager_is_seamless_mode_switch(
				struct drm_encoder *encoder,
				const struct drm_display_mode *old_mode,
				const struct drm_display_mode *new_mode)
{
	struct drm_display_mode current_mode;
	struct drm_bridge *bridge;
	struct msm_dsi *msm_dsi;
	struct msm_dsi *other_dsi;
	bool seamless = false;
	int id;

	if (!encoder || !encoder->crtc || !new_mode)
		return false;

	bridge = drm_bridge_chain_get_first_bridge(encoder);
	if (!bridge || bridge->funcs != &dsi_mgr_bridge_funcs)
		goto out;

	id = dsi_mgr_bridge_get_id(bridge);
	if (IS_BONDED_DSI() && !IS_MASTER_DSI_LINK(id))
		goto out;

	msm_dsi = dsi_mgr_get_dsi(id);
	if (!msm_dsi || !msm_dsi->next_bridge)
		goto out;

	if (dsi_mgr_bridge_can_keep_timing(bridge, old_mode, new_mode)) {
		seamless = true;
		goto out;
	}

	if (!old_mode) {
		if (msm_dsi_host_get_display_mode(msm_dsi->host,
						  &current_mode))
			goto out;

		old_mode = &current_mode;
	}

	if (!drm_panel_bridge_mode_switch_is_seamless(msm_dsi->next_bridge,
							 old_mode, new_mode) ||
	    !msm_dsi_host_is_seamless_mode_switch(msm_dsi->host, new_mode,
						     IS_BONDED_DSI()))
		goto out;

	other_dsi = dsi_mgr_get_other_dsi(id);
	if (IS_BONDED_DSI() &&
	    (!other_dsi ||
	     !msm_dsi_host_is_seamless_mode_switch(other_dsi->host, new_mode,
						      true)))
		goto out;

	seamless = true;

out:
	drm_bridge_put(bridge);
	return seamless;
}

bool msm_dsi_manager_mode_switch_failed(struct drm_encoder *encoder)
{
	struct drm_bridge *bridge;
	bool failed;

	bridge = drm_bridge_chain_get_first_bridge(encoder);
	failed = bridge && bridge->funcs == &dsi_mgr_bridge_funcs &&
		 to_dsi_bridge(bridge)->mode_switch_failed;
	drm_bridge_put(bridge);

	return failed;
}

void msm_dsi_manager_disable_timing_db(struct drm_encoder *encoder)
{
	struct msm_dsi *msm_dsi;
	struct msm_dsi *other_dsi;
	struct drm_bridge *bridge;
	int id;

	if (!encoder)
		return;

	bridge = drm_bridge_chain_get_first_bridge(encoder);
	if (!bridge || bridge->funcs != &dsi_mgr_bridge_funcs)
		goto out;

	id = dsi_mgr_bridge_get_id(bridge);
	if (IS_BONDED_DSI() && !IS_MASTER_DSI_LINK(id))
		goto out;

	msm_dsi = dsi_mgr_get_dsi(id);
	if (msm_dsi)
		msm_dsi_host_disable_timing_db(msm_dsi->host);

	other_dsi = dsi_mgr_get_other_dsi(id);
	if (IS_BONDED_DSI() && other_dsi)
		msm_dsi_host_disable_timing_db(other_dsi->host);

out:
	drm_bridge_put(bridge);
}

/* initialize bridge */
int msm_dsi_manager_connector_init(struct msm_dsi *msm_dsi,
				   struct drm_encoder *encoder)
{
	struct drm_device *dev = msm_dsi->dev;
	struct drm_bridge *bridge;
	struct dsi_bridge *dsi_bridge;
	struct drm_connector *connector;
	int ret;

	dsi_bridge = devm_drm_bridge_alloc(msm_dsi->dev->dev, struct dsi_bridge, base,
					   &dsi_mgr_bridge_funcs);
	if (IS_ERR(dsi_bridge))
		return PTR_ERR(dsi_bridge);

	dsi_bridge->id = msm_dsi->id;

	bridge = &dsi_bridge->base;

	ret = devm_drm_bridge_add(msm_dsi->dev->dev, bridge);
	if (ret)
		return ret;

	ret = drm_bridge_attach(encoder, bridge, NULL, DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		return ret;

	connector = drm_bridge_connector_init(dev, encoder);
	if (IS_ERR(connector)) {
		DRM_ERROR("Unable to create bridge connector\n");
		return PTR_ERR(connector);
	}
	dsi_bridge->connector = connector;
	dsi_bridge->panel_scaling = msm_dsi->next_bridge &&
		of_device_is_compatible(msm_dsi->next_bridge->of_node, "csot,ppc100hb1-1");

	return 0;
}

int msm_dsi_manager_cmd_xfer(int id, const struct mipi_dsi_msg *msg)
{
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *msm_dsi0 = dsi_mgr_get_dsi(DSI_0);
	struct mipi_dsi_host *host = msm_dsi->host;
	bool is_read = (msg->rx_buf && msg->rx_len);
	bool need_sync = (IS_SYNC_NEEDED() && !is_read);
	int ret;

	if (!msg->tx_buf || !msg->tx_len)
		return 0;

	/* In bonded master case, panel requires the same commands sent to
	 * both DSI links. Host issues the command trigger to both links
	 * when DSI_1 calls the cmd transfer function, no matter it happens
	 * before or after DSI_0 cmd transfer.
	 */
	if (need_sync && (id == DSI_0))
		return is_read ? msg->rx_len : msg->tx_len;

	if (need_sync && msm_dsi0) {
		ret = msm_dsi_host_xfer_prepare(msm_dsi0->host, msg);
		if (ret) {
			pr_err("%s: failed to prepare non-trigger host, %d\n",
				__func__, ret);
			return ret;
		}
	}
	ret = msm_dsi_host_xfer_prepare(host, msg);
	if (ret) {
		pr_err("%s: failed to prepare host, %d\n", __func__, ret);
		goto restore_host0;
	}

	ret = is_read ? msm_dsi_host_cmd_rx(host, msg) :
			msm_dsi_host_cmd_tx(host, msg);

	msm_dsi_host_xfer_restore(host, msg);

restore_host0:
	if (need_sync && msm_dsi0)
		msm_dsi_host_xfer_restore(msm_dsi0->host, msg);

	return ret;
}

bool msm_dsi_manager_cmd_xfer_trigger(int id, u32 dma_base, u32 len)
{
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *msm_dsi0 = dsi_mgr_get_dsi(DSI_0);
	struct mipi_dsi_host *host = msm_dsi->host;

	if (IS_SYNC_NEEDED() && (id == DSI_0))
		return false;

	if (IS_SYNC_NEEDED() && msm_dsi0)
		msm_dsi_host_cmd_xfer_commit(msm_dsi0->host, dma_base, len);

	msm_dsi_host_cmd_xfer_commit(host, dma_base, len);

	return true;
}

int msm_dsi_manager_register(struct msm_dsi *msm_dsi)
{
	struct msm_dsi_manager *msm_dsim = &msm_dsim_glb;
	int id = msm_dsi->id;
	int ret;

	if (id >= DSI_MAX) {
		pr_err("%s: invalid id %d\n", __func__, id);
		return -EINVAL;
	}

	if (msm_dsim->dsi[id]) {
		pr_err("%s: dsi%d already registered\n", __func__, id);
		return -EBUSY;
	}

	msm_dsim->dsi[id] = msm_dsi;

	ret = dsi_mgr_parse_of(msm_dsi->pdev->dev.of_node, id);
	if (ret) {
		pr_err("%s: failed to parse OF DSI info\n", __func__);
		goto fail;
	}

	ret = dsi_mgr_setup_components(id);
	if (ret) {
		pr_err("%s: failed to register mipi dsi host for DSI %d: %d\n",
			__func__, id, ret);
		goto fail;
	}

	return 0;

fail:
	msm_dsim->dsi[id] = NULL;
	return ret;
}

void msm_dsi_manager_unregister(struct msm_dsi *msm_dsi)
{
	struct msm_dsi_manager *msm_dsim = &msm_dsim_glb;

	if (msm_dsi->host)
		msm_dsi_host_unregister(msm_dsi->host);

	if (msm_dsi->id >= 0)
		msm_dsim->dsi[msm_dsi->id] = NULL;
}

bool msm_dsi_is_bonded_dsi(struct msm_dsi *msm_dsi)
{
	return IS_BONDED_DSI();
}

bool msm_dsi_is_master_dsi(struct msm_dsi *msm_dsi)
{
	return IS_MASTER_DSI_LINK(msm_dsi->id);
}

const char *msm_dsi_get_te_source(struct msm_dsi *msm_dsi)
{
	return msm_dsi->te_source;
}
