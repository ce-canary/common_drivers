// SPDX-License-Identifier: (GPL-2.0+ OR MIT)
/*
 * Copyright (c) 2019 Amlogic, Inc. All rights reserved.
 */

#include <linux/printk.h>
#include <linux/delay.h>
#include "common.h"

void s1a_reset_div_clk(struct hdmitx_dev *hdev)
{
	/* vid_pll_div */
	hd21_write_reg(RESETCTRL_RESET0, 1 << 19);
}

void set21_s1a_hpll_clk_out(u32 m, u32 frac)
{
	/* 5.94GHz has its own analog setting, m counts 24MHz steps */
	bool vco_5g94 = m == 0xf7;
	u32 ctrl0 = (vco_5g94 ? 0x03120400 : 0x03000400) | m;

	hd21_write_reg(ANACTRL_HDMIPLL_CTRL0, ctrl0);
	hd21_write_reg(ANACTRL_HDMIPLL_CTRL1, frac);
	hd21_write_reg(ANACTRL_HDMIPLL_CTRL2, 0x01000000);
	/* hdmi txpll ctrl3<18> set 0 */
	hd21_write_reg(ANACTRL_HDMIPLL_CTRL3, vco_5g94 ? 0x00218000 : 0x40218000);
	hd21_write_reg(ANACTRL_HDMIPLL_CTRL4, vco_5g94 ? 0x04611001 : 0x05501000);
	hd21_write_reg(ANACTRL_HDMIPLL_CTRL5, vco_5g94 ? 0x00039300 : 0x00150500);
	hd21_write_reg(ANACTRL_HDMIPLL_CTRL6, vco_5g94 ? 0xf0410000 : 0x50450000);
	usleep_range(10, 20);
	hd21_set_reg_bits(ANACTRL_HDMIPLL_CTRL0, 0x1, 28, 1);
	usleep_range(10, 20);
	hd21_write_reg(ANACTRL_HDMIPLL_CTRL0, ctrl0 | 0x30000000);
	hd21_write_reg(ANACTRL_HDMIPLL_CTRL6, vco_5g94 ? 0xf0400000 : 0x50440000);
	HDMITX_INFO("HPLL: 0x%x\n", hd21_read_reg(ANACTRL_HDMIPLL_CTRL0));
}

void set21_phy_by_mode_s1a(u32 mode)
{
	switch (mode) {
	/* SD format, 480p/576p, 270Mbps*/
	case HDMI_PHYPARA_270M:
		hd21_write_reg(ANACTRL_HDMIPHY_CTRL5, 0x564);
		hd21_write_reg(ANACTRL_HDMIPHY_CTRL0, 0x9fe36263);
		hd21_write_reg(ANACTRL_HDMIPHY_CTRL3, 0x5af6fc1b);
		break;
	/* 1.485Gbps */
	case HDMI_PHYPARA_LT3G:
	default:
		hd21_write_reg(ANACTRL_HDMIPHY_CTRL5, 0x564);
		hd21_write_reg(ANACTRL_HDMIPHY_CTRL0, 0x9fe36284);
		hd21_write_reg(ANACTRL_HDMIPHY_CTRL3, 0x5af6fc1b);
		break;
	}
}

void hdmitx_s1a_clock_gate_ctrl(bool en)
{
	if (!en) {
		hd21_set_reg_bits(ANACTRL_HDMIPLL_CTRL0, 0, 29, 1);
		usleep_range(49, 51);
		hd21_set_reg_bits(ANACTRL_HDMIPLL_CTRL0, 0, 28, 1);
	}
}
