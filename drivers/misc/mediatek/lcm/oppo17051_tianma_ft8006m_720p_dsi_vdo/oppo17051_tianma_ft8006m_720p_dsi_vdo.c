// SPDX-License-Identifier: GPL-2.0
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/string.h>

#include "disp_dts_gpio.h"
#include "lcm_drv.h"

#define PANEL_DELAY_MS 0xfc
#define PANEL_END 0xfd
#define BIAS_COMPATIBLE "mediatek,i2c_lcd_bias"
#define BACKLIGHT_COMPATIBLE "mediatek,i2c_bl_lm3697"

struct panel_command {
	u8 command;
	u8 count;
	u8 parameters[16];
};

struct panel_register {
	u8 address;
	u8 value;
};

static LCM_UTIL_FUNCS lcm;
static bool lm3697_present;
static bool power_failed;

/* Commands and timing from the A.40 FT8006M panel driver. */
static const struct panel_command init_commands[] = {
	{ 0x11, 0 }, { PANEL_DELAY_MS, 120 },
	{ 0x50, 2, { 0x5a, 0x0d } }, { 0x80, 1, { 0xf1 } },
	{ 0x50, 2, { 0x5a, 0x0e } }, { 0x83, 3, { 0xec, 0x26, 0x6d } },
	{ 0x50, 2, { 0x5a, 0x19 } },
	{ 0x80, 16, { 0xc5, 0xb3, 0xa5, 0x9a, 0x92, 0x8b, 0x85, 0x81,
		       0x80, 0x80, 0x80, 0x80, 0x77, 0xf7, 0xff, 0xff } },
	{ 0x90, 7, { 0xff, 0x0f, 0xf0, 0xbf, 0x7f, 0x4f, 0x0f } },
	{ 0xa1, 2, { 0x00, 0x44 } }, { 0x50, 2, { 0x5a, 0x23 } },
	{ 0x90, 2, { 0xff, 0x0f } }, { 0x94, 2, { 0x24, 0x02 } },
	{ 0x50, 2, { 0x5a, 0x14 } }, { 0xf6, 5, { 0x18, 0x01, 0xbf, 0x5f, 0x08 } },
	{ 0x50, 2, { 0x5a, 0x15 } }, { 0x8c, 4, { 0x52, 0xd4, 0xe0, 0xe7 } },
	{ 0x90, 1, { 0xf3 } }, { 0x50, 2, { 0x00, 0x2f } },
	{ 0x29, 0 }, { PANEL_DELAY_MS, 20 }, { PANEL_END, 0 },
};

static const struct panel_command suspend_commands[] = {
	{ 0x28, 0 }, { PANEL_DELAY_MS, 30 },
	{ 0x10, 0 }, { PANEL_DELAY_MS, 120 },
	{ 0x04, 1, { 0x5a } }, { 0x05, 1, { 0x5a } },
};

static const struct panel_register bias_registers[] = {
	{ 0x00, 0x14 }, { 0x01, 0x14 }, { 0x03, 0x03 },
};

static const struct panel_register backlight_registers[] = {
	{ 0x10, 0x04 }, { 0x16, 0x00 }, { 0x17, 0x13 }, { 0x18, 0x13 },
	{ 0x19, 0x03 }, { 0x1a, 0x04 }, { 0x1c, 0x0d },
};

static const u16 brightness[] = {
	0, 650, 650, 670, 685, 698, 709, 719, 729, 738, 746, 753, 759, 764, 768, 771,
	774, 777, 779, 780, 782, 784, 786, 788, 789, 791, 793, 795, 797, 798, 800, 802,
	804, 805, 807, 809, 810, 812, 814, 815, 817, 819, 820, 822, 824, 825, 827, 829,
	830, 832, 833, 835, 837, 838, 840, 841, 843, 844, 846, 847, 849, 851, 852, 854,
	855, 857, 858, 860, 861, 863, 864, 866, 867, 868, 870, 871, 873, 874, 876, 877,
	879, 880, 881, 883, 884, 886, 887, 888, 890, 891, 893, 894, 895, 897, 898, 899,
	901, 902, 903, 905, 906, 907, 909, 910, 911, 913, 914, 915, 917, 918, 919, 921,
	922, 923, 924, 926, 927, 928, 929, 931, 932, 933, 934, 936, 937, 938, 939, 941,
	942, 943, 944, 946, 947, 948, 949, 950, 952, 953, 954, 955, 956, 958, 959, 960,
	961, 962, 963, 965, 966, 967, 968, 969, 970, 971, 973, 974, 975, 976, 977, 978,
	979, 981, 982, 983, 984, 985, 986, 987, 988, 989, 991, 992, 993, 994, 995, 996,
	997, 998, 999, 1000, 1001, 1003, 1004, 1005, 1006, 1007, 1008, 1009, 1010, 1011, 1012, 1013,
	1014, 1015, 1016, 1017, 1018, 1019, 1020, 1021, 1022, 1023, 1025, 1026, 1027, 1028, 1029, 1030,
	1031, 1032, 1033, 1034, 1035, 1036, 1037, 1038, 1039, 1040, 1041, 1042, 1043, 1044, 1045, 1046,
	1047, 1048, 1049, 1049, 1050, 1051, 1052, 1053, 1054, 1055, 1056, 1057, 1058, 1059, 1060, 1061,
	1062, 1063, 1064, 1065, 1066, 1067, 1068, 1069, 1070, 1070, 1071, 1072, 1073, 1074, 1075, 1076,
};

static int __init panel_backlight_variant(char *value)
{
	lm3697_present = !strcmp(value, "1");
	return 1;
}
__setup("is_lm3697=", panel_backlight_variant);

static void panel_set_util_funcs(const LCM_UTIL_FUNCS *util)
{
	lcm = *util;
}

static void panel_get_params(LCM_PARAMS *params)
{
	memset(params, 0, sizeof(*params));
	params->type = LCM_TYPE_DSI;
	params->width = 720;
	params->height = 1440;
	params->physical_width = 65;
	params->physical_height = 130;
	params->physical_width_um = 65000;
	params->physical_height_um = 130000;
	params->dsi.mode = BURST_VDO_MODE;
	params->dsi.LANE_NUM = LCM_THREE_LANE;
	params->dsi.data_format.format = LCM_DSI_FORMAT_RGB888;
	params->dsi.PS = LCM_PACKED_PS_24BIT_RGB888;
	params->dsi.packet_size = 256;
	params->dsi.vertical_sync_active = 8;
	params->dsi.vertical_backporch = 37;
	params->dsi.vertical_frontporch = 270;
	params->dsi.vertical_active_line = params->height;
	params->dsi.horizontal_sync_active = 14;
	params->dsi.horizontal_backporch = 36;
	params->dsi.horizontal_frontporch = 45;
	params->dsi.horizontal_active_pixel = params->width;
	params->dsi.PLL_CLOCK = 360;
	params->dsi.ssc_disable = 1;
}

static void panel_send(const struct panel_command *table, size_t count)
{
	size_t i;

	for (i = 0; i < count; i++) {
		u8 parameters[sizeof(table[i].parameters)];

		if (table[i].command == PANEL_END)
			return;
		if (table[i].command == PANEL_DELAY_MS) {
			lcm.mdelay(table[i].count);
			continue;
		}
		memcpy(parameters, table[i].parameters, table[i].count);
		lcm.dsi_set_cmdq_V2(table[i].command, table[i].count, parameters, 1);
	}
}

static int panel_write(const char *compatible, const struct panel_register *regs,
		       size_t count)
{
	struct device_node *node;
	struct i2c_client *client;
	size_t i;
	int ret = 0;

	node = of_find_compatible_node(NULL, NULL, compatible);
	if (!node)
		return -ENODEV;
	client = of_find_i2c_device_by_node(node);
	of_node_put(node);
	if (!client)
		return -ENODEV;

	for (i = 0; i < count; i++) {
		ret = i2c_smbus_write_byte_data(client, regs[i].address, regs[i].value);
		if (ret < 0)
			break;
	}
	put_device(&client->dev);
	return ret;
}

static void panel_suspend_power(void)
{
	disp_dts_gpio_select_state_name("lcd_bias_enn0_gpio");
	disp_dts_gpio_select_state_name("lcd_bias_enp0_gpio");
	lcm.mdelay(10);
	lcm.set_reset_pin(0);
	disp_dts_gpio_select_state_name("lcd_ldo_en0_gpio");
}

static void panel_init_power(void)
{
	long ret;

	lcm.mdelay(50);
	ret = disp_dts_gpio_select_state_name("lcd_ldo_en1_gpio");
	if (!ret) {
		lcm.mdelay(4);
		ret = panel_write(BIAS_COMPATIBLE, bias_registers,
				  ARRAY_SIZE(bias_registers));
	}
	if (!ret)
		ret = disp_dts_gpio_select_state_name("lcd_bias_enp1_gpio");
	if (!ret)
		ret = disp_dts_gpio_select_state_name("lcd_bias_enn1_gpio");
	power_failed = ret != 0;
	if (power_failed) {
		pr_err("FT8006M: panel power setup failed: %ld\n", ret);
		panel_suspend_power();
		return;
	}
	lcm.mdelay(2);
	lcm.set_reset_pin(0);
	lcm.mdelay(7);
	lcm.set_reset_pin(1);
	lcm.mdelay(35);
}

static void panel_init(void)
{
	if (power_failed)
		return;
	panel_send(init_commands, ARRAY_SIZE(init_commands));
	if (!lm3697_present || disp_dts_gpio_select_state_name("lcd_bl_en1_gpio"))
		return;
	lcm.mdelay(5);
	if (panel_write(BACKLIGHT_COMPATIBLE, backlight_registers,
			ARRAY_SIZE(backlight_registers)))
		pr_err("FT8006M: LM3697 setup failed\n");
}

static void panel_suspend(void)
{
	pr_info("FT8006M: suspending panel\n");
	disp_dts_gpio_select_state_name("lcd_bl_en0_gpio");
	if (!power_failed)
		panel_send(suspend_commands, ARRAY_SIZE(suspend_commands));
}

static void panel_set_backlight(unsigned int level)
{
	u16 value = brightness[min_t(unsigned int, level, ARRAY_SIZE(brightness) - 1)];
	struct panel_register regs[] = {
		{ 0x24, 1 }, { 0x20, value & 7 }, { 0x21, value >> 3 }, { 0x10, 0x0d },
	};
	if (power_failed || !lm3697_present ||
	    disp_dts_gpio_select_state_name("lcd_bl_en1_gpio"))
		return;
	if (panel_write(BACKLIGHT_COMPATIBLE, level ? regs : regs + 1,
			level ? ARRAY_SIZE(regs) : 2)) {
		pr_err("FT8006M: LM3697 brightness update failed\n");
		return;
	}
	pr_info_ratelimited("FT8006M: LM3697 backlight request=%u value=%u\n", level, value);
}

static void panel_set_backlight_cmdq(void *handle, unsigned int level)
{
	panel_set_backlight(level);
}

LCM_DRIVER oppo17051_tianma_ft8006m_720p_dsi_vdo_lcm_drv = {
	.name = "oppo17051_tianma_ft8006m_720p_dsi_vdo",
	.set_util_funcs = panel_set_util_funcs,
	.get_params = panel_get_params,
	.init = panel_init,
	.suspend = panel_suspend,
	.resume = panel_init,
	.init_power = panel_init_power,
	.suspend_power = panel_suspend_power,
	.resume_power = panel_init_power,
	.set_backlight = panel_set_backlight,
	.set_backlight_cmdq = panel_set_backlight_cmdq,
};
