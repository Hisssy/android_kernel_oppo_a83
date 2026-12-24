// SPDX-License-Identifier: GPL-2.0
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/string.h>
#include <linux/ktime.h>
#include <linux/timekeeping.h>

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

static struct LCM_UTIL_FUNCS lcm;
static int bl_variant = -1;
static bool backlight_configured;
static bool power_failed;
static ktime_t ldo_off_time;
static bool ldo_off_valid;

#include "a83_tables.h"

static const struct panel_register bias_registers[] = {
	{ 0x00, 0x14 }, { 0x01, 0x14 }, { 0x03, 0x03 },
};

static const struct panel_register backlight_registers[] = {
	/* Disable the bank before changing the static mapping mode. */
	{ 0x24, 0x00 }, { 0x10, 0x04 }, { 0x16, 0x01 },
	{ 0x17, 0x13 }, { 0x18, 0x13 },
	{ 0x19, 0x03 }, { 0x1a, 0x04 }, { 0x1c, 0x0d },
};

static int __init panel_backlight_variant(char *value)
{
	if (value && value[0] >= '0' && value[0] <= '2' && !value[1])
		bl_variant = value[0] - '0';
	return 1;
}
__setup("is_lm3697=", panel_backlight_variant);

static void panel_set_util_funcs(const struct LCM_UTIL_FUNCS *util)
{
	lcm = *util;
}

static void panel_get_params(struct LCM_PARAMS *params, u16 vs, u16 vb, u16 vf,
			     u16 hs, u16 hb, u16 hf)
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
	params->dsi.vertical_sync_active = vs;
	params->dsi.vertical_backporch = vb;
	params->dsi.vertical_frontporch = vf;
	params->dsi.vertical_active_line = params->height;
	params->dsi.horizontal_sync_active = hs;
	params->dsi.horizontal_backporch = hb;
	params->dsi.horizontal_frontporch = hf;
	params->dsi.horizontal_active_pixel = params->width;
	params->dsi.PLL_CLOCK = 360;
	params->dsi.HS_PRPR = 7;
	params->dsi.CLK_TRAIL = 7;
	params->dsi.CLK_HS_PRPR = 7;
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

static void panel_off(bool nt)
{
	disp_dts_gpio_select_state_name("lcd_bias_enn0_gpio");
	if (nt)
		lcm.mdelay(1);
	disp_dts_gpio_select_state_name("lcd_bias_enp0_gpio");
	if (nt) {
		/* NT36525 touch shares the LDO and reset line. */
		lcm.mdelay(2);
		return;
	}
	lcm.mdelay(10);
	disp_dts_gpio_select_state(DTS_GPIO_STATE_LCM_RST_OUT0);
	ldo_off_valid = !disp_dts_gpio_select_state_name("lcd_ldo_en0_gpio");
	if (ldo_off_valid)
		ldo_off_time = ktime_get_boottime();
}

static void panel_power(unsigned int nt_delay, bool account_off_time)
{
	long ret;
	s64 elapsed = 0;

	/* Count time already spent with the LDO off toward the 50 ms
	 * guard. Keep the full wait at boot, after errors and on other panels.
	 */
	if (account_off_time && ldo_off_valid && !power_failed)
		elapsed = ktime_ms_delta(ktime_get_boottime(), ldo_off_time);
	ldo_off_valid = false;
	if (elapsed < 50)
		lcm.mdelay(50 - max_t(s64, elapsed, 0));
	ret = disp_dts_gpio_select_state_name("lcd_ldo_en1_gpio");
	if (!ret) {
		lcm.mdelay(nt_delay ? 1 : 4);
		ret = panel_write(BIAS_COMPATIBLE, bias_registers,
				  ARRAY_SIZE(bias_registers));
	}
	if (!ret)
		ret = disp_dts_gpio_select_state_name("lcd_bias_enp1_gpio");
	if (!ret && nt_delay)
		lcm.mdelay(3);
	if (!ret)
		ret = disp_dts_gpio_select_state_name("lcd_bias_enn1_gpio");
	power_failed = ret != 0;
	if (power_failed) {
		pr_err("A83: panel power setup failed: %ld\n", ret);
		panel_off(nt_delay != 0);
		return;
	}
	if (nt_delay) {
		lcm.mdelay(10);
		disp_dts_gpio_select_state(DTS_GPIO_STATE_LCM_RST_OUT1);
		lcm.mdelay(10);
		disp_dts_gpio_select_state(DTS_GPIO_STATE_LCM_RST_OUT0);
		lcm.mdelay(5);
		disp_dts_gpio_select_state(DTS_GPIO_STATE_LCM_RST_OUT1);
		lcm.mdelay(nt_delay);
		return;
	}
	lcm.mdelay(2);
	disp_dts_gpio_select_state(DTS_GPIO_STATE_LCM_RST_OUT0);
	lcm.mdelay(7);
	disp_dts_gpio_select_state(DTS_GPIO_STATE_LCM_RST_OUT1);
	lcm.mdelay(35);
}

static void panel_sleep(bool nt)
{
	disp_dts_gpio_select_state_name("lcd_bl_en0_gpio");
	backlight_configured = false;
	if (power_failed)
		return;
	if (nt) {
		panel_send(nt_sleep_commands, ARRAY_SIZE(nt_sleep_commands));
		lcm.mdelay(2);
	} else {
		panel_send(ft_suspend, ARRAY_SIZE(ft_suspend));
	}
}

/* LK selects one of three chips at the same I2C address. */
static int setup_backlight(void)
{
	static const struct panel_register bl0[] = {
		{ 0x10, 0x0c }, { 0x11, 0xc9 }, { 0x12, 0x72 }, { 0x13, 0x79 },
		{ 0x15, 0xe1 }, { 0x16, 0xa8 }, { 0x17, 0x50 }, { 0x1e, 0x64 },
	};
	static const struct panel_register bl2[] = {
		{ 0x02, 0x98 }, { 0x03, 0x28 }, { 0x06, 0x1b },
		{ 0x07, 0x00 }, { 0x08, 0x00 },
	};

	if (disp_dts_gpio_select_state_name("lcd_bl_en1_gpio"))
		return -EIO;
	lcm.mdelay(5);
	switch (bl_variant) {
	case 0:
		return panel_write(BACKLIGHT_COMPATIBLE, bl0, ARRAY_SIZE(bl0));
	case 2:
		return panel_write(BACKLIGHT_COMPATIBLE, bl2, ARRAY_SIZE(bl2));
	default:
		return panel_write(BACKLIGHT_COMPATIBLE, backlight_registers,
				   ARRAY_SIZE(backlight_registers));
	}
}

static void panel_set_backlight(unsigned int level)
{
	struct panel_register regs[3];
	static const u8 address[] = { 0x18, 0x20, 0x04 };
	u16 value;
	int count = 2;

	if (power_failed || bl_variant < 0)
		return;
	if (!backlight_configured) {
		if (!level)
			return;
		if (setup_backlight()) {
			pr_err("A83: backlight %d setup failed\n", bl_variant);
			return;
		}
		backlight_configured = true;
	}
	level = min(level, 2047U);
	switch (bl_variant) {
	case 0:
		value = bl0_curve[level];
		regs[2] = (struct panel_register){ 0x10, 0x0d };
		break;
	case 2:
		value = bl2_curve[level];
		regs[2] = (struct panel_register){ 0x02, 0x99 };
		break;
	default:
		value = level;
		regs[2] = (struct panel_register){ 0x24, value != 0 };
		break;
	}
	regs[0] = (struct panel_register){ address[bl_variant], value & 7 };
	regs[1] = (struct panel_register){ address[bl_variant] + 1, value >> 3 };
	if (level || bl_variant == 1)
		count++;
	if (panel_write(BACKLIGHT_COMPATIBLE, regs, count))
		pr_err_ratelimited("A83: backlight %d update failed\n", bl_variant);
}

static void panel_set_backlight_cmdq(void *handle, unsigned int level)
{
	panel_set_backlight(level);
}

/* The display core can query parameters before selecting a driver.
 * Bind the timing and command table to each callback, never to the last query.
 */
#define A83_PANEL(id, table, delay, vs, vb, vf, hs, hb, hf) \
static void table##_params(struct LCM_PARAMS *p) \
{ \
	panel_get_params(p, vs, vb, vf, hs, hb, hf); \
} \
static void table##_power(void) \
{ \
	panel_power(delay, &table[0] == &tianma_ft8006m[0]); \
} \
static void table##_off(void) { panel_off((delay) != 0); } \
static void table##_sleep(void) { panel_sleep((delay) != 0); } \
static void table##_init(void) \
{ \
	if (!power_failed) \
		panel_send(table, ARRAY_SIZE(table)); \
} \
struct LCM_DRIVER id##_lcm_drv = { \
	.name = #id, \
	.set_util_funcs = panel_set_util_funcs, \
	.get_params = table##_params, \
	.init = table##_init, .resume = table##_init, \
	.suspend = table##_sleep, \
	.init_power = table##_power, .resume_power = table##_power, \
	.suspend_power = table##_off, \
	.set_backlight = panel_set_backlight, \
	.set_backlight_cmdq = panel_set_backlight_cmdq, \
}

A83_PANEL(oppo17051_tianma_ft8006m_720p_dsi_vdo, tianma_ft8006m,
	  0, 8, 37, 270, 14, 36, 45);
A83_PANEL(oppo17101_tianma_nt36525_720p_dsi_vdo, tianma_nt36525,
	  10, 2, 8, 10, 10, 130, 130);
A83_PANEL(oppo17051_boe_ft8006m_720p_dsi_vdo, boe_ft8006m,
	  0, 8, 37, 270, 14, 36, 45);
A83_PANEL(oppo17101_truly_ft8006m_720p_dsi_vdo, truly_ft8006m,
	  0, 8, 37, 270, 14, 36, 45);
A83_PANEL(oppo17101_truly_nt36525_720p_dsi_vdo, truly_nt36525,
	  110, 2, 4, 8, 10, 130, 130);
A83_PANEL(oppo17101_innolux_nt36525_720p_dsi_vdo, innolux_nt36525,
	  10, 2, 8, 10, 10, 130, 130);
A83_PANEL(oppo17101_boe_nt36525_720p_dsi_vdo, boe_nt36525,
	  10, 2, 224, 10, 10, 60, 60);
