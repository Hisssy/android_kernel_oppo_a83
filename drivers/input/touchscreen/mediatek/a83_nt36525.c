// SPDX-License-Identifier: GPL-2.0
/* A83 incell touch. NT36xxx I2C protocol and NT36525 memory map from
 * the MT6763 4.9 nt36572_common BSP. Keep the module's factory firmware.
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input/mt.h>
#include "tpd.h"

#define NT_CONTACTS 10
#define NT_FW_ADDR 0x01
#define NT_HW_ADDR 0x62

/* MTK TPD provides a single primary touchscreen. */
static struct i2c_client *nt;
static bool asleep;

static int nt_write(struct i2c_client *c, u16 addr, u8 *data, int len)
{
	struct i2c_msg msg = { .addr = addr, .len = len, .buf = data };
	int ret = i2c_transfer(c->adapter, &msg, 1);

	return ret == 1 ? 0 : ret < 0 ? ret : -EIO;
}

static int nt_read(struct i2c_client *c, u8 reg, u8 *data, int len)
{
	struct i2c_msg msgs[] = {
		{ .addr = NT_FW_ADDR, .len = 1, .buf = &reg },
		{ .addr = NT_FW_ADDR, .flags = I2C_M_RD, .len = len, .buf = data },
	};
	int ret = i2c_transfer(c->adapter, msgs, ARRAY_SIZE(msgs));

	return ret == 2 ? 0 : ret < 0 ? ret : -EIO;
}

static int nt_start(struct i2c_client *c)
{
	u8 reset[] = { 0, 0x69 };
	u8 event_page[] = { 0xff, 0x01, 0x1a };
	u8 state;
	int i, ret;

	ret = nt_write(c, NT_HW_ADDR, reset, sizeof(reset));
	if (ret)
		return ret;
	msleep(35);
	for (i = 0; i < 50; i++) {
		if (!nt_write(c, NT_FW_ADDR, event_page, sizeof(event_page)) &&
		    !nt_read(c, 0x60, &state, 1) && state >= 0xa1 && state <= 0xaf)
			return 0;
		msleep(10);
	}
	return -ETIMEDOUT;
}

static void nt_report(const u8 *packet)
{
	struct input_dev *input = tpd->dev;
	unsigned int active = 0;
	int i;

	for (i = 0; packet && i < NT_CONTACTS; i++) {
		const u8 *p = packet + 6 * i;
		int id = p[0] >> 3;
		int event = p[0] & 7;
		int x = (p[1] << 4) | (p[3] >> 4);
		int y = (p[2] << 4) | (p[3] & 15);

		if (!id || id > NT_CONTACTS || (event != 1 && event != 2) ||
		    x > 720 || y > 1440)
			continue;
		active |= BIT(id - 1);
		input_mt_slot(input, id - 1);
		input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
		input_report_abs(input, ABS_MT_POSITION_X, x);
		input_report_abs(input, ABS_MT_POSITION_Y, y);
		input_report_abs(input, ABS_MT_TOUCH_MAJOR, clamp_t(int, p[4], 1, 100));
	}
	for (i = 0; i < NT_CONTACTS; i++) {
		if (active & BIT(i))
			continue;
		input_mt_slot(input, i);
		input_mt_report_slot_state(input, MT_TOOL_FINGER, false);
	}
	input_report_key(input, BTN_TOUCH, !!active);
	input_sync(input);
}

static irqreturn_t nt_irq(int irq, void *data)
{
	u8 packet[65];

	if (!nt_read(data, 0, packet, sizeof(packet)))
		nt_report(packet);
	return IRQ_HANDLED;
}

static int nt_probe(struct i2c_client *c, const struct i2c_device_id *id)
{
	u8 fw[2];
	int ret;

	if (c->addr != NT_HW_ADDR || c->irq <= 0 || nt)
		return -ENODEV;
	ret = nt_start(c);
	if (ret)
		return ret;
	ret = nt_read(c, 0x78, fw, sizeof(fw));
	if (ret || fw[0] + fw[1] != 0xff)
		return ret ? ret : -ENODEV;
	ret = input_mt_init_slots(tpd->dev, NT_CONTACTS, INPUT_MT_DIRECT);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(&c->dev, c->irq, NULL, nt_irq,
				       IRQF_ONESHOT | IRQF_TRIGGER_RISING,
				       "a83-nt36525", c);
	if (ret)
		return ret;
	nt = c;
	tpd_load_status = 1;
	tpd_type_cap = 1;
	dev_info(&c->dev, "NT36525 firmware %02x, irq %d\n", fw[0], c->irq);
	return 0;
}

static const struct of_device_id nt_match[] = {
	{ .compatible = "nova-nt36525" }, {}
};
static const struct i2c_device_id nt_ids[] = {
	{ "nova-nt36525", 0 }, {}
};
static struct i2c_driver nt_driver = {
	.driver = {
		.name = "a83-nt36525",
		.of_match_table = nt_match,
		.suppress_bind_attrs = true,
	},
	.probe = nt_probe,
	.id_table = nt_ids,
};

static int nt_init(void)
{
	int ret = i2c_add_driver(&nt_driver);

	if (ret)
		return ret;
	if (!nt) {
		i2c_del_driver(&nt_driver);
		return -ENODEV;
	}
	return 0;
}

static void nt_suspend(struct device *dev)
{
	u8 sleep[] = { 0x50, 0x11 };

	if (asleep)
		return;
	disable_irq(nt->irq);
	asleep = true;
	nt_report(NULL);
	if (nt_write(nt, NT_FW_ADDR, sleep, sizeof(sleep)))
		dev_warn(&nt->dev, "deep sleep command failed\n");
	msleep(50);
}

static void nt_resume(struct device *dev)
{
	if (!asleep)
		return;
	if (nt_start(nt)) {
		dev_err(&nt->dev, "NT36525 resume failed\n");
		return;
	}
	asleep = false;
	enable_irq(nt->irq);
}

static bool nt_panel_power(void)
{
	return true;
}

struct tpd_driver_t a83_nt36525_driver = {
	.tpd_device_name = "nova-nt36525",
	.tpd_local_init = nt_init,
	.suspend = nt_suspend,
	.resume = nt_resume,
	.uses_panel_power = nt_panel_power,
};
