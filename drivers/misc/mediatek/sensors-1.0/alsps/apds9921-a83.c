// SPDX-License-Identifier: GPL-2.0
/*
 * APDS9921 ALS/proximity driver for the A83 ColorOS evdev interface.
 * Register programming and lux conversion based on Lee Kai Koon's
 * GPLv2 APDS9921 driver from the OPPO MT6755 kernel.
 */
#include <linux/delay.h>
#include <linux/hwmon-sysfs.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define APDS_MAIN_CTRL		0x00
#define APDS_PS_LED		0x01
#define APDS_PS_PULSES		0x02
#define APDS_PS_RATE		0x03
#define APDS_ALS_RATE		0x04
#define APDS_ALS_GAIN		0x05
#define APDS_PART_ID		0x06
#define APDS_STATUS		0x07
#define APDS_ALS_DATA		0x0d
#define APDS_INT_CFG		0x19
#define APDS_INT_PERSIST	0x1a
#define APDS_PS_THRESHOLDS	0x1b
#define APDS_PS_ENABLED		BIT(0)
#define APDS_ALS_ENABLED	BIT(1)
#define APDS_PS_NEAR		BIT(2)

struct apds9921 {
	struct regmap *regs;
	struct input_dev *input;
	struct miscdevice misc;
	struct mutex lock;
	struct delayed_work als_work;
	unsigned int delay_ms;
	u32 gain1;
	u32 gain2;
	bool als_enabled;
	bool ps_enabled;
	bool first_als;
	bool irq_wake;
};

static void apds9921_report_ps(struct apds9921 *sensor, unsigned int status)
{
	/* The HAL decodes REL_Z=1 as near and REL_Z=2 as far. */
	input_report_rel(sensor->input, REL_Z, status & APDS_PS_NEAR ? 1 : 2);
	input_report_rel(sensor->input, REL_Y, 2);
	input_sync(sensor->input);
}

static irqreturn_t apds9921_irq(int irq, void *data)
{
	struct apds9921 *sensor = data;
	unsigned int status;

	mutex_lock(&sensor->lock);
	if (!regmap_read(sensor->regs, APDS_STATUS, &status) && sensor->ps_enabled)
		apds9921_report_ps(sensor, status);
	mutex_unlock(&sensor->lock);
	return IRQ_HANDLED;
}

static void apds9921_sample_als(struct work_struct *work)
{
	struct apds9921 *sensor = container_of(to_delayed_work(work),
					      struct apds9921, als_work);
	u8 bytes[3];
	u32 raw, lux;

	mutex_lock(&sensor->lock);
	if (!sensor->als_enabled)
		goto unlock;

	if (!regmap_bulk_read(sensor->regs, APDS_ALS_DATA, bytes, sizeof(bytes))) {
		raw = bytes[0] | (bytes[1] << 8) | (bytes[2] << 16);
		/* Stock optical factor 315 * 5, integration 25 ms, gain 18. */
		lux = min_t(u64, DIV_ROUND_CLOSEST_ULL((u64)raw * 1575 * sensor->gain1,
						     25 * 18 * sensor->gain2), 32767);
		if (sensor->first_als) {
			input_report_abs(sensor->input, ABS_X, lux ? lux - 1 : 1);
			sensor->first_als = false;
		}
		input_report_abs(sensor->input, ABS_X, lux);
		input_report_abs(sensor->input, ABS_WHEEL, 2);
		input_sync(sensor->input);
	}
	schedule_delayed_work(&sensor->als_work, msecs_to_jiffies(sensor->delay_ms));

unlock:
	mutex_unlock(&sensor->lock);
}

static int apds9921_set_enable(struct apds9921 *sensor, bool proximity, bool enable)
{
	bool als = proximity ? sensor->als_enabled : enable;
	bool ps = proximity ? enable : sensor->ps_enabled;
	unsigned int status;
	int err;

	if (als == sensor->als_enabled && ps == sensor->ps_enabled)
		return 0;

	err = regmap_write(sensor->regs, APDS_MAIN_CTRL,
			   (als || ps ? APDS_ALS_ENABLED : 0) |
			   (ps ? APDS_PS_ENABLED : 0));
	if (err)
		return err;
	if (ps != sensor->ps_enabled) {
		if (ps) {
			msleep(60);
			err = regmap_read(sensor->regs, APDS_STATUS, &status);
			if (err)
				goto restore;
		}
		err = regmap_write(sensor->regs, APDS_INT_CFG, ps ? 0x11 : 0x10);
		if (err)
			goto restore;
		if (ps)
			apds9921_report_ps(sensor, status);
	}
	sensor->ps_enabled = ps;
	if (als && !sensor->als_enabled) {
		sensor->first_als = true;
		mod_delayed_work(system_wq, &sensor->als_work, msecs_to_jiffies(30));
	}
	sensor->als_enabled = als;
	return 0;

restore:
	regmap_write(sensor->regs, APDS_MAIN_CTRL,
		     (sensor->als_enabled || sensor->ps_enabled ? APDS_ALS_ENABLED : 0) |
		     (sensor->ps_enabled ? APDS_PS_ENABLED : 0));
	return err;
}

static struct apds9921 *apds9921_from_misc(struct device *dev)
{
	struct miscdevice *misc = dev_get_drvdata(dev);

	return container_of(misc, struct apds9921, misc);
}

static ssize_t apds9921_show_div(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	return sprintf(buf, "100\n");
}

static ssize_t apds9921_store_active(struct device *dev, struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct apds9921 *sensor = apds9921_from_misc(dev);
	bool enable;
	int err;

	err = kstrtobool(buf, &enable);
	if (err)
		return err;
	mutex_lock(&sensor->lock);
	err = apds9921_set_enable(sensor, to_sensor_dev_attr(attr)->index, enable);
	mutex_unlock(&sensor->lock);
	return err ? err : count;
}

static ssize_t apds9921_store_delay(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct apds9921 *sensor = apds9921_from_misc(dev);
	u64 ns;
	int err;

	err = kstrtoull(buf, 10, &ns);
	if (err)
		return err;
	mutex_lock(&sensor->lock);
	sensor->delay_ms = clamp_t(u64, div_u64(ns, NSEC_PER_MSEC), 25, 1000);
	mutex_unlock(&sensor->lock);
	return count;
}

static ssize_t apds9921_show_devnum(struct device *dev, struct device_attribute *attr,
				  char *buf)
{
	struct apds9921 *sensor = apds9921_from_misc(dev);
	int number;

	if (sscanf(dev_name(&sensor->input->dev), "input%d", &number) != 1)
		return -ENODEV;
	return sprintf(buf, "%d\n", number);
}

static SENSOR_DEVICE_ATTR(alsactive, 0644, apds9921_show_div, apds9921_store_active, 0);
static SENSOR_DEVICE_ATTR(psactive, 0644, apds9921_show_div, apds9921_store_active, 1);
static DEVICE_ATTR(alsdelay, 0200, NULL, apds9921_store_delay);
static DEVICE_ATTR(alsdevnum, 0444, apds9921_show_devnum, NULL);
static DEVICE_ATTR(psdevnum, 0444, apds9921_show_devnum, NULL);

static struct attribute *apds9921_attrs[] = {
	&sensor_dev_attr_alsactive.dev_attr.attr,
	&sensor_dev_attr_psactive.dev_attr.attr,
	&dev_attr_alsdelay.attr,
	&dev_attr_alsdevnum.attr,
	&dev_attr_psdevnum.attr,
	NULL,
};
ATTRIBUTE_GROUPS(apds9921);

static const struct regmap_config apds9921_regs = {
	.reg_bits = 8,
	.val_bits = 8,
};

static const struct reg_sequence apds9921_setup[] = {
	{ APDS_MAIN_CTRL, 0 },
	{ APDS_PS_LED, 0x77 },	/* 100 kHz, 125 mA pulses */
	{ APDS_PS_PULSES, 32 },
	{ APDS_PS_RATE, 0x54 },	/* 10 bit, 50 ms */
	{ APDS_ALS_RATE, 0x40 },	/* 16 bit, 25 ms */
	{ APDS_ALS_GAIN, 0x04 },	/* 18x */
	{ APDS_INT_PERSIST, 0 },
	{ APDS_INT_CFG, 0x10 },
};

static int apds9921_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct apds9921 *sensor;
	unsigned int part;
	u32 high, low;
	u8 thresholds[4];
	int err;

	if (client->irq <= 0)
		return -EINVAL;

	err = of_property_read_u32(dev->of_node, "ps_threshold_high", &high);
	if (err)
		return err;
	err = of_property_read_u32(dev->of_node, "ps_threshold_low", &low);
	if (err || low >= high || high > 1023)
		return -EINVAL;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	mutex_init(&sensor->lock);
	INIT_DELAYED_WORK(&sensor->als_work, apds9921_sample_als);
	sensor->delay_ms = 200;
	of_property_read_u32(dev->of_node, "als_gain1", &sensor->gain1);
	of_property_read_u32(dev->of_node, "als_gain2", &sensor->gain2);
	if (!sensor->gain1 || !sensor->gain2 || sensor->gain1 > 1000 || sensor->gain2 > 1000)
		return -EINVAL;

	sensor->regs = devm_regmap_init_i2c(client, &apds9921_regs);
	if (IS_ERR(sensor->regs))
		return PTR_ERR(sensor->regs);
	err = regmap_read(sensor->regs, APDS_PART_ID, &part);
	if (err)
		return err;
	if ((part & 0xf0) != 0xb0)
		return -ENODEV;

	err = regmap_multi_reg_write(sensor->regs, apds9921_setup, ARRAY_SIZE(apds9921_setup));
	if (err)
		return err;
	thresholds[0] = high;
	thresholds[1] = high >> 8;
	thresholds[2] = low;
	thresholds[3] = low >> 8;
	err = regmap_bulk_write(sensor->regs, APDS_PS_THRESHOLDS, thresholds, sizeof(thresholds));
	if (err)
		return err;

	sensor->input = devm_input_allocate_device(dev);
	if (!sensor->input)
		return -ENOMEM;
	sensor->input->name = "m_alsps_input";
	input_set_abs_params(sensor->input, ABS_X, -32768, 32767, 0, 0);
	input_set_abs_params(sensor->input, ABS_WHEEL, 0, 64, 0, 0);
	input_set_capability(sensor->input, EV_REL, REL_Y);
	input_set_capability(sensor->input, EV_REL, REL_Z);
	err = input_register_device(sensor->input);
	if (err)
		return err;

	err = devm_request_threaded_irq(dev, client->irq, NULL, apds9921_irq,
					IRQF_ONESHOT, dev_name(dev), sensor);
	if (err)
		return err;

	err = device_init_wakeup(dev, true);
	if (err)
		return err;
	i2c_set_clientdata(client, sensor);
	sensor->misc.minor = MISC_DYNAMIC_MINOR;
	sensor->misc.name = "m_alsps_misc";
	sensor->misc.groups = apds9921_groups;
	err = misc_register(&sensor->misc);
	if (err) {
		device_init_wakeup(dev, false);
		return err;
	}
	dev_info(dev, "APDS9921 part %#x, proximity thresholds %u/%u\n", part, low, high);
	return 0;
}

static int apds9921_remove(struct i2c_client *client)
{
	struct apds9921 *sensor = i2c_get_clientdata(client);

	misc_deregister(&sensor->misc);
	disable_irq(client->irq);
	mutex_lock(&sensor->lock);
	sensor->als_enabled = false;
	sensor->ps_enabled = false;
	regmap_write(sensor->regs, APDS_MAIN_CTRL, 0);
	mutex_unlock(&sensor->lock);
	cancel_delayed_work_sync(&sensor->als_work);
	device_init_wakeup(&client->dev, false);
	return 0;
}

static int __maybe_unused apds9921_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct apds9921 *sensor = i2c_get_clientdata(client);
	int err = 0;

	if (device_may_wakeup(dev) && READ_ONCE(sensor->ps_enabled)) {
		err = enable_irq_wake(client->irq);
		sensor->irq_wake = !err;
	}
	return err;
}

static int __maybe_unused apds9921_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct apds9921 *sensor = i2c_get_clientdata(client);

	if (sensor->irq_wake) {
		disable_irq_wake(client->irq);
		sensor->irq_wake = false;
	}
	return 0;
}

static SIMPLE_DEV_PM_OPS(apds9921_pm, apds9921_suspend, apds9921_resume);

static const struct of_device_id apds9921_of_match[] = {
	{ .compatible = "oppo,a83-apds9921" },
	{ }
};
MODULE_DEVICE_TABLE(of, apds9921_of_match);

static const struct i2c_device_id apds9921_id[] = {
	{ "a83-apds9921", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, apds9921_id);

static struct i2c_driver apds9921_driver = {
	.driver = {
		.name = "a83-apds9921",
		.of_match_table = apds9921_of_match,
		.pm = &apds9921_pm,
	},
	.probe = apds9921_probe,
	.remove = apds9921_remove,
	.id_table = apds9921_id,
};

module_i2c_driver(apds9921_driver);
MODULE_LICENSE("GPL v2");
