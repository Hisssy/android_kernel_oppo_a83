// SPDX-License-Identifier: GPL-2.0
/*
 * APDS9921 ALS/proximity driver for the A83 ColorOS evdev interface.
 * Register programming and lux conversion based on Lee Kai Koon's
 * GPLv2 APDS9921 driver from the OPPO MT6755 kernel.
 */
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/hwmon-sysfs.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include "sensors_io.h"

#define APDS_MAIN_CTRL		0x00
#define APDS_PS_LED		0x01
#define APDS_PS_PULSES		0x02
#define APDS_PS_RATE		0x03
#define APDS_ALS_RATE		0x04
#define APDS_ALS_GAIN		0x05
#define APDS_PART_ID		0x06
#define APDS_STATUS		0x07
#define APDS_PS_DATA		0x08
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
	struct miscdevice cal_misc;
	struct kref ref;
	wait_queue_head_t ps_wait;
	u32 ps_adjust[15];
	int ps_low;
	int ps_high;
	bool ps_near;
	bool removed;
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
	sensor->ps_near = !!(status & APDS_PS_NEAR);
	input_report_rel(sensor->input, REL_Z, sensor->ps_near ? 1 : 2);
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

static int apds9921_read_lux(struct apds9921 *sensor, u32 *lux)
{
	u8 bytes[3];
	u32 raw;
	int ret;

	ret = regmap_bulk_read(sensor->regs, APDS_ALS_DATA, bytes, sizeof(bytes));
	if (ret)
		return ret;

	raw = bytes[0] | (bytes[1] << 8) | (bytes[2] << 16);
	/* Stock optical factor 315 * 5, integration 25 ms, gain 18. */
	*lux = min_t(u64, DIV_ROUND_CLOSEST_ULL((u64)raw * 1575 * sensor->gain1,
					     25 * 18 * sensor->gain2), 32767);
	return 0;
}

static void apds9921_sample_als(struct work_struct *work)
{
	struct apds9921 *sensor = container_of(to_delayed_work(work),
					      struct apds9921, als_work);
	u32 lux;

	mutex_lock(&sensor->lock);
	if (!sensor->als_enabled)
		goto unlock;

	if (!apds9921_read_lux(sensor, &lux)) {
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
	WRITE_ONCE(sensor->ps_enabled, ps);
	if (ps)
		wake_up_interruptible(&sensor->ps_wait);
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

/* These ColorOS ioctls encode an int even when the payload is a record. */
#define APDS_GET_PS_MODE	_IOR(ALSPS, 0x02, int)
#define APDS_GET_PS_DATA	_IOR(ALSPS, 0x03, int)
#define APDS_SET_DYNAMIC_THRESH	_IOR(ALSPS, 0x21, int)
#define APDS_GET_ADJUST_PARAMS	_IOR(ALSPS, 0x22, int)
#define APDS_GET_HIGHLIGHT	_IOR(ALSPS, 0x23, int)
#define APDS_WAIT_PS_ENABLED	_IOR(ALSPS, 0x24, int)
#define APDS_HIGHLIGHT_PARAM	9

struct apds_ps_thresholds {
	s32 low;
	s32 high;
	s32 average;
	s32 state;
};

static int apds9921_read_ps(struct apds9921 *sensor, int *value)
{
	u8 bytes[2];
	int ret;

	ret = regmap_bulk_read(sensor->regs, APDS_PS_DATA, bytes, sizeof(bytes));
	if (!ret)
		*value = bytes[0] | ((bytes[1] & 7) << 8);
	return ret;
}

static int apds9921_write_thresholds(struct apds9921 *sensor, int low, int high)
{
	u8 bytes[] = { high, high >> 8, low, low >> 8 };
	int ret;

	if (low < 0 || high > 2047 || low >= high)
		return -EINVAL;

	ret = regmap_bulk_write(sensor->regs, APDS_PS_THRESHOLDS, bytes, sizeof(bytes));
	if (!ret) {
		sensor->ps_low = low;
		sensor->ps_high = high;
	}
	return ret;
}

/* Keep the current near/far classification when the algorithm moves a threshold. */
static int apds9921_adjust_thresholds(struct apds9921 *sensor,
				     const struct apds_ps_thresholds *thresholds)
{
	int raw, ret;

	if (thresholds->low < 0 || thresholds->high > 2047 ||
	    thresholds->low >= thresholds->high)
		return -EINVAL;
	if (thresholds->low == sensor->ps_low && thresholds->high == sensor->ps_high)
		return 0;

	if (sensor->ps_enabled) {
		ret = apds9921_read_ps(sensor, &raw);
		if (ret)
			return ret;
		if (sensor->ps_near ? raw <= thresholds->low : raw >= thresholds->high)
			return 0;
	}

	ret = apds9921_write_thresholds(sensor, thresholds->low, thresholds->high);
	if (!ret)
		pr_info_ratelimited("apds9921: dynamic proximity thresholds %d/%d\n",
				    thresholds->low, thresholds->high);
	return ret;
}

static void apds9921_free(struct kref *ref)
{
	struct apds9921 *sensor = container_of(ref, struct apds9921, ref);

	kfree(sensor);
}

static void apds9921_put(void *data)
{
	struct apds9921 *sensor = data;

	kref_put(&sensor->ref, apds9921_free);
}

static int apds9921_cal_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct apds9921 *sensor = container_of(misc, struct apds9921, cal_misc);

	kref_get(&sensor->ref);
	file->private_data = sensor;
	return nonseekable_open(inode, file);
}

static int apds9921_cal_release(struct inode *inode, struct file *file)
{
	apds9921_put(file->private_data);
	return 0;
}

static long apds9921_cal_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct apds9921 *sensor = file->private_data;
	struct apds_ps_thresholds thresholds;
	void __user *user = (void __user *)arg;
	int value = 0;
	u32 lux;
	int ret = 0;

	if (cmd == APDS_WAIT_PS_ENABLED) {
		ret = wait_event_interruptible(sensor->ps_wait,
				READ_ONCE(sensor->ps_enabled) || READ_ONCE(sensor->removed));
		if (ret)
			return ret;
		return READ_ONCE(sensor->removed) ? -ENODEV :
			put_user(1, (int __user *)user);
	}

	mutex_lock(&sensor->lock);
	if (sensor->removed) {
		ret = -ENODEV;
		goto unlock;
	}

	switch (cmd) {
	case APDS_GET_ADJUST_PARAMS:
		if (copy_to_user(user, sensor->ps_adjust, sizeof(sensor->ps_adjust)))
			ret = -EFAULT;
		goto unlock;
	case APDS_SET_DYNAMIC_THRESH:
		if (copy_from_user(&thresholds, user, sizeof(thresholds)))
			ret = -EFAULT;
		else
			ret = apds9921_adjust_thresholds(sensor, &thresholds);
		goto unlock;
	case APDS_GET_PS_MODE:
		value = sensor->ps_enabled;
		break;
	case APDS_GET_PS_DATA:
		value = !sensor->ps_near;
		break;
	case ALSPS_GET_PS_RAW_DATA:
		ret = apds9921_read_ps(sensor, &value);
		break;
	case ALSPS_GET_ALS_RAW_DATA:
	case APDS_GET_HIGHLIGHT:
		ret = apds9921_read_lux(sensor, &lux);
		if (!ret)
			value = cmd == APDS_GET_HIGHLIGHT ?
				lux >= sensor->ps_adjust[APDS_HIGHLIGHT_PARAM] : lux;
		break;
	case ALSPS_GET_PS_THRESHOLD_LOW:
		value = sensor->ps_low;
		break;
	case ALSPS_GET_PS_THRESHOLD_HIGH:
		value = sensor->ps_high;
		break;
	default:
		ret = -ENOTTY;
		break;
	}
	if (!ret)
		ret = put_user(value, (int __user *)user);

unlock:
	mutex_unlock(&sensor->lock);
	return ret;
}

#ifdef CONFIG_COMPAT
static long apds9921_cal_compat_ioctl(struct file *file, unsigned int cmd,
				      unsigned long arg)
{
	return apds9921_cal_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct file_operations apds9921_cal_fops = {
	.owner = THIS_MODULE,
	.open = apds9921_cal_open,
	.release = apds9921_cal_release,
	.unlocked_ioctl = apds9921_cal_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = apds9921_cal_compat_ioctl,
#endif
	.llseek = no_llseek,
};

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
	int err;

	if (client->irq <= 0) {
		dev_err(dev, "missing proximity IRQ: %d\n", client->irq);
		return -EINVAL;
	}

	err = of_property_read_u32(dev->of_node, "ps_threshold_high", &high);
	if (err)
		return err;
	err = of_property_read_u32(dev->of_node, "ps_threshold_low", &low);
	if (err || low >= high || high > 1023)
		return -EINVAL;

	sensor = kzalloc(sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	kref_init(&sensor->ref);
	err = devm_add_action(dev, apds9921_put, sensor);
	if (err) {
		apds9921_put(sensor);
		return err;
	}
	mutex_init(&sensor->lock);
	init_waitqueue_head(&sensor->ps_wait);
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
	if (err) {
		dev_err(dev, "cannot read APDS9921 ID: %d\n", err);
		return err;
	}
	if ((part & 0xf0) != 0xb0) {
		dev_err(dev, "unexpected APDS9921 ID: %#x\n", part);
		return -ENODEV;
	}

	err = regmap_multi_reg_write(sensor->regs, apds9921_setup, ARRAY_SIZE(apds9921_setup));
	if (err)
		return err;
	if (part == 0xb3) {
		/* Match A.40's 80 kHz and 28 pulses for this sensor revision. */
		err = regmap_write(sensor->regs, APDS_PS_LED, 0x57);
		if (!err)
			err = regmap_write(sensor->regs, APDS_PS_PULSES, 28);
		if (err)
			return err;
	}
	err = apds9921_write_thresholds(sensor, low, high);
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
	if (!of_property_read_u32_array(dev->of_node, "oppo,ps-adjust-params",
					sensor->ps_adjust, ARRAY_SIZE(sensor->ps_adjust))) {
		sensor->cal_misc.minor = MISC_DYNAMIC_MINOR;
		sensor->cal_misc.name = "als_ps";
		sensor->cal_misc.fops = &apds9921_cal_fops;
		err = misc_register(&sensor->cal_misc);
		if (err) {
			misc_deregister(&sensor->misc);
			device_init_wakeup(dev, false);
			return err;
		}
	}
	dev_info(dev, "APDS9921 part %#x, proximity thresholds %u/%u\n", part, low, high);
	return 0;
}

static int apds9921_remove(struct i2c_client *client)
{
	struct apds9921 *sensor = i2c_get_clientdata(client);

	if (sensor->cal_misc.this_device)
		misc_deregister(&sensor->cal_misc);
	misc_deregister(&sensor->misc);
	disable_irq(client->irq);
	mutex_lock(&sensor->lock);
	WRITE_ONCE(sensor->removed, true);
	wake_up_interruptible(&sensor->ps_wait);
	sensor->als_enabled = false;
	WRITE_ONCE(sensor->ps_enabled, false);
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
