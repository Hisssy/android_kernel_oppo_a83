/*****************************************************************************
 * Copyright (C) 2016 MediaTek Inc.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See http://www.gnu.org/licenses/gpl-2.0.html for more details.
 *
 * Accelerometer Sensor Driver
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 *
 *****************************************************************************/

#include <linux/interrupt.h>
#include <linux/i2c.h>
#include <linux/slab.h>
#include <linux/irq.h>
#include <linux/of.h>
#include <linux/pm_wakeup.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/workqueue.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/kobject.h>
#include <linux/platform_device.h>
#include <linux/atomic.h>

#include "cust_acc.h"
#include "accel.h"
#include "sensors_io.h"
#include "lis3dh.h"

#define POWER_NONE_MACRO MT65XX_POWER_NONE

/*----------------------------------------------------------------------------*/
/* #define I2C_DRIVERID_LIS3DH 345 */
/*----------------------------------------------------------------------------*/
#define DEBUG 1
/*----------------------------------------------------------------------------*/
#define GSENSOR_IOCTL_READ_OFFSET _IOR(GSENSOR, 0x04, struct GSENSOR_VECTOR3D)

#define CONFIG_LIS3DH_LOWPASS   /*apply low pass filter on output*/
/*----------------------------------------------------------------------------*/
#define LIS3DH_AXIS_X			0
#define LIS3DH_AXIS_Y			1
#define LIS3DH_AXIS_Z			2
#define LIS3DH_AXES_NUM			3
#define LIS3DH_DATA_LEN			6
#define LIS3DH_DEV_NAME			"LIS3DH"
/*----------------------------------------------------------------------------*/
static const struct i2c_device_id lis3dh_i2c_id[] = {{LIS3DH_DEV_NAME, 0}, {} };

/* Maintain  cust info here */
struct acc_hw accel_cust;
static struct acc_hw *hw = &accel_cust;

/* For  driver get cust info */
struct acc_hw *get_cust_acc(void)
{
	return &accel_cust;
}

/* static unsigned short lis3dh_force[] = {0x00, LIS3DH_I2C_SLAVE_ADDR, I2C_CLIENT_END, I2C_CLIENT_END}; */
/* static const unsigned short *const lis3dh_forces[] = { lis3dh_force, NULL }; */
/* static struct i2c_client_address_data lis3dh_addr_data = { .forces = lis3dh_forces,}; */

/*----------------------------------------------------------------------------*/
static int lis3dh_i2c_probe(struct i2c_client *client, const struct i2c_device_id *id);
static int lis3dh_i2c_remove(struct i2c_client *client);
static int lis3dh_i2c_detect(struct i2c_client *client, struct i2c_board_info *info);
#ifdef CONFIG_PM_SLEEP
static int lis3dh_suspend(struct device *dev);
static int lis3dh_resume(struct device *dev);
#endif

static int lis3dh_local_init(void);
static int lis3dh_remove(void);
static int lis3dh_init_flag = -1;/* 0<==>OK -1 <==> fail */
/*----------------------------------------------------------------------------*/
enum {
	ADX_TRC_FILTER	= 0x01,
	ADX_TRC_RAWDATA	= 0x02,
	ADX_TRC_IOCTL	= 0x04,
	ADX_TRC_CALI	= 0X08,
	ADX_TRC_INFO	= 0X10,
} ADX_TRC;
/*----------------------------------------------------------------------------*/
struct scale_factor {
	u8  whole;
	u8  fraction;
};
/*----------------------------------------------------------------------------*/
struct data_resolution {
	struct scale_factor scalefactor;
	int sensitivity;
};
/*----------------------------------------------------------------------------*/
#define C_MAX_FIR_LENGTH (32)
/*----------------------------------------------------------------------------*/
struct data_filter {
	s16 raw[C_MAX_FIR_LENGTH][LIS3DH_AXES_NUM];
	int sum[LIS3DH_AXES_NUM];
	int num;
	int idx;
};

/*----------------------------------------------------------------------------*/
static struct acc_init_info lis3dh_init_info = {
	.name = "lis3dh",
	.init = lis3dh_local_init,
	.uninit = lis3dh_remove,
};
#ifdef CONFIG_OF
static const struct of_device_id accel_of_match[] = {
	{.compatible = "oppo,a83-lis2ds12"},
	{.compatible = "oppo,lis3dh"},
	{.compatible = "oppo,a83-kx023"},
	{.compatible = "mediatek,gsensor"},
	{},
};
#endif
/*----------------------------------------------------------------------------*/
/* One MTK accelerometer endpoint, mutually exclusive A.40 assemblies. */
enum acc_part { PART_LIS3DH, PART_LIS2DS12, PART_KX023 };

static const char * const acc_names[] = { "LIS3DH", "LIS2DS12", "KX023" };
static struct data_resolution lis2ds12_resolution = { .sensitivity = 2048 };
static struct data_resolution kx023_resolution = { .sensitivity = 16384 };

struct lis3dh_i2c_data {
	enum acc_part part;
	u8 odr;
	struct i2c_client *client;
	struct acc_hw *hw;
	struct hwmsen_convert   cvt;

	struct miscdevice motion_misc;
	struct input_dev *motion_input;
	struct proc_dir_entry *acc_info;
	struct delayed_work step_work;
	u32 step_total;
	u16 step_last;
	u8 step_mask;
	bool motion_armed;
	unsigned int motion_edges;
	unsigned long motion_last;

	/*misc*/
	struct data_resolution *reso;
	atomic_t trace;
	atomic_t suspend;
	atomic_t selftest;
	atomic_t filter;
	s16 cali_sw[LIS3DH_AXES_NUM+1];

	/*data*/
	s8 offset[LIS3DH_AXES_NUM+1];  /*+1: for 4-byte alignment*/
	s16 data[LIS3DH_AXES_NUM+1];

#if defined(CONFIG_LIS3DH_LOWPASS)
	atomic_t firlen;
	atomic_t fir_en;
	struct data_filter fir;
#endif
};
/*----------------------------------------------------------------------------*/
#ifdef CONFIG_PM_SLEEP
static const struct dev_pm_ops lis3dh_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(lis3dh_suspend, lis3dh_resume)
};
#endif
static struct i2c_driver lis3dh_i2c_driver = {
	.driver = {
		.name		= LIS3DH_DEV_NAME,
#ifdef CONFIG_PM_SLEEP
		.pm		= &lis3dh_pm_ops,
#endif
#ifdef CONFIG_OF
		.of_match_table = accel_of_match,
#endif
	},
	.probe		= lis3dh_i2c_probe,
	.remove		= lis3dh_i2c_remove,
	.detect		= lis3dh_i2c_detect,
	.id_table	= lis3dh_i2c_id,
	/* .address_data = &lis3dh_addr_data, */
};

/*----------------------------------------------------------------------------*/
static struct i2c_client *lis3dh_i2c_client;
static struct lis3dh_i2c_data *obj_i2c_data;
static bool sensor_power = true;
static struct GSENSOR_VECTOR3D gsensor_gain, gsensor_offset;
/* static char selftestRes[10] = {0}; */
static DEFINE_MUTEX(lis3dh_i2c_mutex);
static DEFINE_MUTEX(lis3dh_op_mutex);
static bool enable_status;
static int sensor_suspend;

static struct data_resolution lis3dh_data_resolution[] = {
	/* combination by {FULL_RES,RANGE}*/
	/* dataformat +/-2g  in 12-bit resolution;
	 * { 1, 0} = 1.0 = (2*2*1000)/(2^12);
	 * 1024 = (2^12)/(2*2)
	 */
	{{ 1, 0}, 1024},
	/* dataformat +/-4g  in 12-bit resolution;
	 * { 1, 9} = 1.9 = (2*4*1000)/(2^12);
	 * 512 = (2^12)/(2*4)
	 */
	{{ 1, 9}, 512},
	/* dataformat +/-8g  in 12-bit resolution;
	 * { 1, 0} = 1.0 = (2*8*1000)/(2^12);
	 * 1024 = (2^12)/(2*8)
	 */
	{{ 3, 9}, 256},
};
/*----------------------------------------------------------------------------*/
static struct data_resolution lis3dh_offset_resolution = {{15, 6}, 64};

/*--------------------read function----------------------------------*/
static int lis_i2c_read_block(struct i2c_client *client, u8 addr, u8 *data, u8 len)
{
	u8 beg = addr;
	int err;
	struct i2c_msg msgs[2] = { {0}, {0} };

	mutex_lock(&lis3dh_i2c_mutex);

	msgs[0].addr = client->addr;
	msgs[0].flags = 0;
	msgs[0].len = 1;
	msgs[0].buf = &beg;

	msgs[1].addr = client->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = len;
	msgs[1].buf = data;

	if (!client) {
		mutex_unlock(&lis3dh_i2c_mutex);
		return -EINVAL;
	} else if (len > C_I2C_FIFO_SIZE) {
		pr_debug(" length %d exceeds %d\n", len, C_I2C_FIFO_SIZE);
		mutex_unlock(&lis3dh_i2c_mutex);
		return -EINVAL;
	}

	err = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	/* pr_debug(" lis_i2c_read_block return value  %d\n", err); */
	if (err != 2) {
		pr_debug("i2c_transfer error: (%d %p %d) %d\n", addr, data, len, err);
		err = -EIO;
	} else
		err = 0;

	mutex_unlock(&lis3dh_i2c_mutex);
	return err;

}

static int lis_i2c_write_block(struct i2c_client *client, u8 addr, u8 *data, u8 len)
{
	/*because address also occupies one byte, the maximum length for write is 7 bytes*/
	int err, idx, num;
	char buf[C_I2C_FIFO_SIZE];

	err = 0;

	mutex_lock(&lis3dh_i2c_mutex);
	if (!client) {
		mutex_unlock(&lis3dh_i2c_mutex);
		return -EINVAL;
	} else if (len >= C_I2C_FIFO_SIZE) {
		pr_debug(" length %d exceeds %d\n", len, C_I2C_FIFO_SIZE);
			mutex_unlock(&lis3dh_i2c_mutex);
		return -EINVAL;
	}

	num = 0;
	buf[num++] = addr;
	for (idx = 0; idx < len; idx++)
		buf[num++] = data[idx];

	err = i2c_master_send(client, buf, num);
	if (err < 0) {
		pr_debug("send command error!!\n");
			mutex_unlock(&lis3dh_i2c_mutex);
		return -EFAULT;
	}

	mutex_unlock(&lis3dh_i2c_mutex);
	return err;
}
/*----------------------------------------------------------------------------*/

static void dumpReg(struct i2c_client *client)
{
	int i = 0;
	u8 addr = 0x20;
	u8 regdata = 0;

	for (i = 0; i < 3; i++) {
		lis_i2c_read_block(client, addr, &regdata, 1);
		pr_debug("Reg addr=%x regdata=%x\n", addr, regdata);
		addr++;
	}
}
/*--------------------ADXL power control function----------------------------------*/
static void LIS3DH_power(struct acc_hw *hw, unsigned int on)
{
}
/*----------------------------------------------------------------------------*/
static int LIS3DH_SetDataResolution(struct lis3dh_i2c_data *obj)
{
	int err;
	u8 dat, reso;

	err = lis_i2c_read_block(obj->client, LIS3DH_REG_CTL_REG4, &dat, 0x01);
	if (err < 0) {
		pr_debug("write data format fail!!\n");
		return err;
	}

	/* the data_reso is combined by 3 bits: {FULL_RES, DATA_RANGE}*/
	reso = (dat & 0x30)>>4;
	if (reso >= 0x3)
		reso = 0x2;


	if (reso < ARRAY_SIZE(lis3dh_data_resolution)) {
		obj->reso = &lis3dh_data_resolution[reso];
		return 0;
	} else
		return -EINVAL;
}
/*----------------------------------------------------------------------------*/
/* Match before touching shared state or writing any configuration. */
static int a83_acc_identify(struct i2c_client *client, enum acc_part *part)
{
	u8 id, expected;
	int ret, i;

	if (of_device_is_compatible(client->dev.of_node, "oppo,a83-lis2ds12")) {
		*part = PART_LIS2DS12;
		expected = 0x43;
	} else if (of_device_is_compatible(client->dev.of_node, "oppo,a83-kx023")) {
		*part = PART_KX023;
		expected = 0x15;
	} else {
		expected = 0x33;
	}

	for (i = 0; i < 3; i++) {
		ret = lis_i2c_read_block(client, 0x0f, &id, 1);
		if (!ret && id == expected)
			return 0;
		/* Allow the typical 10 ms KX023 power-up time across retries. */
		if (*part == PART_KX023)
			usleep_range(5000, 6000);
		else
			usleep_range(1000, 1500);
	}
	return -ENODEV;
}

#define LIS2DS12_CTRL1        0x20
#define LIS2DS12_CTRL2        0x21
#define LIS2DS12_STATUS       0x27
#define LIS2DS12_OUT_X_L      0x28
#define LIS2DS12_SOFT_RESET   0x40
#define LIS2DS12_IF_ADD_INC   0x04
#define LIS2DS12_DRDY         0x01
#define LIS2DS12_FS_4G        0x08
#define LIS2DS12_BDU          0x01
#define LIS2DS12_STANDBY      (LIS2DS12_FS_4G | LIS2DS12_BDU)
#define LIS2DS12_HR_100HZ     0x40
#define LIS2DS12_HR_200HZ     0x50

static int lis2ds12_wait(struct i2c_client *c, u8 reg, u8 mask, u8 expected)
{
	int i, ret;
	u8 value;

	for (i = 0; i < 30; i++) {
		usleep_range(1000, 1500);
		ret = lis_i2c_read_block(c, reg, &value, 1);
		if (ret)
			return ret;
		if ((value & mask) == expected)
			return 0;
	}
	return -ETIMEDOUT;
}

static int a83_acc_write_checked(struct i2c_client *c, u8 reg, u8 value)
{
	u8 actual;
	int ret = i2c_smbus_write_byte_data(c, reg, value);

	if (ret)
		return ret;
	ret = lis_i2c_read_block(c, reg, &actual, 1);
	if (ret)
		return ret;
	return actual == value ? 0 : -EIO;
}

/* Only reset at probe/reinitialization, never on an ordinary rate change. */
static int lis2ds12_init(struct i2c_client *c)
{
	int ret;

	ret = i2c_smbus_write_byte_data(c, LIS2DS12_CTRL2, LIS2DS12_SOFT_RESET);
	if (ret)
		return ret;
	sensor_power = false;
	ret = lis2ds12_wait(c, LIS2DS12_CTRL2, LIS2DS12_SOFT_RESET, 0);
	if (ret)
		return ret;
	return a83_acc_write_checked(c, LIS2DS12_CTRL2, LIS2DS12_IF_ADD_INC);
}

static int lis2ds12_config(struct i2c_client *c, u8 odr)
{
	u8 discard[6];
	int ret;

	if (!odr)
		return a83_acc_write_checked(c, LIS2DS12_CTRL1, LIS2DS12_STANDBY);

	if (!sensor_power) {
		/* Drain any data held by BDU before restarting conversions. */
		ret = lis_i2c_read_block(c, LIS2DS12_OUT_X_L, discard, sizeof(discard));
		if (ret)
			return ret;
	}
	ret = a83_acc_write_checked(c, LIS2DS12_CTRL1, LIS2DS12_STANDBY | odr);
	if (!ret && !sensor_power)
		ret = lis2ds12_wait(c, LIS2DS12_STATUS, LIS2DS12_DRDY, LIS2DS12_DRDY);
	if (ret && !sensor_power)
		i2c_smbus_write_byte_data(c, LIS2DS12_CTRL1, LIS2DS12_STANDBY);
	return ret;
}

/*
 * ST LIS2DS12 (AN4748, ST Linux IIO lis2ds12_update_event_functions):
 * both logical sensors share STEP_CNT_ON. A.40 uses 4 g, threshold 14
 * and PEDO_DEB_REG 0x5f. Register 0x3f is CTRL2 in the advanced bank.
 */
#define LIS2_STEP_MINTHS	0x3a
#define LIS2_STEP_LOW		0x3b
#define LIS2_FUNC_CTRL		0x3f
#define LIS2_STEP_DETECT	BIT(0)
#define LIS2_STEP_COUNT		BIT(1)
#define LIS2_STEP_ODR		0x20	/* 25 Hz high resolution */

static int lis2_step_init(struct i2c_client *c)
{
	int ret, restore;

	ret = a83_acc_write_checked(c, LIS2_STEP_MINTHS, BIT(6) | 14);
	if (ret)
		return ret;
	ret = i2c_smbus_write_byte_data(c, LIS2DS12_CTRL2,
					LIS2DS12_IF_ADD_INC | BIT(4));
	if (ret)
		return ret;
	ret = a83_acc_write_checked(c, 0x2b, 0x5f);
	restore = i2c_smbus_write_byte_data(c, LIS2_FUNC_CTRL, LIS2DS12_IF_ADD_INC);
	if (ret || restore)
		return ret ? ret : restore;
	return a83_acc_write_checked(c, LIS2_FUNC_CTRL, 0);
}

static int lis2_step_read(struct lis3dh_i2c_data *obj, u16 *raw)
{
	u8 buf[2];
	int ret = lis_i2c_read_block(obj->client, LIS2_STEP_LOW, buf, 2);

	if (!ret)
		*raw = buf[0] | (buf[1] << 8);
	return ret;
}

/* Called under lis3dh_op_mutex. A.40 consumes one event per SYN_REPORT. */
static int lis2_step_sample(struct lis3dh_i2c_data *obj)
{
	u16 raw, delta;
	int ret = lis2_step_read(obj, &raw);

	if (ret)
		return ret;
	delta = raw - obj->step_last;
	obj->step_last = raw;
	if (delta && (obj->step_mask & LIS2_STEP_COUNT)) {
		obj->step_total += delta;
		input_report_abs(obj->motion_input, ABS_X, obj->step_total);
		input_sync(obj->motion_input);
	}
	/* Never replay a suspend interval as a burst of current footsteps. */
	if ((obj->step_mask & LIS2_STEP_DETECT) && delta <= 8) {
		while (delta--) {
			input_report_rel(obj->motion_input, REL_Y, 1);
			input_sync(obj->motion_input);
		}
	}
	return 0;
}

static void lis2_step_poll(struct work_struct *work)
{
	struct lis3dh_i2c_data *obj = container_of(to_delayed_work(work),
						struct lis3dh_i2c_data, step_work);

	mutex_lock(&lis3dh_op_mutex);
	if (obj->step_mask && !sensor_suspend) {
		if (lis2_step_sample(obj))
			dev_warn_ratelimited(&obj->client->dev, "step read failed\n");
		queue_delayed_work(system_freezable_wq, &obj->step_work,
			msecs_to_jiffies(obj->step_mask & LIS2_STEP_DETECT ? 120 : 500));
	}
	mutex_unlock(&lis3dh_op_mutex);
}

static int lis2_step_enable(struct lis3dh_i2c_data *obj, int handle, bool enable)
{
	struct i2c_client *c = obj->client;
	u8 bit, next;
	int ret;

	if (handle != 17 && handle != 18)
		return enable ? -EOPNOTSUPP : 0;
	bit = handle == 17 ? LIS2_STEP_DETECT : LIS2_STEP_COUNT;
	next = enable ? obj->step_mask | bit : obj->step_mask & ~bit;
	if (next == obj->step_mask)
		return 0;
	if (sensor_suspend)
		return -EBUSY;

	if (!obj->step_mask) {
		if (!sensor_power) {
			ret = a83_acc_write_checked(c, LIS2DS12_CTRL1,
						    LIS2DS12_STANDBY | LIS2_STEP_ODR);
			if (ret)
				return ret;
		}
		ret = a83_acc_write_checked(c, LIS2_FUNC_CTRL, BIT(0));
		if (!ret)
			ret = lis2_step_read(obj, &obj->step_last);
		if (ret) {
			i2c_smbus_write_byte_data(c, LIS2_FUNC_CTRL, 0);
			if (!sensor_power)
				lis2ds12_config(c, 0);
			return ret;
		}
	} else {
		ret = lis2_step_sample(obj);
		if (ret && enable)
			return ret;
	}
	if (!next) {
		ret = a83_acc_write_checked(c, LIS2_FUNC_CTRL, 0);
		if (ret)
			return ret;
		cancel_delayed_work(&obj->step_work);
		obj->step_mask = 0;
		return sensor_power ? 0 : lis2ds12_config(c, 0);
	}
	obj->step_mask = next;
	if (enable && bit == LIS2_STEP_COUNT) {
		/* Force an initial event even for zero or a repeated subscription. */
		input_abs_set_val(obj->motion_input, ABS_X, -1);
		input_report_abs(obj->motion_input, ABS_X, obj->step_total);
		input_sync(obj->motion_input);
	}
	mod_delayed_work(system_freezable_wq, &obj->step_work, msecs_to_jiffies(120));
	return 0;
}

#define KX023_XOUT_L     0x06
#define KX023_CNTL1      0x18
#define KX023_ODCNTL     0x1b
#define KX023_PC1        0x80
#define KX023_RES        0x40
#define KX023_ODR_50HZ   0x02
#define KX023_ODR_100HZ  0x03
#define KX023_ODR_200HZ  0x04

/* Polling only: high resolution, +/-2g, no unhandled wake interrupt. */
static int kx023_config(struct i2c_client *c, u8 odr)
{
	u8 ctrl, rate;
	int ret, startup_us;

	switch (odr) {
	case 0:
		startup_us = 0;
		break;
	case KX023_ODR_50HZ:
		startup_us = 22000;
		break;
	case KX023_ODR_100HZ:
		startup_us = 12000;
		break;
	case KX023_ODR_200HZ:
		startup_us = 7000;
		break;
	default:
		return -EINVAL;
	}

	ret = lis_i2c_read_block(c, KX023_CNTL1, &ctrl, 1);
	if (ret)
		return ret;
	if (odr && sensor_power && ctrl == (KX023_PC1 | KX023_RES)) {
		ret = lis_i2c_read_block(c, KX023_ODCNTL, &rate, 1);
		if (ret || rate == odr)
			return ret;
	}

	/* PC1 must be clear before changing RES, range or filter settings. */
	sensor_power = false;
	if (ctrl & KX023_PC1) {
		ret = a83_acc_write_checked(c, KX023_CNTL1, ctrl & ~KX023_PC1);
		if (ret)
			return ret;
	}
	ret = a83_acc_write_checked(c, KX023_CNTL1, KX023_RES);
	if (ret || !odr)
		return ret;
	ret = a83_acc_write_checked(c, KX023_ODCNTL, odr);
	if (ret)
		return ret;
	ret = a83_acc_write_checked(c, KX023_CNTL1, KX023_PC1 | KX023_RES);
	if (ret) {
		i2c_smbus_write_byte_data(c, KX023_CNTL1, KX023_RES);
		return ret;
	}

	/* KX023-1025 Rev. 12, p.9: PC1 to first valid output. */
	usleep_range(startup_us, startup_us + 1000);
	return 0;
}

static int a83_acc_config(struct lis3dh_i2c_data *obj, bool on)
{
	struct i2c_client *c = obj->client;
	int ret;

	if (obj->part == PART_LIS2DS12)
		ret = obj->step_mask ?
			a83_acc_write_checked(c, LIS2DS12_CTRL1, LIS2DS12_STANDBY |
					      (on ? obj->odr : LIS2_STEP_ODR)) :
			lis2ds12_config(c, on ? obj->odr : 0);
	else
		ret = kx023_config(c, on ? obj->odr : 0);
	if (!ret)
		sensor_power = on;
	return ret;
}

static int LIS3DH_ReadData(struct i2c_client *client, s16 data[LIS3DH_AXES_NUM])
{
	struct lis3dh_i2c_data *priv = i2c_get_clientdata(client);
	u8 buf[LIS3DH_DATA_LEN] = {0};
	int err = 0;

	if (priv->part != PART_LIS3DH) {
		int i;
		u8 reg = priv->part == PART_KX023 ? KX023_XOUT_L : LIS2DS12_OUT_X_L;

		err = lis_i2c_read_block(client, reg, buf, 6);
		if (err)
			return err;
		for (i = 0; i < 3; i++) {
			data[i] = (s16)(buf[2 * i] | (buf[2 * i + 1] << 8));
			/* A.40 uses signed bits [15:2] at +/-4g (2048 LSB/g). */
			if (priv->part == PART_LIS2DS12)
				data[i] >>= 2;
		}
		return 0;
	}

	if (client == NULL)
		err = -EINVAL;
	else {
		if ((lis_i2c_read_block(client, LIS3DH_REG_OUT_X, buf, 0x01)) < 0) {
			pr_debug("read  G sensor data register err!\n");
			return -1;
		}
		if ((lis_i2c_read_block(client, LIS3DH_REG_OUT_X+1, &buf[1], 0x01)) < 0) {
			pr_debug("read  G sensor data register err!\n");
			return -1;
		}

		data[LIS3DH_AXIS_X] = (s16)((buf[0]+(buf[1]<<8))>>4);
		if ((lis_i2c_read_block(client, LIS3DH_REG_OUT_Y, &buf[2], 0x01)) < 0) {
			pr_debug("read  G sensor data register err!\n");
			return -1;
		}
		if ((lis_i2c_read_block(client, LIS3DH_REG_OUT_Y+1, &buf[3], 0x01)) < 0) {
			pr_debug("read  G sensor data register err!\n");
			return -1;
		}

		data[LIS3DH_AXIS_Y] = (s16)((s16)(buf[2] + (buf[3]<<8))>>4);
		if ((lis_i2c_read_block(client, LIS3DH_REG_OUT_Z, &buf[4], 0x01)) < 0) {
			pr_debug("read  G sensor data register err!\n");
			return -1;
		}

		if ((lis_i2c_read_block(client, LIS3DH_REG_OUT_Z+1, &buf[5], 0x01)) < 0) {
			pr_debug("read  G sensor data register err!\n");
			return -1;
		}

		data[LIS3DH_AXIS_Z] = (s16)((buf[4]+(buf[5]<<8))>>4);
		/* pr_debug("[%08X %08X %08X %08x %08x %08x]\n",buf[0],buf[1],buf[2],buf[3],buf[4],buf[5]); */
		data[LIS3DH_AXIS_X] &= 0xfff;
		data[LIS3DH_AXIS_Y] &= 0xfff;
		data[LIS3DH_AXIS_Z] &= 0xfff;


		if (atomic_read(&priv->trace) & ADX_TRC_RAWDATA)
			pr_debug("[%08X %08X %08X] => [%5d %5d %5d]\n", data[LIS3DH_AXIS_X], data[LIS3DH_AXIS_Y],
									data[LIS3DH_AXIS_Z], data[LIS3DH_AXIS_X],
									data[LIS3DH_AXIS_Y], data[LIS3DH_AXIS_Z]);

		if (data[LIS3DH_AXIS_X]&0x800) {
			data[LIS3DH_AXIS_X] = ~data[LIS3DH_AXIS_X];
			data[LIS3DH_AXIS_X] &= 0xfff;
			data[LIS3DH_AXIS_X] += 1;
			data[LIS3DH_AXIS_X] = -data[LIS3DH_AXIS_X];
		}
		if (data[LIS3DH_AXIS_Y]&0x800) {
			data[LIS3DH_AXIS_Y] = ~data[LIS3DH_AXIS_Y];
			data[LIS3DH_AXIS_Y] &= 0xfff;
			data[LIS3DH_AXIS_Y] += 1;
			data[LIS3DH_AXIS_Y] = -data[LIS3DH_AXIS_Y];
		}
		if (data[LIS3DH_AXIS_Z]&0x800) {
			data[LIS3DH_AXIS_Z] = ~data[LIS3DH_AXIS_Z];
			data[LIS3DH_AXIS_Z] &= 0xfff;
			data[LIS3DH_AXIS_Z] += 1;
			data[LIS3DH_AXIS_Z] = -data[LIS3DH_AXIS_Z];
		}

		if (atomic_read(&priv->trace) & ADX_TRC_RAWDATA) {
			pr_debug("[%08X %08X %08X] => [%5d %5d %5d] after\n", data[LIS3DH_AXIS_X], data[LIS3DH_AXIS_Y],
									data[LIS3DH_AXIS_Z], data[LIS3DH_AXIS_X],
									data[LIS3DH_AXIS_Y], data[LIS3DH_AXIS_Z]);
		}

#ifdef CONFIG_LIS3DH_LOWPASS
		if (atomic_read(&priv->filter)) {
			if (atomic_read(&priv->fir_en) && !atomic_read(&priv->suspend)) {
				int idx, firlen = atomic_read(&priv->firlen);

				if (priv->fir.num < firlen) {
					priv->fir.raw[priv->fir.num][LIS3DH_AXIS_X] = data[LIS3DH_AXIS_X];
					priv->fir.raw[priv->fir.num][LIS3DH_AXIS_Y] = data[LIS3DH_AXIS_Y];
					priv->fir.raw[priv->fir.num][LIS3DH_AXIS_Z] = data[LIS3DH_AXIS_Z];
					priv->fir.sum[LIS3DH_AXIS_X] += data[LIS3DH_AXIS_X];
					priv->fir.sum[LIS3DH_AXIS_Y] += data[LIS3DH_AXIS_Y];
					priv->fir.sum[LIS3DH_AXIS_Z] += data[LIS3DH_AXIS_Z];
					if (atomic_read(&priv->trace) & ADX_TRC_FILTER) {
						pr_debug("add [%2d] [%5d %5d %5d] => [%5d %5d %5d]\n", priv->fir.num,
							priv->fir.raw[priv->fir.num][LIS3DH_AXIS_X],
							priv->fir.raw[priv->fir.num][LIS3DH_AXIS_Y],
							priv->fir.raw[priv->fir.num][LIS3DH_AXIS_Z],
							priv->fir.sum[LIS3DH_AXIS_X], priv->fir.sum[LIS3DH_AXIS_Y],
							priv->fir.sum[LIS3DH_AXIS_Z]);
					}
					priv->fir.num++;
					priv->fir.idx++;
				} else {
					idx = priv->fir.idx % firlen;
					priv->fir.sum[LIS3DH_AXIS_X] -= priv->fir.raw[idx][LIS3DH_AXIS_X];
					priv->fir.sum[LIS3DH_AXIS_Y] -= priv->fir.raw[idx][LIS3DH_AXIS_Y];
					priv->fir.sum[LIS3DH_AXIS_Z] -= priv->fir.raw[idx][LIS3DH_AXIS_Z];
					priv->fir.raw[idx][LIS3DH_AXIS_X] = data[LIS3DH_AXIS_X];
					priv->fir.raw[idx][LIS3DH_AXIS_Y] = data[LIS3DH_AXIS_Y];
					priv->fir.raw[idx][LIS3DH_AXIS_Z] = data[LIS3DH_AXIS_Z];
					priv->fir.sum[LIS3DH_AXIS_X] += data[LIS3DH_AXIS_X];
					priv->fir.sum[LIS3DH_AXIS_Y] += data[LIS3DH_AXIS_Y];
					priv->fir.sum[LIS3DH_AXIS_Z] += data[LIS3DH_AXIS_Z];
					priv->fir.idx++;
					data[LIS3DH_AXIS_X] = priv->fir.sum[LIS3DH_AXIS_X]/firlen;
					data[LIS3DH_AXIS_Y] = priv->fir.sum[LIS3DH_AXIS_Y]/firlen;
					data[LIS3DH_AXIS_Z] = priv->fir.sum[LIS3DH_AXIS_Z]/firlen;
					if (atomic_read(&priv->trace) & ADX_TRC_FILTER) {
						pr_debug("add [%2d] [%5d %5d %5d] => [%5d %5d %5d] : [%5d %5d %5d]\n",
										idx, priv->fir.raw[idx][LIS3DH_AXIS_X],
										priv->fir.raw[idx][LIS3DH_AXIS_Y],
										priv->fir.raw[idx][LIS3DH_AXIS_Z],
										priv->fir.sum[LIS3DH_AXIS_X],
										priv->fir.sum[LIS3DH_AXIS_Y],
										priv->fir.sum[LIS3DH_AXIS_Z],
										data[LIS3DH_AXIS_X],
										data[LIS3DH_AXIS_Y],
										data[LIS3DH_AXIS_Z]);
					}
				}
			}
		}
#endif
	}

	return err;
}
/*----------------------------------------------------------------------------*/
#if 0
static int LIS3DH_ReadOffset(struct i2c_client *client, s8 ofs[LIS3DH_AXES_NUM])
{
	int err;

	return err;
}
#endif
/*----------------------------------------------------------------------------*/
static int LIS3DH_ResetCalibration(struct i2c_client *client)
{
	struct lis3dh_i2c_data *obj = i2c_get_clientdata(client);

	memset(obj->cali_sw, 0x00, sizeof(obj->cali_sw));
	return 0;
}
/*----------------------------------------------------------------------------*/
static int LIS3DH_ReadCalibration(struct i2c_client *client, int dat[LIS3DH_AXES_NUM])
{
	struct lis3dh_i2c_data *obj = i2c_get_clientdata(client);

	dat[obj->cvt.map[LIS3DH_AXIS_X]] = obj->cvt.sign[LIS3DH_AXIS_X] * obj->cali_sw[LIS3DH_AXIS_X];
	dat[obj->cvt.map[LIS3DH_AXIS_Y]] = obj->cvt.sign[LIS3DH_AXIS_Y] * obj->cali_sw[LIS3DH_AXIS_Y];
	dat[obj->cvt.map[LIS3DH_AXIS_Z]] = obj->cvt.sign[LIS3DH_AXIS_Z] * obj->cali_sw[LIS3DH_AXIS_Z];

	return 0;
}
/*----------------------------------------------------------------------------*/
#if 0
static int LIS3DH_ReadCalibrationEx(struct i2c_client *client, int act[LIS3DH_AXES_NUM], int raw[LIS3DH_AXES_NUM])
{

	struct lis3dh_i2c_data *obj = i2c_get_clientdata(client);
	int err;
	int mul;

	err = LIS3DH_ReadOffset(client, obj->offset);
	if (err) {
		pr_debug("read offset fail, %d\n", err);
		return err;
	}

	mul = obj->reso->sensitivity/lis3dh_offset_resolution.sensitivity;
	raw[LIS3DH_AXIS_X] = obj->offset[LIS3DH_AXIS_X] * mul + obj->cali_sw[LIS3DH_AXIS_X];
	raw[LIS3DH_AXIS_Y] = obj->offset[LIS3DH_AXIS_Y] * mul + obj->cali_sw[LIS3DH_AXIS_Y];
	raw[LIS3DH_AXIS_Z] = obj->offset[LIS3DH_AXIS_Z] * mul + obj->cali_sw[LIS3DH_AXIS_Z];

	act[obj->cvt.map[LIS3DH_AXIS_X]] = obj->cvt.sign[LIS3DH_AXIS_X] * raw[LIS3DH_AXIS_X];
	act[obj->cvt.map[LIS3DH_AXIS_Y]] = obj->cvt.sign[LIS3DH_AXIS_Y] * raw[LIS3DH_AXIS_Y];
	act[obj->cvt.map[LIS3DH_AXIS_Z]] = obj->cvt.sign[LIS3DH_AXIS_Z] * raw[LIS3DH_AXIS_Z];

	return 0;
}
#endif
/*----------------------------------------------------------------------------*/
static int LIS3DH_WriteCalibration(struct i2c_client *client, int dat[LIS3DH_AXES_NUM])
{
	struct lis3dh_i2c_data *obj = i2c_get_clientdata(client);
	int err = 0;
	/* int cali[LIS3DH_AXES_NUM]; */

	if (!obj || !dat) {
		pr_debug("null ptr!!\n");
		err = -EINVAL;
	} else {
		s16 cali[LIS3DH_AXES_NUM];

		cali[obj->cvt.map[LIS3DH_AXIS_X]] = obj->cvt.sign[LIS3DH_AXIS_X] * obj->cali_sw[LIS3DH_AXIS_X];
		cali[obj->cvt.map[LIS3DH_AXIS_Y]] = obj->cvt.sign[LIS3DH_AXIS_Y] * obj->cali_sw[LIS3DH_AXIS_Y];
		cali[obj->cvt.map[LIS3DH_AXIS_Z]] = obj->cvt.sign[LIS3DH_AXIS_Z] * obj->cali_sw[LIS3DH_AXIS_Z];
		cali[LIS3DH_AXIS_X] += dat[LIS3DH_AXIS_X];
		cali[LIS3DH_AXIS_Y] += dat[LIS3DH_AXIS_Y];
		cali[LIS3DH_AXIS_Z] += dat[LIS3DH_AXIS_Z];

		obj->cali_sw[LIS3DH_AXIS_X] += obj->cvt.sign[LIS3DH_AXIS_X] * dat[obj->cvt.map[LIS3DH_AXIS_X]];
		obj->cali_sw[LIS3DH_AXIS_Y] += obj->cvt.sign[LIS3DH_AXIS_Y] * dat[obj->cvt.map[LIS3DH_AXIS_Y]];
		obj->cali_sw[LIS3DH_AXIS_Z] += obj->cvt.sign[LIS3DH_AXIS_Z] * dat[obj->cvt.map[LIS3DH_AXIS_Z]];
	}

	return err;
}
/*----------------------------------------------------------------------------*/
#if 0
static int LIS3DH_CheckDeviceID(struct i2c_client *client)
{
	u8 databuf[10];
	int res = 0;

	memset(databuf, 0, sizeof(u8) * 10);
	databuf[0] = LIS3DH_REG_DEVID;

	res = i2c_master_send(client, databuf, 0x1);
	if (res <= 0)
		goto exit_LIS3DH_CheckDeviceID;

	udelay(500);

	databuf[0] = 0x0;
	res = i2c_master_recv(client, databuf, 0x01);
	if (res <= 0)
		goto exit_LIS3DH_CheckDeviceID;


	if (databuf[0] != LIS3DH_FIXED_DEVID)
		return LIS3DH_ERR_IDENTIFICATION;

exit_LIS3DH_CheckDeviceID:
	if (res <= 0)
		return LIS3DH_ERR_I2C;

	return LIS3DH_SUCCESS;
}
#endif
/*----------------------------------------------------------------------------*/
static int LIS3DH_SetPowerMode(struct i2c_client *client, bool enable)
{
	u8 databuf[2];
	int res = 0;
	u8 addr = LIS3DH_REG_CTL_REG1;
	struct lis3dh_i2c_data *obj = i2c_get_clientdata(client);

	/* pr_debug("enter Sensor power status is sensor_power = %d\n",sensor_power); */

	if (obj->part != PART_LIS3DH)
		return a83_acc_config(obj, enable);

	if (enable == sensor_power) {
		pr_debug("Sensor power status is newest!\n");
		return LIS3DH_SUCCESS;
	}

	if ((lis_i2c_read_block(client, addr, databuf, 0x01)) < 0) {
		pr_debug("read power ctl register err!\n");
		return LIS3DH_ERR_I2C;
	}

	if (enable)
		databuf[0] &= ~LIS3DH_MEASURE_MODE;
	else
		databuf[0] |= LIS3DH_MEASURE_MODE;

	res = lis_i2c_write_block(client, LIS3DH_REG_CTL_REG1, databuf, 0x1);

	if (res <= 0) {
		pr_debug("set power mode failed!\n");
		return LIS3DH_ERR_I2C;
	} else if (atomic_read(&obj->trace) & ADX_TRC_INFO)
		pr_debug("set power mode ok %d!\n", databuf[1]);

	sensor_power = enable;
	/* pr_debug("leave Sensor power status is sensor_power = %d\n",sensor_power); */
	return LIS3DH_SUCCESS;
}
/*----------------------------------------------------------------------------*/
static int LIS3DH_SetDataFormat(struct i2c_client *client, u8 dataformat)
{
	struct lis3dh_i2c_data *obj = i2c_get_clientdata(client);
	u8 databuf[10];
	u8 addr = LIS3DH_REG_CTL_REG4;
	int res = 0;

	memset(databuf, 0, sizeof(u8) * 10);

	if ((lis_i2c_read_block(client, addr, databuf, 0x01)) < 0) {
		pr_debug("read reg_ctl_reg1 register err!\n");
		return LIS3DH_ERR_I2C;
	}

	databuf[0] &= ~0x30;
	databuf[0] |= dataformat;

	res = lis_i2c_write_block(client, LIS3DH_REG_CTL_REG4, databuf, 0x1);

	if (res < 0)
		return LIS3DH_ERR_I2C;

	return LIS3DH_SetDataResolution(obj);
}
/*----------------------------------------------------------------------------*/
static int LIS3DH_SetBWRate(struct i2c_client *client, u8 bwrate)
{
	u8 databuf[10];
	u8 addr = LIS3DH_REG_CTL_REG1;
	int res = 0;

	memset(databuf, 0, sizeof(u8) * 10);

	if ((lis_i2c_read_block(client, addr, databuf, 0x01)) < 0) {
		pr_debug("read reg_ctl_reg1 register err!\n");
		return LIS3DH_ERR_I2C;
	}

	databuf[0] &= ~0xF0;
	databuf[0] |= bwrate;

	res = lis_i2c_write_block(client, LIS3DH_REG_CTL_REG1, databuf, 0x1);

	if (res < 0)
		return LIS3DH_ERR_I2C;

	return LIS3DH_SUCCESS;
}

/* enalbe data ready interrupt */
static int LIS3DH_SetIntEnable(struct i2c_client *client, u8 intenable)
{
	u8 databuf[2];
	u8 addr = LIS3DH_REG_CTL_REG3;
	int res = 0;

	memset(databuf, 0, sizeof(u8) * 2);

	if ((lis_i2c_read_block(client, addr, databuf, 0x01)) < 0) {
		pr_debug("read reg_ctl_reg1 register err!\n");
		return LIS3DH_ERR_I2C;
	}

	databuf[0] = 0x00;

	res = lis_i2c_write_block(client, LIS3DH_REG_CTL_REG3, databuf, 0x01);
	if (res < 0)
		return LIS3DH_ERR_I2C;

	return LIS3DH_SUCCESS;
}

static int LIS3DH_Init(struct i2c_client *client, int reset_cali)
{
	struct lis3dh_i2c_data *obj = i2c_get_clientdata(client);
	int res = 0;
	u8 databuf[2] = {0, 0};

#if 0
	res = LIS3DH_CheckDeviceID(client);
	if (res != LIS3DH_SUCCESS)
		return res;
#endif

	if (obj->part != PART_LIS3DH) {
		if (obj->part == PART_LIS2DS12) {
			if (obj->step_mask)
				return -EBUSY;
			res = lis2ds12_init(client);
			if (!res && obj->motion_misc.this_device)
				res = lis2_step_init(client);
			if (res)
				return res;
		}
		obj->reso = obj->part == PART_KX023 ?
			&kx023_resolution : &lis2ds12_resolution;
		gsensor_gain.x = gsensor_gain.y = gsensor_gain.z = obj->reso->sensitivity;
		if (reset_cali)
			LIS3DH_ResetCalibration(client);
		return a83_acc_config(obj, enable_status);
	}

	/* first clear reg1 */
	databuf[0] = 0x0f;
	res = lis_i2c_write_block(client, LIS3DH_REG_CTL_REG1, databuf, 0x01);
	if (res < 0) {
		pr_debug("LIS3DH_Init step 1!\n");
		return res;
	}

	res = LIS3DH_SetBWRate(client, LIS3DH_BW_100HZ);
	if (res < 0) {
		pr_debug("LIS3DH_Init step 2!\n");
		return res;
	}

	res = LIS3DH_SetDataFormat(client, LIS3DH_RANGE_2G);
	if (res < 0) {
		pr_debug("LIS3DH_Init step 3!\n");
		return res;
	}
	gsensor_gain.x = gsensor_gain.y = gsensor_gain.z = obj->reso->sensitivity;

	res = LIS3DH_SetIntEnable(client, false);
	if (res < 0) {
		pr_debug("LIS3DH_Init step 4!\n");
		return res;
	}

	res = LIS3DH_SetPowerMode(client, enable_status);
	if (res < 0) {
		pr_debug("LIS3DH_Init step 5!\n");
		return res;
	}

	/* reset calibration only in power on */
	if (reset_cali != 0) {
		res = LIS3DH_ResetCalibration(client);
		if (res < 0)
			return res;
	}

#ifdef CONFIG_LIS3DH_LOWPASS
	memset(&obj->fir, 0x00, sizeof(obj->fir));
#endif

	return LIS3DH_SUCCESS;
}
/*----------------------------------------------------------------------------*/
static int LIS3DH_ReadChipInfo(struct i2c_client *client, char *buf, int bufsize)
{
	u8 databuf[10];

	memset(databuf, 0, sizeof(u8) * 10);

	if ((buf == NULL) || (bufsize <= 30))
		return -1;

	if (client == NULL) {
		*buf = 0;
		return -2;
	}

	sprintf(buf, "%s Chip", acc_names[obj_i2c_data->part]);
	return 0;
}
/*----------------------------------------------------------------------------*/
static int LIS3DH_ReadSensorData(struct i2c_client *client, char *buf, int bufsize)
{
	struct lis3dh_i2c_data *obj = (struct lis3dh_i2c_data *)i2c_get_clientdata(client);
	u8 databuf[20];
	int acc[LIS3DH_AXES_NUM];
	int res = 0;

	memset(databuf, 0, sizeof(u8) * 10);

	if (buf == NULL)
		return -1;

	if (client == NULL) {
		*buf = 0;
		return -2;
	}

	*buf = 0;
	if (sensor_suspend == 1)
		return -EAGAIN;
#if 0
	if (sensor_power == FALSE) {
		res = LIS3DH_SetPowerMode(client, true);
		if (res)
			pr_debug("Power on lis3dh error %d!\n", res);
		msleep(20);
	}
#endif
	res = LIS3DH_ReadData(client, obj->data);
	if (!res) {
		obj->data[LIS3DH_AXIS_X] += obj->cali_sw[LIS3DH_AXIS_X];
		obj->data[LIS3DH_AXIS_Y] += obj->cali_sw[LIS3DH_AXIS_Y];
		obj->data[LIS3DH_AXIS_Z] += obj->cali_sw[LIS3DH_AXIS_Z];

		/* remap coordinate */
		acc[obj->cvt.map[LIS3DH_AXIS_X]] = obj->cvt.sign[LIS3DH_AXIS_X] * obj->data[LIS3DH_AXIS_X];
		acc[obj->cvt.map[LIS3DH_AXIS_Y]] = obj->cvt.sign[LIS3DH_AXIS_Y] * obj->data[LIS3DH_AXIS_Y];
		acc[obj->cvt.map[LIS3DH_AXIS_Z]] = obj->cvt.sign[LIS3DH_AXIS_Z] * obj->data[LIS3DH_AXIS_Z];

		/* pr_debug("Mapped gsensor data: %d, %d, %d!\n", acc[LIS3DH_AXIS_X], acc[LIS3DH_AXIS_Y],
		 * acc[LIS3DH_AXIS_Z]);
		 */

		/* Out put the mg */
		acc[LIS3DH_AXIS_X] = acc[LIS3DH_AXIS_X] * GRAVITY_EARTH_1000 / obj->reso->sensitivity;
		acc[LIS3DH_AXIS_Y] = acc[LIS3DH_AXIS_Y] * GRAVITY_EARTH_1000 / obj->reso->sensitivity;
		acc[LIS3DH_AXIS_Z] = acc[LIS3DH_AXIS_Z] * GRAVITY_EARTH_1000 / obj->reso->sensitivity;

		sprintf(buf, "%04x %04x %04x", acc[LIS3DH_AXIS_X], acc[LIS3DH_AXIS_Y], acc[LIS3DH_AXIS_Z]);
		if (atomic_read(&obj->trace) & ADX_TRC_IOCTL) {
			pr_debug("gsensor data: %s!\n", buf);
			dumpReg(client);
		}
	} else {
		pr_debug("I2C error: ret value=%d", res);
		return -3;
	}

	return 0;
}
/*----------------------------------------------------------------------------*/
static int LIS3DH_ReadRawData(struct i2c_client *client, char *buf)
{
	struct lis3dh_i2c_data *obj = (struct lis3dh_i2c_data *)i2c_get_clientdata(client);
	int res = 0;

	if (!buf || !client)
		return -EINVAL;

	res = LIS3DH_ReadData(client, obj->data);
	if (!res)
		sprintf(buf, "%04x %04x %04x", obj->data[LIS3DH_AXIS_X],
			obj->data[LIS3DH_AXIS_Y], obj->data[LIS3DH_AXIS_Z]);
	else {
		pr_debug("I2C error: ret value=%d", res);
		return -EIO;
	}

	return 0;
}

/*----------------------------------------------------------------------------*/
static ssize_t show_chipinfo_value(struct device_driver *ddri, char *buf)
{
	struct i2c_client *client = lis3dh_i2c_client;
	char strbuf[LIS3DH_BUFSIZE];

	if (client == NULL) {
		pr_debug("i2c client is null!!\n");
		return 0;
	}

	LIS3DH_ReadChipInfo(client, strbuf, LIS3DH_BUFSIZE);
	return snprintf(buf, PAGE_SIZE, "%s\n", strbuf);
}
/*----------------------------------------------------------------------------*/
static ssize_t show_sensordata_value(struct device_driver *ddri, char *buf)
{
	struct i2c_client *client = lis3dh_i2c_client;
	char strbuf[LIS3DH_BUFSIZE];

	if (client == NULL) {
		pr_debug("i2c client is null!!\n");
		return 0;
	}
	LIS3DH_ReadSensorData(client, strbuf, LIS3DH_BUFSIZE);
	return snprintf(buf, PAGE_SIZE, "%s\n", strbuf);
}
/*----------------------------------------------------------------------------*/
static ssize_t show_cali_value(struct device_driver *ddri, char *buf)
{
	struct i2c_client *client = lis3dh_i2c_client;
	struct lis3dh_i2c_data *obj;
	int err, len, mul;
	int tmp[LIS3DH_AXES_NUM];

	len = 0;

	if (client == NULL) {
		pr_debug("i2c client is null!!\n");
		return 0;
	}

	obj = i2c_get_clientdata(client);

	err = LIS3DH_ReadCalibration(client, tmp);
	if (!err) {
		mul = obj->reso->sensitivity/lis3dh_offset_resolution.sensitivity;
		len += snprintf(buf+len, PAGE_SIZE-len, "[HW ][%d] (%+3d, %+3d, %+3d) : (0x%02X, 0x%02X, 0x%02X)\n",
			mul,
			obj->offset[LIS3DH_AXIS_X], obj->offset[LIS3DH_AXIS_Y], obj->offset[LIS3DH_AXIS_Z],
			obj->offset[LIS3DH_AXIS_X], obj->offset[LIS3DH_AXIS_Y], obj->offset[LIS3DH_AXIS_Z]);
		len += snprintf(buf+len, PAGE_SIZE-len, "[SW ][%d] (%+3d, %+3d, %+3d)\n", 1,
			obj->cali_sw[LIS3DH_AXIS_X], obj->cali_sw[LIS3DH_AXIS_Y], obj->cali_sw[LIS3DH_AXIS_Z]);

		len += snprintf(buf+len, PAGE_SIZE-len, "[ALL]    (%+3d, %+3d, %+3d) : (%+3d, %+3d, %+3d)\n",
			obj->offset[LIS3DH_AXIS_X] * mul + obj->cali_sw[LIS3DH_AXIS_X],
			obj->offset[LIS3DH_AXIS_Y] * mul + obj->cali_sw[LIS3DH_AXIS_Y],
			obj->offset[LIS3DH_AXIS_Z] * mul + obj->cali_sw[LIS3DH_AXIS_Z],
			tmp[LIS3DH_AXIS_X], tmp[LIS3DH_AXIS_Y], tmp[LIS3DH_AXIS_Z]);

		return len;
	} else
		return -EINVAL;
}
/*----------------------------------------------------------------------------*/
static ssize_t store_cali_value(struct device_driver *ddri, const char *buf, size_t count)
{
	struct i2c_client *client = lis3dh_i2c_client;
	int err, x, y, z;
	int dat[LIS3DH_AXES_NUM];

	if (!strncmp(buf, "rst", 3)) {
		err = LIS3DH_ResetCalibration(client);
		if (err)
			pr_debug("reset offset err = %d\n", err);
	} else if (sscanf(buf, "0x%02X 0x%02X 0x%02X", &x, &y, &z) == 3) {
		dat[LIS3DH_AXIS_X] = x;
		dat[LIS3DH_AXIS_Y] = y;
		dat[LIS3DH_AXIS_Z] = z;
		err = LIS3DH_WriteCalibration(client, dat);
		if (err)
			pr_debug("write calibration err = %d\n", err);
	} else
		pr_debug("invalid format\n");

	return count;
}
/*----------------------------------------------------------------------------*/

static ssize_t show_power_status(struct device_driver *ddri, char *buf)
{
	struct i2c_client *client = lis3dh_i2c_client;
	struct lis3dh_i2c_data *obj;
	u8 data;

	if (client == NULL) {
		pr_debug("i2c client is null!!\n");
		return 0;
	}

	obj = i2c_get_clientdata(client);
	lis_i2c_read_block(client, LIS3DH_REG_CTL_REG1, &data, 0x01);
	return snprintf(buf, PAGE_SIZE, "%x\n", data);
}
/*----------------------------------------------------------------------------*/
static ssize_t show_firlen_value(struct device_driver *ddri, char *buf)
{
#ifdef CONFIG_LIS3DH_LOWPASS
	struct i2c_client *client = lis3dh_i2c_client;
	struct lis3dh_i2c_data *obj = i2c_get_clientdata(client);

	if (atomic_read(&obj->firlen)) {
		int idx, len = atomic_read(&obj->firlen);

		pr_debug("len = %2d, idx = %2d\n", obj->fir.num, obj->fir.idx);

		for (idx = 0; idx < len; idx++)
			pr_debug("[%5d %5d %5d]\n", obj->fir.raw[idx][LIS3DH_AXIS_X], obj->fir.raw[idx][LIS3DH_AXIS_Y],
										obj->fir.raw[idx][LIS3DH_AXIS_Z]);

		pr_debug("sum = [%5d %5d %5d]\n", obj->fir.sum[LIS3DH_AXIS_X], obj->fir.sum[LIS3DH_AXIS_Y],
										obj->fir.sum[LIS3DH_AXIS_Z]);
		pr_debug("avg = [%5d %5d %5d]\n", obj->fir.sum[LIS3DH_AXIS_X]/len, obj->fir.sum[LIS3DH_AXIS_Y]/len,
										obj->fir.sum[LIS3DH_AXIS_Z]/len);
	}
	return snprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&obj->firlen));
#else
	return snprintf(buf, PAGE_SIZE, "not support\n");
#endif
}
/*----------------------------------------------------------------------------*/
static ssize_t store_firlen_value(struct device_driver *ddri, const char *buf, size_t count)
{
#ifdef CONFIG_LIS3DH_LOWPASS
	struct i2c_client *client = lis3dh_i2c_client;
	struct lis3dh_i2c_data *obj = i2c_get_clientdata(client);
	int firlen, err;

	err = kstrtoint(buf, 10, &firlen);

	if (err)
		pr_debug("invallid format\n");
	else if (firlen > C_MAX_FIR_LENGTH)
		pr_debug("exceeds maximum filter length\n");
	else {
		atomic_set(&obj->firlen, firlen);
		if (firlen == 0)
			atomic_set(&obj->fir_en, 0);
		else {
			memset(&obj->fir, 0x00, sizeof(obj->fir));
			atomic_set(&obj->fir_en, 1);
		}
	}
#endif
	return count;
}
/*----------------------------------------------------------------------------*/
static ssize_t show_trace_value(struct device_driver *ddri, char *buf)
{
	ssize_t res;
	struct lis3dh_i2c_data *obj = obj_i2c_data;

	if (obj == NULL) {
		pr_debug("i2c_data obj is null!!\n");
		return 0;
	}

	res = snprintf(buf, PAGE_SIZE, "0x%04X\n", atomic_read(&obj->trace));
	return res;
}
/*----------------------------------------------------------------------------*/
static ssize_t store_trace_value(struct device_driver *ddri, const char *buf, size_t count)
{
	struct lis3dh_i2c_data *obj = obj_i2c_data;
	int trace;

	if (obj == NULL) {
		pr_debug("i2c_data obj is null!!\n");
		return 0;
	}

	if (sscanf(buf, "0x%x", &trace) == 1)
		atomic_set(&obj->trace, trace);
	else
		pr_debug("invalid content: %s, length = %d\n", buf, (int)count);

	return count;
}
/*----------------------------------------------------------------------------*/
static ssize_t show_status_value(struct device_driver *ddri, char *buf)
{
	ssize_t len = 0;
	struct lis3dh_i2c_data *obj = obj_i2c_data;

	if (obj == NULL) {
		pr_debug("i2c_data obj is null!!\n");
		return 0;
	}

	if (obj->hw)
		len += snprintf(buf+len, PAGE_SIZE-len, "CUST: %d %d (%d %d)\n",
			obj->hw->i2c_num, obj->hw->direction, obj->hw->power_id, obj->hw->power_vol);
	else
		len += snprintf(buf+len, PAGE_SIZE-len, "CUST: NULL\n");

	return len;
}
/*----------------------------------------------------------------------------*/
static DRIVER_ATTR(chipinfo, S_IRUGO, show_chipinfo_value, NULL);
static DRIVER_ATTR(sensordata, S_IRUGO, show_sensordata_value, NULL);
static DRIVER_ATTR(cali, S_IWUSR | S_IRUGO, show_cali_value, store_cali_value);
static DRIVER_ATTR(power, S_IRUGO, show_power_status, NULL);
static DRIVER_ATTR(firlen, S_IWUSR | S_IRUGO, show_firlen_value, store_firlen_value);
static DRIVER_ATTR(trace, S_IWUSR | S_IRUGO, show_trace_value, store_trace_value);
static DRIVER_ATTR(status, S_IRUGO, show_status_value, NULL);
/*----------------------------------------------------------------------------*/
static struct driver_attribute *lis3dh_attr_list[] = {
	&driver_attr_chipinfo,		/*chip information*/
	&driver_attr_sensordata,	/*dump sensor data*/
	&driver_attr_cali,		/*show calibration data*/
	&driver_attr_power,		/*show power reg*/
	&driver_attr_firlen,		/*filter length: 0: disable, others: enable*/
	&driver_attr_trace,		/*trace log*/
	&driver_attr_status,
};
/*----------------------------------------------------------------------------*/
static int lis3dh_create_attr(struct device_driver *driver)
{
	int idx, err = 0;
	int num = (int)(ARRAY_SIZE(lis3dh_attr_list));

	if (driver == NULL)
		return -EINVAL;

	for (idx = 0; idx < num; idx++) {
		err = driver_create_file(driver, lis3dh_attr_list[idx]);
		if (err) {
			pr_debug("driver_create_file (%s) = %d\n", lis3dh_attr_list[idx]->attr.name, err);
			break;
		}
	}

	return err;
}
/*----------------------------------------------------------------------------*/
static int lis3dh_delete_attr(struct device_driver *driver)
{
	int idx, err = 0;
	int num = (int)(ARRAY_SIZE(lis3dh_attr_list));

	if (driver == NULL)
		return -EINVAL;


	for (idx = 0; idx < num; idx++)
		driver_remove_file(driver, lis3dh_attr_list[idx]);

	return err;
}

/*----------------------------------------------------------------------------*/
int lis3dh_operate(void *self, uint32_t command, void *buff_in, int size_in,
		void *buff_out, int size_out, int *actualout)
{
	int err = 0;
	int value, sample_delay;
	struct lis3dh_i2c_data *priv = (struct lis3dh_i2c_data *)self;
	struct hwm_sensor_data *gsensor_data;
	char buff[LIS3DH_BUFSIZE];

	switch (command) {
	case SENSOR_DELAY:
		if ((buff_in == NULL) || (size_in < sizeof(int))) {
			pr_debug("Set delay parameter error!\n");
			err = -EINVAL;
		} else {
			value = *(int *)buff_in;
			if (value <= 5)
				sample_delay = LIS3DH_BW_200HZ;
			else if (value <= 10)
				sample_delay = LIS3DH_BW_100HZ;
			else
				sample_delay = LIS3DH_BW_50HZ;

			mutex_lock(&lis3dh_op_mutex);
			err = LIS3DH_SetBWRate(priv->client, sample_delay);
			if (err != LIS3DH_SUCCESS)/* 0x2C->BW=100Hz */
				pr_debug("Set delay parameter error!\n");
			mutex_unlock(&lis3dh_op_mutex);

			if (value >= 50)
				atomic_set(&priv->filter, 0);
			else {
				priv->fir.num = 0;
				priv->fir.idx = 0;
				priv->fir.sum[LIS3DH_AXIS_X] = 0;
				priv->fir.sum[LIS3DH_AXIS_Y] = 0;
				priv->fir.sum[LIS3DH_AXIS_Z] = 0;
				atomic_set(&priv->filter, 1);
			}
		}
		break;

	case SENSOR_ENABLE:
		if ((buff_in == NULL) || (size_in < sizeof(int))) {
			pr_debug("Enable sensor parameter error!\n");
			err = -EINVAL;
		} else {

			value = *(int *)buff_in;
			mutex_lock(&lis3dh_op_mutex);
			pr_debug("Gsensor device enable function enable = %d, sensor_power = %d!\n", value,
												sensor_power);
			if (((value == 0) && (sensor_power == false)) ||
				((value == 1) && (sensor_power == true))) {
				enable_status = sensor_power;
				pr_debug("Gsensor device have updated!\n");
			} else {
				enable_status = !sensor_power;
				err = LIS3DH_SetPowerMode(priv->client, !sensor_power);
				pr_debug("Gsensor not in suspend lis3dh_SetPowerMode!, enable_status = %d\n",
												enable_status);
			}
			mutex_unlock(&lis3dh_op_mutex);
		}
		break;

	case SENSOR_GET_DATA:
		if ((buff_out == NULL) || (size_out < sizeof(struct hwm_sensor_data))) {
			pr_debug("get sensor data parameter error!\n");
			err = -EINVAL;
		} else {
			mutex_lock(&lis3dh_op_mutex);
			gsensor_data = (struct hwm_sensor_data *)buff_out;
			LIS3DH_ReadSensorData(priv->client, buff, LIS3DH_BUFSIZE);
			if (sscanf(buff, "%x %x %x", &gsensor_data->values[0],
				&gsensor_data->values[1], &gsensor_data->values[2]) != 3)
				err = -EINVAL;
			gsensor_data->status = SENSOR_STATUS_ACCURACY_MEDIUM;
			gsensor_data->value_divide = 1000;
			mutex_unlock(&lis3dh_op_mutex);
		}
		break;
	default:
		pr_debug("gsensor operate function no this parameter %d!\n", command);
		err = -1;
		break;
	}

	return err;
}

/******************************************************************************
 * Function Configuration
******************************************************************************/
static int lis3dh_open(struct inode *inode, struct file *file)
{
	file->private_data = lis3dh_i2c_client;

	if (file->private_data == NULL) {
		pr_debug("null pointer!!\n");
		return -EINVAL;
	}
	return nonseekable_open(inode, file);
}
/*----------------------------------------------------------------------------*/
static int lis3dh_release(struct inode *inode, struct file *file)
{
	file->private_data = NULL;
	return 0;
}
/*----------------------------------------------------------------------------*/
#ifdef CONFIG_COMPAT
static long lis3dh_compat_ioctl(struct file *file, unsigned int cmd,
						unsigned long arg)
{
	long err = 0;

	void __user *arg32 = compat_ptr(arg);

	if (!file->f_op || !file->f_op->unlocked_ioctl)
		return -ENOTTY;

	switch (cmd) {
	case COMPAT_GSENSOR_IOCTL_READ_SENSORDATA:
		if (arg32 == NULL) {
			err = -EINVAL;
			break;
		}

		err = file->f_op->unlocked_ioctl(file, GSENSOR_IOCTL_READ_SENSORDATA, (unsigned long)arg32);
		if (err) {
			pr_debug("GSENSOR_IOCTL_READ_SENSORDATA unlocked_ioctl failed.");
			return err;
		}
		break;
	case COMPAT_GSENSOR_IOCTL_SET_CALI:
		if (arg32 == NULL) {
			err = -EINVAL;
			break;
		}

		err = file->f_op->unlocked_ioctl(file, GSENSOR_IOCTL_SET_CALI, (unsigned long)arg32);
		if (err) {
			pr_debug("GSENSOR_IOCTL_SET_CALI unlocked_ioctl failed.");
			return err;
		}
		break;
	case COMPAT_GSENSOR_IOCTL_GET_CALI:
		if (arg32 == NULL) {
			err = -EINVAL;
			break;
		}

		err = file->f_op->unlocked_ioctl(file, GSENSOR_IOCTL_GET_CALI, (unsigned long)arg32);
		if (err) {
			pr_debug("GSENSOR_IOCTL_GET_CALI unlocked_ioctl failed.");
			return err;
		}
		break;
	case COMPAT_GSENSOR_IOCTL_CLR_CALI:
		if (arg32 == NULL) {
			err = -EINVAL;
			break;
		}

		err = file->f_op->unlocked_ioctl(file, GSENSOR_IOCTL_CLR_CALI, (unsigned long)arg32);
		if (err) {
			pr_debug("GSENSOR_IOCTL_CLR_CALI unlocked_ioctl failed.");
			return err;
		}
		break;
	default:
		pr_debug("unknown IOCTL: 0x%08x\n", cmd);
		err = -ENOIOCTLCMD;
		break;
	}

	return err;
}
#endif

static long lis3dh_unlocked_ioctl(struct file *file, unsigned int cmd,
						unsigned long arg)

{
	struct i2c_client *client = (struct i2c_client *)file->private_data;
	struct lis3dh_i2c_data *obj = (struct lis3dh_i2c_data *)i2c_get_clientdata(client);
	char strbuf[LIS3DH_BUFSIZE];
	void __user *data;
	struct SENSOR_DATA sensor_data;
	long err = 0;
	int cali[3];

	if (_IOC_DIR(cmd) & _IOC_READ)
		err = !access_ok(VERIFY_WRITE, (void __user *)arg, _IOC_SIZE(cmd));
	else if (_IOC_DIR(cmd) & _IOC_WRITE)
		err = !access_ok(VERIFY_READ, (void __user *)arg, _IOC_SIZE(cmd));

	if (err) {
		pr_debug("access error: %08X, (%2d, %2d)\n", cmd, _IOC_DIR(cmd), _IOC_SIZE(cmd));
		return -EFAULT;
	}

	switch (cmd) {
	case GSENSOR_IOCTL_INIT:
		mutex_lock(&lis3dh_op_mutex);
		err = sensor_suspend ? -EAGAIN : LIS3DH_Init(client, 0);
		mutex_unlock(&lis3dh_op_mutex);
		break;

	case GSENSOR_IOCTL_READ_CHIPINFO:
		data = (void __user *) arg;
		if (data == NULL) {
			err = -EINVAL;
			break;
		}

		LIS3DH_ReadChipInfo(client, strbuf, LIS3DH_BUFSIZE);
		if (copy_to_user(data, strbuf, strlen(strbuf)+1)) {
			err = -EFAULT;
			break;
		}
		break;

	case GSENSOR_IOCTL_READ_SENSORDATA:
		data = (void __user *) arg;
		if (data == NULL) {
			err = -EINVAL;
			break;
		}
		mutex_lock(&lis3dh_op_mutex);
		err = sensor_suspend ? -EAGAIN : LIS3DH_SetPowerMode(client, true);
		if (!err)
			err = LIS3DH_ReadSensorData(client, strbuf, LIS3DH_BUFSIZE);
		mutex_unlock(&lis3dh_op_mutex);
		if (err)
			break;
		if (copy_to_user(data, strbuf, strlen(strbuf)+1)) {
			err = -EFAULT;
			break;
		}
		break;

	case GSENSOR_IOCTL_READ_GAIN:
		data = (void __user *) arg;
		if (data == NULL) {
			err = -EINVAL;
			break;
		}

		if (copy_to_user(data, &gsensor_gain, sizeof(struct GSENSOR_VECTOR3D))) {
			err = -EFAULT;
			break;
		}
		break;

	case GSENSOR_IOCTL_READ_OFFSET:
		data = (void __user *) arg;
		if (data == NULL) {
			err = -EINVAL;
			break;
		}

		if (copy_to_user(data, &gsensor_offset, sizeof(struct GSENSOR_VECTOR3D))) {
			err = -EFAULT;
			break;
		}
		break;

	case GSENSOR_IOCTL_READ_RAW_DATA:
		data = (void __user *) arg;
		if (data == NULL) {
			err = -EINVAL;
			break;
		}
		mutex_lock(&lis3dh_op_mutex);
		err = sensor_suspend ? -EAGAIN : LIS3DH_ReadRawData(client, strbuf);
		mutex_unlock(&lis3dh_op_mutex);
		if (err)
			break;
		if (copy_to_user(data, &strbuf, strlen(strbuf)+1)) {
			err = -EFAULT;
			break;
		}
		break;

	case GSENSOR_IOCTL_SET_CALI:
		data = (void __user *)arg;
		if (data == NULL) {
			err = -EINVAL;
			break;
		}
		if (copy_from_user(&sensor_data, data, sizeof(sensor_data))) {
			err = -EFAULT;
			break;
		}
		if (atomic_read(&obj->suspend)) {
			pr_debug("Perform calibration in suspend state!!\n");
			err = -EINVAL;
		} else {
			cali[LIS3DH_AXIS_X] = sensor_data.x * obj->reso->sensitivity / GRAVITY_EARTH_1000;
			cali[LIS3DH_AXIS_Y] = sensor_data.y * obj->reso->sensitivity / GRAVITY_EARTH_1000;
			cali[LIS3DH_AXIS_Z] = sensor_data.z * obj->reso->sensitivity / GRAVITY_EARTH_1000;
			err = LIS3DH_WriteCalibration(client, cali);
		}
		break;

	case GSENSOR_IOCTL_CLR_CALI:
		err = LIS3DH_ResetCalibration(client);
		break;

	case GSENSOR_IOCTL_GET_CALI:
		data = (void __user *)arg;
		if (data == NULL) {
			err = -EINVAL;
			break;
		}
		err = LIS3DH_ReadCalibration(client, cali);
		if (err)
			break;

		sensor_data.x = cali[LIS3DH_AXIS_X] * GRAVITY_EARTH_1000 / obj->reso->sensitivity;
		sensor_data.y = cali[LIS3DH_AXIS_Y] * GRAVITY_EARTH_1000 / obj->reso->sensitivity;
		sensor_data.z = cali[LIS3DH_AXIS_Z] * GRAVITY_EARTH_1000 / obj->reso->sensitivity;
		if (copy_to_user(data, &sensor_data, sizeof(sensor_data))) {
			err = -EFAULT;
			break;
		}
		break;


	default:
		pr_debug("unknown IOCTL: 0x%08x\n", cmd);
		err = -ENOIOCTLCMD;
		break;

	}

	return err;
}


/*----------------------------------------------------------------------------*/
static const struct file_operations lis3dh_fops = {
	.owner = THIS_MODULE,
	.open = lis3dh_open,
	.release = lis3dh_release,
	.unlocked_ioctl = lis3dh_unlocked_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = lis3dh_compat_ioctl,
#endif

};
/*----------------------------------------------------------------------------*/
static struct miscdevice lis3dh_device = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "gsensor",
	.fops = &lis3dh_fops,
};
/*----------------------------------------------------------------------------*/
/* A.40's StepCounterSensor uses evdev for the significant-motion event. */
#define LIS3DH_SMD_HANDLE	16
#define LIS3DH_INT1_CFG		0x30
#define LIS3DH_INT1_THS		0x32
#define LIS3DH_INT1_DURATION	0x33
#define LIS3DH_INT1_ROUTE	BIT(6)

static int lis3dh_motion_write(struct lis3dh_i2c_data *obj, u8 reg, u8 value)
{
	int ret = lis_i2c_write_block(obj->client, reg, &value, 1);

	return ret < 0 ? ret : 0;
}

/* Caller holds lis3dh_op_mutex. */
static int lis3dh_motion_enable(struct lis3dh_i2c_data *obj, bool enable)
{
	int irq = obj->client->irq;
	int ret;

	if (enable == obj->motion_armed)
		return 0;
	if (!enable) {
		ret = lis3dh_motion_write(obj, LIS3DH_REG_CTL_REG3, 0);
		disable_irq_wake(irq);
		obj->motion_armed = false;
		return ret;
	}

	/* A.40 uses 6D movement at ~320 mg. Scale its 4 g threshold to 2 g. */
	ret = lis3dh_motion_write(obj, LIS3DH_INT1_THS, 0x14);
	if (!ret)
		ret = lis3dh_motion_write(obj, LIS3DH_INT1_DURATION, 0);
	if (!ret)
		ret = lis3dh_motion_write(obj, LIS3DH_INT1_CFG, 0x7f);
	if (ret)
		return ret;

	ret = enable_irq_wake(irq);
	if (ret)
		return ret;
	ret = lis3dh_motion_write(obj, LIS3DH_REG_CTL_REG3, LIS3DH_INT1_ROUTE);
	if (ret) {
		disable_irq_wake(irq);
		return ret;
	}
	obj->motion_edges = 0;
	obj->motion_armed = true;
	return 0;
}

static irqreturn_t lis3dh_motion_irq(int irq, void *data)
{
	struct lis3dh_i2c_data *obj = data;
	unsigned long now = jiffies;

	mutex_lock(&lis3dh_op_mutex);
	if (!obj->motion_armed)
		goto out;

	/* Stock qualifies three edges, masking for 300 ms and expiring at 4 s. */
	if (obj->motion_edges &&
	    time_before(now, obj->motion_last + msecs_to_jiffies(300)))
		goto out;
	if (obj->motion_edges && time_after(now, obj->motion_last + 4 * HZ))
		obj->motion_edges = 0;

	obj->motion_last = now;
	if (++obj->motion_edges == 3) {
		lis3dh_motion_enable(obj, false);
		pm_wakeup_event(&obj->client->dev, 1000);
		input_report_rel(obj->motion_input, REL_Z, 1);
		input_sync(obj->motion_input);
		dev_info(&obj->client->dev, "significant motion reported\n");
	}
out:
	mutex_unlock(&lis3dh_op_mutex);
	return IRQ_HANDLED;
}

static ssize_t step_cactive_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "1\n");
}

static ssize_t step_cactive_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct miscdevice *misc = dev_get_drvdata(dev);
	struct lis3dh_i2c_data *obj = container_of(misc, struct lis3dh_i2c_data, motion_misc);
	int handle, enable, ret;

	if (sscanf(buf, "%d,%d", &handle, &enable) != 2 || (enable != 0 && enable != 1))
		return -EINVAL;
	if (obj->part == PART_LIS2DS12) {
		mutex_lock(&lis3dh_op_mutex);
		ret = lis2_step_enable(obj, handle, enable);
		mutex_unlock(&lis3dh_op_mutex);
		return ret ? ret : count;
	}
	if (handle != LIS3DH_SMD_HANDLE)
		return enable ? -EOPNOTSUPP : count;

	mutex_lock(&lis3dh_op_mutex);
	ret = lis3dh_motion_enable(obj, enable);
	mutex_unlock(&lis3dh_op_mutex);
	return ret ? ret : count;
}

static ssize_t step_cdevnum_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct miscdevice *misc = dev_get_drvdata(dev);
	struct lis3dh_i2c_data *obj = container_of(misc, struct lis3dh_i2c_data, motion_misc);
	int number;

	if (sscanf(dev_name(&obj->motion_input->dev), "input%d", &number) != 1)
		return -ENODEV;
	return sprintf(buf, "%d\n", number);
}

/* A.40 sends handle,latency_nonzero. No hardware event FIFO advertised. */
static ssize_t step_cbatch_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	int handle, batch;

	if (sscanf(buf, "%d,%d", &handle, &batch) != 2 ||
	    handle < 16 || handle > 18)
		return -EINVAL;
	return count;
}

static DEVICE_ATTR_WO(step_cbatch);
static DEVICE_ATTR_RW(step_cactive);
static DEVICE_ATTR_RO(step_cdevnum);

static struct attribute *lis3dh_motion_attrs[] = {
	&dev_attr_step_cactive.attr,
	&dev_attr_step_cbatch.attr,
	&dev_attr_step_cdevnum.attr,
	NULL,
};
ATTRIBUTE_GROUPS(lis3dh_motion);

/* A.40 reads the third whitespace-delimited token. */
static int a83_acc_info_show(struct seq_file *s, void *unused)
{
	seq_printf(s, "Device version: %s\n", (const char *)s->private);
	return 0;
}

static int a83_acc_info_open(struct inode *inode, struct file *file)
{
	return single_open(file, a83_acc_info_show, PDE_DATA(inode));
}

static const struct file_operations a83_acc_info_fops = {
	.owner = THIS_MODULE,
	.open = a83_acc_info_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int lis3dh_motion_setup(struct lis3dh_i2c_data *obj)
{
	struct device *dev = &obj->client->dev;
	int irq = obj->client->irq;
	int ret;

	obj->motion_input = devm_input_allocate_device(dev);
	if (!obj->motion_input)
		return -ENOMEM;
	obj->motion_input->name = "m_step_c_input";
	if (obj->part == PART_LIS2DS12) {
		INIT_DELAYED_WORK(&obj->step_work, lis2_step_poll);
		input_set_abs_params(obj->motion_input, ABS_X, 0, INT_MAX, 0, 0);
		input_set_capability(obj->motion_input, EV_REL, REL_Y);
	} else {
		input_set_capability(obj->motion_input, EV_REL, REL_Z);
	}
	ret = input_register_device(obj->motion_input);
	if (ret)
		return ret;

	if (obj->part == PART_LIS2DS12)
		goto register_misc;
	ret = devm_request_threaded_irq(dev, irq, NULL, lis3dh_motion_irq,
					IRQF_ONESHOT, "lis3dh-motion", obj);
	if (ret)
		return ret;
	ret = device_init_wakeup(dev, true);
	if (ret)
		goto free_irq;

register_misc:
	obj->motion_misc.minor = MISC_DYNAMIC_MINOR;
	obj->motion_misc.name = "m_step_c_misc";
	obj->motion_misc.groups = lis3dh_motion_groups;
	ret = misc_register(&obj->motion_misc);
	if (!ret)
		return 0;

	if (obj->part == PART_LIS2DS12) {
		obj->motion_misc.this_device = NULL;
		return ret;
	}
	device_init_wakeup(dev, false);
free_irq:
	devm_free_irq(dev, irq, obj);
	obj->motion_misc.this_device = NULL;
	return ret;
}

#ifdef CONFIG_PM_SLEEP
/*----------------------------------------------------------------------------*/
static int lis3dh_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct lis3dh_i2c_data *obj = i2c_get_clientdata(client);
	int err = 0;

	mutex_lock(&lis3dh_op_mutex);
	if (obj == NULL) {
		mutex_unlock(&lis3dh_op_mutex);
		pr_debug("null pointer!!\n");
		return -EINVAL;
	}
	/* read old data */
	if (!obj->motion_armed)
		err = LIS3DH_SetPowerMode(obj->client, false);
	if (err) {
		pr_debug("write power control fail!!\n");
		mutex_unlock(&lis3dh_op_mutex);
		return err;
	}

	atomic_set(&obj->suspend, 1);
	if (!obj->motion_armed && !obj->step_mask)
		LIS3DH_power(obj->hw, 0);
	sensor_suspend = 1;
	mutex_unlock(&lis3dh_op_mutex);
	return err;
}
/*----------------------------------------------------------------------------*/
static int lis3dh_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct lis3dh_i2c_data *obj = i2c_get_clientdata(client);
	int err = 0;

	mutex_lock(&lis3dh_op_mutex);
	if (obj == NULL) {
		mutex_unlock(&lis3dh_op_mutex);
		pr_debug("null pointer!!\n");
		return -EINVAL;
	}

	if (obj->step_mask) {
		err = a83_acc_config(obj, enable_status);
		mod_delayed_work(system_freezable_wq, &obj->step_work, 0);
	} else if (!obj->motion_armed) {
		LIS3DH_power(obj->hw, 1);
		err = LIS3DH_Init(client, 0);
		if (err && obj->part != PART_LIS3DH) {
			if (obj->part == PART_KX023)
				usleep_range(10000, 11000);
			else
				usleep_range(2000, 3000);
			err = LIS3DH_Init(client, 0);
		}
	}
	if (err) {
		mutex_unlock(&lis3dh_op_mutex);
		pr_debug("initialize client fail!!\n");
		return err;
	}
	atomic_set(&obj->suspend, 0);
	sensor_suspend = 0;
	mutex_unlock(&lis3dh_op_mutex);
	return 0;
}
#endif /*CONFIG_PM_SLEEP*/
/*----------------------------------------------------------------------------*/
static int lis3dh_i2c_detect(struct i2c_client *client, struct i2c_board_info *info)
{
	strcpy(info->type, LIS3DH_DEV_NAME);
	return 0;
}

/* if use  this typ of enable,
 * Gsensor should report inputEvent(x, y, z, stats, div) to HAL
 */
static int lis3dh_open_report_data(int open)
{
	/* should queuq work to report event
	 * if  is_report_input_direct=true
	 */
	return 0;
}

/*
 * if use  this typ of enable,
 * Gsensor only enabled but not report inputEvent to HAL
 */
static int lis3dh_enable_nodata(int en)
{
	int res = 0;
	bool power = false;

	if (en == 1)
		power = true;
	if (en == 0)
		power = false;

	if (obj_i2c_data->part != PART_LIS3DH) {
		mutex_lock(&lis3dh_op_mutex);
		if (!sensor_suspend)
			res = a83_acc_config(obj_i2c_data, power);
		if (!res)
			enable_status = power;
		mutex_unlock(&lis3dh_op_mutex);
		return res;
	}
	res = LIS3DH_SetPowerMode(obj_i2c_data->client, power);
	if (res != LIS3DH_SUCCESS) {
		pr_debug("LIS3DH_SetPowerMode fail!\n");
		return -1;
	}

	pr_debug("lis3dh_enable_nodata OK!\n");
	return 0;
}

static int a83_acc_delay(struct lis3dh_i2c_data *obj, u64 ns)
{
	int ret = 0;
	u8 odr;

	if (obj->part == PART_KX023)
		odr = ns < 10000000 ? KX023_ODR_200HZ :
		      ns < 20000000 ? KX023_ODR_100HZ : KX023_ODR_50HZ;
	else
		/* Round up to the next supported rate for 5-10 ms requests. */
		odr = ns < 10000000 ? LIS2DS12_HR_200HZ : LIS2DS12_HR_100HZ;

	mutex_lock(&lis3dh_op_mutex);
	if (obj->odr != odr) {
		u8 old = obj->odr;

		obj->odr = odr;
		if (sensor_power && !sensor_suspend)
			ret = a83_acc_config(obj, true);
		if (ret) {
			obj->odr = old;
			if (obj->part == PART_LIS2DS12)
				lis2ds12_config(obj->client, old);
			else
				a83_acc_config(obj, true);
		}
	}
	mutex_unlock(&lis3dh_op_mutex);
	return ret;
}

static int lis3dh_batch(int flag, int64_t samplingPeriodNs, int64_t maxBatchReportLatencyNs)
{
	int value = 0;

	if (obj_i2c_data->part != PART_LIS3DH)
		return a83_acc_delay(obj_i2c_data, samplingPeriodNs);
	value = (int)samplingPeriodNs/1000/1000;
	pr_debug("lis3dh_batch(%d), chip only use 1024HZ\n", value);
	return 0;
}

static int lis3dh_flush(void)
{
	return acc_flush_report();
}

static int lis3dh_set_delay(u64 ns)
{
	int value = 0;
	int sample_delay = 0;
	int err;

	if (obj_i2c_data->part != PART_LIS3DH)
		return a83_acc_delay(obj_i2c_data, ns);
	value = (int)ns/1000/1000;
	if (value <= 5)
		sample_delay = LIS3DH_BW_200HZ;
	else if (value <= 10)
		sample_delay = LIS3DH_BW_100HZ;
	else
		sample_delay = LIS3DH_BW_50HZ;

	mutex_lock(&lis3dh_op_mutex);
	err = LIS3DH_SetBWRate(obj_i2c_data->client, sample_delay);
	if (err != LIS3DH_SUCCESS)/* 0x2C->BW=100Hz */
		pr_debug("Set delay parameter error!\n");
	mutex_unlock(&lis3dh_op_mutex);

	if (value >= 50)
		atomic_set(&obj_i2c_data->filter, 0);
	else {
		obj_i2c_data->fir.num = 0;
		obj_i2c_data->fir.idx = 0;
		obj_i2c_data->fir.sum[LIS3DH_AXIS_X] = 0;
		obj_i2c_data->fir.sum[LIS3DH_AXIS_Y] = 0;
		obj_i2c_data->fir.sum[LIS3DH_AXIS_Z] = 0;
		atomic_set(&obj_i2c_data->filter, 1);
	}

	pr_debug("lis3dh_set_delay (%d)\n", value);
	return 0;
}

static int lis3dh_get_data(int *x, int *y, int *z, int *status)
{
	char buff[LIS3DH_BUFSIZE];
	int ret;

	mutex_lock(&lis3dh_op_mutex);
	ret = 0;
	/* A failed ODR rollback may have left the KX023 in standby. */
	if (obj_i2c_data->part == PART_KX023 && !sensor_suspend &&
	    enable_status && !sensor_power)
		ret = a83_acc_config(obj_i2c_data, true);
	if (!ret)
		ret = LIS3DH_ReadSensorData(obj_i2c_data->client, buff, LIS3DH_BUFSIZE);
	mutex_unlock(&lis3dh_op_mutex);
	if (ret)
		return -EIO;

	if (sscanf(buff, "%x %x %x", x, y, z) != 3)
		return -1;

	*status = SENSOR_STATUS_ACCURACY_MEDIUM;

	return 0;
}


/*----------------------------------------------------------------------------*/
static int lis3dh_i2c_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	struct i2c_client *new_client;
	struct lis3dh_i2c_data *obj;
	/* struct acc_drv_obj sobj; */
	int err = 0;
	int retry = 0;

	struct acc_control_path ctl = {0};
	struct acc_data_path data = {0};
	enum acc_part part = PART_LIS3DH;

	if (of_machine_is_compatible("oppo,a83")) {
		if (!lis3dh_init_flag)
			return -ENODEV;
		err = a83_acc_identify(client, &part);
		if (err)
			return err;
	}

	err = get_accel_dts_func(client->dev.of_node, hw);
	if (err < 0) {
		pr_debug("get cust_baro dts info fail\n");
		goto exit;
	}

	obj = kzalloc(sizeof(*obj), GFP_KERNEL);
	if (!obj) {
		err = -ENOMEM;
		goto exit;
	}

	memset(obj, 0, sizeof(struct lis3dh_i2c_data));

	obj->hw = hw;

	obj->part = part;
	obj->odr = part == PART_KX023 ? KX023_ODR_100HZ : LIS2DS12_HR_100HZ;
	if (part == PART_LIS2DS12 && hw->direction == 8) {
		/* OPPO mapping 8 negates all three axes without swapping X/Y. */
		obj->cvt = (struct hwmsen_convert) { {-1, -1, -1}, {0, 1, 2} };
	} else {
		err = hwmsen_get_convert(obj->hw->direction, &obj->cvt);
	}
	if (err) {
		pr_debug("invalid direction: %d\n", obj->hw->direction);
		kfree(obj);
		goto exit;
	}

	obj_i2c_data = obj;
	obj->client = client;
	new_client = obj->client;
	i2c_set_clientdata(new_client, obj);

	atomic_set(&obj->trace, 0);
	atomic_set(&obj->suspend, 0);

#ifdef CONFIG_LIS3DH_LOWPASS
	if (obj->hw->firlen > C_MAX_FIR_LENGTH)
		atomic_set(&obj->firlen, C_MAX_FIR_LENGTH);
	else
		atomic_set(&obj->firlen, obj->hw->firlen);

	if (atomic_read(&obj->firlen) > 0)
		atomic_set(&obj->fir_en, 1);

#endif

	lis3dh_i2c_client = new_client;

	for (retry = 0; retry < 3; retry++) {
		err = LIS3DH_Init(new_client, 1);
		if (!err)
			break;
		usleep_range(1000, 1500);
	}
	if (err != 0)
		goto exit_init_failed;

	err = misc_register(&lis3dh_device);
	if (err) {
		pr_debug("lis3dh_device register failed\n");
		goto exit_misc_device_register_failed;
	}

	err = lis3dh_create_attr(&(lis3dh_init_info.platform_diver_addr->driver));
	if (err) {
		pr_debug("create attribute err = %d\n", err);
		goto exit_create_attr_failed;
	}

	ctl.open_report_data = lis3dh_open_report_data;
	ctl.enable_nodata = lis3dh_enable_nodata;
	ctl.batch = lis3dh_batch;
	ctl.flush = lis3dh_flush;
	ctl.set_delay = lis3dh_set_delay;
	ctl.is_report_input_direct = false;

	err = acc_register_control_path(&ctl);
	if (err) {
		pr_debug("register acc control path err\n");
		goto exit_attrs;
	}

	data.get_data = lis3dh_get_data;
	data.vender_div = 1000;
	err = acc_register_data_path(&data);
	if (err) {
		pr_debug("register acc data path err\n");
		goto exit_attrs;
	}

#ifdef USE_EARLY_SUSPEND
	obj->early_drv.level    = EARLY_SUSPEND_LEVEL_STOP_DRAWING - 2,
	obj->early_drv.suspend  = lis3dh_early_suspend,
	obj->early_drv.resume   = lis3dh_late_resume,
	register_early_suspend(&obj->early_drv);
#endif

	if (part == PART_LIS2DS12 && of_machine_is_compatible("oppo,a83")) {
		err = lis2_step_init(client);
		if (err) {
			/* Recover the normal register bank for accelerometer use. */
			dev_warn(&client->dev, "step configuration failed: %d\n", err);
			LIS3DH_Init(client, 0);
		} else {
			err = lis3dh_motion_setup(obj);
			if (err)
				dev_warn(&client->dev, "step input unavailable: %d\n", err);
		}
	}
	if (of_machine_is_compatible("oppo,a83") &&
	    (part != PART_LIS2DS12 || obj->motion_misc.this_device)) {
		const char *name = part == PART_LIS2DS12 ? "lis2ds12" :
				   part == PART_KX023 ? "kx023" : "lis3dh";

		obj->acc_info = proc_create_data("devinfo/Sensor_accel", 0444, NULL,
						&a83_acc_info_fops, (void *)name);
		if (!obj->acc_info)
			dev_warn(&client->dev, "cannot publish Sensor_accel\n");
	}
	if (part == PART_LIS3DH && of_machine_is_compatible("oppo,a83") && client->irq > 0) {
		err = lis3dh_motion_setup(obj);
		if (err)
			dev_warn(&client->dev, "significant motion unavailable: %d\n", err);
	}

	pr_debug("%s: OK\n", __func__);
	dev_info(&client->dev, "accelerometer %s direction %d\n",
		 acc_names[part], hw->direction);
	lis3dh_init_flag = 0;
	return 0;

exit_attrs:
	lis3dh_delete_attr(&lis3dh_init_info.platform_diver_addr->driver);
exit_create_attr_failed:
	misc_deregister(&lis3dh_device);
exit_misc_device_register_failed:
exit_init_failed:
	/*i2c_detach_client(new_client); */
	i2c_set_clientdata(client, NULL);
	obj_i2c_data = NULL;
	lis3dh_i2c_client = NULL;
	kfree(obj);
exit:
	dev_err(&client->dev, "LIS3DH probe failed: %d\n", err);
	lis3dh_init_flag = -1;
	return err;
}

/*----------------------------------------------------------------------------*/
static int lis3dh_i2c_remove(struct i2c_client *client)
{
	int err = 0;

	struct lis3dh_i2c_data *obj = i2c_get_clientdata(client);

	proc_remove(obj->acc_info);
	if (obj->motion_misc.this_device && obj->part == PART_LIS2DS12) {
		misc_deregister(&obj->motion_misc);
		mutex_lock(&lis3dh_op_mutex);
		obj->step_mask = 0;
		i2c_smbus_write_byte_data(client, LIS2_FUNC_CTRL, 0);
		mutex_unlock(&lis3dh_op_mutex);
		cancel_delayed_work_sync(&obj->step_work);
	} else if (obj->motion_misc.this_device) {
		misc_deregister(&obj->motion_misc);
		mutex_lock(&lis3dh_op_mutex);
		lis3dh_motion_enable(obj, false);
		mutex_unlock(&lis3dh_op_mutex);
		devm_free_irq(&client->dev, client->irq, obj);
		device_init_wakeup(&client->dev, false);
	}

	err = lis3dh_delete_attr(&(lis3dh_init_info.platform_diver_addr->driver));
	if (err)
		pr_debug("lis3dh_delete_attr fail: %d\n", err);

	misc_deregister(&lis3dh_device);
	lis3dh_i2c_client = NULL;
	obj_i2c_data = NULL;
	i2c_set_clientdata(client, NULL);
	kfree(obj);
	return 0;
}
/*----------------------------------------------------------------------------*/
/*----------------------------------------------------------------------------*/
static int lis3dh_remove(void)
{
	LIS3DH_power(hw, 0);
	i2c_del_driver(&lis3dh_i2c_driver);
	return 0;
}
/*----------------------------------------------------------------------------*/

/*----------------------------------------------------------------------------*/

static int lis3dh_local_init(void)
{
	LIS3DH_power(hw, 1);
	if (i2c_add_driver(&lis3dh_i2c_driver)) {
		pr_debug("add driver error\n");
		return -1;
	}

	if (lis3dh_init_flag == -1)
		return -1;

	return 0;
}

/*----------------------------------------------------------------------------*/
static int __init lis3dh_init(void)
{
	acc_driver_add(&lis3dh_init_info);
	return 0;
}
/*----------------------------------------------------------------------------*/
static void __exit lis3dh_exit(void)
{
}
/*----------------------------------------------------------------------------*/
module_init(lis3dh_init);
module_exit(lis3dh_exit);
/*----------------------------------------------------------------------------*/
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("LIS3DH I2C driver");
MODULE_AUTHOR("Chunlei.Wang@mediatek.com");
