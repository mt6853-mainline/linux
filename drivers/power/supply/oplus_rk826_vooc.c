// SPDX-License-Identifier: GPL-2.0-only
/*
 * Oplus/Realme RK826 VOOC 4.0 (30W Dart Charge) sideband controller driver
 * for realme V5 (RMX2111 / Project 20611).
 *
 * Talks exclusively to the factory-flashed RK826 MCU via its GPIO clock/data
 * handshake (GPIO64/GPIO63), reset (GPIO132), and D+/D- mux switches
 * (GPIO32/GPIO76). Never writes or erases RK826 flash over I2C.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/power/bq27xxx_battery.h>
#include <linux/power/mt6360_vooc.h>
#include <linux/power_supply.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/workqueue.h>

/* 7-bit commands received from RK826 MCU over AP_DATA */
#define VOOC_NOTIFY_FAST_PRESENT		0x52
#define VOOC_NOTIFY_LOW_TEMP_FULL		0x53
#define VOOC_NOTIFY_FAST_ABSENT			0x54
#define VOOC_NOTIFY_ALLOW_READING_IIC		0x58
#define VOOC_NOTIFY_BAD_CONNECTED		0x59
#define VOOC_NOTIFY_NORMAL_TEMP_FULL		0x5a
#define VOOC_NOTIFY_ADAPTER_FW_UPDATE		0x5b
#define VOOC_NOTIFY_TEMP_OVER			0x5c
#define VOOC_NOTIFY_BTB_TEMP_OVER		0x5d
#define VOOC_NOTIFY_ADAPTER_MODEL_FACTORY	0x5e

#define VOOC_DEVICE_TYPE_BQ27541		0

#define RK826_REG_RESET				0x5140
#define RK826_REG_SYS0				0x52C0
#define RK826_REG_SLAVE				0x52CC
#define RK826_SW_RESET_FLAG			0x0000fdb9

#define VOOC_DETECT_DELAY_MS			300
#define VOOC_PROBE_TIMEOUT_MS			6000
#define VOOC_WATCHDOG_MS			25000

static bool enable = true;
module_param(enable, bool, 0644);
MODULE_PARM_DESC(enable, "Enable RK826 VOOC 4.0 fast charging handshake (default: Y)");

static unsigned int max_current_level = 6;
module_param(max_current_level, uint, 0644);
MODULE_PARM_DESC(max_current_level,
		 "Maximum VOOC current level 1..6 (1.5/2/3/4/5/6 A, default: 6)");

static const unsigned int vooc_current_ma[] = {
	0, 1500, 2000, 3000, 4000, 5000, 6000
};

struct rk826_vooc {
	struct device *dev;
	struct i2c_client *client;
	struct device *i2c_bus_dev;

	struct gpio_desc *usb_on_gpio;		/* GPIO40: USB_ON / chargerid_switch */
	struct gpio_desc *switch1_gpio;		/* GPIO32: USB_SW_CTRL1 */
	struct gpio_desc *switch1_ctrl_gpio;	/* GPIO76: USB_SW_CTRL2 */
	struct gpio_desc *reset_gpio;		/* GPIO132: MCU_EN */
	struct gpio_desc *clock_gpio;		/* GPIO64: AP_CLK */
	struct gpio_desc *data_gpio;		/* GPIO63: AP_DATA */
	struct gpio_desc *asic_id_gpio;		/* GPIO134: optional ASIC ID */

	int data_irq;
	int asic_id_val;
	int last_boot_probe;
	bool irq_registered;

	struct mutex lock;
	bool vooc_mode;
	bool fastchg_started;
	bool expect_adapter_model;
	bool mt6360_suspended;
	bool i2c_paused;
	bool tried_this_attach;
	bool retry_done;

	u8 adapter_id;
	u8 last_cmd;
	u8 last_level;

	spinlock_t psy_lock;
	char chg_psy_name[64];
	struct notifier_block psy_nb;

	struct work_struct psy_work;
	struct work_struct fastchg_work;
	struct delayed_work detect_work;
	struct delayed_work probe_timeout_work;
	struct delayed_work wd_work;
};

static irqreturn_t rk826_data_irq_handler(int irq, void *dev_id);

static void rk826_register_irq_locked(struct rk826_vooc *vooc)
{
	int ret;

	if (vooc->data_irq <= 0 || vooc->irq_registered)
		return;

	ret = request_irq(vooc->data_irq, rk826_data_irq_handler,
			  IRQF_TRIGGER_RISING, "vooc-ap-data", vooc);
	if (ret == 0)
		vooc->irq_registered = true;
	else
		dev_err(vooc->dev, "failed to request data irq %d: %d\n",
			vooc->data_irq, ret);
}

static void rk826_unregister_irq_locked(struct rk826_vooc *vooc)
{
	if (vooc->data_irq <= 0 || !vooc->irq_registered)
		return;

	vooc->irq_registered = false;
	free_irq(vooc->data_irq, vooc);
}

/* Exact stock 4.14 GPIO timing helpers */
static void rk826_set_clock_active(struct rk826_vooc *vooc)
{
	gpiod_direction_output(vooc->clock_gpio, 0);
}

static void rk826_set_clock_sleep(struct rk826_vooc *vooc)
{
	gpiod_direction_output(vooc->clock_gpio, 1);
}

static void rk826_set_data_active(struct rk826_vooc *vooc)
{
	gpiod_direction_input(vooc->data_gpio);
}

static void rk826_set_data_sleep(struct rk826_vooc *vooc)
{
	int ret = gpiod_direction_output(vooc->data_gpio, 0);

	if (ret)
		dev_warn(vooc->dev, "failed to switch data_gpio to output: %d\n", ret);
}

static void rk826_set_switch_normal(struct rk826_vooc *vooc)
{
	gpiod_direction_output(vooc->switch1_gpio, 0);
	gpiod_direction_output(vooc->switch1_ctrl_gpio, 0);
	if (vooc->usb_on_gpio)
		gpiod_direction_output(vooc->usb_on_gpio, 0);
}

static void rk826_set_switch_vooc(struct rk826_vooc *vooc)
{
	int retry = 10;

	if (vooc->usb_on_gpio)
		gpiod_direction_output(vooc->usb_on_gpio, 1);

	while (retry-- > 0) {
		if (gpiod_get_value_cansleep(vooc->reset_gpio) == 1) {
			gpiod_direction_output(vooc->switch1_gpio, 1);
			gpiod_direction_output(vooc->switch1_ctrl_gpio, 0);
			return;
		}
		usleep_range(5000, 5500);
	}

	dev_warn(vooc->dev, "reset_gpio did not read high before VOOC mux switch\n");
	gpiod_direction_output(vooc->switch1_gpio, 1);
	gpiod_direction_output(vooc->switch1_ctrl_gpio, 0);
}

static int rk826_i2c_read32(struct i2c_client *client, u16 reg, u8 buf[4])
{
	u8 addr[2] = { reg & 0xff, reg >> 8 };
	struct i2c_msg msgs[2] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = sizeof(addr),
			.buf = addr,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = 4,
			.buf = buf,
		},
	};
	int ret;

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	return (ret == ARRAY_SIZE(msgs)) ? 0 : (ret < 0 ? ret : -EIO);
}

static int rk826_i2c_write32(struct i2c_client *client, u16 reg, u32 val)
{
	u8 buf[6] = {
		reg & 0xff,
		reg >> 8,
		val & 0xff,
		(val >> 8) & 0xff,
		(val >> 16) & 0xff,
		(val >> 24) & 0xff,
	};
	struct i2c_msg msg = {
		.addr = client->addr,
		.flags = 0,
		.len = sizeof(buf),
		.buf = buf,
	};
	int ret;

	ret = i2c_transfer(client->adapter, &msg, 1);
	return (ret == 1) ? 0 : (ret < 0 ? ret : -EIO);
}

/*
 * Exact stock 4.14 rk826_asic_fw_status() sequence (oplus_rk826.c#L1255).
 * Non-destructive software reset to exit ROM bootloader into factory app FW.
 * Never writes FORCE_UPDATE_FLAG or any MTP/SRAM registers.
 */
static int rk826_check_boot_status(struct rk826_vooc *vooc)
{
	u8 pre_buf[4] = { }, post_buf[4] = { };
	int pre_ret, post_ret;

	if (!vooc->client)
		return -ENODEV;

	pre_ret = rk826_i2c_read32(vooc->client, RK826_REG_SLAVE, pre_buf);
	rk826_i2c_write32(vooc->client, RK826_REG_SYS0, 0x00000000);
	rk826_i2c_write32(vooc->client, RK826_REG_SLAVE, 0x00000000);
	msleep(10);
	rk826_i2c_write32(vooc->client, RK826_REG_RESET, RK826_SW_RESET_FLAG);
	msleep(150);
	post_ret = rk826_i2c_read32(vooc->client, RK826_REG_SLAVE, post_buf);

	if (post_ret == 0 &&
	    post_buf[0] == 0x45 && post_buf[1] == 0x4c &&
	    post_buf[2] == 0x44 && post_buf[3] == 0x49) {
		dev_warn(vooc->dev,
			 "RK826 still in ROM bootloader (ELDI) after SW_RESET (pre_rc=%d pre=%*ph)\n",
			 pre_ret, 4, pre_buf);
		vooc->last_boot_probe = 0;
		return 0;
	}

	dev_info(vooc->dev,
		 "RK826 fw_status ok (pre_rc=%d pre=%*ph -> post_rc=%d post=%*ph)\n",
		 pre_ret, 4, pre_buf, post_ret, 4, post_buf);
	vooc->last_boot_probe = (post_ret < 0) ? 1 : 2;
	return 1;
}

static void rk826_reset_active(struct rk826_vooc *vooc)
{
	gpiod_direction_output(vooc->switch1_gpio, 0);
	gpiod_direction_output(vooc->reset_gpio, 1);
	usleep_range(10000, 10500);
	gpiod_set_value_cansleep(vooc->reset_gpio, 0);
	usleep_range(10000, 10500);
	gpiod_set_value_cansleep(vooc->reset_gpio, 1);
	usleep_range(5000, 5500);
}

static void rk826_reset_sleep(struct rk826_vooc *vooc)
{
	gpiod_direction_output(vooc->switch1_gpio, 0);
	gpiod_direction_output(vooc->reset_gpio, 0);
	usleep_range(10000, 10500);
	gpiod_set_value_cansleep(vooc->reset_gpio, 1);
	usleep_range(10000, 10500);
	gpiod_set_value_cansleep(vooc->reset_gpio, 0);
	usleep_range(1000, 1500);
}

static int rk826_read_ap_bit(struct rk826_vooc *vooc)
{
	rk826_set_clock_active(vooc);
	usleep_range(1000, 1100);
	rk826_set_clock_sleep(vooc);
	usleep_range(19000, 19500);
	return gpiod_get_value_cansleep(vooc->data_gpio) ? 1 : 0;
}

static void rk826_reply_mcu_4bits(struct rk826_vooc *vooc, u8 ret_info, u8 dev_type)
{
	int i;

	for (i = 0; i < 4; i++) {
		int bit = (i < 3) ? ((ret_info >> (2 - i)) & 0x1) : (dev_type & 0x1);

		gpiod_set_value_cansleep(vooc->data_gpio, bit);
		rk826_set_clock_active(vooc);
		usleep_range(1000, 1100);
		rk826_set_clock_sleep(vooc);
		usleep_range(19000, 19500);
	}
}

static void rk826_set_i2c_paused_locked(struct rk826_vooc *vooc, bool paused)
{
	if (vooc->i2c_paused == paused)
		return;
	vooc->i2c_paused = paused;
	bq27xxx_set_bus_paused(vooc->i2c_bus_dev, paused);
}

static void rk826_exit_locked(struct rk826_vooc *vooc, const char *reason,
			      bool clear_tried)
{
	bool was_active = vooc->vooc_mode || vooc->fastchg_started ||
			  vooc->i2c_paused || vooc->mt6360_suspended;

	rk826_unregister_irq_locked(vooc);
	rk826_set_switch_normal(vooc);
	if (vooc->vooc_mode || vooc->fastchg_started)
		rk826_reset_sleep(vooc);
	else
		gpiod_direction_output(vooc->reset_gpio, 0);
	rk826_set_clock_sleep(vooc);
	rk826_set_data_active(vooc);

	vooc->vooc_mode = false;
	vooc->fastchg_started = false;
	vooc->expect_adapter_model = false;
	vooc->last_level = 0;
	if (clear_tried)
		vooc->tried_this_attach = false;

	rk826_set_i2c_paused_locked(vooc, false);
	if (was_active) {
		vooc->mt6360_suspended = false;
		mt6360_charger_set_vooc_suspend(false);
		dev_info(vooc->dev, "VOOC stopped (%s), restored NORMAL_CHARGER_MODE\n",
			 reason);
	}
}

static int rk826_read_bat_props(int *temp_ddeg, int *soc, int *volt_uv, int *curr_ua)
{
	struct power_supply *bat;
	union power_supply_propval val = { };
	int ret = 0;

	bat = power_supply_get_by_name("bq27541-0");
	if (!bat)
		return -ENODEV;

	if (temp_ddeg) {
		if (power_supply_get_property(bat, POWER_SUPPLY_PROP_TEMP, &val))
			ret = -ENODATA;
		else
			*temp_ddeg = val.intval;
	}
	if (soc) {
		if (power_supply_get_property(bat, POWER_SUPPLY_PROP_CAPACITY, &val))
			ret = -ENODATA;
		else
			*soc = val.intval;
	}
	if (volt_uv) {
		if (power_supply_get_property(bat, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val))
			ret = -ENODATA;
		else
			*volt_uv = val.intval;
	}
	if (curr_ua) {
		if (power_supply_get_property(bat, POWER_SUPPLY_PROP_CURRENT_NOW, &val))
			*curr_ua = 0;
		else
			*curr_ua = val.intval;
	}

	power_supply_put(bat);
	return ret;
}

static struct power_supply *rk826_find_chg_psy(struct rk826_vooc *vooc)
{
	unsigned long flags;
	char name[64];

	spin_lock_irqsave(&vooc->psy_lock, flags);
	strscpy(name, vooc->chg_psy_name, sizeof(name));
	spin_unlock_irqrestore(&vooc->psy_lock, flags);

	if (name[0])
		return power_supply_get_by_name(name);

	return power_supply_get_by_name("mt6360-chg.3.auto");
}

static int rk826_read_chg_state(struct rk826_vooc *vooc, int *online, int *usb_type)
{
	struct power_supply *psy;
	union power_supply_propval val = { };
	int ret;

	psy = rk826_find_chg_psy(vooc);
	if (!psy)
		return -ENODEV;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_ONLINE, &val);
	if (!ret && online)
		*online = val.intval;

	if (!ret && usb_type) {
		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_USB_TYPE, &val);
		if (!ret)
			*usb_type = val.intval;
	}

	power_supply_put(psy);
	return ret;
}

static u8 rk826_compute_level(int temp_ddeg, int soc, bool *exit_temp)
{
	unsigned int cap_lvl = clamp(max_current_level, 1u, 6u);
	u8 level;

	if (temp_ddeg < 50 || temp_ddeg > 435) {
		*exit_temp = true;
		return 2;
	}
	*exit_temp = false;

	if (temp_ddeg < 120)
		level = 4;
	else if (temp_ddeg <= 390)
		level = 6;
	else if (temp_ddeg <= 410)
		level = 4;
	else if (temp_ddeg <= 425)
		level = 3;
	else
		level = 2;

	if (soc > 85 && level > 3)
		level = 3;
	else if (soc > 75 && level > 5)
		level = 5;

	if (level > cap_lvl)
		level = cap_lvl;
	return level;
}

static void rk826_stop_vooc(struct rk826_vooc *vooc, const char *reason,
			    bool clear_tried)
{
	mutex_lock(&vooc->lock);
	rk826_unregister_irq_locked(vooc);
	mutex_unlock(&vooc->lock);
	cancel_delayed_work_sync(&vooc->detect_work);
	cancel_delayed_work_sync(&vooc->probe_timeout_work);
	cancel_delayed_work_sync(&vooc->wd_work);
	cancel_work_sync(&vooc->fastchg_work);

	mutex_lock(&vooc->lock);
	rk826_exit_locked(vooc, reason, clear_tried);
	mutex_unlock(&vooc->lock);
}

static irqreturn_t rk826_data_irq_handler(int irq, void *dev_id)
{
	struct rk826_vooc *vooc = dev_id;

	schedule_work(&vooc->fastchg_work);
	return IRQ_HANDLED;
}

static void rk826_fastchg_work(struct work_struct *work)
{
	struct rk826_vooc *vooc = container_of(work, struct rk826_vooc, fastchg_work);
	bool exit_after_reply = false;
	bool need_350ms_wait = false;
	bool data_err = false;
	const char *exit_reason = "unknown";
	u8 cmd = 0, cmd_head = 0, ret_info = 0x02;
	int i;

	usleep_range(2000, 2200);
	if (gpiod_get_value_cansleep(vooc->data_gpio) != 1)
		return;

	mutex_lock(&vooc->lock);
	if (!vooc->vooc_mode) {
		mutex_unlock(&vooc->lock);
		return;
	}

	rk826_unregister_irq_locked(vooc);

	for (i = 0; i < 7; i++) {
		int bit = rk826_read_ap_bit(vooc);

		cmd |= bit << (6 - i);
		if (i == 2)
			cmd_head = cmd;
	}

	vooc->last_cmd = cmd;
	dev_dbg(vooc->dev, "rx cmd=0x%02x (expect_model=%d)\n",
		cmd, vooc->expect_adapter_model);

	if (cmd_head != 0x50 && !vooc->expect_adapter_model) {
		dev_warn(vooc->dev, "invalid VOOC command header: 0x%02x\n", cmd);
		data_err = true;
		exit_reason = "bad_header";
		goto out_err;
	}

	if (vooc->expect_adapter_model) {
		vooc->adapter_id = cmd;
		vooc->expect_adapter_model = false;
		ret_info = 0x02;
		dev_info(vooc->dev, "VOOC adapter model id: 0x%02x\n", vooc->adapter_id);
	} else {
		switch (cmd) {
		case VOOC_NOTIFY_FAST_PRESENT:
			cancel_delayed_work(&vooc->probe_timeout_work);
			mt6360_charger_set_vooc_aicr(1200000);
			rk826_set_i2c_paused_locked(vooc, true);
			mod_delayed_work(system_dfl_wq, &vooc->wd_work,
					 msecs_to_jiffies(VOOC_WATCHDOG_MS));
			vooc->fastchg_started = true;
			vooc->mt6360_suspended = false;
			vooc->expect_adapter_model = false;
			ret_info = 0x02;
			dev_info(vooc->dev, "VOOC 0x52 FAST_PRESENT (reply=0x%02x)\n",
				 ret_info);
			break;

		case VOOC_NOTIFY_ADAPTER_MODEL_FACTORY:
			vooc->expect_adapter_model = true;
			ret_info = 0x02;
			break;

		case VOOC_NOTIFY_ALLOW_READING_IIC: {
			int temp_ddeg = 250, soc = 50, volt_uv = 3800000, curr_ua = 0;
			bool was_suspended = vooc->mt6360_suspended;
			u8 prev_level = vooc->last_level;
			bool exit_temp = false;

			mod_delayed_work(system_dfl_wq, &vooc->wd_work,
					 msecs_to_jiffies(VOOC_WATCHDOG_MS));
			bq27xxx_refresh_on_bus(vooc->i2c_bus_dev);
			rk826_read_bat_props(&temp_ddeg, &soc, &volt_uv, &curr_ua);

			if (!vooc->mt6360_suspended) {
				mt6360_charger_set_vooc_suspend(true);
				vooc->mt6360_suspended = true;
			}

			ret_info = rk826_compute_level(temp_ddeg, soc, &exit_temp);
			vooc->last_level = ret_info;
			if (!was_suspended || ret_info != prev_level || exit_temp)
				dev_info(vooc->dev,
					 "VOOC 0x58: Vbat=%d mV Ibat=%d mA T=%d.%d C SOC=%d%% -> level=%u (%u mA)\n",
					 volt_uv / 1000, curr_ua / 1000,
					 temp_ddeg / 10, abs(temp_ddeg % 10),
					 soc, ret_info, vooc_current_ma[ret_info]);
			else
				dev_dbg(vooc->dev,
					"VOOC 0x58: Vbat=%d mV Ibat=%d mA T=%d.%d C SOC=%d%% -> level=%u (%u mA)\n",
					volt_uv / 1000, curr_ua / 1000,
					temp_ddeg / 10, abs(temp_ddeg % 10),
					soc, ret_info, vooc_current_ma[ret_info]);

			if (exit_temp) {
				exit_after_reply = true;
				need_350ms_wait = true;
				exit_reason = "temp_out_of_range";
				cancel_delayed_work(&vooc->wd_work);
				rk826_set_switch_normal(vooc);
				rk826_reset_sleep(vooc);
			}
			break;
		}

		case VOOC_NOTIFY_FAST_ABSENT:
			exit_reason = "fast_absent_0x54";
			exit_after_reply = true;
			need_350ms_wait = false;
			ret_info = 0x02;
			cancel_delayed_work(&vooc->wd_work);
			rk826_set_switch_normal(vooc);
			rk826_reset_sleep(vooc);
			break;

		case VOOC_NOTIFY_NORMAL_TEMP_FULL:
			exit_reason = "normal_temp_full_0x5a";
			exit_after_reply = true;
			need_350ms_wait = true;
			ret_info = 0x02;
			cancel_delayed_work(&vooc->wd_work);
			rk826_set_switch_normal(vooc);
			rk826_reset_sleep(vooc);
			break;

		case VOOC_NOTIFY_LOW_TEMP_FULL:
			exit_reason = "low_temp_full_0x53";
			exit_after_reply = true;
			need_350ms_wait = true;
			ret_info = 0x02;
			cancel_delayed_work(&vooc->wd_work);
			rk826_set_switch_normal(vooc);
			rk826_reset_sleep(vooc);
			break;

		case VOOC_NOTIFY_BAD_CONNECTED:
			exit_reason = "bad_connected_0x59";
			exit_after_reply = true;
			need_350ms_wait = true;
			ret_info = 0x02;
			cancel_delayed_work(&vooc->wd_work);
			rk826_set_switch_normal(vooc);
			rk826_reset_sleep(vooc);
			break;

		case VOOC_NOTIFY_ADAPTER_FW_UPDATE:
			exit_reason = "adapter_fw_update_0x5b";
			exit_after_reply = true;
			need_350ms_wait = false;
			ret_info = 0x02;
			cancel_delayed_work(&vooc->wd_work);
			rk826_set_switch_normal(vooc);
			rk826_reset_sleep(vooc);
			break;

		case VOOC_NOTIFY_TEMP_OVER:
			exit_reason = "temp_over_0x5c";
			exit_after_reply = true;
			need_350ms_wait = true;
			ret_info = 0x02;
			cancel_delayed_work(&vooc->wd_work);
			rk826_set_switch_normal(vooc);
			rk826_reset_sleep(vooc);
			break;

		case VOOC_NOTIFY_BTB_TEMP_OVER:
			exit_reason = "btb_temp_over_0x5d";
			exit_after_reply = true;
			need_350ms_wait = false;
			ret_info = 0x02;
			cancel_delayed_work(&vooc->wd_work);
			rk826_set_switch_normal(vooc);
			rk826_reset_sleep(vooc);
			break;

		default:
			dev_warn(vooc->dev, "unknown VOOC command: 0x%02x\n", cmd);
			data_err = true;
			exit_reason = "unknown_cmd";
			goto out_err;
		}
	}

	msleep(2);
	rk826_set_data_sleep(vooc);
	rk826_reply_mcu_4bits(vooc, ret_info, VOOC_DEVICE_TYPE_BQ27541);

out_err:
	rk826_set_data_active(vooc);
	rk826_set_clock_active(vooc);
	usleep_range(10000, 10500);
	rk826_set_clock_sleep(vooc);
	usleep_range(25000, 25500);

	if (data_err) {
		if (vooc->fastchg_started) {
			cancel_delayed_work(&vooc->probe_timeout_work);
			cancel_delayed_work(&vooc->wd_work);
			rk826_exit_locked(vooc, exit_reason, false);
		} else {
			dev_info(vooc->dev,
				 "ignoring pre-handshake data_err (0x%02x), keeping VOOC mode\n",
				 cmd);
			rk826_register_irq_locked(vooc);
		}
	} else if (exit_after_reply) {
		if (need_350ms_wait)
			usleep_range(350000, 355000);
		vooc->fastchg_started = false;
		vooc->vooc_mode = false;
		vooc->expect_adapter_model = false;
		rk826_set_i2c_paused_locked(vooc, false);
		if (vooc->mt6360_suspended) {
			vooc->mt6360_suspended = false;
			mt6360_charger_set_vooc_suspend(false);
		}
		dev_info(vooc->dev, "VOOC exited (%s), normal charging restored\n",
			 exit_reason);
	} else {
		rk826_register_irq_locked(vooc);
	}

	mutex_unlock(&vooc->lock);
}

static void rk826_probe_timeout_work(struct work_struct *work)
{
	struct rk826_vooc *vooc = container_of(work, struct rk826_vooc,
					       probe_timeout_work.work);

	mutex_lock(&vooc->lock);
	if (vooc->vooc_mode && !vooc->fastchg_started && !vooc->retry_done) {
		vooc->retry_done = true;
		dev_info(vooc->dev,
			 "VOOC attempt 1 timed out, running stock adapter reset + MCU re-reset\n");

		rk826_unregister_irq_locked(vooc);
		mt6360_charger_set_vooc_suspend(true);
		msleep(1000);
		mt6360_charger_set_vooc_suspend(false);
		mt6360_charger_set_vooc_aicr(500000);
		msleep(50);

		rk826_set_clock_sleep(vooc);
		rk826_set_data_active(vooc);
		rk826_reset_active(vooc);
		rk826_set_switch_vooc(vooc);
		rk826_check_boot_status(vooc);
		rk826_register_irq_locked(vooc);

		dev_info(vooc->dev,
			 "retry handshake gpios: usb_on=%d sw1=%d sw1_ctrl=%d rst=%d clk=%d data=%d boot_probe=%d\n",
			 vooc->usb_on_gpio ? gpiod_get_value_cansleep(vooc->usb_on_gpio) : -1,
			 gpiod_get_value_cansleep(vooc->switch1_gpio),
			 gpiod_get_value_cansleep(vooc->switch1_ctrl_gpio),
			 gpiod_get_value_cansleep(vooc->reset_gpio),
			 gpiod_get_value_cansleep(vooc->clock_gpio),
			 gpiod_get_value_cansleep(vooc->data_gpio),
			 vooc->last_boot_probe);

		mod_delayed_work(system_dfl_wq, &vooc->probe_timeout_work,
				 msecs_to_jiffies(VOOC_PROBE_TIMEOUT_MS));
		mutex_unlock(&vooc->lock);
		return;
	}

	if (vooc->vooc_mode && !vooc->fastchg_started) {
		dev_info(vooc->dev,
			 "probe timeout gpios: usb_on=%d sw1=%d rst=%d clk=%d data=%d boot_probe=%d\n",
			 vooc->usb_on_gpio ? gpiod_get_value_cansleep(vooc->usb_on_gpio) : -1,
			 gpiod_get_value_cansleep(vooc->switch1_gpio),
			 gpiod_get_value_cansleep(vooc->reset_gpio),
			 gpiod_get_value_cansleep(vooc->clock_gpio),
			 gpiod_get_value_cansleep(vooc->data_gpio),
			 vooc->last_boot_probe);
		rk826_exit_locked(vooc, "no_vooc_adapter_timeout", false);
	}
	mutex_unlock(&vooc->lock);
}

static void rk826_wd_work(struct work_struct *work)
{
	struct rk826_vooc *vooc = container_of(work, struct rk826_vooc, wd_work.work);

	mutex_lock(&vooc->lock);
	if (vooc->vooc_mode || vooc->fastchg_started)
		rk826_exit_locked(vooc, "watchdog_timeout", false);
	mutex_unlock(&vooc->lock);
}

static void rk826_detect_work(struct work_struct *work)
{
	struct rk826_vooc *vooc = container_of(work, struct rk826_vooc,
					       detect_work.work);
	int online = 0, usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	int temp_ddeg = 250, soc = 50, volt_uv = 3800000;

	if (!enable)
		return;

	if (rk826_read_chg_state(vooc, &online, &usb_type))
		return;
	if (!online || usb_type != POWER_SUPPLY_USB_TYPE_DCP)
		return;

	if (rk826_read_bat_props(&temp_ddeg, &soc, &volt_uv, NULL)) {
		dev_info(vooc->dev, "skipping VOOC detect: bq27541 not ready\n");
		return;
	}

	if (temp_ddeg < 50 || temp_ddeg >= 430 || soc < 1 || soc > 85 ||
	    volt_uv < 3350000 || volt_uv >= 4350000) {
		dev_info(vooc->dev,
			 "skipping VOOC detect: T=%d.%d C SOC=%d%% Vbat=%d mV\n",
			 temp_ddeg / 10, abs(temp_ddeg % 10), soc, volt_uv / 1000);
		return;
	}

	mutex_lock(&vooc->lock);
	if (vooc->vooc_mode || vooc->tried_this_attach) {
		mutex_unlock(&vooc->lock);
		return;
	}

	vooc->tried_this_attach = true;
	vooc->retry_done = false;
	vooc->vooc_mode = true;
	vooc->fastchg_started = false;
	vooc->expect_adapter_model = false;
	vooc->adapter_id = 0;
	vooc->last_level = 0;

	dev_info(vooc->dev,
		 "DCP detected (T=%d.%d C SOC=%d%% Vbat=%d mV), starting RK826 handshake\n",
		 temp_ddeg / 10, abs(temp_ddeg % 10), soc, volt_uv / 1000);

	/* Match stock 4.14 initial DCP current during VOOC handshake */
	mt6360_charger_set_vooc_aicr(500000);
	if (vooc->usb_on_gpio) {
		gpiod_direction_output(vooc->usb_on_gpio, 1);
		msleep(100);
	}
	rk826_set_clock_sleep(vooc);
	rk826_set_data_active(vooc);
	rk826_reset_active(vooc);
	rk826_set_switch_vooc(vooc);
	rk826_check_boot_status(vooc);
	rk826_register_irq_locked(vooc);

	dev_info(vooc->dev,
		 "handshake gpios: usb_on=%d sw1=%d sw1_ctrl=%d rst=%d clk=%d data=%d boot_probe=%d\n",
		 vooc->usb_on_gpio ? gpiod_get_value_cansleep(vooc->usb_on_gpio) : -1,
		 gpiod_get_value_cansleep(vooc->switch1_gpio),
		 gpiod_get_value_cansleep(vooc->switch1_ctrl_gpio),
		 gpiod_get_value_cansleep(vooc->reset_gpio),
		 gpiod_get_value_cansleep(vooc->clock_gpio),
		 gpiod_get_value_cansleep(vooc->data_gpio),
		 vooc->last_boot_probe);

	mod_delayed_work(system_dfl_wq, &vooc->probe_timeout_work,
			 msecs_to_jiffies(VOOC_PROBE_TIMEOUT_MS));
	mutex_unlock(&vooc->lock);
}

static void rk826_psy_work(struct work_struct *work)
{
	struct rk826_vooc *vooc = container_of(work, struct rk826_vooc, psy_work);
	int online = 0, usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;

	if (rk826_read_chg_state(vooc, &online, &usb_type))
		return;

	if (!online) {
		rk826_stop_vooc(vooc, "vbus_unplug", true);
		return;
	}

	if (enable && usb_type == POWER_SUPPLY_USB_TYPE_DCP) {
		mutex_lock(&vooc->lock);
		if (!vooc->vooc_mode && !vooc->tried_this_attach)
			mod_delayed_work(system_dfl_wq, &vooc->detect_work,
					 msecs_to_jiffies(VOOC_DETECT_DELAY_MS));
		mutex_unlock(&vooc->lock);
	} else {
		cancel_delayed_work(&vooc->detect_work);
	}
}

static int rk826_psy_notifier_cb(struct notifier_block *nb,
				 unsigned long event, void *data)
{
	struct rk826_vooc *vooc = container_of(nb, struct rk826_vooc, psy_nb);
	struct power_supply *psy = data;
	unsigned long flags;

	if (event != PSY_EVENT_PROP_CHANGED || !psy || !psy->desc || !psy->desc->name)
		return NOTIFY_OK;
	if (strncmp(psy->desc->name, "mt6360-chg", 10) != 0)
		return NOTIFY_OK;

	spin_lock_irqsave(&vooc->psy_lock, flags);
	strscpy(vooc->chg_psy_name, psy->desc->name, sizeof(vooc->chg_psy_name));
	spin_unlock_irqrestore(&vooc->psy_lock, flags);

	schedule_work(&vooc->psy_work);
	return NOTIFY_OK;
}

static ssize_t status_show(struct device *dev,
			   struct device_attribute *attr, char *buf)
{
	struct rk826_vooc *vooc = dev_get_drvdata(dev);
	ssize_t len;

	mutex_lock(&vooc->lock);
	len = sysfs_emit(buf,
			 "vooc_mode=%d fastchg_started=%d adapter_id=0x%02x last_cmd=0x%02x last_level=%u max_level=%u i2c_paused=%d mt6360_suspended=%d tried_this_attach=%d asic_id=%d usb_on=%d boot_probe=%d\n",
			 vooc->vooc_mode, vooc->fastchg_started,
			 vooc->adapter_id, vooc->last_cmd, vooc->last_level,
			 clamp(max_current_level, 1u, 6u), vooc->i2c_paused,
			 vooc->mt6360_suspended, vooc->tried_this_attach,
			 vooc->asic_id_val,
			 vooc->usb_on_gpio ? gpiod_get_value_cansleep(vooc->usb_on_gpio) : -1,
			 vooc->last_boot_probe);
	mutex_unlock(&vooc->lock);

	return len;
}
static DEVICE_ATTR_RO(status);

static struct attribute *rk826_attrs[] = {
	&dev_attr_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(rk826);

static int rk826_vooc_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct rk826_vooc *vooc;
	int ret;

	vooc = devm_kzalloc(dev, sizeof(*vooc), GFP_KERNEL);
	if (!vooc)
		return -ENOMEM;

	vooc->dev = dev;
	vooc->client = client;
	vooc->i2c_bus_dev = &client->adapter->dev;
	vooc->asic_id_val = -1;
	vooc->last_boot_probe = -1;

	mutex_init(&vooc->lock);
	spin_lock_init(&vooc->psy_lock);

	INIT_WORK(&vooc->psy_work, rk826_psy_work);
	INIT_WORK(&vooc->fastchg_work, rk826_fastchg_work);
	INIT_DELAYED_WORK(&vooc->detect_work, rk826_detect_work);
	INIT_DELAYED_WORK(&vooc->probe_timeout_work, rk826_probe_timeout_work);
	INIT_DELAYED_WORK(&vooc->wd_work, rk826_wd_work);

	i2c_set_clientdata(client, vooc);

	/* Safe initial levels: NORMAL_CHARGER_MODE, RK826 asleep, AP_CLK high */
	vooc->usb_on_gpio = devm_gpiod_get_optional(dev, "usb-on", GPIOD_OUT_LOW);
	if (IS_ERR(vooc->usb_on_gpio))
		return dev_err_probe(dev, PTR_ERR(vooc->usb_on_gpio),
				     "failed to get usb-on gpio\n");

	vooc->switch1_gpio = devm_gpiod_get(dev, "switch1", GPIOD_OUT_LOW);
	if (IS_ERR(vooc->switch1_gpio))
		return dev_err_probe(dev, PTR_ERR(vooc->switch1_gpio),
				     "failed to get switch1 gpio\n");

	vooc->switch1_ctrl_gpio = devm_gpiod_get(dev, "switch1-ctrl", GPIOD_OUT_LOW);
	if (IS_ERR(vooc->switch1_ctrl_gpio))
		return dev_err_probe(dev, PTR_ERR(vooc->switch1_ctrl_gpio),
				     "failed to get switch1-ctrl gpio\n");

	vooc->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(vooc->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(vooc->reset_gpio),
				     "failed to get reset gpio\n");

	vooc->clock_gpio = devm_gpiod_get(dev, "clock", GPIOD_OUT_HIGH);
	if (IS_ERR(vooc->clock_gpio))
		return dev_err_probe(dev, PTR_ERR(vooc->clock_gpio),
				     "failed to get clock gpio\n");

	vooc->data_gpio = devm_gpiod_get(dev, "data", GPIOD_IN);
	if (IS_ERR(vooc->data_gpio))
		return dev_err_probe(dev, PTR_ERR(vooc->data_gpio),
				     "failed to get data gpio\n");

	vooc->asic_id_gpio = devm_gpiod_get_optional(dev, "asic-id", GPIOD_IN);
	if (IS_ERR(vooc->asic_id_gpio))
		return dev_err_probe(dev, PTR_ERR(vooc->asic_id_gpio),
				     "failed to get asic-id gpio\n");
	if (vooc->asic_id_gpio)
		vooc->asic_id_val = gpiod_get_value_cansleep(vooc->asic_id_gpio);

	vooc->data_irq = gpiod_to_irq(vooc->data_gpio);
	if (vooc->data_irq < 0)
		return dev_err_probe(dev, vooc->data_irq,
				     "failed to map data gpio irq\n");

	vooc->psy_nb.notifier_call = rk826_psy_notifier_cb;
	ret = power_supply_reg_notifier(&vooc->psy_nb);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register psy notifier\n");

	schedule_work(&vooc->psy_work);

	dev_info(dev, "RK826 VOOC 4.0 ready (NORMAL_CHARGER_MODE, usb_on=%d, asic_id=%d (pull-down), irq=%d)\n",
		 vooc->usb_on_gpio ? 1 : 0, vooc->asic_id_val, vooc->data_irq);
	return 0;
}

static void rk826_vooc_remove(struct i2c_client *client)
{
	struct rk826_vooc *vooc = i2c_get_clientdata(client);

	power_supply_unreg_notifier(&vooc->psy_nb);
	cancel_work_sync(&vooc->psy_work);
	rk826_stop_vooc(vooc, "remove", true);
}

static void rk826_vooc_shutdown(struct i2c_client *client)
{
	struct rk826_vooc *vooc = i2c_get_clientdata(client);

	power_supply_unreg_notifier(&vooc->psy_nb);
	cancel_work_sync(&vooc->psy_work);
	rk826_stop_vooc(vooc, "shutdown", true);
}

static const struct of_device_id rk826_vooc_of_match[] = {
	{ .compatible = "oplus,rk826-vooc" },
	{ }
};
MODULE_DEVICE_TABLE(of, rk826_vooc_of_match);

static const struct i2c_device_id rk826_vooc_id[] = {
	{ "rk826-vooc" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, rk826_vooc_id);

static struct i2c_driver rk826_vooc_driver = {
	.driver = {
		.name = "oplus-rk826-vooc",
		.of_match_table = rk826_vooc_of_match,
		.dev_groups = rk826_groups,
	},
	.probe = rk826_vooc_probe,
	.remove = rk826_vooc_remove,
	.shutdown = rk826_vooc_shutdown,
	.id_table = rk826_vooc_id,
};
module_i2c_driver(rk826_vooc_driver);

MODULE_DESCRIPTION("Oplus/Realme RK826 VOOC 4.0 Fast Charge Controller");
MODULE_LICENSE("GPL");
