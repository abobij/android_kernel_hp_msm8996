// SPDX-License-Identifier: GPL-2.0
/*
 * STMicroelectronics FTS 36:70 touchscreen in the HP Elite x3.
 *
 * This controller uses the register and event layout from the HP
 * HFCA 0.42.238 stock kernel. It runs its existing on-controller firmware.
 */
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of_gpio.h>
#include <linux/regulator/consumer.h>

#define FTS_EVENT_SIZE		8
#define FTS_MAX_EVENTS		63
#define FTS_SLOTS		10
#define FTS_X_MAX		1439
#define FTS_Y_MAX		2559

#define FTS_READ_EVENT		0x85
#define FTS_READ_FIFO		0x86
#define FTS_SENSE_OFF		0x92
#define FTS_SENSE_ON		0x93
#define FTS_FLUSH_FIFO		0xa1
#define FTS_EVENT_ENTER		0x03
#define FTS_EVENT_LEAVE		0x04
#define FTS_EVENT_MOVE		0x05
#define FTS_EVENT_READY		0x10

struct falkon_fts {
	struct i2c_client *client;
	struct input_dev *input;
	struct regulator_bulk_data supplies[2];
	int reset_gpio;
	bool irq_enabled;
};

static int falkon_fts_read(struct i2c_client *client, const u8 *cmd, int cmd_len,
			   u8 *data, int len)
{
	struct i2c_msg messages[] = {
		{ .addr = client->addr, .len = cmd_len, .buf = (u8 *)cmd },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = len,
		  .buf = data },
	};
	int ret = i2c_transfer(client->adapter, messages, ARRAY_SIZE(messages));

	if (ret < 0)
		return ret;
	return ret == ARRAY_SIZE(messages) ? 0 : -EIO;
}

static int falkon_fts_write(struct i2c_client *client, const u8 *data, int len)
{
	int ret = i2c_master_send(client, data, len);

	if (ret < 0)
		return ret;
	return ret == len ? 0 : -EIO;
}

static int falkon_fts_controller_irq(struct i2c_client *client, bool enable)
{
	const u8 cmd[] = { 0xb6, 0x00, 0x2c, enable ? 0x41 : 0x00 };

	return falkon_fts_write(client, cmd, sizeof(cmd));
}

static void falkon_fts_release_slots(struct input_dev *input)
{
	int slot;

	for (slot = 0; slot < FTS_SLOTS; slot++) {
		input_mt_slot(input, slot);
		input_mt_report_slot_state(input, MT_TOOL_FINGER, false);
	}
	input_mt_sync_frame(input);
	input_sync(input);
}

static int falkon_fts_start(struct falkon_fts *fts)
{
	static const u8 reset[] = { 0xb6, 0x00, 0x28, 0x80 };
	static const u8 read_id[] = { 0xb6, 0x00, 0x04 };
	const u8 read_event = FTS_READ_EVENT;
	const u8 sense_on = FTS_SENSE_ON;
	const u8 flush = FTS_FLUSH_FIFO;
	struct i2c_client *client = fts->client;
	u8 data[FTS_EVENT_SIZE];
	int attempt, ret;

	gpio_set_value_cansleep(fts->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpio_set_value_cansleep(fts->reset_gpio, 1);
	msleep(70);

	ret = falkon_fts_write(client, reset, sizeof(reset));
	if (ret)
		return ret;
	usleep_range(5000, 6000);
	for (attempt = 0; attempt < 50; attempt++) {
		ret = falkon_fts_read(client, &read_event, 1, data, sizeof(data));
		if (ret)
			return ret;
		if (data[0] == FTS_EVENT_READY)
			break;
		msleep(10);
	}
	if (attempt == 50)
		return -ETIMEDOUT;

	ret = falkon_fts_read(client, read_id, sizeof(read_id), data,
			      sizeof(data));
	if (ret)
		return ret;
	if (data[1] != 0x36 || data[2] != 0x70) {
		dev_err(&client->dev, "unexpected chip ID %02x:%02x\n",
			data[1], data[2]);
		return -ENODEV;
	}

	ret = falkon_fts_controller_irq(client, false);
	if (ret)
		return ret;
	ret = falkon_fts_write(client, &sense_on, 1);
	if (ret)
		return ret;
	return falkon_fts_write(client, &flush, 1);
}

static irqreturn_t falkon_fts_irq(int irq, void *data)
{
	static const u8 read_count[] = { 0xb6, 0x00, 0x23 };
	const u8 read_fifo = FTS_READ_FIFO;
	struct falkon_fts *fts = data;
	struct input_dev *input = fts->input;
	u8 events[FTS_MAX_EVENTS][FTS_EVENT_SIZE], count[2];
	unsigned int i, event_count;
	int ret;

	ret = falkon_fts_read(fts->client, read_count, sizeof(read_count),
			      count, sizeof(count));
	if (ret)
		goto read_error;

	event_count = count[1] >> 1;
	if (!event_count || event_count > FTS_MAX_EVENTS)
		return IRQ_HANDLED;

	ret = falkon_fts_read(fts->client, &read_fifo, 1, events[0],
			      event_count * FTS_EVENT_SIZE);
	if (ret)
		goto read_error;

	for (i = 0; i < event_count; i++) {
		const u8 *event = events[i];
		unsigned int slot = event[1] & 0x0f;
		unsigned int x, y, pressure;

		if (event[0] == FTS_EVENT_READY) {
			falkon_fts_release_slots(input);
			continue;
		}
		if (slot >= FTS_SLOTS)
			continue;
		switch (event[0]) {
		case FTS_EVENT_ENTER:
		case FTS_EVENT_MOVE:
			x = (event[2] << 4) | (event[4] >> 4);
			y = (event[3] << 4) | (event[4] & 0x0f);
			pressure = event[5] & 0x3f;
			input_mt_slot(input, slot);
			input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
			input_report_abs(input, ABS_MT_POSITION_X,
					 min(x, (unsigned int)FTS_X_MAX));
			input_report_abs(input, ABS_MT_POSITION_Y,
					 min(y, (unsigned int)FTS_Y_MAX));
			input_report_abs(input, ABS_MT_TOUCH_MAJOR, pressure);
			input_report_abs(input, ABS_MT_PRESSURE, pressure);
			break;
		case FTS_EVENT_LEAVE:
			input_mt_slot(input, slot);
			input_mt_report_slot_state(input, MT_TOOL_FINGER, false);
			break;
		}
	}
	input_mt_sync_frame(input);
	input_sync(input);
	return IRQ_HANDLED;

read_error:
	dev_err_ratelimited(&fts->client->dev, "event read failed: %d\n", ret);
	return IRQ_HANDLED;
}

static void falkon_fts_power_off(void *data)
{
	struct falkon_fts *fts = data;

	gpio_set_value_cansleep(fts->reset_gpio, 0);
	regulator_bulk_disable(ARRAY_SIZE(fts->supplies), fts->supplies);
}

static int falkon_fts_probe(struct i2c_client *client,
			    const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct device_node *node = dev->of_node;
	struct input_dev *input;
	struct falkon_fts *fts;
	int irq_gpio, irq, ret, i;

	if (!node || !i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	fts = devm_kzalloc(dev, sizeof(*fts), GFP_KERNEL);
	if (!fts)
		return -ENOMEM;
	fts->client = client;
	i2c_set_clientdata(client, fts);

	ret = of_property_read_string(node, "touch,regulator_vdd",
				      &fts->supplies[0].supply);
	if (ret)
		return ret;
	ret = of_property_read_string(node, "touch,regulator_vddio",
				      &fts->supplies[1].supply);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(fts->supplies); i++) {
		struct regulator_bulk_data *supply = &fts->supplies[i];

		/* The factory DT names both rails without supply phandles. */
		supply->consumer = devm_regulator_get_optional(dev,
							      supply->supply);
		if (IS_ERR(supply->consumer)) {
			ret = PTR_ERR(supply->consumer);
			return ret == -ENODEV ? -EPROBE_DEFER : ret;
		}
	}

	fts->reset_gpio = of_get_named_gpio(node, "touch,reset-gpio", 0);
	if (fts->reset_gpio < 0)
		return fts->reset_gpio;
	ret = devm_gpio_request_one(dev, fts->reset_gpio, GPIOF_OUT_INIT_LOW,
				   "fts_reset");
	if (ret)
		return ret;

	irq_gpio = of_get_named_gpio(node, "touch,irq-gpio", 0);
	if (irq_gpio < 0)
		return irq_gpio;
	ret = devm_gpio_request_one(dev, irq_gpio, GPIOF_IN, "fts_irq");
	if (ret)
		return ret;
	irq = gpio_to_irq(irq_gpio);
	if (irq < 0)
		return irq;
	client->irq = irq;

	ret = regulator_bulk_enable(ARRAY_SIZE(fts->supplies), fts->supplies);
	if (ret)
		return ret;
	ret = devm_add_action(dev, falkon_fts_power_off, fts);
	if (ret) {
		falkon_fts_power_off(fts);
		return ret;
	}

	ret = falkon_fts_start(fts);
	if (ret) {
		dev_err(dev, "controller initialization failed: %d\n", ret);
		return ret;
	}

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	fts->input = input;
	input->name = "ST FTS touchscreen";
	input->id.bustype = BUS_I2C;
	input_set_abs_params(input, ABS_MT_POSITION_X, 0, FTS_X_MAX, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, FTS_Y_MAX, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 0x3f, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0, 0x3f, 0, 0);
	ret = input_mt_init_slots(input, FTS_SLOTS, INPUT_MT_DIRECT);
	if (ret)
		return ret;
	ret = input_register_device(input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, NULL, falkon_fts_irq,
					IRQF_TRIGGER_LOW | IRQF_ONESHOT,
					dev_name(dev), fts);
	if (ret)
		return ret;
	ret = falkon_fts_controller_irq(client, true);
	if (ret)
		return ret;
	fts->irq_enabled = true;

	dev_info(dev, "ST FTS 36:70 touchscreen registered\n");
	return 0;
}

static int __maybe_unused falkon_fts_suspend(struct device *dev)
{
	const u8 sense_off = FTS_SENSE_OFF;
	struct falkon_fts *fts = i2c_get_clientdata(to_i2c_client(dev));

	if (fts->irq_enabled) {
		disable_irq(fts->client->irq);
		fts->irq_enabled = false;
	}
	falkon_fts_release_slots(fts->input);
	falkon_fts_controller_irq(fts->client, false);
	falkon_fts_write(fts->client, &sense_off, 1);
	gpio_set_value_cansleep(fts->reset_gpio, 0);
	return 0;
}

static int __maybe_unused falkon_fts_resume(struct device *dev)
{
	struct falkon_fts *fts = i2c_get_clientdata(to_i2c_client(dev));
	int ret;

	ret = falkon_fts_start(fts);
	if (!ret)
		ret = falkon_fts_controller_irq(fts->client, true);
	if (ret) {
		dev_err(dev, "controller resume failed: %d\n", ret);
		return ret;
	}
	enable_irq(fts->client->irq);
	fts->irq_enabled = true;
	return 0;
}

static SIMPLE_DEV_PM_OPS(falkon_fts_pm_ops, falkon_fts_suspend,
			 falkon_fts_resume);

static const struct of_device_id falkon_fts_of_match[] = {
	{ .compatible = "st,fts" },
	{ }
};
MODULE_DEVICE_TABLE(of, falkon_fts_of_match);

static const struct i2c_device_id falkon_fts_ids[] = {
	{ "fts_falkon", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, falkon_fts_ids);

static struct i2c_driver falkon_fts_driver = {
	.driver = {
		.name = "fts_falkon",
		.of_match_table = falkon_fts_of_match,
		.pm = &falkon_fts_pm_ops,
	},
	.probe = falkon_fts_probe,
	.id_table = falkon_fts_ids,
};
module_i2c_driver(falkon_fts_driver);

MODULE_DESCRIPTION("HP Elite x3 STMicroelectronics FTS touchscreen");
MODULE_LICENSE("GPL v2");
