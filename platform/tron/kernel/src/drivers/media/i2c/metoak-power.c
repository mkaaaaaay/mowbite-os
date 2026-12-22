// SPDX-License-Identifier: GPL-2.0
/*
 * Power of the Metoak stereo camera module ("xc_power" in the vendor device tree) and the order of its start: "test"
 * switches the module on, "fpga" carries a heartbeat that toggles every second for as long as the system runs, as the
 * vendor kernel does. The module comes up beside the boot, in a work item: each camera driver is registered once its
 * chip had the vendor's time, so that a bound driver means a chip that is up. Last comes the supply the other chips
 * on the module's bus wait for, a child node: nothing touches the bus before.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/timer.h>
#include <linux/workqueue.h>

#include "metoak-stereo.h"

/* From the power to the reset of the Simor, and from there to the bridge behind it (vendor: 4 s plus 2 s). */
#define METOAK_POWER_MS		3000
#define METOAK_SIMOR_MS		6000
#define METOAK_BEAT		HZ

struct metoak_power {
	struct device *dev;
	struct gpio_desc *fpga;
	struct gpio_desc *test;
	struct timer_list beat;
	int level;
	struct work_struct start;
};

/* A timer as in the vendor kernel, so the beat keeps its pace under load; the GPIO bank never sleeps. */
static void metoak_power_beat(struct timer_list *t)
{
	struct metoak_power *p = from_timer(p, t, beat);

	p->level = !p->level;
	gpiod_set_value(p->fpga, p->level);
	mod_timer(&p->beat, jiffies + METOAK_BEAT);
}

static void metoak_del_driver(void *driver)
{
	i2c_del_driver(driver);
}

/* Registers the driver of a camera chip for as long as the power driver is bound. */
static int metoak_add_driver(struct device *dev, struct i2c_driver *driver)
{
	int ret = i2c_add_driver(driver) ?: devm_add_action_or_reset(dev, metoak_del_driver, driver);

	if (ret)
		dev_err(dev, "no driver %s: %d\n", driver->driver.name, ret);
	return ret;
}

static void metoak_power_start(struct work_struct *work)
{
	struct metoak_power *p = container_of(work, struct metoak_power, start);
	int ret;

	msleep(METOAK_POWER_MS);
	if (metoak_add_driver(p->dev, &mosimor_driver))
		return;
	msleep(METOAK_SIMOR_MS);
	metoak_add_driver(p->dev, &xc9080_driver);
	dev_info(p->dev, "camera module up\n");
	ret = devm_of_platform_populate(p->dev);
	if (ret)
		dev_err(p->dev, "no supply for the other chips: %d\n", ret);
}

static int metoak_power_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct metoak_power *p;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->dev = dev;
	p->fpga = devm_gpiod_get(dev, "fpga", GPIOD_OUT_HIGH);
	if (IS_ERR(p->fpga))
		return dev_err_probe(dev, PTR_ERR(p->fpga), "no fpga line\n");
	p->test = devm_gpiod_get(dev, "test", GPIOD_OUT_HIGH);
	if (IS_ERR(p->test))
		return dev_err_probe(dev, PTR_ERR(p->test), "no test line\n");
	if (gpiod_cansleep(p->fpga))
		return dev_err_probe(dev, -EINVAL, "fpga line on a sleeping GPIO chip\n");
	platform_set_drvdata(pdev, p);

	/* The first beat sets the line high again, then it alternates: high 2 s, then 1 s each. */
	timer_setup(&p->beat, metoak_power_beat, 0);
	mod_timer(&p->beat, jiffies + METOAK_BEAT);

	INIT_WORK(&p->start, metoak_power_start);
	queue_work(system_long_wq, &p->start);
	dev_info(dev, "camera module powered\n");
	return 0;
}

static void metoak_power_remove(struct platform_device *pdev)
{
	struct metoak_power *p = platform_get_drvdata(pdev);

	cancel_work_sync(&p->start);
	timer_delete_sync(&p->beat);
}

static const struct of_device_id metoak_power_of_match[] = {
	{ .compatible = "xc_power" },
	{}
};
MODULE_DEVICE_TABLE(of, metoak_power_of_match);

static struct platform_driver metoak_power_driver = {
	.driver = {
		.name = "metoak-power",
		.of_match_table = metoak_power_of_match,
	},
	.probe = metoak_power_probe,
	.remove = metoak_power_remove,
};
module_platform_driver(metoak_power_driver);

MODULE_DESCRIPTION("Metoak stereo camera module of the Airseekers Tron");
MODULE_LICENSE("GPL v2");
