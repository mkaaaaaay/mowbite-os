// SPDX-License-Identifier: GPL-2.0
/*
 * Power of the Metoak stereo camera module ("xc_power" in the vendor device tree): "test" switches the module on,
 * "fpga" carries a heartbeat that toggles every second for as long as the system runs, as the vendor kernel does.
 * The probe returns once the module had its 3 s to settle; the Simor driver waits for that.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/timer.h>

#include "metoak-stereo.h"

#define METOAK_SETTLE_MS	3000
#define METOAK_BEAT		HZ

struct metoak_power {
	struct gpio_desc *fpga;
	struct gpio_desc *test;
	struct timer_list beat;
	int level;
};

/* A timer as in the vendor kernel, so the beat keeps its pace under load; the GPIO bank never sleeps. */
static void metoak_power_beat(struct timer_list *t)
{
	struct metoak_power *p = from_timer(p, t, beat);

	p->level = !p->level;
	gpiod_set_value(p->fpga, p->level);
	mod_timer(&p->beat, jiffies + METOAK_BEAT);
}

static int metoak_power_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct metoak_power *p;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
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

	msleep(METOAK_SETTLE_MS);
	smp_store_release(&metoak_powered, true); /* pairs with mosimor_probe() */
	dev_info(dev, "camera module powered\n");
	return 0;
}

static int metoak_power_remove(struct platform_device *pdev)
{
	struct metoak_power *p = platform_get_drvdata(pdev);

	del_timer_sync(&p->beat);
	return 0;
}

static const struct of_device_id metoak_power_of_match[] = {
	{ .compatible = "xc_power" },
	{}
};
MODULE_DEVICE_TABLE(of, metoak_power_of_match);

struct platform_driver metoak_power_driver = {
	.driver = {
		.name = "metoak-power",
		.of_match_table = metoak_power_of_match,
	},
	.probe = metoak_power_probe,
	.remove = metoak_power_remove,
};
