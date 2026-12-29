// SPDX-License-Identifier: GPL-2.0-only
/*
 * Cleanly blank the Realme X2 Pro (samurai) Samsung SOFEF03F_M AMOLED panel
 * as soon as TLMM probes so ABL's splash framebuffer doesn't turn into
 * white+blue stripes before msm.ko + panel-samsung-sofef03f.ko load.
 */

#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/printk.h>
#include <linux/workqueue.h>

static struct delayed_work samurai_blank_work;
static int samurai_blank_tries;

static void samurai_blank_fn(struct work_struct *work)
{
	struct device_node *np;
	struct gpio_desc *rst, *vci;

	np = of_find_compatible_node(NULL, NULL, "samsung,sofef03f-m");
	if (!np)
		return;

	rst = fwnode_gpiod_get_index(of_fwnode_handle(np), "reset", 0,
				     GPIOD_OUT_HIGH, "samurai-early-rst");
	vci = fwnode_gpiod_get_index(of_fwnode_handle(np), "vci", 0,
				     GPIOD_OUT_LOW, "samurai-early-vci");
	of_node_put(np);

	if ((IS_ERR(rst) && PTR_ERR(rst) == -EPROBE_DEFER) ||
	    (IS_ERR(vci) && PTR_ERR(vci) == -EPROBE_DEFER)) {
		if (!IS_ERR(rst))
			gpiod_put(rst);
		if (!IS_ERR(vci))
			gpiod_put(vci);
		if (++samurai_blank_tries < 100)
			schedule_delayed_work(&samurai_blank_work, msecs_to_jiffies(10));
		return;
	}

	pr_info("samurai_early_panel_blank: OK on try %d (rst=%d vci=%d)\n",
		samurai_blank_tries + 1,
		IS_ERR(rst) ? (int)PTR_ERR(rst) : 0,
		IS_ERR(vci) ? (int)PTR_ERR(vci) : 0);

	/* Release descriptors immediately while keeping hardware output pins LOW */
	if (!IS_ERR(rst))
		gpiod_put(rst);
	if (!IS_ERR(vci))
		gpiod_put(vci);
}

static int __init samurai_early_panel_blank_init(void)
{
	INIT_DELAYED_WORK(&samurai_blank_work, samurai_blank_fn);
	schedule_delayed_work(&samurai_blank_work, 0);
	return 0;
}
device_initcall(samurai_early_panel_blank_init);
