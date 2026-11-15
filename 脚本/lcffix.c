// SPDX-License-Identifier: GPL-2.0
/*
 * lcffix.c — 运行期 LCF (STRATEGY_LOW_CURR_FULL) 屏蔽 kretprobe 模块
 *
 * 唯一注入点（受 lcf_enable 总开关门控，默认 lcf_enable=0 fail-safe）：
 *   __lcf_strategy_get_data / lcf_strategy_get_data：
 *     返回前将出参 *ret_val 归零，避免 STRATEGY_LOW_CURR_FULL 触发
 *     CHG_FULL_VOTER 投出 ufcs_disable=1。
 *
 * 卸载零残留：exit 中反注册 kretprobe，无内存或状态残留。
 */
#include <linux/atomic.h>
#include <linux/kernel.h>
#include <linux/kprobes.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/types.h>

#define LCF_MAXACTIVE 32

/* fail-safe：默认不生效，必须用户态显式写 1 */
static bool lcf_enable;
module_param(lcf_enable, bool, 0644);
MODULE_PARM_DESC(lcf_enable, "1 = enable LCF kretprobe hook (default 0, fail-safe)");

static bool lcf_debug;
module_param(lcf_debug, bool, 0644);
MODULE_PARM_DESC(lcf_debug, "1 = verbose kmsg");

static atomic_t lcf_seen   = ATOMIC_INIT(0); /* 目标函数被调用次数 */
static atomic_t lcf_forced = ATOMIC_INIT(0); /* *ret_val 被改回 0 的次数 */
/* 漏挡计数使用 kretprobe 内建 lcf_krp.nmissed（只读），不再单独维护 */

/*
 * 按顺序尝试的符号名，两者都满足「x1 = 出参指针」：
 *   __lcf_strategy_get_data(s, ret, off) —— 核心判据，主目标
 *   lcf_strategy_get_data(s, ret)        —— ops vtable 入口，32B 包装
 * （lcf_strategy_get_custom_data 的出参在 x2，不列入。）
 */
static const char * const lcf_syms[] = {
	"__lcf_strategy_get_data",
	"lcf_strategy_get_data",
};

struct lcf_inst {
	int *ret_val;
};

static int lcf_entry(struct kretprobe_instance *ri, struct pt_regs *regs)
{
	struct lcf_inst *d = (struct lcf_inst *)ri->data;

	d->ret_val = (int *)regs->regs[1];	/* x1 = 出参指针 */
	atomic_inc(&lcf_seen);
	return 0;
}

static int lcf_return(struct kretprobe_instance *ri, struct pt_regs *regs)
{
	struct lcf_inst *d = (struct lcf_inst *)ri->data;

	if (!READ_ONCE(lcf_enable) || !d->ret_val)
		return 0;

	if (READ_ONCE(*d->ret_val)) {
		WRITE_ONCE(*d->ret_val, 0);
		atomic_inc(&lcf_forced);
		if (READ_ONCE(lcf_debug))
			pr_info("lcffix: *ret_val forced 0 (seen=%d forced=%d)\n",
				atomic_read(&lcf_seen), atomic_read(&lcf_forced));
	}
	return 0;
}

static struct kretprobe lcf_krp = {
	.kp.symbol_name = NULL,
	.entry_handler  = lcf_entry,
	.handler        = lcf_return,
	.data_size      = sizeof(struct lcf_inst),
	.maxactive      = LCF_MAXACTIVE,
};

/* 只读统计参数（手写 itoa，避免引入 scnprintf 的新 CRC） */
static int lcf_itoa(char *buf, int v)
{
	char rev[12];
	unsigned int u;
	int n = 0, r = 0, i;

	if (v < 0) {
		buf[n++] = '-';
		u = 0U - (unsigned int)v;
	} else {
		u = (unsigned int)v;
	}

	if (u == 0U) {
		buf[n++] = '0';
		return n;
	}

	while (u > 0U) {
		rev[r++] = '0' + (u % 10U);
		u /= 10U;
	}
	for (i = r - 1; i >= 0; i--)
		buf[n++] = rev[i];

	return n;
}

static int lcf_stat_get(char *buf, const struct kernel_param *kp)
{
	int n = 0;

	n += lcf_itoa(buf + n, atomic_read(&lcf_seen));
	buf[n++] = ' ';
	n += lcf_itoa(buf + n, atomic_read(&lcf_forced));
	buf[n++] = ' ';
	/* kretprobe 自己的漏挡计数（实例分配失败/并发超 maxactive 时递增） */
	n += lcf_itoa(buf + n, lcf_krp.nmissed);
	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops lcf_stat_ops = { .get = lcf_stat_get };
static int lcf_stat_val;
module_param_cb(lcf_stat, &lcf_stat_ops, &lcf_stat_val, 0444);
MODULE_PARM_DESC(lcf_stat, "read: seen forced nmissed");

static int __init lcffix_init(void)
{
	const char *chosen = NULL;
	int i, ret = -ENOENT;

	for (i = 0; i < ARRAY_SIZE(lcf_syms); i++) {
		lcf_krp.kp.symbol_name = lcf_syms[i];
		lcf_krp.kp.addr = NULL;
		ret = register_kretprobe(&lcf_krp);
		if (!ret) {
			chosen = lcf_syms[i];
			break;
		}
		pr_warn("lcffix: register_kretprobe(%s) -> %d\n", lcf_syms[i], ret);
	}

	if (!chosen) {
		pr_err("lcffix: 无可用符号，拒绝加载（fail-safe）\n");
		return -ENOENT;
	}

	pr_info("lcffix: ready @ %s (addr=%px, enable=%d, maxactive=%d)\n",
		chosen, lcf_krp.kp.addr, lcf_enable, LCF_MAXACTIVE);
	pr_info("lcffix: 写入 /sys/module/lcffix/parameters/lcf_enable=1 才生效\n");
	return 0;
}

static void __exit lcffix_exit(void)
{
	unregister_kretprobe(&lcf_krp);
	pr_info("lcffix: unloaded (seen=%d forced=%d nmissed=%d)\n",
		atomic_read(&lcf_seen), atomic_read(&lcf_forced), lcf_krp.nmissed);
}

module_init(lcffix_init);
module_exit(lcffix_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("OnePlus 13: neutralize STRATEGY_LOW_CURR_FULL via kretprobe");
