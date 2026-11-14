// SPDX-License-Identifier: GPL-2.0
// lcffix.c — 运行期 LCF 屏蔽 + SVOOC cool_down / curve_num 调流 kretprobe 模块
//
// 三个注入点（全部受 lcf_enable 总开关门控，默认 lcf_enable=0 fail-safe）：
//   1. __lcf_strategy_get_data / lcf_strategy_get_data：返回前把出参 *ret_val 归零，
//      避免 STRATEGY_LOW_CURR_FULL 触发 CHG_FULL_VOTER 投出 ufcs_disable=1。
//   2. oplus_adsp_voocphy_set_curve_num：svooc_curve_soc0=1 时屏蔽 soc_range 高位为 0。
//   3. oplus_adsp_voocphy_set_cool_down：svooc_curr_ma>0 时钳位至 svooc_max_ma 并改写档位/电流。
//
// 卸载零残留：exit 中按注册状态反注册全部 kretprobe，无内存/状态残留。
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/kprobes.h>
#include <linux/kernel.h>
#include <linux/types.h>
#include <linux/atomic.h>

#define LCF_MAXACTIVE 32

/* fail-safe：默认不生效，必须用户态显式写 1 */
static bool lcf_enable;
module_param(lcf_enable, bool, 0644);
MODULE_PARM_DESC(lcf_enable, "1 = enable LCF and SVOOC kretprobe hooks (default 0, fail-safe)");

static bool lcf_debug;
module_param(lcf_debug, bool, 0644);
MODULE_PARM_DESC(lcf_debug, "1 = verbose kmsg");

static atomic_t lcf_seen   = ATOMIC_INIT(0); /* 目标函数被调用次数 */
static atomic_t lcf_forced = ATOMIC_INIT(0); /* *ret_val 被改回 0 的次数 */
/* 漏挡计数用 kretprobe 内建 lcf_krp.nmissed（只读），不再单独维护 */

static bool svooc_curve_soc0;
module_param(svooc_curve_soc0, bool, 0644);
MODULE_PARM_DESC(svooc_curve_soc0, "1 = mask SVOOC curve_num soc_range bits to 0 (default 0)");

static int svooc_curr_ma;
module_param(svooc_curr_ma, int, 0644);
MODULE_PARM_DESC(svooc_curr_ma, "SVOOC cool_down override mA (0 = passthrough)");

static int svooc_max_ma = 9500;
module_param(svooc_max_ma, int, 0644);
MODULE_PARM_DESC(svooc_max_ma, "SVOOC cool_down max clamp mA (default 9500, max 12500)");

static atomic_t svooc_curve_seen   = ATOMIC_INIT(0);
static atomic_t svooc_curve_forced = ATOMIC_INIT(0);
static atomic_t svooc_cd_seen      = ATOMIC_INIT(0);
static atomic_t svooc_cd_forced    = ATOMIC_INIT(0);

static bool svooc_curve_registered;
static bool svooc_cd_registered;

/* 按顺序尝试的符号名。两者都满足「x1 = 出参指针」：
 *   __lcf_strategy_get_data(s, ret, off)      —— 核心判据，主目标
 *   lcf_strategy_get_data(s, ret)             —— ops vtable 入口，32B 包装
 * （lcf_strategy_get_custom_data 的出参在 x2，不列入。） */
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

	if (READ_ONCE(lcf_enable) && d->ret_val && *d->ret_val) {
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

static int svooc_noop_return(struct kretprobe_instance *ri, struct pt_regs *regs)
{
	return 0;
}

static int svooc_curve_entry(struct kretprobe_instance *ri, struct pt_regs *regs)
{
	u32 orig, masked;

	atomic_inc(&svooc_curve_seen);
	if (!READ_ONCE(lcf_enable))
		return 0;
	if (READ_ONCE(svooc_curve_soc0)) {
		orig = (u32)regs->regs[0];
		masked = orig & 0x0fU;
		if (masked != orig) {
			regs->regs[0] = (u64)masked;
			atomic_inc(&svooc_curve_forced);
			if (READ_ONCE(lcf_debug))
				pr_info("lcffix: curve_num 0x%x -> 0x%x\n", orig, masked);
		}
	}
	return 0;
}

static struct kretprobe svooc_curve_krp = {
	.kp.symbol_name = "oplus_adsp_voocphy_set_curve_num",
	.entry_handler  = svooc_curve_entry,
	.handler        = svooc_noop_return,
	.data_size      = 0,
	.maxactive      = LCF_MAXACTIVE,
};

static int svooc_ma_to_level(int ma)
{
	if (ma <= 1500) return 1;
	if (ma <= 2000) return 3;
	if (ma <= 2500) return 4;
	if (ma <= 3000) return 5;
	if (ma <= 3500) return 6;
	if (ma <= 4000) return 7;
	if (ma <= 4500) return 8;
	if (ma <= 5000) return 9;
	if (ma <= 5500) return 10;
	if (ma <= 6000) return 11;
	if (ma <= 6300) return 12;
	if (ma <= 6500) return 13;
	if (ma <= 7000) return 14;
	if (ma <= 7500) return 15;
	if (ma <= 8000) return 16;
	if (ma <= 8500) return 17;
	if (ma <= 9000) return 18;
	if (ma <= 9500) return 19;
	if (ma <= 10000) return 20;
	if (ma <= 10500) return 21;
	if (ma <= 11000) return 22;
	if (ma <= 11500) return 23;
	if (ma <= 12000) return 24;
	return 25;
}

static int svooc_cd_entry(struct kretprobe_instance *ri, struct pt_regs *regs)
{
	int curr, cap, target, lvl;

	atomic_inc(&svooc_cd_seen);
	if (!READ_ONCE(lcf_enable))
		return 0;
	curr = READ_ONCE(svooc_curr_ma);
	if (curr > 0) {
		cap = READ_ONCE(svooc_max_ma);
		if (cap < 300)
			cap = 300;
		if (cap > 12500)
			cap = 12500;
		target = curr;
		if (target < 300)
			target = 300;
		if (target > cap)
			target = cap;
		lvl = svooc_ma_to_level(target);
		regs->regs[0] = (u64)(u32)lvl;
		regs->regs[1] = (u64)(u32)target;
		atomic_inc(&svooc_cd_forced);
		if (READ_ONCE(lcf_debug))
			pr_info("lcffix: cool_down forced lvl=%d curr=%d\n", lvl, target);
	}
	return 0;
}

static struct kretprobe svooc_cd_krp = {
	.kp.symbol_name = "oplus_adsp_voocphy_set_cool_down",
	.entry_handler  = svooc_cd_entry,
	.handler        = svooc_noop_return,
	.data_size      = 0,
	.maxactive      = LCF_MAXACTIVE,
};

/* 只读统计参数（手写 itoa，避免引入 scnprintf 的新 CRC） */
static int lcf_itoa(char *buf, int v)
{
	int n = 0, i;
	char rev[12];
	int r = 0;

	if (v < 0) { buf[n++] = '-'; v = -v; }
	if (v == 0) { buf[n++] = '0'; }
	else {
		while (v > 0) { rev[r++] = '0' + (v % 10); v /= 10; }
		for (i = r - 1; i >= 0; i--) buf[n++] = rev[i];
	}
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

static int svooc_stat_get(char *buf, const struct kernel_param *kp)
{
	int n = 0;

	n += lcf_itoa(buf + n, atomic_read(&svooc_cd_seen));
	buf[n++] = ' ';
	n += lcf_itoa(buf + n, atomic_read(&svooc_cd_forced));
	buf[n++] = ' ';
	n += lcf_itoa(buf + n, svooc_cd_krp.nmissed);
	buf[n++] = ' ';
	n += lcf_itoa(buf + n, atomic_read(&svooc_curve_seen));
	buf[n++] = ' ';
	n += lcf_itoa(buf + n, atomic_read(&svooc_curve_forced));
	buf[n++] = ' ';
	n += lcf_itoa(buf + n, svooc_curve_krp.nmissed);
	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops svooc_stat_ops = { .get = svooc_stat_get };
static int svooc_stat_val;
module_param_cb(svooc_stat, &svooc_stat_ops, &svooc_stat_val, 0444);
MODULE_PARM_DESC(svooc_stat, "read: cd_seen cd_forced cd_nmissed curve_seen curve_forced curve_nmissed");

static int __init lcffix_init(void)
{
	const char *chosen = NULL;
	int i, ret = -ENOENT, sret;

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

	svooc_curve_krp.kp.addr = NULL;
	sret = register_kretprobe(&svooc_curve_krp);
	if (!sret) {
		svooc_curve_registered = true;
		pr_info("lcffix: svooc curve probe ready @ %s (addr=%px)\n",
			svooc_curve_krp.kp.symbol_name, svooc_curve_krp.kp.addr);
	} else {
		pr_warn("lcffix: svooc curve probe unavailable (%d)\n", sret);
	}

	svooc_cd_krp.kp.addr = NULL;
	sret = register_kretprobe(&svooc_cd_krp);
	if (!sret) {
		svooc_cd_registered = true;
		pr_info("lcffix: svooc cool_down probe ready @ %s (addr=%px)\n",
			svooc_cd_krp.kp.symbol_name, svooc_cd_krp.kp.addr);
	} else {
		pr_warn("lcffix: svooc cool_down probe unavailable (%d)\n", sret);
	}

	pr_info("lcffix: ready @ %s (addr=%px, enable=%d, maxactive=%d)\n",
		chosen, lcf_krp.kp.addr, lcf_enable, LCF_MAXACTIVE);
	pr_info("lcffix: 写入 /sys/module/lcffix/parameters/lcf_enable=1 才生效\n");
	return 0;
}

static void __exit lcffix_exit(void)
{
	if (svooc_cd_registered)
		unregister_kretprobe(&svooc_cd_krp);
	if (svooc_curve_registered)
		unregister_kretprobe(&svooc_curve_krp);
	unregister_kretprobe(&lcf_krp);
	pr_info("lcffix: unloaded (seen=%d forced=%d nmissed=%d cd=%d/%d curve=%d/%d)\n",
		atomic_read(&lcf_seen), atomic_read(&lcf_forced), lcf_krp.nmissed,
		atomic_read(&svooc_cd_seen), atomic_read(&svooc_cd_forced),
		atomic_read(&svooc_curve_seen), atomic_read(&svooc_curve_forced));
}

module_init(lcffix_init);
module_exit(lcffix_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("OnePlus 13: neutralize STRATEGY_LOW_CURR_FULL and SVOOC limiters via kretprobe");
