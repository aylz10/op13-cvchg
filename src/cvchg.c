// SPDX-License-Identifier: GPL-2.0
/*
 * cvchg 内核辅助模块 —— 一加13 三协议恒压充电
 *
 * 两个注入点（都在厂商驱动 oplus_chg_v2.ko 内）：
 *
 *  A) 阶梯末档改写 kprobe（puc_strategy_get_data 的 v2 实现）
 *     把三方 PPS/UFCS 充电曲线末档的 target_vbat 从 4500mV 抬到 ladder_vbat(默认 4570)，
 *     避免策略在 4500 就 curve exit 掉回 5V。
 *     ∵ 该函数有两份同名 LOCAL 实现、且 delta/结构偏移每个小版本都不同，
 *     故用「puc2_strategy_register 锚点自定位 + 指纹校验」在加载时动态解析，而非硬编码。
 *
 *  B) 满充票拦截 kprobe（vote）
 *     仅针对 PPS_DISABLE / PPS_NOT_ALLOW / UFCS_DISABLE / UFCS_NOT_ALLOW 四条 votable，
 *     将 CHG_FULL_VOTER（en->0）及 CHG_FULL_COOL_VOTER / CHG_FULL_WARM_VOTER（en->0, val->0）
 *     撤票，阻止内核"低电流误判满充"以及 44.5℃ WARM 区间 4130mV 满充锁死导致 PPS/UFCS 退 5V，
 *     同时绝不误伤 CHG_DISABLE / VOOC_DISABLE 及 BATT_TEMP/BTB_TEMP/IBAT_OVER 等安全 voter。
 *
 * 历史：v1.6.x 之前的 LCF kretprobe（__lcf_strategy_get_data）已于 v1.7.0 移除 ——
 * 实测 full_hook 完全覆盖其作用（LCF 关闭 + full_hook 开启，3%→100% 零掉压）。
 */
#include <linux/atomic.h>
#include <linux/irqflags.h>
#include <linux/kernel.h>
#include <linux/kprobes.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/types.h>

/* 手写 itoa：只读参数的格式化，避免引入 scnprintf 的未导出符号 */
static int int_str(char *buf, int v)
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

static void puc_restore_all(void);

/* ============================================================================
 * 满充投票屏蔽（full_hook）—— 把第三方 PPS / UFCS 的"满充退出"推迟到 4560mV
 *
 * 背景（见 报告/CI、BF）：
 *   - PPS 满充判定内联在 oplus_pps_monitor_work，读 pps_full_*（cool/normal_sw=4500、
 *     normal_hw=4540、warm=4130），去抖后向 PPS_DISABLE 投 CHG_FULL_VOTER=1，
 *     并向 PPS_NOT_ALLOW 投 CHG_FULL_COOL_VOTER；这两票是"退出 PPS"的两道门。
 *   - UFCS 满充判定在 oplus_ufcs_monitor_work（三方组 4500/4500/4540，原厂组 4600/4600/4610，
 *     warm 4130），同样投 UFCS_DISABLE 的 CHG_FULL_VOTER。
 *   - 这些阈值只在 probe 时解析进 chip 字段，运行期没有 sysfs 回写口；用户态 force 会
 *     压掉整条 votable 的全部 voter（含安全保护），不可用于常驻。
 *
 * 注入点：vote(votable, client_name, en, val)（oplus_chg_v2 的 LOCAL 符号，kallsyms 可见）
 *   双重白名单过滤：
 *     1) votable->name 严格限定为 PPS_DISABLE / PPS_NOT_ALLOW / UFCS_DISABLE / UFCS_NOT_ALLOW；
 *     2) client 为 CHG_FULL_VOTER 时，将入参 en(x2) 置 0（撤票）；
 *        client 为 CHG_FULL_COOL_VOTER 或 CHG_FULL_WARM_VOTER 时，将入参 en(x2) 置 0 且清 val(x3)=0；
 *        真机实测确认 PPS_NOT_ALLOW 与 UFCS_NOT_ALLOW 均为 type=Min，清 en=0 撤票可避免保留
 *        en=1,val=0 时经 Min 聚合屏蔽 BTB_TEMP_OVER / BATT_TEMP 等同 votable 安全票。
 *   ⇒ 注意：刻意不拦截 UFCS_DISABLE 的 SWITCH_TEMP_RANGE（反汇编证实其切入时已将状态置 0x13 且
 *     将温区索引清 0，强拦会卡死在 0x13 每 500ms 重复下发 4000mA PDO + msleep(200)；放行后
 *     oplus_ufcs_switch_check_work 会在 ~2s 内自清并重入，而 CHG_FULL_WARM_VOTER 已拦截，
 *     配合 puc_pre 抬高 strategy_temp_warm 末档 4130->4570mV 即可跨 44.5℃ 稳跑 9V）。
 *   ⇒ 其余 votable（CHG_DISABLE / VOOC_DISABLE 等）及同 votable 内其余安全 voter
 *     （IBAT_OVER/BATT_TEMP/BTB_TEMP/CP_OFFLINE/NO_DATA/TIMEOUT…）全部保持原样。
 *
 * fail-safe：
 *   - 默认 full_hook=0，仅由用户态 cvchg.sh 在 ENGAGE 接管期显式置 1；
 *   - 若指针不合法（NULL / 非内核空间 / ERR_PTR），只累加 full_seen、不修改任何寄存器；
 *   - 真正的电压收口与温度保护由用户态 cvchg.sh 负责（FAILSAFE 及 FULL_HOOK_MAX_TEMP 默认 50.0℃、
 *     切协议/释放/退出时均立即将 full_hook 置 0 交还内核）。
 * ==========================================================================*/
static bool full_hook;
module_param(full_hook, bool, 0644);
MODULE_PARM_DESC(full_hook, "1 = suppress CHG_FULL / CHG_FULL_COOL / CHG_FULL_WARM on PPS/UFCS votables (default 0)");

static bool full_debug;
module_param(full_debug, bool, 0644);
MODULE_PARM_DESC(full_debug, "1 = verbose kmsg for full_hook");

static atomic_t full_seen    = ATOMIC_INIT(0); /* vote() 被调用次数 */
static atomic_t full_blocked = ATOMIC_INIT(0); /* 实际改写次数 */

#define KADDR_MIN 0xffff000000000000UL
#define KADDR_MAX ((unsigned long)-4095UL)

/* 统一内核指针校验：排除 NULL、用户态/非规范地址以及 ERR_PTR(-4095..-1) */
static inline bool kaddr_valid(unsigned long p)
{
	return p >= KADDR_MIN && p < KADDR_MAX;
}

static bool kname_eq(const char *p, const char *lit, int len)
{
	int i;
	char c;

	if (!kaddr_valid((unsigned long)p))
		return false;
	for (i = 0; i < len; i++) {
		c = READ_ONCE(p[i]);
		if (c != lit[i])
			return false;
	}
	return true;
}

/* 前置声明：字节读取助手（定义在文件后半部） */
static int puc_rd(void *dst, const void *src, size_t n);
static unsigned long puc_rd_u64(const void *src);
static u32 puc_rd_u32(const void *src);

/* 严格校验 votable->name，仅放行 PPS_DISABLE / PPS_NOT_ALLOW / UFCS_DISABLE / UFCS_NOT_ALLOW */
static bool vote_target_votable(unsigned long votable)
{
	unsigned long name_ptr;

	if (!kaddr_valid(votable) || (votable & 7))
		return false;
	/* votable->name 在 +0x0（见 oplus_chg_v2 votable_name(): ldr x0, [x0]）*/
	name_ptr = puc_rd_u64((const void *)votable);
	if (!kaddr_valid(name_ptr))
		return false;
	return kname_eq((const char *)name_ptr, "PPS_DISABLE", 12) ||
	       kname_eq((const char *)name_ptr, "PPS_NOT_ALLOW", 14) ||
	       kname_eq((const char *)name_ptr, "UFCS_DISABLE", 13) ||
	       kname_eq((const char *)name_ptr, "UFCS_NOT_ALLOW", 15);
}

#ifdef CVCHG_ENABLE_UFCS_PROBE
/* ============================================================================
 * 调试专用只读探针（默认编译宏关闭，需显式 -DCVCHG_ENABLE_UFCS_PROBE 启用）：
 * 确认 UFCS 电流上限的三处落点关系：
 *   chip+0xf1c  = votable MIN 聚合结果（oplus_ufcs_curr_vote_callback 写入）
 *   chip+0xbd4  = MAX_VOTER 的初值来源（本机 9100，来自 DT）
 *   chip+0x101c = ufcs_pr_set_pdo 二次夹断后的实际 PDO 电流
 * 只读、不改任何值。写 ufcs_probe=1 生效，值变化时才打印（上限 400 条）。
 * ==========================================================================*/
static bool ufcs_probe;
module_param(ufcs_probe, bool, 0644);
MODULE_PARM_DESC(ufcs_probe, "1 = dump UFCS_CURR vote + chip{f1c,bd4,pdo} (read-only, debug build)");

static atomic_t ufcs_dumps = ATOMIC_INIT(0);
static u32 ufcs_lf1c, ufcs_lbd4, ufcs_lpdo;

static void ufcs_probe_vote(unsigned long votable, const char *client, u32 en, u32 val)
{
	unsigned long name_ptr, chip;
	u32 f1c, bd4, pdo;

	if (!kaddr_valid(votable) || (votable & 7))
		return;
	/* votable->name 在 +0x0，严格匹配完整字符串 "UFCS_CURR" */
	name_ptr = puc_rd_u64((const void *)votable);
	if (!kname_eq((const char *)name_ptr, "UFCS_CURR", 10))
		return;
	chip = puc_rd_u64((const void *)(votable + 0x168));
	if (!kaddr_valid(chip) || (chip & 7))
		return;
	f1c = puc_rd_u32((const void *)(chip + 0xf1c));
	bd4 = puc_rd_u32((const void *)(chip + 0xbd4));
	pdo = puc_rd_u32((const void *)(chip + 0x101c));
	if (f1c == READ_ONCE(ufcs_lf1c) &&
	    bd4 == READ_ONCE(ufcs_lbd4) &&
	    pdo == READ_ONCE(ufcs_lpdo))
		return;
	WRITE_ONCE(ufcs_lf1c, f1c);
	WRITE_ONCE(ufcs_lbd4, bd4);
	WRITE_ONCE(ufcs_lpdo, pdo);
	if (atomic_inc_return(&ufcs_dumps) > 400)
		return;
	pr_info("cvchg: UFCS_CURR vote cli=%s en=%u val=%u | f1c=%u bd4=%u pdo=%u\n",
		kaddr_valid((unsigned long)client) ? client : "?",
		en, val, f1c, bd4, pdo);
}
#endif /* CVCHG_ENABLE_UFCS_PROBE */

static int vote_pre(struct kprobe *kp, struct pt_regs *regs)
{
	const char *client = (const char *)regs->regs[1];	/* x1 = client name */
	unsigned long votable = (unsigned long)regs->regs[0];	/* x0 = votable */

#ifdef CVCHG_ENABLE_UFCS_PROBE
	if (READ_ONCE(ufcs_probe))
		ufcs_probe_vote(votable, client, (u32)regs->regs[2], (u32)regs->regs[3]);
#endif

	if (!READ_ONCE(full_hook))
		return 0;

	atomic_inc(&full_seen);

	if (kname_eq(client, "CHG_FULL_VOTER", 15)) {
		if (((u32)regs->regs[2] & 1u) && vote_target_votable(votable)) {
			regs->regs[2] = 0;			/* en = 0 */
			atomic_inc(&full_blocked);
			if (READ_ONCE(full_debug))
				pr_info("cvchg: block CHG_FULL_VOTER (en->0)\n");
		}
		return 0;
	}

	if (kname_eq(client, "CHG_FULL_COOL_VOTER", 20)) {
		if (((u32)regs->regs[2] & 1u) && vote_target_votable(votable)) {
			regs->regs[2] = 0;			/* en = 0（明确撤票，防 VOTE_MIN 副效应）*/
			regs->regs[3] = 0;			/* val = 0（同步清值）*/
			atomic_inc(&full_blocked);
			if (READ_ONCE(full_debug))
				pr_info("cvchg: block CHG_FULL_COOL_VOTER (en->0 val->0)\n");
		}
		return 0;
	}

	if (kname_eq(client, "CHG_FULL_WARM_VOTER", 20)) {
		if (((u32)regs->regs[2] & 1u) && vote_target_votable(votable)) {
			regs->regs[2] = 0;			/* en = 0（明确撤票，防 44.5℃ 锁死 UFCS_NOT_ALLOW）*/
			regs->regs[3] = 0;			/* val = 0（同步清值）*/
			atomic_inc(&full_blocked);
			if (READ_ONCE(full_debug))
				pr_info("cvchg: block CHG_FULL_WARM_VOTER (en->0 val->0)\n");
		}
	}
	return 0;
}

static struct kprobe vote_kp = {
	.symbol_name = "vote",
	.pre_handler = vote_pre,
};

static bool vote_kp_ok;

static int full_stat_get(char *buf, const struct kernel_param *kp)
{
	int n = 0;

	n += int_str(buf + n, atomic_read(&full_seen));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&full_blocked));
	buf[n++] = ' ';
	n += int_str(buf + n, vote_kp_ok ? 1 : 0);
	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops full_stat_ops = { .get = full_stat_get };
module_param_cb(full_stat, &full_stat_ops, NULL, 0444);
MODULE_PARM_DESC(full_stat, "read: vote_seen blocked kprobe_ok");

/* ============================================================================
 * 阶梯表运行期改写参数（见下方 puc_kp）
 *   ladder_hook  1 = 允许改写曲线末档 target_vbat（默认 0，由 cvchg.sh 在 ENGAGE 后开启）
 *   ladder_vbat  末档目标电压 mV（默认 4570 = 原厂 UFCS 末档值；强制校验 4400..4600）
 *   ladder_probe 1 = 打印曲线末档行（诊断用，默认 0）
 * ==========================================================================*/
static int puc_hook_set(const char *val, const struct kernel_param *kp);
static int puc_hook_get(char *buf, const struct kernel_param *kp);
static const struct kernel_param_ops puc_hook_ops = { .set = puc_hook_set, .get = puc_hook_get };
static int ladder_hook;   /* 0/1 */
module_param_cb(ladder_hook, &puc_hook_ops, &ladder_hook, 0644);
MODULE_PARM_DESC(ladder_hook, "1 = allow last-row target_vbat rewrite; 0 = disable and restore (default 0)");

static int ladder_vbat = 4570;

static int ladder_vbat_set(const char *val, const struct kernel_param *kp)
{
	int v = 0, ret = kstrtoint(val, 0, &v);

	if (ret)
		return ret;
	if (v < 4400 || v > 4600)
		return -EINVAL;
	WRITE_ONCE(ladder_vbat, v);
	return 0;
}

static int ladder_vbat_get(char *buf, const struct kernel_param *kp)
{
	int n = int_str(buf, READ_ONCE(ladder_vbat));

	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops ladder_vbat_ops = {
	.set = ladder_vbat_set,
	.get = ladder_vbat_get,
};
module_param_cb(ladder_vbat, &ladder_vbat_ops, &ladder_vbat, 0644);
MODULE_PARM_DESC(ladder_vbat, "target mV for last level (4400..4600, default 4570)");

static bool ladder_probe;
module_param(ladder_probe, bool, 0644);
MODULE_PARM_DESC(ladder_probe, "1 = log puc_strategy last row (read-only)");

/* 调试用：忽略校验中毒状态强制改写（默认 0）*/
static bool ladder_force;
module_param(ladder_force, bool, 0644);
MODULE_PARM_DESC(ladder_force, "1 = ignore poison and patch anyway (debug only)");

/* ============================================================================
 * PPS/UFCS 阶梯表运行期改写（ladder_hook）—— 离线 RE 结论
 *
 * puc_strategy_get_data(puc, out)（copy2，实际由 vtable 调用）：
 *   puc + g_desc_off     -> curve_desc { rows@+0x0, num@+0x8 }
 *                           （g_desc_off 随小版本变化：如 C15=0x2f0 / C16.0.5=0x310 / C16.0.10 & C17=0x378）
 *   puc + g_desc_off + 8 -> cur_level（档位索引）
 *   row = rows + cur_level * 0x14；行结构 5×u32（20B），其中 row[1](+0x04) = target_vbat，
 *   row[3](+0x0c) = flags（bit0=1 标示末档）
 *   推进条件：vbat > row[cur].target_vbat -> cur++；cur >= num -> "curve exit"
 *
 * 所以"改表"= 把**最后一行的 target_vbat** 抬高至 ladder_vbat（默认 4570mV）：
 *   index 到 num-1 就停住，不再越界 -> 不打印 curve exit -> PPS/UFCS 不退。
 *
 * 定位方式：默认通过全局唯一锚点 puc2_strategy_register 动态解析 copy2 入口地址与 g_desc_off；
 *   仅在显式传入加载参数 ladder_dup_delta (>0) 时走 symbol_name + offset 手工兜底。
 * ==========================================================================*/
#define PUC_DUP_DELTA   0x2d1c	/* 参考基线：C16.0.10.501 (0x1a4314 - 0x1a15f8) */
#define PUC_DESC_OFF    0x378	/* 手工 delta 兜底默认偏移（自动锚点模式下动态解析覆盖）*/
#define PUC_ROW_SZ      0x14
#define PUC_ROW_VBAT    0x04

/* 前置声明：入口序言校验 */
static bool puc_entry_ok(u32 insn);

/* ============================================================================
 * 跨版本锚点自定位
 * 问题：puc_strategy_get_data 有两份同名 LOCAL 函数，vtable 用第二份；两份的 delta
 *       每个小版本都不同（实测 0x2654/0x26f0/0x260c/0x2698/0x2d1c/0x2f3c），
 *       结构体偏移也不同（0x2f0 / 0x310 / 0x378）。硬编码必然失效。
 * 做法：puc2_strategy_register 在全部已知版本（C15~C17）里都是唯一的 36 字节 GLOBAL 函数，
 *       其前几条指令用 adrp + add(sh=0) 装载 v2 描述符地址；desc+0x38 就是 get_data 指针。
 *       于是完全不依赖 delta / 结构表，OTA 后自动跟。任一步失败 -> 不注册钩子（fail-closed）。
 * ==========================================================================*/
static unsigned long g_puc_addr;   /* 解析出的 get_data 实际地址 */
static int g_desc_off = PUC_DESC_OFF;
static int g_ladder_src;           /* 0=未启用 1=锚点 2=手工 delta */

static int ladder_dup_delta;       /* >0 = 加载时手工指定 delta（兜底/调试，仅加载时生效）*/
module_param(ladder_dup_delta, int, 0444);
MODULE_PARM_DESC(ladder_dup_delta, "manual dup delta for puc_strategy_get_data (0 = auto anchor, >=0)");

static u32 cv_rd32(unsigned long a)
{
	u32 v = 0;

	puc_rd(&v, (const void *)a, 4);
	return v;
}

/* adrp Xd, imm ; add Xd, Xd, #imm12 (sh=0) -> 绝对地址 */
static unsigned long cv_adrp_add(unsigned long pc, u32 adrp, u32 add)
{
	long immhi = (long)((adrp >> 5) & 0x7FFFFu);
	long immlo = (long)((adrp >> 29) & 0x3u);
	long imm = (immhi << 2) | immlo;

	if (imm & (1L << 20))
		imm -= (1L << 21);
	imm <<= 12;
	return (pc & ~0xFFFUL) + (unsigned long)imm + (unsigned long)((add >> 10) & 0xFFFu);
}

static unsigned long cv_anchor_desc(unsigned long fn)
{
	u32 w[8];
	int i;

	for (i = 0; i < 8; i++)
		w[i] = cv_rd32(fn + i * 4);
	for (i = 0; i + 1 < 8; i++) {
		if ((w[i] & 0x9F000000u) != 0x90000000u)		/* adrp */
			continue;
		if ((w[i + 1] & 0xFFC00000u) != 0x91000000u)	/* add Xd, Xn, #imm12, lsl #0 (sh=0) */
			continue;
		if ((w[i] & 0x1Fu) != (w[i + 1] & 0x1Fu))		/* Rd 相同 */
			continue;
		if ((w[i] & 0x1Fu) != ((w[i + 1] >> 5) & 0x1Fu))/* Rn == Rd */
			continue;
		return cv_adrp_add(fn + i * 4, w[i], w[i + 1]);
	}
	return 0;
}

/* 在 get_data 入口 64 条指令内找来自 puc（x0 或其 mov xM,x0 别名）的
 * ldr Xt,[base,#o1] 与随后同基址家族 ldr Wt,[base,#o1+8]（验证 curve_desc + cur_level 布局）。
 * 跨 C15~C17 7 个实机 OTA 镜像已验证：w[i] 均以 x0 为基址，w[j] 以 x0 或 x20(mov x20,x0) 为基址。 */
static bool cv_fingerprint(unsigned long fn, int *desc_off)
{
	u32 w[64];
	u32 base_mask = 1u << 0; /* 已知持有 puc 指针的寄存器位图，初始仅含 x0 */
	int i, j;

	for (i = 0; i < 64; i++)
		w[i] = cv_rd32(fn + i * 4);
	for (i = 0; i < 64; i++) {
		int o1;
		u32 rn1;

		/* 记录序言中 mov xRd, x0（即 orr xRd, xzr, x0: 0xAA0003E0 | Rd）*/
		if ((w[i] & 0xFFFFFFE0u) == 0xAA0003E0u) {
			u32 rd = w[i] & 0x1Fu;

			if (rd < 31)
				base_mask |= (1u << rd);
			continue;
		}
		if ((w[i] & 0xFFC00000u) != 0xF9400000u)	/* ldr Xt,[Xn,#imm] */
			continue;
		rn1 = (w[i] >> 5) & 0x1Fu;
		if (rn1 != 0 && !(base_mask & (1u << rn1)))	/* 基址必须为 x0 或其别名 */
			continue;
		o1 = (int)(((w[i] >> 10) & 0xFFFu) * 8);
		if (o1 < 0x200 || o1 > 0x400)
			continue;
		{
			u32 inner_mask = base_mask;

			for (j = i + 1; j < 64; j++) {
				int o2;
				u32 rn2;

				if ((w[j] & 0xFFFFFFE0u) == 0xAA0003E0u) {
					u32 rd = w[j] & 0x1Fu;

					if (rd < 31)
						inner_mask |= (1u << rd);
					continue;
				}
				if ((w[j] & 0xFFC00000u) != 0xB9400000u)/* ldr Wt,[Xm,#imm] */
					continue;
				rn2 = (w[j] >> 5) & 0x1Fu;
				if (!(inner_mask & (1u << rn2)))	/* 与 puc 同源基址 */
					continue;
				o2 = (int)(((w[j] >> 10) & 0xFFFu) * 4);
				if (o2 != o1 + 8)
					continue;
				*desc_off = o1;
				return true;
			}
		}
	}
	return false;
}

/* 行步长指纹：函数体内应出现 mov w?,#0x14 */
static bool cv_has_stride(unsigned long fn)
{
	u32 w[64];
	int i;

	for (i = 0; i < 64; i++)
		w[i] = cv_rd32(fn + i * 4);
	for (i = 0; i < 64; i++)
		if ((w[i] & 0xFF800000u) == 0x52800000u && ((w[i] >> 5) & 0xFFFFu) == 0x14u)
			return true;
	return false;
}

/* 返回 0 且 g_puc_addr 非 0 表示锚点解析成功 */
static int cv_resolve_puc(void)
{
	struct kprobe anchor = { .symbol_name = "puc2_strategy_register" };
	unsigned long an, desc, gd;
	int doff = 0;

	if (register_kprobe(&anchor)) {
		pr_err("cvchg: anchor puc2_strategy_register 不可解析\n");
		return -ENOENT;
	}
	an = (unsigned long)anchor.addr;
	unregister_kprobe(&anchor);

	if (!kaddr_valid(an) || (an & 3)) {
		pr_err("cvchg: anchor 地址非法 %#lx\n", an);
		return -EINVAL;
	}
	desc = cv_anchor_desc(an);
	if (!kaddr_valid(desc) || (desc & 7)) {
		pr_err("cvchg: anchor desc 解码失败 %#lx\n", desc);
		return -EINVAL;
	}
	gd = puc_rd_u64((const void *)(desc + 0x38));
	if (!kaddr_valid(gd) || (gd & 3)) {
		pr_err("cvchg: anchor get_data 指针非法 %#lx\n", gd);
		return -EINVAL;
	}
	if (!puc_entry_ok(cv_rd32(gd))) {
		pr_err("cvchg: anchor get_data 入口指纹不符 %#lx\n", gd);
		return -EINVAL;
	}
	if (!cv_fingerprint(gd, &doff)) {
		pr_err("cvchg: 结构偏移指纹未匹配\n");
		return -EINVAL;
	}
	if (!cv_has_stride(gd)) {
		pr_err("cvchg: 行步长指纹未匹配\n");
		return -EINVAL;
	}
	g_puc_addr = gd;
	g_desc_off = doff;
	g_ladder_src = 1;
	pr_info("cvchg: anchor ok get_data=%px desc_off=%#x\n",
		(void *)gd, g_desc_off);
	return 0;
}

static atomic_t puc_calls = ATOMIC_INIT(0);
static atomic_t puc_patch = ATOMIC_INIT(0);

#define PUC_MAXROWS   32
#define PUC_MAXSAVE   256

/* 注意：本内核手工 symvers 仅导出 11 个基础符号（含 memcpy/memset，不含
 * copy_from_kernel_nofault / _raw_spin_lock_irqsave / scnprintf）。
 * 因此这里用纯内联指令实现关中断 + acquire/release 自旋锁以及字节读，
 * 零新增未导出符号；安全边界由「严格指针/值域校验 + 不可恢复错误 fail-closed」保障。*/

struct puc_save {
	unsigned long addr;
	u32 orig;
	u32 patched;
};
static struct puc_save puc_saved[PUC_MAXSAVE];
static int puc_saved_n; /* 仅在 puc_lock 保护下读写 */

/* 关本地中断 + acquire/release 自旋锁（纯 inline 指令，不引入 _raw_spin_lock_irqsave）：
 * - local_irq_save 防止进程上下文（sysfs 写 ladder_hook=0）持锁期间被同核中断/抢占进 kprobe 死锁；
 * - atomic_cmpxchg_acquire / atomic_set_release 确保 ARM64 弱内存序下 puc_saved[] 与
 *   target_vbat 写回对多核完全可见，杜绝撕裂读与关钩子 TOCTOU。*/
static atomic_t puc_lockv = ATOMIC_INIT(0);

static inline void puc_lock(unsigned long *flags)
{
	local_irq_save(*flags);
	while (atomic_cmpxchg_acquire(&puc_lockv, 0, 1) != 0)
		cpu_relax();
}

static inline void puc_unlock(unsigned long flags)
{
	atomic_set_release(&puc_lockv, 0);
	local_irq_restore(flags);
}

/* 1 = 不可恢复错误（入口序言不符或原值保存表已满），永久停写（fail-closed）；
 * 曲线内容或指针异常仅走 puc_skip 跳过本次，不置 poison。*/
static atomic_t puc_poisoned = ATOMIC_INIT(0);
static atomic_t puc_skipped = ATOMIC_INIT(0);
static atomic_t puc_skip_reason = ATOMIC_INIT(0);
static bool puc_skip_logged;

static void puc_poison(const char *why)
{
	if (atomic_xchg(&puc_poisoned, 1) == 0)
		pr_err("cvchg: puc disabled (%s) -> 停写；调试可写 ladder_force=1\n", why);
}

/* 运行期"这条曲线不符合预期" -> 跳过本次改写，不停写。首次打印具体原因与数值。*/
static int puc_skip(int reason, const char *why, u32 num, u32 extra)
{
	atomic_inc(&puc_skipped);
	atomic_set(&puc_skip_reason, reason);
	if (!READ_ONCE(puc_skip_logged)) {
		WRITE_ONCE(puc_skip_logged, true);
		pr_info("cvchg: puc skip curve (%s) num=%u extra=%u -> 本次不改写\n",
			why, num, extra);
	}
	return 0;
}

/* 显式清除 poison（默认 fail-closed：校验失败即永久停写，必须人工 reset）*/
static int ladder_reset_set(const char *val, const struct kernel_param *kp)
{
	int v = 0, ret = kstrtoint(val, 0, &v);

	if (ret)
		return ret;
	if (v) {
		atomic_set(&puc_poisoned, 0);
		pr_info("cvchg: puc poison cleared by user\n");
	}
	return 0;
}

static const struct kernel_param_ops ladder_reset_ops = { .set = ladder_reset_set };
module_param_cb(ladder_reset, &ladder_reset_ops, NULL, 0200);
MODULE_PARM_DESC(ladder_reset, "write 1 to clear poison flag (fail-closed by default)");

static int puc_rd(void *dst, const void *src, size_t n)
{
	u8 *d = (u8 *)dst;
	const u8 *s = (const u8 *)src;
	size_t i;

	for (i = 0; i < n; i++)
		d[i] = READ_ONCE(s[i]);
	return 0;
}

static unsigned long puc_rd_u64(const void *src)
{
	unsigned long v = 0;

	puc_rd(&v, src, sizeof(v));
	return v;
}

static u32 puc_rd_u32(const void *src)
{
	u32 v = 0;

	puc_rd(&v, src, sizeof(v));
	return v;
}

/* 写前保存原值（调用方必须已持 puc_lock）；返回 false 表示保存表已满，调用方必须拒绝写入 */
static bool puc_save_orig_locked(unsigned long addr, u32 orig, u32 patched)
{
	int i;

	for (i = 0; i < puc_saved_n && i < PUC_MAXSAVE; i++) {
		if (puc_saved[i].addr == addr) {
			/* 同一地址再次被抬高（如调高 ladder_vbat）：保留最初 orig，更新 patched */
			puc_saved[i].patched = patched;
			return true;
		}
	}
	/* N6：保存表已满时拒绝写入，绝不"继续改但记不下原值"（否则无法恢复）*/
	if (puc_saved_n >= PUC_MAXSAVE)
		return false;

	puc_saved[puc_saved_n].addr = addr;
	puc_saved[puc_saved_n].orig = orig;
	puc_saved[puc_saved_n].patched = patched;
	puc_saved_n++;
	return true;
}

/* 恢复全部已改写行（调用方必须已持 puc_lock；严禁在关中断临界区内调用 printk）*/
static void puc_restore_all_locked(int *restored, int *skipped, unsigned long *first_skip)
{
	int i, done = 0, skip = 0;
	unsigned long skip_addr = 0;

	for (i = 0; i < puc_saved_n && i < PUC_MAXSAVE; i++) {
		if (!puc_saved[i].addr)
			continue;
		/* N8：仅当当前值仍等于我们上次写入的 patched 时才回写，避免误写被释放/复用的内存 */
		if (puc_rd_u32((const void *)puc_saved[i].addr) != puc_saved[i].patched) {
			if (!skip_addr)
				skip_addr = puc_saved[i].addr;
			skip++;
			puc_saved[i].addr = 0;
			continue;
		}
		WRITE_ONCE(*(u32 *)puc_saved[i].addr, puc_saved[i].orig);
		puc_saved[i].addr = 0;
		done++;
	}
	puc_saved_n = 0;
	*restored = done;
	*skipped = skip;
	*first_skip = skip_addr;
}

static void puc_restore_log(int done, int skip, unsigned long first_skip)
{
	if (skip)
		pr_warn("cvchg: restore skipped %d row(s) (value changed, first=%px)\n",
			skip, (void *)first_skip);
	if (done)
		pr_info("cvchg: ladder table restored (%d rows)\n", done);
}

static void puc_restore_all(void)
{
	int done = 0, skip = 0;
	unsigned long flags, first_skip = 0;

	puc_lock(&flags);
	puc_restore_all_locked(&done, &skip, &first_skip);
	puc_unlock(flags);
	puc_restore_log(done, skip, first_skip);
}

/* ladder_hook 参数：写 1 = 允许改写（不清 poison，清 poison 需写 ladder_reset=1）；
 * 写 0 = 在同一 puc_lock 下置 0 并恢复原表，彻底消除与 puc_pre 的 TOCTOU 竞态。*/
static int puc_hook_set(const char *val, const struct kernel_param *kp)
{
	int v = 0, ret = kstrtoint(val, 0, &v);
	int done = 0, skip = 0;
	unsigned long flags, first_skip = 0;

	if (ret)
		return ret;
	if (v) {
		puc_lock(&flags);
		WRITE_ONCE(ladder_hook, 1);
		puc_unlock(flags);
	} else {
		puc_lock(&flags);
		WRITE_ONCE(ladder_hook, 0);
		puc_restore_all_locked(&done, &skip, &first_skip);
		puc_unlock(flags);
		puc_restore_log(done, skip, first_skip);
	}
	return 0;
}

static int puc_hook_get(char *buf, const struct kernel_param *kp)
{
	int n = int_str(buf, READ_ONCE(ladder_hook));

	buf[n++] = '\n';
	return n;
}

/* 读路径统一经 puc_rd 逐行校验（仅占 20B 栈帧，避免在 kprobe 栈上分配 640B 数组），
 * 先全表校验再持锁原子保存并写入，任一异常均跳过或 fail-closed。*/
static int puc_pre(struct kprobe *kp, struct pt_regs *regs)
{
	unsigned long puc = (unsigned long)regs->regs[0];
	unsigned long desc, rows;
	u32 num, prev_vbat = 0, row[5];
	int want, i;

	if (!READ_ONCE(ladder_hook) || !kaddr_valid(puc) || (puc & 7))
		return 0;

	atomic_inc(&puc_calls);

	if (atomic_read(&puc_poisoned) && !READ_ONCE(ladder_force))
		return 0;

	desc = puc_rd_u64((const void *)(puc + (unsigned long)g_desc_off));
	if (!kaddr_valid(desc) || (desc & 7))
		return puc_skip(1, "curve_desc ptr", 0, (u32)desc);
	rows = puc_rd_u64((const void *)desc);
	num  = puc_rd_u32((const void *)(desc + 0x8));
	if (!kaddr_valid(rows) || (rows & 3))
		return puc_skip(2, "rows ptr", num, (u32)rows);
	if (num < 1 || num > PUC_MAXROWS)
		return puc_skip(3, "num out of range", num, PUC_MAXROWS);

	/* 全表逐行校验：
	 * 行布局（共 0x14 = 20B，5×u32，离线 RE 确认）：
	 *   row[0] (+0x00): target_curr (mA, 合法 0..12000)
	 *   row[1] (+0x04): target_vbat (mV, 合法 3800..4700，逐行单调不减)
	 *   row[2] (+0x08): step/exit 辅参 (合法 0..20000)
	 *   row[3] (+0x0c): flags（仅低 3 位有效，末档 bit0 必须置 1）
	 *   row[4] (+0x10): 保留/辅参
	 * 循环正常结束时，row[0..4] 即为末档行（num - 1）。*/
	for (i = 0; i < (int)num; i++) {
		puc_rd(row, (const void *)(rows + (unsigned long)i * PUC_ROW_SZ), PUC_ROW_SZ);
		if (row[1] < 3800 || row[1] > 4700 || row[2] > 20000 ||
		    row[0] > 12000 || (row[3] & ~7u))
			return puc_skip(4, "row range", num, row[1]);
		if (i && row[1] < prev_vbat)
			return puc_skip(5, "row order", num, row[1]);
		prev_vbat = row[1];
	}
	if (!(row[3] & 1u))
		return puc_skip(6, "last flag bit0 not set", num, row[3]);

	want = READ_ONCE(ladder_vbat);

	if (READ_ONCE(ladder_probe) && (atomic_read(&puc_calls) % 50) == 0)
		pr_info("cvchg: puc num=%u last=[%u %u %u %u]\n",
			num, row[0], row[1], row[2], row[3]);

	/* 末档抬 target_vbat（解除 curve exit）：二次检查 ladder_hook + 保存原值 + 写入同一把锁 */
	if (row[1] >= 4000 && want >= 4400 && want > (int)row[1] && want <= 4600) {
		unsigned long a = rows + (unsigned long)(num - 1) * PUC_ROW_SZ + PUC_ROW_VBAT;
		unsigned long flags;
		u32 cur_vbat = row[1];
		bool did_patch = false;
		bool table_full = false;

		puc_lock(&flags);
		if (READ_ONCE(ladder_hook) &&
		    (!atomic_read(&puc_poisoned) || READ_ONCE(ladder_force))) {
			cur_vbat = puc_rd_u32((const void *)a);
			if (cur_vbat >= 4000 && want > (int)cur_vbat && want <= 4600) {
				if (puc_save_orig_locked(a, cur_vbat, (u32)want)) {
					WRITE_ONCE(*(u32 *)a, (u32)want);
					did_patch = true;
				} else {
					table_full = true;
				}
			}
		}
		puc_unlock(flags);

		if (table_full)
			puc_poison("save table full");
		if (did_patch) {
			atomic_inc(&puc_patch);
			pr_info("cvchg: puc last row vbat %u -> %d (num=%u)\n",
				cur_vbat, want, num);
		}
	}

	return 0;
}

/* 确认注入点确实落在函数入口（避免 OTA 后 offset 落到函数中段）*/
static bool puc_entry_ok(u32 insn)
{
	/* 只接受"函数入口风格"的首指令（AArch64 编码精确掩码）：
	 *   paciasp 0xD503233F / pacibsp 0xD503237F
	 *   bti c 0xD503245F / bti j 0xD503249F / bti jc 0xD50324DF
	 *   stp x29,x30,[sp,#-N]!  (insn & 0xFFC07FFF) == 0xA9807BFD
	 *   sub sp,sp,#N           (insn & 0xFF8003FF) == 0xD10003FF  <- 必须 Rn=Rd=SP
	 *   mov x29,sp             0x910003FD */
	switch (insn) {
	case 0xD503233F:
	case 0xD503237F:
	case 0xD503245F:
	case 0xD503249F:
	case 0xD50324DF:
	case 0x910003FD:
		return true;
	default:
		break;
	}
	if ((insn & 0xFFC07FFFu) == 0xA9807BFDu)
		return true;
	if ((insn & 0xFF8003FFu) == 0xD10003FFu)
		return true;
	return false;
}

static struct kprobe puc_kp = {
	.symbol_name = "puc_strategy_get_data",
	.offset      = PUC_DUP_DELTA,
	.pre_handler = puc_pre,
};

static bool puc_kp_ok;

static int puc_stat_get(char *buf, const struct kernel_param *kp)
{
	int n = 0;

	n += int_str(buf + n, atomic_read(&puc_calls));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&puc_patch));
	buf[n++] = ' ';
	n += int_str(buf + n, puc_kp_ok ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&puc_poisoned));
	buf[n++] = ' ';
	n += int_str(buf + n, g_ladder_src);
	buf[n++] = ' ';
	n += int_str(buf + n, g_desc_off);
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&puc_skipped));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&puc_skip_reason));
	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops puc_stat_ops = { .get = puc_stat_get };
module_param_cb(puc_stat, &puc_stat_ops, NULL, 0444);
MODULE_PARM_DESC(puc_stat, "read: calls patched kprobe_ok poisoned ladder_src desc_off skipped skip_reason");

static int __init cvchg_init(void)
{
	int ret;

	if (ladder_dup_delta < 0) {
		pr_err("cvchg: ladder_dup_delta=%d 非法（不得为负），拒绝加载\n",
		       ladder_dup_delta);
		return -EINVAL;
	}

	/* 钩子 A：阶梯末档改写。先确定注入点（锚点自定位 / 手工 delta） */
	if (ladder_dup_delta > 0) {
		puc_kp.symbol_name = "puc_strategy_get_data";
		puc_kp.offset = (unsigned int)ladder_dup_delta;
		g_ladder_src = 2;
		pr_warn("cvchg: 使用手工 delta %#x\n", ladder_dup_delta);
	} else if (cv_resolve_puc() == 0 && g_puc_addr) {
		puc_kp.symbol_name = NULL;
		puc_kp.offset = 0;
		puc_kp.addr = (kprobe_opcode_t *)g_puc_addr;
	} else {
		pr_err("cvchg: 跨版本锚点解析失败，puc 阶梯改写不启用（fail-closed）\n");
		goto puc_skip;
	}

	ret = register_kprobe(&puc_kp);
	if (!ret) {
		puc_kp_ok = true;
		if (!puc_entry_ok((u32)puc_kp.opcode))
			puc_poison("entry prologue mismatch");
		pr_info("cvchg: puc kprobe @ %px (src=%d desc_off=%#x, hook=%d vbat=%d)\n",
			puc_kp.addr, g_ladder_src, g_desc_off, ladder_hook, ladder_vbat);
	} else {
		pr_warn("cvchg: register_kprobe(puc) -> %d\n", ret);
	}
puc_skip:;

	/* 钩子 B：满充票拦截 */
	ret = register_kprobe(&vote_kp);
	if (!ret) {
		vote_kp_ok = true;
		pr_info("cvchg: vote kprobe @ %px (full_hook=%d)\n", vote_kp.addr, full_hook);
	} else {
		pr_warn("cvchg: register_kprobe(vote) -> %d (full_hook 不可用)\n", ret);
	}

	/* 两个钩子都没挂上 -> 模块没有任何作用，拒绝加载（fail-safe） */
	if (!puc_kp_ok && !vote_kp_ok) {
		pr_err("cvchg: 两个钩子都未注册成功，拒绝加载\n");
		return -ENOENT;
	}

	pr_info("cvchg: ready (puc=%d vote=%d) —— 写 ladder_hook/full_hook=1 才生效\n",
		puc_kp_ok ? 1 : 0, vote_kp_ok ? 1 : 0);
	return 0;
}

static void __exit cvchg_exit(void)
{
	WRITE_ONCE(full_hook, false);
	WRITE_ONCE(ladder_hook, 0);
	/* 先反注册，确保没有在途 puc_pre 会在 restore 之后把改写值再写回去 */
	if (puc_kp_ok) {
		unregister_kprobe(&puc_kp);
		puc_kp_ok = false;
	}
	puc_restore_all();
	if (vote_kp_ok) {
		unregister_kprobe(&vote_kp);
		vote_kp_ok = false;
	}
	pr_info("cvchg: unloaded (full_seen=%d full_blocked=%d puc_calls=%d puc_patched=%d)\n",
		atomic_read(&full_seen), atomic_read(&full_blocked),
		atomic_read(&puc_calls), atomic_read(&puc_patch));
}

module_init(cvchg_init);
module_exit(cvchg_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("OnePlus 13 CV charge helper: ladder endpoint rewrite + full-vote block");
