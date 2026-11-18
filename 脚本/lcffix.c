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
#include <linux/spinlock.h>
#include <linux/uaccess.h>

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
 *   过滤 client 名：CHG_FULL_VOTER → 入参 en(x2)=0；CHG_FULL_COOL_VOTER → val(x3)=0
 *   ⇒ 只是"不让它投满"，其余 voter（IBAT_OVER/BATT_TEMP/BTB_TEMP/CP_OFFLINE/NO_DATA/
 *     TIMEOUT/SWITCH_TEMP_RANGE/warm 的 CHG_FULL_WARM_VOTER …）全部保持原样。
 *
 * fail-safe：
 *   - 默认 full_hook=0，必须用户态显式写 1；
 *   - 若签名与预期不符（client 不是字符串），只累加 full_seen、不修改任何寄存器；
 *   - 真正的电压收口仍由用户态负责（zwcv2.sh 的 FULL_HOOK_MV / FAILSAFE），
 *     warm（≥42℃）由用户态把 full_hook 置 0 交还内核。
 * ==========================================================================*/
static bool full_hook;
module_param(full_hook, bool, 0644);
MODULE_PARM_DESC(full_hook, "1 = suppress CHG_FULL_VOTER / CHG_FULL_COOL_VOTER votes (default 0)");

static bool full_debug;
module_param(full_debug, bool, 0644);
MODULE_PARM_DESC(full_debug, "1 = verbose kmsg for full_hook");

static atomic_t full_seen    = ATOMIC_INIT(0); /* vote() 被调用次数 */
static atomic_t full_blocked = ATOMIC_INIT(0); /* 实际改写次数 */

#define KADDR_MIN 0xffff000000000000UL

static bool kname_eq(const char *p, const char *lit, int len)
{
	int i;
	char c;

	/* 非内核地址一律视为签名不符，直接放弃（不动寄存器） */
	if ((unsigned long)p < KADDR_MIN)
		return false;
	for (i = 0; i < len; i++) {
		c = READ_ONCE(p[i]);
		if (c != lit[i])
			return false;
	}
	return true;
}

static int vote_pre(struct kprobe *kp, struct pt_regs *regs)
{
	const char *client = (const char *)regs->regs[1];	/* x1 = client name */

	if (!READ_ONCE(full_hook))
		return 0;

	atomic_inc(&full_seen);

	if (kname_eq(client, "CHG_FULL_VOTER", 15)) {
		if (regs->regs[2]) {
			regs->regs[2] = 0;			/* en = 0 */
			atomic_inc(&full_blocked);
			if (READ_ONCE(full_debug))
				pr_info("lcffix: block CHG_FULL_VOTER (en->0)\n");
		}
		return 0;
	}

	if (kname_eq(client, "CHG_FULL_COOL_VOTER", 20)) {
		if (regs->regs[3]) {
			regs->regs[3] = 0;			/* val = 0 */
			atomic_inc(&full_blocked);
			if (READ_ONCE(full_debug))
				pr_info("lcffix: block CHG_FULL_COOL_VOTER (val->0)\n");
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

	n += lcf_itoa(buf + n, atomic_read(&full_seen));
	buf[n++] = ' ';
	n += lcf_itoa(buf + n, atomic_read(&full_blocked));
	buf[n++] = ' ';
	n += lcf_itoa(buf + n, vote_kp_ok ? 1 : 0);
	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops full_stat_ops = { .get = full_stat_get };
static int full_stat_val;
module_param_cb(full_stat, &full_stat_ops, &full_stat_val, 0444);
MODULE_PARM_DESC(full_stat, "read: vote_seen blocked kprobe_ok");


/* ============================================================================
 * 阶梯表运行期改写参数（见下方 puc_kp：离线 RE 确定的注入点）
 *   ladder_hook  1 = 允许改写曲线末档 target_vbat（默认 0，由 zwcv2.sh 在 ENGAGE 后开启）
 *   ladder_vbat  末档目标电压 mV（默认 4570 = 原厂 UFCS 末档值；合法 4400..4600）
 *   ladder_probe 1 = 打印曲线末档行（诊断用，默认 0）
 * ==========================================================================*/
static int puc_hook_set(const char *val, const struct kernel_param *kp);
static int puc_hook_get(char *buf, const struct kernel_param *kp);
static const struct kernel_param_ops puc_hook_ops = { .set = puc_hook_set, .get = puc_hook_get };
static int ladder_hook;   /* 0/1 */
module_param_cb(ladder_hook, &puc_hook_ops, &ladder_hook, 0644);

static int ladder_vbat = 4570;
module_param(ladder_vbat, int, 0644);
MODULE_PARM_DESC(ladder_vbat, "target mV for last level (4400..4600, default 4570)");

static bool ladder_probe;
module_param(ladder_probe, bool, 0644);
MODULE_PARM_DESC(ladder_probe, "1 = log puc_strategy last row (read-only)");


/* 调试用：忽略校验中毒状态强制改写（默认 0）*/
static bool ladder_force;
module_param(ladder_force, bool, 0644);
MODULE_PARM_DESC(ladder_force, "1 = ignore poison and patch anyway (debug only)");


/* ============================================================================
 * PPS/UFCS 阶梯表运行期改写（ladder_hook）—— 离线 RE 结论（见下）
 *
 * puc_strategy_get_data(puc, out):
 *   puc+0x290 -> curve_desc { rows@+0x0, num@+0x8 }
 *   puc+0x298 -> cur_level（档位索引）
 *   row = rows + cur_level*0x14 ; row+0x04 = target_vbat ; row+0x0C = flag
 *   推进条件：vbat > row[cur].target_vbat -> cur++；cur >= num -> "curve exit"
 *
 * 所以"改表"= 把**最后一行的 target_vbat** 抬高（默认 4560）：
 *   index 到 num-1 就停住，不再越界 -> 不打印 curve exit -> PPS/UFCS 不退。
 *
 * 注入点：puc_strategy_get_data **第二份拷贝**（本 ko 里有两份同名函数，
 *   kallsyms 解析到第一份，而 vtable 调第二份）：
 *   第一份 0x1a15f8、第二份 0x1a4314，相差 0x2d1c -> 用 symbol_name + offset 定位。
 * ==========================================================================*/
#define PUC_DUP_DELTA   0x2d1c	/* 0x1a4314 - 0x1a15f8 */
#define PUC_DESC_OFF    0x378	/* copy2（实际执行）用 0x378；copy1 是 0x290 */
#define PUC_LEVEL_OFF   0x380
#define PUC_ROW_SZ      0x14
#define PUC_ROW_VBAT    0x04
#define PUC_ROW_FLAG    0x0c

/* 前置声明：锚点解析要用到后面定义的安全读与入口校验 */
static int puc_rd(void *dst, const void *src, size_t n);
static unsigned long puc_rd_u64(const void *src);
static bool puc_entry_ok(u32 insn);

/* ============================================================================
 * 跨版本锚点自定位（v1.6.1）
 * 问题：puc_strategy_get_data 有两份同名 LOCAL 函数，vtable 用第二份；两份的 delta
 *       每个小版本都不同（实测 0x2654/0x26f0/0x260c/0x2698/0x2d1c/0x2f3c），
 *       结构体偏移也不同（0x2f0 / 0x310 / 0x378）。硬编码必然失效。
 * 做法：puc2_strategy_register 在全部已知版本里都是唯一的 36 字节 GLOBAL 函数，
 *       其前几条指令用 adrp/add 装载 v2 描述符地址；desc+0x38 就是 get_data 指针。
 *       于是完全不依赖 delta / 结构表，OTA 后自动跟。任一步失败 -> 不注册钩子。
 * ==========================================================================*/
static unsigned long g_puc_addr;   /* 解析出的 get_data 实际地址 */
static int g_desc_off = PUC_DESC_OFF;
static int g_level_off = PUC_LEVEL_OFF;
static int g_ladder_src;           /* 0=未启用 1=锚点 2=手工 delta */

static int ladder_dup_delta;       /* 非 0 = 手工指定 delta（兜底/调试）*/
module_param(ladder_dup_delta, int, 0644);
MODULE_PARM_DESC(ladder_dup_delta, "manual dup delta for puc_strategy_get_data (0 = auto anchor)");

static u32 lcf_rd32(unsigned long a)
{
	u32 v = 0;

	puc_rd(&v, (const void *)a, 4);
	return v;
}

/* adrp Xd, imm ; add Xd, Xd, #imm12 -> 绝对地址 */
static unsigned long lcf_adrp_add(unsigned long pc, u32 adrp, u32 add)
{
	long immhi = (long)((adrp >> 5) & 0x7FFFFu);
	long immlo = (long)((adrp >> 29) & 0x3u);
	long imm = (immhi << 2) | immlo;

	if (imm & (1L << 20))
		imm -= (1L << 21);
	imm <<= 12;
	return (pc & ~0xFFFUL) + (unsigned long)imm + (unsigned long)((add >> 10) & 0xFFFu);
}

static unsigned long lcf_anchor_desc(unsigned long fn)
{
	u32 w[8];
	int i;

	for (i = 0; i < 8; i++)
		w[i] = lcf_rd32(fn + i * 4);
	for (i = 0; i + 1 < 8; i++) {
		if ((w[i] & 0x9F000000u) != 0x90000000u)		/* adrp */
			continue;
		if ((w[i + 1] & 0xFF800000u) != 0x91000000u)	/* add imm */
			continue;
		if ((w[i] & 0x1Fu) != (w[i + 1] & 0x1Fu))		/* Rd 相同 */
			continue;
		if ((w[i] & 0x1Fu) != ((w[i + 1] >> 5) & 0x1Fu))/* Rn == Rd */
			continue;
		return lcf_adrp_add(fn + i * 4, w[i], w[i + 1]);
	}
	return 0;
}

/* 在 get_data 入口 64 条指令内找 ldr x,[x0,#imm] + ldr w,[xM,#imm+8] */
static bool lcf_fingerprint(unsigned long fn, int *desc_off, int *level_off)
{
	u32 w[64];
	int i, j;

	for (i = 0; i < 64; i++)
		w[i] = lcf_rd32(fn + i * 4);
	for (i = 0; i < 64; i++) {
		int o1;

		if ((w[i] & 0xFFC00000u) != 0xF9400000u)	/* ldr Xt,[Xn,#imm] */
			continue;
		o1 = (int)(((w[i] >> 10) & 0xFFFu) * 8);
		if (o1 < 0x200 || o1 > 0x400)
			continue;
		for (j = i + 1; j < 64; j++) {
			int o2;

			if ((w[j] & 0xFFC00000u) != 0xB9400000u)	/* ldr Wt,[Xm,#imm] */
				continue;
			o2 = (int)(((w[j] >> 10) & 0xFFFu) * 4);
			if (o2 != o1 + 8)
				continue;
			*desc_off = o1;
			*level_off = o2;
			return true;
		}
	}
	return false;
}

/* 行步长指纹：函数体内应出现 mov w?,#0x14 */
static bool lcf_has_stride(unsigned long fn)
{
	u32 w[64];
	int i;

	for (i = 0; i < 64; i++)
		w[i] = lcf_rd32(fn + i * 4);
	for (i = 0; i < 64; i++)
		if ((w[i] & 0xFF800000u) == 0x52800000u && ((w[i] >> 5) & 0xFFFFu) == 0x14u)
			return true;
	return false;
}

/* 返回 0 且 g_puc_addr 非 0 表示锚点解析成功 */
static int lcf_resolve_puc(void)
{
	struct kprobe anchor = { .symbol_name = "puc2_strategy_register" };
	unsigned long an, desc, gd;
	int doff = 0, loff = 0;

	if (register_kprobe(&anchor)) {
		pr_err("lcffix: anchor puc2_strategy_register 不可解析\n");
		return -ENOENT;
	}
	an = (unsigned long)anchor.addr;
	unregister_kprobe(&anchor);

	desc = lcf_anchor_desc(an);
	if (!desc) {
		pr_err("lcffix: anchor desc 解码失败\n");
		return -EINVAL;
	}
	gd = puc_rd_u64((const void *)(desc + 0x38));
	if (gd < KADDR_MIN || (gd & 3)) {
		pr_err("lcffix: anchor get_data 指针非法 %#lx\n", gd);
		return -EINVAL;
	}
	if (!puc_entry_ok(lcf_rd32(gd))) {
		pr_err("lcffix: anchor get_data 入口指纹不符 %#lx\n", gd);
		return -EINVAL;
	}
	if (!lcf_fingerprint(gd, &doff, &loff)) {
		pr_err("lcffix: 结构偏移指纹未匹配\n");
		return -EINVAL;
	}
	if (!lcf_has_stride(gd)) {
		pr_err("lcffix: 行步长指纹未匹配\n");
		return -EINVAL;
	}
	g_puc_addr = gd;
	g_desc_off = doff;
	g_level_off = loff;
	g_ladder_src = 1;
	pr_info("lcffix: anchor ok get_data=%px desc_off=%#x level_off=%#x\n",
		(void *)gd, g_desc_off, g_level_off);
	return 0;
}

static atomic_t puc_calls = ATOMIC_INIT(0);
static atomic_t puc_patch = ATOMIC_INIT(0);

/* ---- P1：安全读取（OTA 偏移漂移时不得在 kprobe 上下文踩野地址）---- */
#define PUC_MAXROWS   32
#define PUC_MAXSAVE   256

/* 注意：本内核的 Module.symvers 只有 9 个符号（手工 CRC 表），
 * copy_from_kernel_nofault / spinlock / scnprintf / memcpy 全部不可链接。
 * 因此这里只用内联原子操作 + 自写字节拷贝；读取无法做到 fault-safe，
 * 风险靠"一次性严格校验 + 校验失败永久停写"收敛（见文件头说明）。*/

struct puc_save { unsigned long addr; u32 orig; u32 patched; };
static struct puc_save puc_saved[PUC_MAXSAVE];
static atomic_t puc_saved_n = ATOMIC_INIT(0);
static atomic_t puc_poisoned = ATOMIC_INIT(0);   /* 1 = 地址级校验失败，永久停写（fail-closed）*/
/* v1.6.2：曲线"内容不合预期"时只跳过本次改写，不打死整个钩子 */
static atomic_t puc_skipped = ATOMIC_INIT(0);
static atomic_t puc_skip_reason = ATOMIC_INIT(0);
static bool puc_skip_logged;

static void puc_poison(const char *why)
{
	if (atomic_xchg(&puc_poisoned, 1) == 0)
		pr_err("lcffix: puc disabled (%s) -> 停写；调试可写 ladder_force=1\n", why);
}

/* 运行期"这条曲线不符合预期" -> 跳过本次改写，不停写。首次打印具体原因与数值。*/
static int puc_skip(int reason, const char *why, u32 num, u32 extra)
{
	atomic_inc(&puc_skipped);
	atomic_set(&puc_skip_reason, reason);
	if (!READ_ONCE(puc_skip_logged)) {
		WRITE_ONCE(puc_skip_logged, true);
		pr_info("lcffix: puc skip curve (%s) num=%u extra=%u -> 本次不改写\n",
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
		pr_info("lcffix: puc poison cleared by user\n");
	}
	return 0;
}

static const struct kernel_param_ops ladder_reset_ops = { .set = ladder_reset_set };
static int ladder_reset_val;
module_param_cb(ladder_reset, &ladder_reset_ops, &ladder_reset_val, 0200);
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

/* 写前保存原值（按地址去重）；恢复时写回 —— M1 */
static void puc_save_orig(unsigned long addr, u32 orig, u32 patched)
{
	int i, n = atomic_read(&puc_saved_n);

	for (i = 0; i < n && i < PUC_MAXSAVE; i++)
		if (puc_saved[i].addr == addr)
			return;
	/* N6：满了必须停写，不能"继续改但记不下原值"（否则永远无法恢复）*/
	if (n >= PUC_MAXSAVE) {
		puc_poison("save table full");
		return;
	}
	/* N7：atomic_inc_return 预约下标，避免并发首次改写撞车丢记录 */
	n = atomic_inc_return(&puc_saved_n) - 1;
	if (n >= PUC_MAXSAVE) {
		atomic_dec(&puc_saved_n);
		puc_poison("save table full");
		return;
	}
	puc_saved[n].addr = addr;
	puc_saved[n].orig = orig;
	puc_saved[n].patched = patched;
}

static void puc_restore_all(void)
{
	int i, n = atomic_read(&puc_saved_n), done = 0;

	for (i = 0; i < n && i < PUC_MAXSAVE; i++) {
		if (!puc_saved[i].addr)
			continue;
		/* N8：只有"当前值仍是我写进去的那个"才回写，避免写到已释放/被复用的内存 */
		if (puc_rd_u32((const void *)puc_saved[i].addr) != puc_saved[i].patched) {
			pr_warn("lcffix: restore skip %px (value changed)\n", (void *)puc_saved[i].addr);
			puc_saved[i].addr = 0;
			continue;
		}
		WRITE_ONCE(*(u32 *)puc_saved[i].addr, puc_saved[i].orig);
		puc_saved[i].addr = 0;
		done++;
	}
	atomic_set(&puc_saved_n, 0);
	if (done)
		pr_info("lcffix: ladder table restored (%d rows)\n", done);
}

/* ladder_hook 参数：写 1 重新允许改写（并清 poison），写 0 恢复原表 */
static int puc_hook_set(const char *val, const struct kernel_param *kp)
{
	int v = 0, ret = kstrtoint(val, 0, &v);

	if (ret)
		return ret;
	if (v) {
		WRITE_ONCE(ladder_hook, 1);
	} else {
		WRITE_ONCE(ladder_hook, 0);
		puc_restore_all();
	}
	return 0;
}

static int puc_hook_get(char *buf, const struct kernel_param *kp)
{
	int n = lcf_itoa(buf, READ_ONCE(ladder_hook));

	buf[n++] = '\n';
	return n;
}


/* P1：读路径统一走 puc_rd，且"先校验后写"。
 * 本内核只导出 9 个符号，无法用 copy_from_kernel_nofault，故读取本身无法 fault-safe；
 * 风险靠严格校验 + 校验失败永久停写（fail-closed）收敛。 */
static int puc_pre(struct kprobe *kp, struct pt_regs *regs)
{
	unsigned long puc = (unsigned long)regs->regs[0];
	unsigned long desc, rows;
	u32 num, vbat, flg, buf[PUC_MAXROWS * 5];
	int want, i;

	if (!READ_ONCE(ladder_hook) || puc < KADDR_MIN || (puc & 7))
		return 0;

	atomic_inc(&puc_calls);

	if (atomic_read(&puc_poisoned) && !READ_ONCE(ladder_force))
		return 0;

	desc = puc_rd_u64((const void *)(puc + (unsigned long)g_desc_off));
	if (desc < KADDR_MIN || (desc & 7))
		return puc_skip(1, "curve_desc ptr", 0, (u32)desc);
	rows = puc_rd_u64((const void *)desc);
	num  = puc_rd_u32((const void *)(desc + 0x8));
	if (rows < KADDR_MIN || (rows & 3))
		return puc_skip(2, "rows ptr", num, (u32)rows);
	if (num < 1 || num > PUC_MAXROWS)
		return puc_skip(3, "num out of range", num, PUC_MAXROWS);
	puc_rd(buf, (const void *)rows, num * PUC_ROW_SZ);

	/* 全表校验：值域 + vbat 单调不减 + 末档 flag==1 */
	for (i = 0; i < (int)num; i++) {
		u32 *r = &buf[i * 5];

		if (r[1] < 3800 || r[1] > 4700 || r[2] > 20000 || r[0] > 12000 || (r[3] & ~7u))
			return puc_skip(4, "row range", num, r[1]);
		if (i && r[1] < buf[(i - 1) * 5 + 1])
			return puc_skip(5, "row order", num, r[1]);
	}
	if (!(buf[(num - 1) * 5 + 3] & 1u))
		return puc_skip(6, "last flag bit0 not set", num, buf[(num - 1) * 5 + 3]);

	vbat = buf[(num - 1) * 5 + 1];
	flg  = buf[(num - 1) * 5 + 3];
	want = READ_ONCE(ladder_vbat);

	if (READ_ONCE(ladder_probe) && (atomic_read(&puc_calls) % 50) == 0)
		pr_info("lcffix: puc num=%u last=[%u %u %u %u]\n", num,
			buf[(num - 1) * 5], vbat, buf[(num - 1) * 5 + 2], flg);

	/* (1) 末档：抬 target_vbat（解除 curve exit）*/
	if ((flg & 1u) && vbat >= 4000 && want > (int)vbat && want <= 4600) {
		unsigned long a = rows + (num - 1) * PUC_ROW_SZ + PUC_ROW_VBAT;

		puc_save_orig(a, vbat, (u32)want);
		WRITE_ONCE(*(u32 *)a, (u32)want);
		atomic_inc(&puc_patch);
		pr_info("lcffix: puc last row vbat %u -> %d (num=%u)\n", vbat, want, num);
	}

	return 0;
}

/* P1：确认注入点确实落在函数入口（避免 OTA 后 offset 落到函数中段）*/
static bool puc_entry_ok(u32 insn)
{
	/* 只接受"函数入口风格"的首指令（AArch64 编码精确掩码）：
	 *   paciasp 0xD503233F / pacibsp 0xD503237F
	 *   bti c 0xD503245F / bti j 0xD503249F / bti jc 0xD50324DF
	 *   stp x29,x30,[sp,#-N]!  (insn & 0xFFC07FFF) == 0xA9807BFD
	 *   sub sp,sp,#N           (insn & 0xFF8003FF) == 0xD10003FF  <- 必须 Rn=Rd=SP
	 *   mov x29,sp             0x910003FD
	 * v1.5.2 原用 (insn & 0xFF800000)==0xD1000000，会接受任意 sub Xd,Xn,#imm
	 * （如 "sub x0,x29,#0xc"），等于把函数中段当入口。*/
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

	n += lcf_itoa(buf + n, atomic_read(&puc_calls));
	buf[n++] = ' ';
	n += lcf_itoa(buf + n, atomic_read(&puc_patch));
	buf[n++] = ' ';
	n += lcf_itoa(buf + n, puc_kp_ok ? 1 : 0);
	buf[n++] = ' ';
	n += lcf_itoa(buf + n, atomic_read(&puc_poisoned));
	buf[n++] = ' ';
	n += lcf_itoa(buf + n, g_ladder_src);
	buf[n++] = ' ';
	n += lcf_itoa(buf + n, g_desc_off);
	buf[n++] = ' ';
	n += lcf_itoa(buf + n, atomic_read(&puc_skipped));
	buf[n++] = ' ';
	n += lcf_itoa(buf + n, atomic_read(&puc_skip_reason));
	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops puc_stat_ops = { .get = puc_stat_get };
static int puc_stat_val;
module_param_cb(puc_stat, &puc_stat_ops, &puc_stat_val, 0444);
MODULE_PARM_DESC(puc_stat, "read: calls patched kprobe_ok poisoned ladder_src desc_off skipped skip_reason");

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

	/* 阶梯表改写钩子：先确定注入点（锚点自定位 / 手工 delta），失败就整段不注册 */
	if (ladder_dup_delta) {
		puc_kp.symbol_name = "puc_strategy_get_data";
		puc_kp.offset = (unsigned int)ladder_dup_delta;
		g_ladder_src = 2;
		pr_warn("lcffix: 使用手工 delta %#x\n", ladder_dup_delta);
	} else if (lcf_resolve_puc() == 0 && g_puc_addr) {
		puc_kp.symbol_name = NULL;
		puc_kp.offset = 0;
		puc_kp.addr = (kprobe_opcode_t *)g_puc_addr;
	} else {
		pr_err("lcffix: 跨版本锚点解析失败，puc 阶梯改写不启用（fail-closed）\n");
		goto puc_skip;
	}

	/* 阶梯表改写钩子：失败不阻断其它钩子，只降级 */
	ret = register_kprobe(&puc_kp);
	if (!ret) {
		puc_kp_ok = true;
		if (!puc_entry_ok((u32)puc_kp.opcode))
			puc_poison("entry prologue mismatch");
		pr_info("lcffix: puc kprobe @ %px (src=%d desc_off=%#x, hook=%d vbat=%d)\n",
			puc_kp.addr, g_ladder_src, g_desc_off, ladder_hook, ladder_vbat);
	} else {
		pr_warn("lcffix: register_kprobe(puc) -> %d\n", ret);
	}
puc_skip:;

	/* 满充投票屏蔽钩子：失败不阻断 LCF，只降级 */
	ret = register_kprobe(&vote_kp);
	if (!ret) {
		vote_kp_ok = true;
		pr_info("lcffix: vote kprobe @ %px (full_hook=%d)\n",
			vote_kp.addr, full_hook);
	} else {
		pr_warn("lcffix: register_kprobe(vote) -> %d (full_hook 不可用)\n", ret);
	}

	pr_info("lcffix: ready @ %s (addr=%px, enable=%d, maxactive=%d)\n",
		chosen, lcf_krp.kp.addr, lcf_enable, LCF_MAXACTIVE);
	pr_info("lcffix: 写入 /sys/module/lcffix/parameters/lcf_enable=1 才生效\n");
	return 0;
}

static void __exit lcffix_exit(void)
{
	WRITE_ONCE(full_hook, false);
	WRITE_ONCE(ladder_hook, false);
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
	unregister_kretprobe(&lcf_krp);
	pr_info("lcffix: unloaded (seen=%d forced=%d nmissed=%d full_seen=%d full_blocked=%d)\n",
		atomic_read(&lcf_seen), atomic_read(&lcf_forced), lcf_krp.nmissed,
		atomic_read(&full_seen), atomic_read(&full_blocked));
}

module_init(lcffix_init);
module_exit(lcffix_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("OnePlus 13: neutralize STRATEGY_LOW_CURR_FULL via kretprobe");
