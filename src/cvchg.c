// SPDX-License-Identifier: GPL-2.0
/*
 * cvchg 内核辅助模块 —— 一加13 三协议恒压充电
 *
 * 两个注入点（都在厂商驱动 oplus_chg_v2.ko 内）：
 *
 *  A) 阶梯末档改写 kprobe（puc_strategy_get_data 的 v2 实现）
 *     把三方 PPS/UFCS 充电曲线末档的 target_vbat 从 4500mV 抬到 ladder_vbat(4570)，
 *     避免策略在 4500 就 curve exit 掉回 5V。
 *     ∵ 该函数有两份同名 LOCAL 实现、且 delta/结构偏移每个小版本都不同，
 *     故用「锚点自定位 + 指纹校验」在加载时动态解析，而非硬编码。
 *
 *  B) 满充票拦截 kprobe（vote）
 *     把 CHG_FULL_VOTER / CHG_FULL_COOL_VOTER 的 en 置 0，
 *     阻止内核"低电流误判满充"导致 PPS/UFCS 在 4560mV 前退出。
 *     实测原厂100W UFCS 全程拦下 92 票、尾段 vbus 稳定 9.1V。
 *
 * 历史：v1.6.x 之前的 LCF kretprobe（__lcf_strategy_get_data）已于 v1.7.0 移除 ——
 * 实测 full_hook 完全覆盖其作用（LCF 关闭 + full_hook 开启，3%→100% 零掉压）。
 */
#include <linux/atomic.h>
#include <linux/kernel.h>
#include <linux/kprobes.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/types.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>



/* 手写 itoa：只读参数的格式化，避免引入 scnprintf 的新 CRC */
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
 *   过滤 client 名：CHG_FULL_VOTER → 入参 en(x2)=0；CHG_FULL_COOL_VOTER → val(x3)=0
 *   ⇒ 只是"不让它投满"，其余 voter（IBAT_OVER/BATT_TEMP/BTB_TEMP/CP_OFFLINE/NO_DATA/
 *     TIMEOUT/SWITCH_TEMP_RANGE/warm 的 CHG_FULL_WARM_VOTER …）全部保持原样。
 *
 * fail-safe：
 *   - 默认 full_hook=0，必须用户态显式写 1；
 *   - 若签名与预期不符（client 不是字符串），只累加 full_seen、不修改任何寄存器；
 *   - 真正的电压收口仍由用户态负责（cvchg.sh 的 FULL_HOOK_MV / FAILSAFE），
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

/* 前置声明：安全读（定义在文件后半部） */
static int puc_rd(void *dst, const void *src, size_t n);
static unsigned long puc_rd_u64(const void *src);
static u32 puc_rd_u32(const void *src);

/* ============================================================================
 * C 阶段只读探针：确认 UFCS 电流上限的三处落点关系
 *   chip+0xf1c  = votable MIN 聚合结果（oplus_ufcs_curr_vote_callback 写入）
 *   chip+0xbd4  = MAX_VOTER 的初值来源（本机 9100，来自 DT）
 *   chip+0x101c = ufcs_pr_set_pdo 二次夹断后的实际 PDO 电流
 * 只读、不改任何值。写 ufcs_probe=1 生效，值变化时才打印（上限 400 条）。
 * ==========================================================================*/
static bool ufcs_probe;
module_param(ufcs_probe, bool, 0644);
MODULE_PARM_DESC(ufcs_probe, "1 = dump UFCS_CURR vote + chip{f1c,bd4,pdo} (read-only)");

static atomic_t ufcs_dumps = ATOMIC_INIT(0);
static u32 ufcs_lf1c, ufcs_lbd4, ufcs_lpdo;

static void ufcs_probe_vote(unsigned long votable, const char *client, u32 en, u32 val)
{
	unsigned long chip;
	char nb[8];
	u32 f1c, bd4, pdo;

	if (!votable || votable < KADDR_MIN || (votable & 7))
		return;
	/* votable->name 在 +0x0（见 votable_name(): ldr x0,[x0]）*/
	puc_rd(nb, (const void *)puc_rd_u64((const void *)votable), sizeof(nb));
	if (nb[0] != 'U' || nb[1] != 'F' || nb[2] != 'C' || nb[3] != 'S')
		return;
	chip = (unsigned long)puc_rd_u64((const void *)(votable + 0x168));
	if (chip < KADDR_MIN || (chip & 7))
		return;
	f1c = puc_rd_u32((const void *)(chip + 0xf1c));
	bd4 = puc_rd_u32((const void *)(chip + 0xbd4));
	pdo = puc_rd_u32((const void *)(chip + 0x101c));
	if (f1c == ufcs_lf1c && bd4 == ufcs_lbd4 && pdo == ufcs_lpdo)
		return;
	ufcs_lf1c = f1c;
	ufcs_lbd4 = bd4;
	ufcs_lpdo = pdo;
	if (atomic_inc_return(&ufcs_dumps) > 400)
		return;
	pr_info("cvchg: UFCS vote cli=%s en=%u val=%u | f1c=%u bd4=%u pdo=%u\n",
		client ? client : "?", en, val, f1c, bd4, pdo);
}

static int vote_pre(struct kprobe *kp, struct pt_regs *regs)
{
	const char *client = (const char *)regs->regs[1];	/* x1 = client name */
	unsigned long votable = (unsigned long)regs->regs[0];	/* x0 = votable */

	if (READ_ONCE(ufcs_probe))
		ufcs_probe_vote(votable, client, (u32)regs->regs[2], (u32)regs->regs[3]);

	if (!READ_ONCE(full_hook))
		return 0;

	atomic_inc(&full_seen);

	if (kname_eq(client, "CHG_FULL_VOTER", 15)) {
		if (regs->regs[2]) {
			regs->regs[2] = 0;			/* en = 0 */
			atomic_inc(&full_blocked);
			if (READ_ONCE(full_debug))
				pr_info("cvchg: block CHG_FULL_VOTER (en->0)\n");
		}
		return 0;
	}

	if (kname_eq(client, "CHG_FULL_COOL_VOTER", 20)) {
		if (regs->regs[3]) {
			regs->regs[3] = 0;			/* val = 0 */
			atomic_inc(&full_blocked);
			if (READ_ONCE(full_debug))
				pr_info("cvchg: block CHG_FULL_COOL_VOTER (val->0)\n");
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
static int full_stat_val;
module_param_cb(full_stat, &full_stat_ops, &full_stat_val, 0444);
MODULE_PARM_DESC(full_stat, "read: vote_seen blocked kprobe_ok");


/* ============================================================================
 * 阶梯表运行期改写参数（见下方 puc_kp：离线 RE 确定的注入点）
 *   ladder_hook  1 = 允许改写曲线末档 target_vbat（默认 0，由 cvchg.sh 在 ENGAGE 后开启）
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

static u32 cv_rd32(unsigned long a)
{
	u32 v = 0;

	puc_rd(&v, (const void *)a, 4);
	return v;
}

/* adrp Xd, imm ; add Xd, Xd, #imm12 -> 绝对地址 */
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
		if ((w[i + 1] & 0xFF800000u) != 0x91000000u)	/* add imm */
			continue;
		if ((w[i] & 0x1Fu) != (w[i + 1] & 0x1Fu))		/* Rd 相同 */
			continue;
		if ((w[i] & 0x1Fu) != ((w[i + 1] >> 5) & 0x1Fu))/* Rn == Rd */
			continue;
		return cv_adrp_add(fn + i * 4, w[i], w[i + 1]);
	}
	return 0;
}

/* 在 get_data 入口 64 条指令内找 ldr x,[x0,#imm] + ldr w,[xM,#imm+8] */
static bool cv_fingerprint(unsigned long fn, int *desc_off, int *level_off)
{
	u32 w[64];
	int i, j;

	for (i = 0; i < 64; i++)
		w[i] = cv_rd32(fn + i * 4);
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
	int doff = 0, loff = 0;

	if (register_kprobe(&anchor)) {
		pr_err("cvchg: anchor puc2_strategy_register 不可解析\n");
		return -ENOENT;
	}
	an = (unsigned long)anchor.addr;
	unregister_kprobe(&anchor);

	desc = cv_anchor_desc(an);
	if (!desc) {
		pr_err("cvchg: anchor desc 解码失败\n");
		return -EINVAL;
	}
	gd = puc_rd_u64((const void *)(desc + 0x38));
	if (gd < KADDR_MIN || (gd & 3)) {
		pr_err("cvchg: anchor get_data 指针非法 %#lx\n", gd);
		return -EINVAL;
	}
	if (!puc_entry_ok(cv_rd32(gd))) {
		pr_err("cvchg: anchor get_data 入口指纹不符 %#lx\n", gd);
		return -EINVAL;
	}
	if (!cv_fingerprint(gd, &doff, &loff)) {
		pr_err("cvchg: 结构偏移指纹未匹配\n");
		return -EINVAL;
	}
	if (!cv_has_stride(gd)) {
		pr_err("cvchg: 行步长指纹未匹配\n");
		return -EINVAL;
	}
	g_puc_addr = gd;
	g_desc_off = doff;
	g_level_off = loff;
	g_ladder_src = 1;
	pr_info("cvchg: anchor ok get_data=%px desc_off=%#x level_off=%#x\n",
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
/* P2：puc_save_orig 在 kprobe 上下文跑，puc_restore_all 在参数写入路径跑，
 * 二者并发会"恢复时正在写" -> 丢原值 / 把已恢复的行又改回去。
 * 注意：本内核只导出极少符号，_raw_spin_lock_irqsave 未导出（modpost 会失败），
 * 故用 atomic_cmpxchg 自旋锁（纯 inline 代码，不产生外部符号）。临界区只有几条 store。 */
static atomic_t puc_lockv = ATOMIC_INIT(0);
static inline void puc_lock(void)
{
	while (atomic_cmpxchg(&puc_lockv, 0, 1) != 0)
		cpu_relax();
}
static inline void puc_unlock(void)
{
	atomic_set(&puc_lockv, 0);
}
static atomic_t puc_poisoned = ATOMIC_INIT(0);   /* 1 = 地址级校验失败，永久停写（fail-closed）*/
/* v1.6.2：曲线"内容不合预期"时只跳过本次改写，不打死整个钩子 */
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
	int i, n;

	puc_lock();
	n = atomic_read(&puc_saved_n);
	for (i = 0; i < n && i < PUC_MAXSAVE; i++)
		if (puc_saved[i].addr == addr) {
			puc_unlock();
			return;
		}
	/* N6：满了必须停写，不能"继续改但记不下原值"（否则永远无法恢复）*/
	if (n >= PUC_MAXSAVE) {
		puc_unlock();
		puc_poison("save table full");
		return;
	}
	/* N7：atomic_inc_return 预约下标，避免并发首次改写撞车丢记录 */
	n = atomic_inc_return(&puc_saved_n) - 1;
	if (n >= PUC_MAXSAVE) {
		atomic_dec(&puc_saved_n);
		puc_unlock();
		puc_poison("save table full");
		return;
	}
	puc_saved[n].addr = addr;
	puc_saved[n].orig = orig;
	puc_saved[n].patched = patched;
	puc_unlock();
}

static void puc_restore_all(void)
{
	int i, n, done = 0;

	puc_lock();
	n = atomic_read(&puc_saved_n);
	for (i = 0; i < n && i < PUC_MAXSAVE; i++) {
		if (!puc_saved[i].addr)
			continue;
		/* N8：只有"当前值仍是我写进去的那个"才回写，避免写到已释放/被复用的内存 */
		if (puc_rd_u32((const void *)puc_saved[i].addr) != puc_saved[i].patched) {
			pr_warn("cvchg: restore skip %px (value changed)\n", (void *)puc_saved[i].addr);
			puc_saved[i].addr = 0;
			continue;
		}
		WRITE_ONCE(*(u32 *)puc_saved[i].addr, puc_saved[i].orig);
		puc_saved[i].addr = 0;
		done++;
	}
	atomic_set(&puc_saved_n, 0);
	puc_unlock();
	if (done)
		pr_info("cvchg: ladder table restored (%d rows)\n", done);
}

/* ladder_hook 参数：写 1 = 允许改写（不清 poison，清 poison 要写 ladder_reset=1）；写 0 = 恢复原表 */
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
	int n = int_str(buf, READ_ONCE(ladder_hook));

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
		pr_info("cvchg: puc num=%u last=[%u %u %u %u]\n", num,
			buf[(num - 1) * 5], vbat, buf[(num - 1) * 5 + 2], flg);

	/* (1) 末档：抬 target_vbat（解除 curve exit）*/
	if ((flg & 1u) && vbat >= 4000 && want > (int)vbat && want <= 4600) {
		unsigned long a = rows + (num - 1) * PUC_ROW_SZ + PUC_ROW_VBAT;

		puc_save_orig(a, vbat, (u32)want);
		WRITE_ONCE(*(u32 *)a, (u32)want);
		atomic_inc(&puc_patch);
		pr_info("cvchg: puc last row vbat %u -> %d (num=%u)\n", vbat, want, num);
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
static int puc_stat_val;
module_param_cb(puc_stat, &puc_stat_ops, &puc_stat_val, 0444);
MODULE_PARM_DESC(puc_stat, "read: calls patched kprobe_ok poisoned ladder_src desc_off skipped skip_reason");

static int __init cvchg_init(void)
{
	int ret;

	/* 钩子 A：阶梯末档改写。先确定注入点（锚点自定位 / 手工 delta） */
	if (ladder_dup_delta) {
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
	pr_info("cvchg: unloaded (full_seen=%d full_blocked=%d puc_calls=%d puc_patched=%d)\n",
		atomic_read(&full_seen), atomic_read(&full_blocked),
		atomic_read(&puc_calls), atomic_read(&puc_patch));
}

module_init(cvchg_init);
module_exit(cvchg_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("OnePlus 13 CV charge helper: ladder endpoint rewrite + full-vote block");