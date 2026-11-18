# 恒压充电模块（KernelSU / Magisk）v1.6.3-ramp

> 适用设备：一加 13（PJZ110 / ColorOS 16–17 / 内核 6.6.118 / KernelSU）
> 用户态 votable 控制器 + `lcffix.ko` 内核辅助，不刷分区、不改 dtbo、不注入目标进程代码。

---

## 核心特性

1. **UFCS / PPS 双协议恒压控制、100W/150W 功率护栏与三协议开关**
   - **UFCS (`charge_type=15`)**：主目标 `SETPOINT=4560 mV`，`FV_TARGET=4500 mV`，进入高压接管门限 `high_v_mv=6500 mV`（覆盖低 SOC 下 `7.3–7.7V` 母线电压，并与 `BUS_DROP < 6000 mV` 保持 `500 mV` 滞回）。实证原厂 PJZ110 DTBO 将 UFCS 与 SVOOC 均封顶 `100W`（`9100 mA`），社区 150W UFCS（电池端约 `124W`）依赖刷写 150W DTBO 或修改驱动解除 CPA 与过流门限；本模块通过 `cap_for_proto()` 按 `min(adapter_power, cpa_power)` 自动适应：原厂 100W DTBO（`<= 100000 mW`）下自动封顶 `9100 mA` 防触发内核过流保护，同时取消人工 `9100` 硬截断（`UFCS_CAP_MAX=13700`），已刷入 150W DTBO 或解锁驱动（`CPA > 100W`）时最高可按功率升至 `min(CAP_MAX, 13700)`（`150W -> 13636 mA` ≈ `124W`）。
   - **PPS (`charge_type=8`)**：目标 `PPS_SETPOINT=4560 mV`，电流上限 `min(CAP_MAX, PPS_CAP_MAX=5000 mA)`。原厂 DT 里**三方 PPS 阶梯曲线末档为 `4500/1000/flag=1`**，vbat 一到 4500 就 `curve exit` → 退 PPS 掉 5V（这是历史"掉压"的真因）。v1.5.0 起由 `LADDER_HOOK` 在运行期把末档 `target_vbat` 改写到 `SETPOINT+LADDER_MV_MARGIN`（默认 4570，对齐原厂 UFCS 末档 `4570/1200/flag=1`），**实测三方 PPS 可稳定恒压 4560 mV/芯、`curve exit` 0 次**。当 `LADDER_HOOK_ENABLE=0` 时 `PPS_SETPOINT` 自动降回 `4480 mV` 以避开 4500 回落点。
   - **SVOOC (`charge_type=14`) / PD (`charge_type=6`) / 未知功率**：运行期调流直接旁路交还原厂固件控制，模块不激活 `VOOC_CURR / WIRED_FCC / WIRED_ICL`；需禁止 SVOOC 时可通过 `VOOC_ENABLE=0` 控制 `VOOC_DISABLE=1`。
   - **完整协议开关（`UFCS_ENABLE / VOOC_ENABLE / PPS_ENABLE`）**：分别映射内核节点 `UFCS_DISABLE`、`VOOC_DISABLE`、`PPS_DISABLE`（绝不写 `PPS_BOOT` 或不存在的 `PD_DISABLE`/`QC_DISABLE`）。**三者不可同时为 `0`**（WebUI 与 `conf_validate_vars` 拒绝并报错，运行期 `enforce_protocol_safety` 兜底恢复 `PPS_ENABLE=1`）；开关变更需物理重新拔插充电器生效，处于高温退回保持期时仅落盘配置并延迟至降温恢复后写入节点。

2. **50°C 温控曲线与完整高温退回原厂（仅负责交还原厂）**
   - `<= 50.0°C` 运行可定制三点折线限流（三档预设均满足 `TLO < TMID < THI <= 500`）：
     - `comfort`（舒适）：`38.0 / 40.0 / 48.0 °C`，`I*=4109 mA`，地板 `910 mA`
     - `balanced`（均衡，默认）：`41.0 / 45.0 / 50.0 °C`，`I*=4877 mA`，地板 `910 mA`
     - `aggressive`（激进）：`42.0 / 46.0 / 50.0 °C`，`I*=5453 mA`，地板 `910 mA`
     - `custom`（自定义）：手动配置 `TEMP_DERATE_TLO / TMID / THI / DERATE_I_STAR / DERATE_FLOOR_MA`
   - `>= ENGAGE_MAX_TEMP`（默认 `500` = `50.0°C`）触发 **`HIGH_TEMP_RELEASE` / `HIGH_TEMP_HOLD`**：通过 `clear_all_forces()` 清零 **9 个活动节点**（含 `VOOC_DISABLE`）与 **3 个原厂交接遗留节点**（`VOOC_CURR WIRED_FCC WIRED_ICL`）并恢复 `mmi_charging_enable=1`，同时写入 `$HT_HOLD_FILE`（`logs/.ht_hold`）与 `lcf_enable=0` 完整交还原厂策略。高温退出/拔线/重启及 WebUI 调参期间均保持挂起（不误恢复 `lcf_enable=1` 或写入 `*_DISABLE=1`），降至 `<= ENGAGE_RESUME_TEMP`（默认 `480` = `48.0°C`）后清除 `$HT_HOLD_FILE`、恢复 `lcf_enable=1` 并重同步协议开关。模块自定义温控仅负责交还原厂，不干预其他模块。

3. **电芯过压红线与状态安全**
   - `FAILSAFE=4575 mV` 对全协议保持一致（不会因 PPS 的 `4480 mV` 目标降低锁存门限）。连续 `FAILSAFE_HOLD_TICKS=3` 拍达标后置 `CHG_DISABLE=1` 锁存，直到单芯回落 `< FAILSAFE_RECOVER_MV`（默认 `4200 mV`，校验要求 `<= WARN_ZONE`）或物理拔线恢复；**锁存优先级高于高温退出**。
   - `CV_ONLY`：`SOC >= 85%` 或单芯 `>= 4560 mV`（PPS 按 `4480 mV`）起只降不升。
   - `TIMER_RESET`（仅 UFCS `15`，禁止对 PPS `8` 触发）：按 `TIMER_RESET_INTERVAL=180s` 触发 `mmi` 脉冲（默认 `2000ms`），复位后含重协商等待与 `renegotiate_until_ms` 宽限检测，避免重协商瞬间被误判为 `BUS_DROP`。
   - **安全兜底与非阻塞提示**：`enforce_protocol_safety()` 仅禁止三协议同时关闭（自动兜底 `PPS_ENABLE=1`），不再阻止单独关闭 `UFCS_ENABLE`；`lcffix.ko` 仅提供 UFCS 满电防断充钩子，非高温态若 `UFCS_ENABLE=1` 且 `lcffix` 未启用时仅在 WebUI 提示 `LCF_WARN`。

4. **公共库与 MIUIX WebUI（全部 40 项参数）**
   - `lib/common.sh` 统一封装 `VOT_NODES`（9 个活动节点：`UFCS_CURR PPS_CURR COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE`）/`STOCK_HANDOVER_NODES`（3 个仅做交接防御清理的遗留/原厂节点：`VOOC_CURR WIRED_FCC WIRED_ICL`）、`sync_protocol_disables`、`enforce_protocol_safety`、高温滞回状态接口（`ht_hold_set` / `ht_hold_clear` / `ht_hold_exists` / `ht_hold_is_active` / `read_batt_temp`）、sysfs 读值、`cap_from_power` / `proto_max_cap` / `cap_for_proto`、`derate_ceiling_calc`、`read_battery_log`、进程查找/清理（`find_module_pids` / `kill_module_procs`）与 40 项配置解析/校验/原子写回（`conf_set_defaults` / `conf_set_var` / `conf_parse_file` / `conf_validate_vars` / `conf_update_keys` / `conf_write_default`）。
   - WebUI 支持总览（实时功率/协议/温度/动态温限、4 档预设 + SVG 50°C 截断预览、`UFCS / VOOC / PPS` 三协议开关与节点状态胶囊、`Timer Reset` 开关）、调参（全 40 项持久化，含 `inFsRecover.max` 随 `WARN_ZONE` 动态同步校验，原子 `awk` 就地更新 `zwcv1.conf`，不丢失注释、未知键与未修改项）及诊断（PID / `lcffix` 统计 / 9 个核心强控节点实时状态 / CSV 预览卡片及 MIUIX 详细交互分析弹窗 / 日志过滤与导出）。

---

### 1.1 内核三钩子（`lcffix.ko`，v1.5.0）

| 钩子 | 注入点 | 作用 | 实测 |
|---|---|---|---|
| LCF kretprobe | `__lcf_strategy_get_data` | UFCS 低电流满充（LCF）判据改写 | 基线已有 |
| `vote` kprobe | `oplus_chg_v2:vote` | 拦截 `CHG_FULL_VOTER` / `CHG_FULL_COOL_VOTER` 满充票（`FULL_HOOK`） | 单次会话拦下 **634 票** |
| `puc` kprobe | `puc_strategy_get_data + 0x2d1c` | 入口读 `puc+0x378 → curve_desc{rows,num}`，把**末档行的 `target_vbat`（+0x04）**从 4500 改写到 `ladder_vbat`（`LADDER_HOOK`） | `puc last row vbat 4500 -> 4570 (num=4)` |

> `puc_strategy_get_data` 在该 ko 里有**两份同名拷贝**（`0x1a15f8` 与 `0x1a4314`），kallsyms 按名字只解析到第一份，而 vtable 实际调用第二份，且第二份的上下文结构更大（`curve_desc@+0x378`、`cur_level@+0x380`）。因此钩子用 `symbol_name + offset 0x2d1c` 定位。

**阶梯推进/退出语义（离线 RE 实证）**：`row = rows + cur_level*0x14`，`vbat > row.target_vbat` 时 `cur_level++`；`cur_level >= num` 即 `curve exit`。所以抬高末档 `target_vbat` 就等于抬高曲线天花板，不需要动 `num`/索引，也不会越界。

**安全阀**：`LADDER_HOOK` / `FULL_HOOK` 默认由 `zwcv2.sh` 在 ENGAGE 后按协议开启，温度 ≥ `FULL_HOOK_MAX_TEMP`(42.0℃)、`vbat ≥ ladder_vbat`、协议变化、`release_all` / `cleanup` / 拔线 / `service.sh` / `watchdog.sh` / `uninstall.sh` 均会清零，避免无人值守过充。

## 模块结构

```text
zwcv2_lcffix/
├── module.prop         # 模块元信息 (v1.5.1-hookfix, versionCode=21)
├── customize.sh        # 安装权限设置与已有 zwcv1.conf 保留
├── service.sh          # 开机按高温状态初始化 lcf_enable 与三协议开关，并循环启动 charger_wait -> zwcv2.sh
├── post-fs-data.sh     # 启动早期清理残留强制节点、mmi=1 与 .ht_hold 标记
├── uninstall.sh        # 卸载前按 PID 停服、清理 .ht_hold 并释放全部强制节点
├── zwcv1.conf          # 主配置文件（40 项，默认保留可选覆盖注释）
├── lib/common.sh       # 公共函数库（9+3 votable / 协议 cap / 高温滞回 / 40 项配置校验写回 / 安全释放）
├── bin/
│   ├── charger_wait    # Netlink uevent 零轮询阻塞等插电
│   ├── lcffix.ko       # 内核 kretprobe 模块（仅 LCF hook，无 SVOOC 参数）
│   ├── watchdog.sh     # 守护监控（service 异常退出时清场 9+3 节点）
│   ├── webui.sh        # KSU WebUI 后端 CLI
│   └── zwcv2.sh        # 主充电控制器（仅控 UFCS/PPS，SVOOC 旁路交还原厂）
└── webroot/            # MIUIX WebUI 前端 (index.html, style.css, app.js)
```

---

## 配置说明（`模块目录/zwcv1.conf`，共 42 项）


> **v1.5.0 新增两项**：
> - `LADDER_HOOK_ENABLE`（默认 `1`）：运行期改写三方 PPS/UFCS 阶梯曲线末档 `target_vbat`。关闭时 `PPS_SETPOINT` 自动降回 `4480`。
> - `LADDER_MV_MARGIN`（默认 `10`）：末档目标 = `SETPOINT + margin`（默认 4570 mV，钳在 4400–4590）。
>
> 另有两项修正：`FV_TARGET` 默认 `4560` 并**自动对齐到 ≥ `SETPOINT`**（基线里 `FV_TARGET=4500 < SETPOINT=4560` 会让框架在 4500 先判满，属自锁 bug）；`PPS_SETPOINT` 默认 `4480 → 4560`。
通过 WebUI 保存或在 `zwcv1.conf` 手动修改即可生效（`UFCS_ENABLE / VOOC_ENABLE / PPS_ENABLE` 切换后需物理重新拔插充电器生效，三者不可全关，高温保持期间延迟生效；其余参数通常在 2~5s 内热重载生效）：

| 分组 | 键名 | 默认值 | 说明与校验范围 |
|---|---|---:|---|
| 基础预设 | `TEMP_PRESET` | `balanced` | `comfort` / `balanced` / `aggressive` / `custom` |
| 协议开关 | `UFCS_ENABLE` | `1` | `1`=放行 UFCS（`UFCS_DISABLE=0`）；`0`=禁用 UFCS（拔插生效，与下两项不可全 `0`） |
| 协议开关 | `VOOC_ENABLE` | `1` | `1`=放行 VOOC/SVOOC（`VOOC_DISABLE=0`，仍由原厂接管）；`0`=禁用 SVOOC，配合禁 UFCS 可让多协议头走 PPS |
| 协议开关 | `PPS_ENABLE` | `1` | `1`=放行 PPS（`PPS_DISABLE=0`）；`0`=禁用 PPS（拔插生效，三协议不可全关） |
| 曲线拐点 | `TEMP_DERATE_TLO` / `TMID` / `THI` | `410` / `450` / `500` | 单位 `0.1°C`；`200<=TLO<TMID<THI<=500`（`<=50°C`） |
| 曲线电流 | `DERATE_I_STAR` / `DERATE_FLOOR_MA` | `4877` / `910` | `FLOOR` `300..2000`，`I*` `FLOOR..13700` |
| 高温交还 | `ENGAGE_MAX_TEMP` / `ENGAGE_RESUME_TEMP` | `500` / `480` | 退回门限 `350..500`，恢复门限 `300..<MAX` |
| 电流上限 | `CAP_MAX` / `PPS_CAP_MAX` | `12500` / `5000` | `CAP_MAX` `500..13700`（UFCS 原厂 100W DTBO 自动封顶 `9100`；150W DTBO/`CPA>100W` 最高升至 `min(CAP_MAX, 13700)`）；`PPS_CAP_MAX` `500..5000` |
| CV_ONLY | `SOC_CV_ONLY` / `VBAT_CV_ONLY` | `85` / `4560` | `0..100` / `4000..4600 mV` |
| 恒压目标 | `SETPOINT` / `PPS_SETPOINT` / `FV_TARGET` | `4560` / `4480` / `4500` | `4300..4585` / `4200..4495` / `4000..4600` |
| 过压保护 | `WARN_ZONE` / `STOP_ZONE` / `VOLT_MAX` | `4500` / `4530` / `4565` | `4200<=WARN<STOP<SETPOINT<=VOLT_MAX<=4600` |
| 红线锁存 | `HARD_RED` / `FAILSAFE` / `HOLD_TICKS` / `RECOVER` | `4570` / `4575` / `3` / `4200` | `SETPOINT<HARD_RED<FAILSAFE<=4600`，`1..10`，`3800..<=WARN` |
| Timer Reset | `TIMER_RESET_ENABLE` / `INTERVAL` / `SOC` / `MAX` / `PULSE_MS` / `VBAT_MARGIN` | `1` / `180` / `80` / `8` / `2000` / `50` | 仅 UFCS `15`；间隔 `30..3600`s，SOC `1..100`，次数 `0..20`，脉冲 `1000..5000`ms，余量 `0..200`mV |
| 重接管 | `MAX_REENGAGE` | `3` | 单会话掉 5V 后最大重接管次数（`0..10`） |
| 进阶 PID | `KP` / `KI` / `KD` | `2` / `1` / `6` | 各 `0..100` |
| 满充终止 | `TERM_CURR` / `TERM_SOC` / `TERM_COUNT` | `1100` / `100` / `3` | `100..3000` / `90..100` / `1..10` |
| 底层分频 | `GAUGE_RATE` / `VOTABLE_DIV` | `1000` / `1` | `100..1000` / `1..10` |

---

## 安装与日志

1. 在 KernelSU / Magisk 管理器中刷入 `zwcv2_lcffix-v1.5.3-harden2.zip` 并重启（升级刷入自动保留已有 `zwcv1.conf`）。
2. 主日志路径：`/data/adb/modules/zwcv2_lcffix/logs/zwcv2_lcffix.log`；每次会话采样保存于 `logs/zwcv2-run-<epoch>.csv`（保留最近 10 份）。
3. 关键日志事件：`CAP`、`ENGAGE`、`RE-ENGAGE`、`CV_ONLY`、`HARD_RED`、`EMERG`、`FAILSAFE`、`HIGH_TEMP_RELEASE`、`HIGH_TEMP_HOLD`、`HIGH_TEMP_BOOT_HOLD`、`STARTUP_HIGH_TEMP_HOLD`、`HIGH_TEMP_HOLD_SERVICE`、`HIGH_TEMP_RESUME`、`HIGH_TEMP_RESUME_STARTUP`、`HIGH_TEMP_RESUME_SERVICE`、`PROTO_SWITCHES`、`ALL_PROTOCOLS_DISABLED`、`TIMER_RESET`、`BUS_DROP`、`TERMINATE`、`RELEASE_ALL`、`STOP_AND_CLEAR`、`CLEANUP`。
4. 如需回滚或停用，可在 WebUI 点击「停用并释放节点」立即恢复原厂，或直接在 KSU 管理器禁用/卸载模块（卸载脚本会自动停止进程并清零强控节点）。

---

## 变更记录

### v1.6.3-ramp（versionCode=27）

**修复"起始爬升慢"回归（v1.5.0 引入）**

现象：原厂 100W UFCS 从插上到 77W，v1.4.2 只需 30 秒，v1.6.x 要 2 分钟。

根因（实测定位）：`e5380ef`（v1.5.0）把 UFCS 的接管门槛 `high_v_mv` **8000 → 6500**。

| | v1.4.2 | v1.5.0+ |
|---|---|---|
| 接管时刻 | vbus > 8V（原厂已自己爬到 8–9A） | vbus 7.36V / ibat **3.44A** |
| 之后怎么涨 | 只需封顶 | PID **+1%/拍**（≈50 mA/s） |
| 3.4A → 9.1A | — | **117 秒** |
| 到 9A | **25.4 秒** | 117.8 秒 |

同一份 `pid_step` 在 18cc5e8 与 HEAD **逐字相同**，`KP/KI/KD`、`TIMER_RESET`、`cap`、`ladder/full_hook` 全部排除（`diff -u` 已核对）。

**修法：保留早接管（更安全），把爬升速率解耦** —— 新增"粗调段"：

```sh
# 目标 < cap×85% 且 vbat < CV目标-120mV 时，每拍 +500mA；否则维持 +1%/拍
RAMP_COARSE_MA=500          # 0 = 关闭，退回纯 1%/拍
RAMP_COARSE_BELOW_PCT=85
```

效果（按代码模拟）：

| 场景 | 旧 | 新 |
|---|---|---|
| UFCS 3.4A→9.1A | 117 拍 ≈ 117 s | **23 拍 ≈ 25 s**（与原厂 25.4s 一致） |
| PPS 1.2A→5A | ≈165 s | **14 拍 ≈ 15 s** |

安全门：端压进入 CV 目标 120mV 以内即自动退出粗调，避免尾段/`CV_UNLATCH` 后过冲；EMERG/HARD_RED/FAILSAFE 三层保护不变。

**顺带澄清**：11-17 那次第三方 55W PPS 的"爬升慢"**不是新回归** —— PPS 的门槛两版都是 5500mV，v1.4.2 下同样是 ~35mA/s（有 11-16 02:44 的 v1.4.2 时段记录 164.7s 到 5A 为证）。

### v1.6.2-skipfix（versionCode=26）

**修复：一条曲线不合预期 → 永久打死整个钩子（错误失败模式）**

原厂 100W UFCS 实测发现 `puc disabled (rows/num)`：该曲线的 `num` 超出预期范围，旧实现在此 `puc_poison()`，导致**整条阶梯钩子永久停写**（`patched=0`，还看不见）。
`rows/num` 这类**内容**异常本来就不该当成结构性问题。

改为：

| 失败类型 | 旧行为 | 新行为 |
|---|---|---|
| 地址/入口指纹（init） | poison（fail-closed） | **不变**（这是真结构性错误） |
| `curve_desc` 指针非法 | poison | **跳过本次**（reason=1） |
| `rows` 指针非法 | poison | 跳过（reason=2） |
| `num` 超范围 | poison | 跳过（reason=3，并打印实际 num） |
| 行值域异常 | poison | 跳过（reason=4，并打印该行 vbat） |
| 行 vbat 非单调 | poison | 跳过（reason=5） |
| 末档 flag bit0 未置 | poison | 跳过（reason=6，并打印 flag） |

配套：`PUC_MAXROWS` 16→32；`puc_stat` 扩为 8 列 `calls patched kprobe_ok poisoned ladder_src desc_off skipped skip_reason`；首次跳过时 `pr_info` 打印具体原因与数值（上次就是因为没打印，只能靠猜）。

**健康检查心跳**：`ladder_health` 所在分支每分钟落一行 `HEALTH tick hook_on=… puc_stat=[…]`，用于确认检查是否真的在执行（此前 poison 持续 9 分钟却没有任何 `LADDER_HOOK_DEAD`，需要现场证据定位）。

### v1.6.1-anchor（versionCode=25）

**puc 钩子改为跨版本锚点自定位**（不再有硬编码 delta / 结构偏移表）。

问题：`puc_strategy_get_data` 有两份同名 LOCAL 函数（vtable 用第二份），实测各版本：

| 版本 | delta | `curve_desc` 偏移 |
|---|---|---|
| C15.0.0.126 | 0x2654 | 0x2f0 |
| C15.0.0.821 / .861 | 0x26f0 | 0x2f0 |
| C16.0.0.212 | 0x260c | 0x2f0 |
| C16.0.5.701 | 0x2698 | 0x310 |
| C16.0.10.501 | 0x2d1c | 0x378 |
| C17.0.0.100 | 0x2f3c | 0x378 |

做法（不依赖任何硬编码）：

1. `puc2_strategy_register` 在全部已知版本都是**唯一的 36 字节 GLOBAL 函数**；注册一个临时 kprobe 取到它的地址后立刻反注册
2. 解码其前 8 条指令里的 `adrp`+`add` 对 → 得到 v2 描述符地址
3. 读 `desc+0x38` → 真正的 `get_data` 地址（该槽位全版本稳定）
4. 用入口指纹（`paciasp` 等）+ 结构指纹（`ldr x,[x0,#imm]` + `ldr w,[xM,#imm+8]` + `mov w,#0x14`）校验并反解出 `desc_off`/`level_off`
5. 全部通过才 `register_kprobe(.addr = 解出的地址)`；任一步失败 → **不注册**（fail-closed，kmsg 说明原因）

兜底与观测：`ladder_dup_delta`（非 0 = 手工指定 delta）；`puc_stat` 扩为 6 列 `calls patched kprobe_ok poisoned ladder_src desc_off`，`ladder_src` 1=锚点 2=手工。

真机验证（C16.0.10.501）：

```
lcffix: anchor ok get_data=ffffffe246fc2454 desc_off=0x378 level_off=0x380
lcffix: puc kprobe @ ffffffe246fc2454 (src=1 desc_off=0x378, hook=0 vbat=4570)
# 与旧硬编码 symbol+0x2d1c 得到的地址完全一致
```
错误 delta 的 fail-closed 也已验证：`ladder_dup_delta=0x3000` → `puc disabled (entry prologue mismatch)` → `puc_stat` 的 poisoned=1。

### v1.6.0-trim（versionCode=24）

**精简（按"只留能产生功能的改动"）**

删除：

| 项 | 理由 |
|---|---|
| APDO 自适应全套（`init_apdo_cap`/`apdo_check`/`apdo_learn_trip`/`.apdo_learn`/`bin/apdo_pin.sh`） | 前提被否证：跳闸是**充电头热保护**（外部散热后 20.2min 零跳闸），与请求电流无因果；且 `adapter_power = 11000 × APDO_Imax`，`cap_from_power` 已经算对，不存在越限 |
| `LADDER_VBAT_SHIFT`（4490→4530） | 电流被 force 覆盖，阶梯 ibus 不生效；shift 只影响档位推进，末档已抬到 4570，无实际收益 |
| `LADDER_IBUS_FLOOR` | 恒 0 的死旋钮 |
| `PPS_APDO_MAX` | 与 `CAP_MAX`/`PPS_CAP_MAX` 三重 min 语义重叠，且默认关闭等于不存在 |
| 为其服务的防御代码（`apdo_peak`/`apdo_hits`/`apdo_backoffs`/`adapter_id` 解析等） | 随功能一起删 |

保留：**puc 阶梯末档改写**、**vote 满充票拦截**、**LCF kretprobe**、单实例锁、钩子健康自检（`puc_stat` 4 列 + `ladder_health`）、电压三层保护（EMERG/HARD_RED/FAILSAFE）、`CV_ONLY` 与 `CV_UNLATCH`。

规模：`zwcv2.sh` 1043→931 行，`lcffix.c` 670→635 行，内核参数 14→12，`lcffix.ko` 38344→36336 B。

### v1.5.3-harden2（versionCode=23）

第二轮审查（含对 v1.5.1/v1.5.2 的复审）后的整改：

**内核侧**
- **M1 闭环补完**：恢复表容量 48→**256**；满了 `puc_poison("save table full")` **停写**（原实现满后静默继续改，导致那些行永远无法恢复）；下标改 `atomic_inc_return` 预约，避免并发首次改写丢记录。
- **恢复前反校验**：`struct puc_save` 增加 `patched` 字段，`puc_restore_all()` 只在"当前值仍是我写进去的那个"时才回写，否则 `pr_warn` 跳过 —— 把"写到已释放/被复用的内存"降级为"不写"。
- **poison 可观测**：`puc_stat` 变 4 列 `calls patched kprobe_ok poisoned`；新增 `ladder_reset`（只写）显式清 poison；`ladder_hook=1` **不再**自动清 poison（fail-closed 才成立）。
- **入口判据精确化**：`stp x29,x30,[sp,#-N]!` 用 `(insn&0xFFC07FFF)==0xA9807BFD`、`sub sp,sp,#N` 用 `(insn&0xFF8003FF)==0xD10003FF`（原掩码会接受任意 `sub Xd,Xn,#imm`，把中段当入口）；补 `bti j/jc`、`pacibsp`、`mov x29,sp`。
- `PUC_MAXROWS` 8→**16**（官方 UFCS `normal_low` 实为 **10 行**，8 会让整表判毒）；`flag` 按**位域**处理（驱动用 bit0/bit1/bit2，原来 `>1` 就判毒）。
- `__exit` 改为**先 `unregister_kprobe` 再 `puc_restore_all()`**，避免在途 `puc_pre` 在恢复后又写回。
- `脚本/lcffix.symvers` 补 `memset`（CRC `0xdcb764ad`，取自真机 `oplus_chg_v2.ko` 的 `__versions`）。

**用户态**
- **修 LOCK_FAIL 死锁**：锁只认"pid 活着 且 `/proc/$pid/cmdline` 含 zwcv2"；死 pid / pid 复用 / 1.2s 内没写 pid 一律回收陈旧锁。原实现遇到"pid 文件存在但进程已死"会永久 `LOCK_FAIL`（`kill -9`、OOM、管理器强杀都会触发），充电全程失去模块控制。
- `ladder_health`：每 60s 读 `puc_stat`，`poisoned=1` → 记 `LADDER_HOOK_DEAD` 并自动关钩子（不再出现"on 但没改写"的假成功）。
- 钩子开启链补 `else` 日志；清钩子前判 `[ -w ]`（去掉每次开机的 can not create 报错）；学习表命中日志改为 `APDO_PIN`（明确是人工 pin）。

**符号可用性的更正**：v1.5.2 README 写"`memcpy` 不可链接"是**错的**（`memcpy` 一直在内核 `Module.symvers` 里）；`copy_from_kernel_nofault` 实际**已被内核导出**（`/proc/kallsyms` 有 `__ksymtab_`），只是本项目的 `Module.symvers` 被裁剪成 9 行，缺 CRC。拿到 CRC 后即可改用官方 fault-safe 读（列为下一步）。

### v1.5.2-harden（versionCode=22）

内核钩子（lcffix.ko）加固，对应审查 P1/M1：

1. **先校验后写**：`puc_pre` 现在先把整张阶梯表拷到本地缓冲（≤8 行），校验「每行 vbat 3800–4700 / ibus ≤20000 / vbus ≤12000 / flag∈{0,1}」「vbat 单调不减」「末档 flag==1」，**全部通过才写**；任一失败 → `puc_poison()` 记 `pr_err` 并**永久停写**（fail-closed），调试可用新参数 `ladder_force=1` 强制。
2. **入口序言校验**：注册后用 `kp->opcode`（kprobes 保存的原指令）确认注入点确实是函数入口（`paciasp`/`bti c`/`stp x29,x30,[sp,#-N]!`/`sub sp,sp,#N`），防止 OTA 后 offset 落到函数中段。注意**不能读 `kp->addr`** —— 注册后该处首指令已被 BRK 替换（开发中实测踩到过）。
3. **去掉 `0x290` 静默回退**：原实现在 `0x378` 取不到 desc 时会悄悄改用 `0x290`（copy1 的偏移）继续改写，并在钩错函数时仍让 `puc_patch` 自增，制造"看起来在工作"的假象；现已删除，直接 fail-closed。
4. **`num` 收窄到 1..8**（实测为 4/8/10，超 8 视为异常）。
5. **M1 原表恢复**：`ladder_hook` 改为 `module_param_cb`，写 `0` 时把此前改写的行**按保存的原值写回**（此前只是停止改写，内存里仍是 4570，要等 rmmod/重启才恢复）；`__exit` 同样恢复。日志会打 `lcffix: ladder table restored (N rows)`。
6. **限制说明**：本机内核 `Module.symvers` 只有 9 个符号（手工 CRC 表），`copy_from_kernel_nofault`/`spinlock`/`scnprintf`/`memcpy` **均不可链接**，因此读取本身仍无法做到 fault-safe；风险靠「严格校验 + 失败永久停写 + 一次性入口校验」收敛。

### v1.5.1-hookfix（versionCode=21）

修复 v1.5.0 引入的健壮性问题（全部经代码审查复核）：

1. **单实例锁**：原实现 `trap 'rm -rf $LOCKD' EXIT` 被后续 `trap cleanup EXIT` 覆盖，锁永不释放；且抢锁失败时会 `rm -rf` 掉对方刚 mkdir 还没写 pid 的锁，导致双实例并发。现改为：写 pid 后**回读校验**（不一致即 LOCK_LOST 退出）、抢锁失败先等 1.2s 再判陈旧、锁统一由 `cleanup()` 释放。
2. **watchdog 死亡路径**：zwcv2 被 SIGKILL 时不再残留 `full_hook`/`ladder_hook`（否则会残留满充票抑制 + 4570 末档且无人监控）。
3. **post-fs-data 死代码**：写在 `exit 0` 之后的 3 行 fail-safe 永不执行，已删除（该阶段 ko 尚未 insmod，本就不可能生效）。
4. **APDO 自适应默认关闭**（`APDO_AUTO=0`，方案待定）：
   - 删除 `resid < 60%x(17.5mΩ x I)` 比例判据 —— 实测 PPS 下等效只有 **4.5mΩ**（vbus 是 ADSP 跟随 `2xvbat` 的稳压余量，不是 IR 压降），满电流恒误判；且原判据要求 `vbus > 7000`，真塌陷时 vbus 掉到 5000 反而看不见。
   - `apdo_learn_trip` 触发条件从"任何 8→x"收紧为 **8→2 且 vbus ≤ 5500**（原来用户拔线 `8→0`、切协议 `8→15` 也会被永久降档），并**取消写学习表**（单向棘轮），改为只记 `ADAPTER_HICCUP` 日志。
   - 实证依据：该砖跳闸是**充电头热保护**（45W 连续 17–20min 打嗝；外部散热后 20.2min 零跳闸，4.9A/5.15A 都跳），与请求电流无因果。
5. 细节：`apdo_pin.sh` 下限统一 3000（原来 2000–2999 会被 floor 静默忽略）、写入后回读校验、纳入 `build.sh` 的 `sh -n` 清单；`uninstall.sh` 清钩子移到 `rmmod` 之前；学习表 `.tmp` 加 `$` 后缀。

### v1.5.0-ladder（versionCode=20）

1. **新增 `LADDER_HOOK`（内核 `puc` kprobe）**：运行期把三方 PPS/UFCS 阶梯曲线**末档 `target_vbat`** 从 `4500` 改写到 `SETPOINT + LADDER_MV_MARGIN`（默认 4570）。这是"三方 PPS 一到 4500 就掉 5V"的**真因**所在（`curve exit`），此前用 `PPS_SETPOINT=4480` 只是绕开它。
2. **新增 `FULL_HOOK`（内核 `vote` kprobe）**：拦截 `CHG_FULL_VOTER` / `CHG_FULL_COOL_VOTER`，单次会话实测拦下 634 票。
3. **修复 `FV_TARGET < SETPOINT` 自锁**：`FV_TARGET` 默认 4500 → 4560，并自动对齐到 `>= SETPOINT`。
4. **`PPS_SETPOINT` 默认 4480 → 4560**；`LADDER_HOOK_ENABLE=0` 时自动降回 4480。
5. **`lcffix.ko` 精简**：移除已验证无效的两支 kretprobe（`puc_strategy_get_data` 第一份拷贝、`oplus_chg_strategy_get_data` 转发器），保留 `puc` / `vote` / LCF 三支。
6. **实测结果**：三方 PPS（vivo 120W 砖）`soc 83→100` 全程 8.9–9.15V，vbat 稳定 `4556–4563 mV`，`curve exit` 0 次，恒压段 11 min、电流 1868→925 mA 正常衰减；对照基线（4480 + 原阶梯）同区间需 45.1 min 且 vbat 仅到 4489。

### v1.4.2-timer（versionCode=19）

- `TIMER_RESET`（仅 UFCS）、`SOC_CV_ONLY=85`、`FV_TARGET=4500`、三协议开关、高温退回原厂、50°C 折线限流、WebUI 40 项调参。
