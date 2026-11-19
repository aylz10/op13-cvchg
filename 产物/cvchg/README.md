# 恒压充电控制模块 `cvchg`（KernelSU / Magisk）

- **当前版本**：`v1.23.0-auditfix`（`versionCode=84`）
- **适用环境**：一加 13（`PJZ110` / ColorOS 16 / Linux `6.6.118` SMP PREEMPT / KernelSU & Magisk）
- **工作原理**：用户态 `/proc/oplus-votable` 恒压与闭环温控控制器 + 轻量辅助模块 `cvchg.ko`，不刷分区、不改 `dtbo`、不修改原厂驱动镜像。

---

## 核心行为

1. **协议分工与功率封顶**
   - **UFCS（`charge_type=15`）**：默认目标 `SETPOINT=4560 mV`、`FV_TARGET=4560 mV`；接入高压门限 `6500 mV`（与 `BUS_DROP < 6000 mV` 保持 500 mV 滞回）。电流上限由 `min(adapter_power, cpa_power)`、11V 单调查表、`ADAPTER_IMAX_VOTER` 与 `CAP_MAX`（默认 `13700`）共同收敛：原厂 100W DTBO 自动封顶 `9100 mA`，已解锁 150W DTBO/驱动最高可达 `13636 mA`。
   - **PPS（`charge_type=8`）**：默认目标 `PPS_SETPOINT=4560 mV`，上限 `min(CAP_MAX, PPS_CAP_MAX=5000 mA)`。三方 PPS 阶梯曲线原厂末档为 `4500 mV`，默认开启 `LADDER_HOOK_ENABLE=1` 后由 `cvchg.ko` 将末档 `target_vbat` 抬高到 `eff_setpoint + LADDER_MV_MARGIN`（默认 `4570 mV`），避免 4500 mV 提前退出；若手动关闭 `LADDER_HOOK_ENABLE=0`，`PPS_SETPOINT` 必须 `<= 4490 mV`（WebUI 关闭开关时会弹窗确认同步降压到 `4480 mV`）。
   - **SVOOC（`14`）/ PD（`6`）/ 未知功率**：主控直接旁路交还原厂，不写入 `VOOC_CURR` / `WIRED_FCC` / `WIRED_ICL`。
   - **三协议开关（`UFCS_ENABLE` / `VOOC_ENABLE` / `PPS_ENABLE`）**：对应控制 `{UFCS,VOOC,PPS}_DISABLE` 节点，切换后需**物理重新拔插充电器**生效；三者禁止同时关闭（前后端均拦截，运行期兜底恢复 `PPS_ENABLE=1`）。

2. **闭环预测温控与 50°C 高温退回原厂**
   - **闭环温控（外环）**：以 45s 滑动窗口（5s 采样步长、15–30s 预热阻尼）按真实采样间隔计算温升速率并预测温度，与 `THERMAL_TARGET`（默认 `450` = 45.0°C）比较后温和调节电流上限（`k_up=8`、`k_dn=12`、`+120/-180 mA/s`，地板 `DERATE_FLOOR_MA=910`），仅调电流天花板、不交出控制权。
   - **高温退回（`>= ENGAGE_MAX_TEMP`，默认 `500` = 50.0°C）**：清空全部 9 个活动 votable 与 3 个交接防御节点（`VOOC_CURR WIRED_FCC WIRED_ICL`），关闭内核钩子，恢复 `mmi_charging_enable=1`，写入 `logs/.ht_hold` 完整交还原厂；期间严禁再写任何 `*_DISABLE=1`。温度回落至 `<= ENGAGE_RESUME_TEMP`（默认 `480` = 48.0°C）后清除标记并恢复协议开关。

3. **过压红线、`TIMER_RESET`、`BUS_DROP` 与满充复充**
   - **过压锁存**：`FAILSAFE=4575 mV` 连续 `FAILSAFE_HOLD_TICKS=3` 拍触发 `CHG_DISABLE=1` 锁存，直到单芯回落 `< FAILSAFE_RECOVER_MV`（默认 `4200 mV`）或拔线解锁。**优先级高于高温交还**，即使主控异常退出且仍插电，守护服务也会保留该锁存。
   - **`CV_ONLY`**：达到 `SOC_CV_ONLY=85%` 或 `VBAT_CV_ONLY=4560 mV` 后进入只降不升模式，仅在同时满足 `SOC < SOC_CV_ONLY` 且 `vbat < eff_setpoint - 30 mV` 连续 10 拍时解锁。
   - **`TIMER_RESET`（仅 UFCS）**：默认每 `180s` 在安全窗口内执行防超时伪插拔——先撤 `UFCS_CURR`，若 `VOOC_ENABLE=1` 则临时置 `VOOC_DISABLE=1` 防双协议头误切 SVOOC，脉冲完成后自动恢复并重置温控滑窗；若仍切到 SVOOC 或拔线则立刻退出轮询并清零重协商窗，当拍释放。
   - **`BUS_DROP` 与熔断恢复**：连续低母线电压 `>= 3500ms` 计一次 `BUS_DROP`（低流尾段做隔离避免误判）；重接管保留温控积分 `ith_cur`；达到 `MAX_REENGAGE` 熔断后，若电池降温 `>= 3.0°C`、SOC 上升 `>= 10` 或满 5 分钟自动衰减/复位，不会一次抖动终身熔断。
   - **满充自动复充**：触发 `TERMINATE`（`done_full=1`）后若未拔线且电量跌至 `< TERM_SOC - 5`（默认 `< 95%`），自动解除终止状态恢复接管。

4. **内核辅助 `cvchg.ko`**
   - **`vote` kprobe（`full_hook`）**：严格按 `votable->name` 白名单过滤，仅拦截 `PPS_DISABLE` / `PPS_NOT_ALLOW` / `UFCS_DISABLE` / `UFCS_NOT_ALLOW` 下的 `CHG_FULL_VOTER`（`en=0`）、`CHG_FULL_COOL_VOTER` 与 `CHG_FULL_WARM_VOTER`（`en=0, val=0`），防止 44.5°C `WARM` 区间 4130 mV 满充锁死 UFCS。
   - **`puc_strategy_get_data` kprobe（`ladder_hook`）**：通过 `puc2_strategy_register` 自动锚点定位函数与结构偏移，先校验整表再改写末档 `target_vbat`，关钩子或卸载时恢复原值；校验或表满 fail-closed 停写（状态见 `puc_stat`）。
   - **统一生命周期**：两个钩子**仅在 `cvchg.sh` 接管期、非高温、非 `FAILSAFE` 且协议为 UFCS/PPS 时由主控开启并热同步**；待机、拔线、切协议、高温、停服、卸载一律清 `0`。WebUI 开关绑定配置意图，旁侧徽标展示内核实时激活态。

---

## 模块文件结构

```text
cvchg/
├── module.prop         # 模块元信息（v1.23.0-auditfix / versionCode=84）
├── customize.sh        # 安装权限设置；覆盖升级保留 cvchg.conf 与 logs/
├── service.sh          # 开机自启守护（.service.lock、日志轮转、charger_wait -> cvchg.sh）
├── post-fs-data.sh     # 启动早期清理残留强制节点、锁与瞬态状态文件
├── uninstall.sh        # 停服、清钩子、rmmod cvchg、释放全部节点
├── cvchg.conf          # 主配置文件（42 项）
├── README.md           # 本文档
├── lib/common.sh       # 公共库（9+3 votable、.conf.lock、功率封顶、42 项校验/原子写）
├── bin/
│   ├── charger_wait    # Netlink uevent 零轮询阻塞监听插电
│   ├── cvchg.ko        # 内核辅助模块（vote + puc_strategy_get_data kprobe）
│   ├── cvchg.sh        # 主充电控制器（UFCS / PPS）
│   ├── watchdog.sh     # service.sh 异常死亡兜底清场
│   └── webui.sh        # WebUI 后端 CLI
└── webroot/            # MIUIX WebUI（index.html / style.css / app.js）
```

---

## 配置说明（`cvchg.conf`，共 42 项）

通过 WebUI 保存采用**增量写入**（只写入实际变更的键），一般 1–2 秒内由运行中的 `cvchg.sh` 热重载生效；三协议开关需物理重新拔插生效。

> 2S 串联电池说明：以下所有电压均为**单芯 mV**，整包功率 = `2 × 单芯电压 × 电池电流`。温度单位统一为 `0.1°C`（WebUI 界面按 `°C` 显示与输入）。

| 分组 | 键名 | 默认值 | 校验范围与约束 |
|---|---|---:|---|
| 协议开关 | `UFCS_ENABLE` | `1` | `0` / `1`（与下两项不可同时为 `0`，拔插生效） |
| 协议开关 | `VOOC_ENABLE` | `1` | `0` / `1`（`1` 时 SVOOC 交还原厂；`0` 禁用 SVOOC） |
| 协议开关 | `PPS_ENABLE` | `1` | `0` / `1`（三协议不可全关） |
| 闭环温控 | `THERMAL_TARGET` | `450` | `300..500`（`0.1°C`，默认 `45.0°C`） |
| 闭环温控 | `DERATE_FLOOR_MA` | `910` | `300..2000`（mA，温控最低电流天花板） |
| 高温交还 | `ENGAGE_MAX_TEMP` | `500` | `350..500`（`0.1°C`，达到即交还原厂） |
| 高温交还 | `ENGAGE_RESUME_TEMP` | `480` | `300..< ENGAGE_MAX_TEMP`（滞回恢复门限） |
| 电流上限 | `CAP_MAX` | `13700` | `500..13700`（mA，全局电流上限） |
| 电流上限 | `PPS_CAP_MAX` | `5000` | `500..5000`（mA，PPS 电流上限） |
| 起始爬升 | `RAMP_COARSE_MA` | `500` | `0..2000`（mA/拍，`0` 表示关闭粗调爬升） |
| 起始爬升 | `RAMP_COARSE_BELOW_PCT` | `85` | `0..100`（`%`，低于 cap 此比例且端压距目标 >120 mV 走粗调） |
| 恒压目标 | `SETPOINT` | `4560` | `4300..4585`（mV，UFCS 目标单芯电压） |
| 恒压目标 | `PPS_SETPOINT` | `4560` | `4200..4590`（mV；`LADDER_HOOK_ENABLE=0` 时必须 `<= 4490`） |
| 恒压目标 | `FV_TARGET` | `4560` | `4000..4600`（mV，必须 `>= SETPOINT`） |
| 电压区间 | `WARN_ZONE` | `4500` | `4200..< STOP_ZONE`（mV） |
| 电压区间 | `STOP_ZONE` | `4530` | `4201..< SETPOINT`（mV） |
| 电压区间 | `VOLT_MAX` | `4565` | `SETPOINT..4600`（mV，超过触发 `EMERG` 降流） |
| 过压红线 | `HARD_RED` | `4570` | `> SETPOINT` 且 `<= 4595`（mV） |
| 过压红线 | `FAILSAFE` | `4575` | `> HARD_RED` 且 `<= 4600`（mV，触发锁存） |
| 过压红线 | `FAILSAFE_HOLD_TICKS` | `3` | `1..10`（连续达标拍数） |
| 过压红线 | `FAILSAFE_RECOVER_MV` | `4200` | `3800..<= WARN_ZONE`（mV，低于此值解锁） |
| CV_ONLY | `SOC_CV_ONLY` | `85` | `0..100`（`%`） |
| CV_ONLY | `VBAT_CV_ONLY` | `4560` | `4000..4600`（mV） |
| 内核钩子 | `FULL_HOOK_ENABLE` | `0` | `0` / `1`（接管期启用满充票拦截） |
| 内核钩子 | `FULL_HOOK_MAX_TEMP` | `500` | `300..500`（`0.1°C`，钩子温度安全阀） |
| 内核钩子 | `LADDER_HOOK_ENABLE` | `1` | `0` / `1`（接管期改写阶梯末档电压） |
| 内核钩子 | `LADDER_MV_MARGIN` | `10` | `0..40`（mV，末档 = `eff_setpoint + margin`，钳在 `4400..4590`） |
| Timer Reset | `TIMER_RESET_ENABLE` | `1` | `0` / `1`（仅 UFCS 有效，不对 PPS 触发） |
| Timer Reset | `TIMER_RESET_INTERVAL` | `180` | `30..3600`（秒） |
| Timer Reset | `TIMER_RESET_SOC` | `80` | `1..100`（`%`，低于此电量才触发） |
| Timer Reset | `TIMER_RESET_MAX` | `8` | `0..20`（单次会话最大次数） |
| Timer Reset | `TIMER_RESET_PULSE_MS` | `2000` | `1000..5000`（毫秒） |
| Timer Reset | `TIMER_RESET_VBAT_MARGIN` | `50` | `0..200`（mV，端压须 `< eff_setpoint - margin`） |
| 重接管 | `MAX_REENGAGE` | `3` | `0..10`（`0` 表示首次 `BUS_DROP` 即熔断，不阻断首次接管） |
| PID 参数 | `KP` / `KI` / `KD` | `2` / `1` / `6` | 各 `0..100` |
| 满充终止 | `TERM_CURR` | `1100` | `100..3000`（mA） |
| 满充终止 | `TERM_SOC` | `100` | `90..100`（`%`；拔线前跌至 `< TERM_SOC - 5` 自动复充） |
| 满充终止 | `TERM_COUNT` | `3` | `1..10`（连续达标拍数） |
| 底层参数 | `GAUGE_RATE` | `1000` | `100..1000`（ms，电量计更新周期投票） |
| 底层参数 | `VOTABLE_DIV` | `1` | `1..10`（电流投票除数） |

---

## 安装、日志与 WebUI 操作

1. **安装 / 覆盖升级**：在 KernelSU 或 Magisk 管理器中刷入 `cvchg-v1.23.0-auditfix.zip` 并重启。覆盖升级自动保留已有 `cvchg.conf` 与 `logs/`（自动清理旧瞬态锁与状态文件）。
2. **日志与历史记录**：
   - 运行日志：`/data/adb/modules/cvchg/logs/cvchg.log`（超过 512KB 自动轮转，固定保留 3 份：`cvchg.log`、`.1`、`.2`）。
   - 会话记录：`logs/cvchg-run-<epoch>.csv`（历史会话自动压缩为 `.csv.gz` 并**永久保留**，不会自动删除；可在 WebUI 总览卡片、会话列表或详情弹窗中手动删除，正在写入的当前会话受保护禁止误删）。
3. **WebUI 安全约束**：
   - 充电接管运行期间，诊断/操作区的「仅清强控节点/MMI」按钮会自动灰置并拦截，避免与运行中的控制器打架；如需立即恢复原厂，请点击「停用并释放节点」。
   - 卸载模块时 `uninstall.sh` 会自动停止全部后台进程、清零内核钩子、`rmmod cvchg` 并释放全部投票节点。

---

## 近期版本演进

- **`v1.23.0-auditfix`（`versionCode=84`）**：全仓审计与双轮复核修复——重构 45s 滑动窗预测温控（根治 26 秒砍半过冲）；`TIMER_RESET` 撤票 + 临时禁 VOOC + 遇 SVOOC 立即退出消除 22 秒挂票；拆除 `RE-ENGAGE` 温控清零炸弹与熔断恢复死代码；`done_full` 改为相对滞回 `TERM_SOC - 5` 自动复充；移除死键 `FULL_HOOK_MV`；`cvchg.ko` 改用零外部符号 `local_irq_save` + acquire/release 自旋锁、消除 TOCTOU、`vote_pre` 加白名单并统一清 `en=0`、宏隔离 `ufcs_probe`；内核钩子统一收口至 `cvchg.sh` 接管期并热同步；`service.sh`/`watchdog.sh` 加锁防竞态、秒起且支持 `cvchg.log` 512KB 3 份轮转；WebUI 支持增量保存、运行期禁清节点、永久保留 CSV + 行数缓存 + 手动删除，修复 Votable 节点卡片排版溢出。
- **`v1.22.1–v1.22.6`**：修复 `mksh` 32 位算术下 `now_ms()` 溢出，改用 `/proc/uptime` 差值时间门；加入 `BUS_DROP` 防抖与 `DROP_RESET/DECAY` 雏形；源码与产物目录彻底分离。
- **`v1.9.0–v1.15.x`**：移除三点折线与 `TEMP_PRESET`/`UFCS_CAP_100W`，转向闭环温控与 `CAP_MAX` 统一封顶；清理前端残留。
- **`v1.5.0–v1.6.3`**：引入 `cvchg.ko` 的 `vote` 与 `puc_strategy_get_data` 双 kprobe 及 `puc2_strategy_register` 跨版本锚点自定位；引入 `RAMP_COARSE_MA` 起始粗调爬升；移除无效的 APDO 自适应学习。
