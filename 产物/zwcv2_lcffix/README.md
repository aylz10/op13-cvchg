# 恒压充电模块（KSU/Magisk 模块）v1.4.2-timer（实验分支）

> 一加13 PJZ110 / ColorOS 16 / 内核 6.6.118 / KernelSU
> 用户态 votable 控制器，不刷分区、不改 dtbo、不执行目标进程代码。

## v1.4.2-timer 审计加固与精简优化

- **修复 `derate_ceiling` 在 `cap_current=0`（PPS 5V 接管）下返回 `0mA` 的缺陷**：PPS 满充退回 5V 时 `adapter_power` 常归零，现回退 `CAP_MAX` 作为插值上限，确保常温下 `PPS_5V` 维持 3000mA、高温下平滑降额至 910mA；
- **修复 `PPS_5V` 分支 `CHG_DISABLE` 锁死与满充终止**：电压回落 `< SETPOINT` 时自动清零 `CHG_DISABLE`，并接入 `TERMINATE` 满充释放判定；
- **消除 `TERMINATE` 内层循环穿透漏洞**：移除多余内层 `while true`，统一由外层循环 `done_full=1` 分支等待拔线；
- **补齐 `mmi_charging_enable=1`（权限 `0644`）全链路恢复**：`service.sh:clear_forces`、`zwcv2.sh` 启动/退出、`post-fs-data.sh`、`uninstall.sh` 均恢复 `mmi_charging_enable=1` 并保持 `0644` 权限，防止控制器被单独 `SIGKILL` 时停充残留；
- **修复 UFCS/PPS 在 `CV_ONLY` 下的 300mA 维护地板与整数截断死区**：与 SVOOC 对齐，并在 `FAILSAFE` 中仅单向压低电流；
- **精简与零 fork 优化**：合并重复 `ENGAGE`/`RE-ENGAGE` 代码块、移除旧版残留死变量，PID 运算改用 POSIX 原生 `$(( ... ))` 整数算术（每拍减少 4 次子进程 fork），升级模块时自动保留已有 `zwcv1.conf`，`charger_wait` 在 `-ENOBUFS` 时复核 `online`。

## v1.4.1-timer 实验：timer-only pseudo

- 分支 exp/timer-reset-pseudo，不合并 main；
- timer reset 是唯一 pseudo 机制；旧 ladder/pseudo_plug/MAX_RESET 已移除；
- 每 180s、SOC<80、仅 UFCS/SVOOC，mmi 0→2s→1；
- 不拆 UFCS/PPS/VOOC，不改 target，不做 status 伪装；
- 最多 TIMER_RESET_MAX=8 次；写后读回；watchdog 恢复 mmi=1；
- 已真机验证 9→29 平均功率 54.53W，优于/不输 main 的 55.28W（main 多花 18s）。

## v1.3.11 调整：FAILSAFE 锁存恢复阈值

- FAILSAFE 锁存后，CHG_DISABLE 会让 vbat 从 4.52V 快速回落到 4.3–4.4V；
- 原恢复条件 vbat<WARN_ZONE=4500 会立即触发，锁存无法保持；
- v1.3.11 改用 FAILSAFE_RECOVER_MV=4200，只有深度回落到 4200 以下或拔线才恢复；
- 锁存期间跳过 BUS_DROP/5V 回落，CHG_DISABLE 保持。

## v1.3.8 调整：runtime watchdog

- service 启动 `bin/watchdog.sh`，监控 service PID；service 被 SIGKILL 后 2–5s 内杀掉残留控制器并清 12 个 force 节点；
- 开机早期仍由 `post-fs-data.sh` 清一次，二者互补；
- 控制器逻辑不变（v1.3.7）。

## v1.3.7 调整：安全与 fail-closed

- **FAILSAFE 不再 release/exit**：连续 3 拍 vbat>=4575 后置 `CHG_DISABLE=1` 锁存，保持 910mA 地板；vbat<4500 或拔线才恢复/释放；
- **CV_ONLY 0mA**：cv=1 且 vbat<4560 时给 300mA 维护地板，避免 target 跟到 0 停摆；SVOOC CV 只降不升；
- **写后读回 + 缺节点 fail-closed**：12 节点启动检查；`force_val/force_active` 写后读回；写失败 `WRITE_FAIL -> release/exit`；
- **lcffix 未 armed**：服务/脚本强制 `UFCS_ENABLE=1` 并告警，不再无 LCF 跑 UFCS=0；
- **协议切换清旧 CURR**：last_chgtype 变化时清旧协议节点；
- **VOTABLE_DIV**：先 cap 后 div；
- **post-fs-data.sh**：开机早期清 12 节点，覆盖 service 被 SIGKILL 的残留。

## v1.3.6 调整：高温 PPS 满充门限

- DTBO warm 档 `pps_full_warm_vbat=4130mV`；53C 时 PPS 可能在 4.13V 就退出，而不是 4.50V；
- 入口阈值：`temp>=44C` 用 4100mV，常温仍 4460mV；
- 53C、vbat 4.13V 的模拟：ENGAGE target=910，PPS_5V_TAKEOVER target=910，写 WIRED_FCC/ICL=910。

## v1.3.5 调整：5V 接管沿用 UFCS 温控曲线

- 5V 接管不再 45C 硬停充；改用与 UFCS 相同的 `derate_ceiling`；
- 53C 时 5V 目标 = min(3000, 910) = **910mA**，仍保持接管；
- 只在 vbat>=4560mV 时 `CHG_DISABLE=1`；
- 45C/48C/50C/52C 分别约 4877/3177/2043/910mA（与 UFCS balanced 曲线一致）。

## v1.3.4 调整：5V 接管默认 3000mA

- 实测 500mA 目标净充 0、1000mA 净充 0.46A、2000mA 净充 1.0A、3000mA 净充 1.47A；
- 1000mA 会把 80→100% 拖慢约 2–3 倍，默认改为 **3000mA**；
- temp>=43.0C 自动降到 2000mA，temp>=45.0C 仍 CHG_DISABLE。

## v1.3.3 新增：PPS 5V 接管

- PPS 在 vbat≈4.50V 触发 DTBO 满充退出、适配器回落 5V 时，不再 `RELEASE_ALL`；
- 进入 5V 接管：清 PPS_CURR，写 `WIRED_FCC/WIRED_ICL = PPS_5V_MA`（默认 1000mA）；
- vbat>=4560mV 或 temp>=45.0C 时置 `CHG_DISABLE=1`；拔线/重新协商 9V 时清理并退出；
- 仅 `active_proto=8` 生效，UFCS/SVOOC 路径不变；
- 可配置：`PPS_FULL_VBAT`（默认 4460）、`PPS_5V_MA`（默认 1000，范围 300–3000）。

## v1.3.2 修复

- PPS 的 vbus 跟随 2×vbat：低 SOC 只有 7–8V，不再用固定 8V 门限；
- 高压判据按协议：PPS 5.5V，UFCS/SVOOC 8V；
- 伪插拔恢复只看 `status=Charging`，不再要求回 9V；
- PPS 不做 180s 时间驱动 reset，避免 8.xV 下周期性掉流；
- 伪插拔后恢复 `saved_target`，不再砸回 1200mA；
- BUS_DROP：PPS 用 <5.5V，UFCS/SVOOC 用 <6V + saw_high_v；
- 启动日志改到 `load_conf` 之后，`cv_soc/ufcs` 不再显示默认值。

## v1.3.1 修复

- v1.3 的 UFCS_ENABLE=0 是 zwcv2 启动后才置 UFCS_DISABLE；但 service 是在插电后才启动 zwcv2，此时充电器已经握手 UFCS，再置 disable 只会掉到 5V，不会重新选 SVOOC/PPS。
- v1.3.1 让 service 在 **charger_wait 之前（未插电）** 读取 zwcv1.conf 并预置 UFCS_DISABLE；插上时充电器直接看到 UFCS 禁用，才会选 SVOOC/PPS。
- 实测：v1.3 的第一次 SVOOC 重插失败（停在 UFCS 15/5V）；v1.3.1 修复后重测。

## v1.3 做了什么

- 多协议：UFCS（charge_type=15）、PPS（8）、SVOOC（14）三条控制路径；
- 动态 cap：按 adapter_power / cpa_power 的较小值查表，未知或 0 时 fail-closed，不接管；
- UFCS_ENABLE 开关：1=UFCS 优先；0=UFCS_DISABLE=1，PPS/SVOOC 由充电器自己选；
- 主动 CV_ONLY：SOC>=85% 或 vbat>=4560mV 时接管但只降不升，首拍不抬 1200mA 地板；
- FAILSAFE：vbat>=4575mV 时先压 910mA 地板，连续 3 拍不回落才释放退出；
- 12 节点清理：3 个 CURR + 2 个 SVOOC 附加 + 4 个 DISABLE + COOL_DOWN/FV_MAX/GAUGE_UPDATE；
- 电压统一官方：SETPOINT 4560 / FV_MAX 4500 / VOLT_MAX 4565 / HARD_RED 4570 / FAILSAFE 4575，不再按协议降 4490/4500；
- 配置不再 eval：白名单 + 数字/范围校验；注入串会被忽略并记 CONF_IGNORE。

## KSU WebUI（MIUIX 风格）

- 入口：`webroot/index.html` + `webroot/style.css` + `webroot/app.js` + `bin/webui.sh`；
- **总览**：实时 2S 包功率、SOC 环、vbat/ibat/温度/VBUS/动态 cap/目标电流/Timer Reset 计数、4 档温控预设切换与 SVG 曲线预览、`UFCS_ENABLE` 与 `TIMER_RESET_ENABLE` 开关、重启服务/停用并释放 12 节点/恢复默认配置；
- **调参**：`custom` 温控曲线、`CAP_MAX`/`CV_ONLY`、PPS 5V 接管、Timer Reset 参数、以及需二次确认解锁的高压保护阈值；
- **诊断**：守护 PID 与 `lcffix` 统计（`seen/forced/nmissed`）及 `lcf_enable`/`lcf_debug` 开关、12 个 votable + `mmi` 实时监视、CSV 趋势图预览/导出到 `/sdcard/Download/zwcv2/`、日志过滤/导出。

## 安装

1. KSU/Magisk 刷入 zwcv2_lcffix-v1.3.zip；
2. 重启；
3. 看日志 /data/adb/modules/zwcv2_lcffix/logs/zwcv2_lcffix.log。

## 配置：模块目录/zwcv1.conf

service.sh 会把它作为 CONF 传给 zwcv2.sh。修改后重启服务或等下一轮 load_conf；UFCS_ENABLE 切换必须物理拔插一次。

| 键 | 默认 | 作用 |
|---|---|---|
| UFCS_ENABLE | 1 | 1=UFCS 优先；0=禁 UFCS，PPS/SVOOC 由充电器选 |
| TEMP_PRESET | balanced | comfort / balanced / aggressive / custom |
| SOC_CV_ONLY | 85 | 达到该 SOC 后只降不升 |
| VBAT_CV_ONLY | 4560 | 达到该 vbat 后只降不升 |
| FAILSAFE_HOLD_TICKS | 3 | FAILSAFE 压 910mA 后连续多少拍才释放 |
| TIMER_RESET_ENABLE | 1 | timer reset 开关 |
| TIMER_RESET_INTERVAL | 180 | timer reset 间隔秒数（30–3600） |
| TIMER_RESET_SOC | 80 | SOC 上限；>=80% 不再 timer reset |
| TIMER_RESET_MAX | 8 | 单会话最多 timer reset 次数 |
| TIMER_RESET_PULSE_MS | 2000 | mmi 断充脉冲（1000–5000ms） |
| TIMER_RESET_VBAT_MARGIN | 50 | vbat < SETPOINT-该值 才允许 timer reset |
| CAP_MAX | 9100 | 动态 cap 上限 |
| SETPOINT / FV_TARGET / HARD_RED / FAILSAFE | 4560 / 4500 / 4570 / 4575 | 官方电压；取消注释可覆盖 |

显式写 TEMP_DERATE_TLO/TMID/THI/DERATE_I_STAR/DERATE_FLOOR_MA 会关闭预设覆盖；TEMP_PRESET=custom 使用显式值。

## 协议与 cap

| 协议 | charge_type | 控制节点 | 典型 cap |
|---|---:|---|---:|
| UFCS | 15 | UFCS_CURR | 100W→9100；vivo 33W→3000 |
| PPS | 8 | PPS_CURR | 55W→5000 |
| SVOOC | 14 | VOOC_CURR + WIRED_FCC + WIRED_ICL | 100W→9100 |

- 动态 cap 用 min(adapter_power, cpa_power)；已知功率查表，未知功率用 mW/11，上限 9100；
- adapter_power 或 cpa_power 为 0/读不到：不接管；
- SVOOC 直接写目标，不走 PID ramp；PPS/UFCS 走 PID；
- Xiaomi 67W 是 PD（charge_type=6），不在本模块范围，直接拒绝。

## UFCS_ENABLE 的实际效果

| 适配器 | UFCS_ENABLE=1 | UFCS_ENABLE=0 |
|---|---|---|
| 原厂 100W | UFCS 100W，cap 9100 | SVOOC 100W，cap 9100 |
| vivo 120W | UFCS 33W，cap 3000 | PPS 55W，cap 5000 |
| Xiaomi 67W | PD 6，拒绝 | PD 6，拒绝 |

关闭 UFCS 后，模块只置 UFCS_DISABLE=1，PPS_DISABLE/VOOC_DISABLE 保持 0；充电器自己选 PPS 还是 SVOOC。模块不能替用户拔线；切换后必须物理拔插，日志会写 replug required。

## 安全与清理

- CV_ONLY：85% / 4560mV 起只降不升；高 SOC 新插枪不会先抬 1200mA；
- FAILSAFE：4575mV 先压 910mA，3 拍不回落才释放退出；
- HARD_RED：4570mV 降 8% 并冻结升流，回落到 WARN_ZONE 以下解冻；
- 温度降速带：单调下降 + 910mA 绝对地板；56℃ 以上仍接管，不交还原厂；
- 清理：release_all 清 12 个节点；启动、service 启动前、子进程退出后都清；SIGTERM 由 trap 清；SIGKILL 由下一次启动清；
- 伪插拔窗口内被杀不会留下 DISABLE=1。

## 日志

- /data/adb/modules/zwcv2_lcffix/logs/zwcv2_lcffix.log：服务事件 + 控制器 stdout；
- zwcv2-run-<epoch>.csv：逐拍采样，保留最近 10 份；
- 关键行：CAP、ENGAGE、CV_ONLY、SVOOC_DIRECT、FAILSAFE、HARD_RED、PSEUDO_PLUG、CLEANUP。

## 已验证 / 未验证

- 协议节点与真机握手已实测：原厂 100W UFCS 100W、SVOOC 100W；vivo 120W UFCS 33W、PPS 55W；Xiaomi 67W PD 被拒绝；
- v1.3 控制逻辑已用宿主假 sysfs 覆盖：UFCS/PPS/SVOOC、动态 cap、CV_ONLY、FAILSAFE、12 节点清理、配置注入、UFCS_ENABLE；
- v1.3 尚未做完整 0→100 真机满充验收；首次刷入建议先看日志和温度，保留 v1.2.1 ZIP 回滚。

## 回滚

- 卸载 v1.3，重刷 zwcv2_lcffix-v1.2.1.zip（v1.2 + 8-force 清理热修）；
- 或 git checkout v1.2.1 -- 脚本/zwcv2.sh 产物/zwcv2_lcffix/。
