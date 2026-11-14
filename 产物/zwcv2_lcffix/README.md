# 恒压充电模块（KernelSU / Magisk）v1.4.2-timer

> 适用设备：一加 13（PJZ110 / ColorOS 16–17 / 内核 6.6.118 / KernelSU）
> 用户态 votable 控制器 + `lcffix.ko` 内核辅助，不刷分区、不改 dtbo、不注入目标进程代码。

---

## 核心特性

1. **三协议统一恒压控制与协议上限**
   - **UFCS (`charge_type=15`)**：主目标 `SETPOINT=4560 mV`，动态 cap 查表上限 `min(CAP_MAX, 9100 mA)`，`FV_TARGET=4500 mV`（默认）。
   - **PPS (`charge_type=8`)**：专用目标 `PPS_SETPOINT=4480 mV`（低于原厂约 4500 mV 设备树退出/回落点，避免尾段跳回 5V），电流上限 `min(CAP_MAX, PPS_CAP_MAX=5000 mA)`；**已移除 PPS 5V 尾段接管路径**。
   - **SVOOC (`charge_type=14`)**：支持基于 `lcffix.ko` 的 `cool_down` 直控 + 6s 步进恒压 PID + 曲线区段解锁（`SVOOC_CURVE_UNLOCK=1`）、软启动（按当前 `ibat` 起步而非直接跳满上限）及 `SVOOC_MAX_MA=9500 mA`（可调至 `12500 mA`）协议上限；全局 `CAP_MAX=12500 mA`（可调 `500..13700`，覆盖 120W/150W 档位）；`SVOOC_CV_ENABLE=0` 时可回退 `SVOOC_DIRECT` 直写。
   - **PD (`charge_type=6`) / 未知功率**：直接旁路交还原厂（fail-closed）。

2. **50°C 温控曲线与完整高温退回原厂**
   - `<= 50.0°C` 运行可定制三点折线限流（三档预设均满足 `TLO < TMID < THI <= 500`）：
     - `comfort`（舒适）：`38.0 / 40.0 / 48.0 °C`，`I*=4109 mA`，地板 `910 mA`
     - `balanced`（均衡，默认）：`41.0 / 45.0 / 50.0 °C`，`I*=4877 mA`，地板 `910 mA`
     - `aggressive`（激进）：`42.0 / 46.0 / 50.0 °C`，`I*=5453 mA`，地板 `910 mA`
     - `custom`（自定义）：手动配置 `TEMP_DERATE_TLO / TMID / THI / DERATE_I_STAR / DERATE_FLOOR_MA`
   - `>= ENGAGE_MAX_TEMP`（默认 `500` = `50.0°C`）触发 **`HIGH_TEMP_RELEASE` / `HIGH_TEMP_HOLD`**：释放全部 12 个 votable 节点 + `mmi_charging_enable=1`，并置 `lcf_enable=0` 完整交还原厂策略；降至 `<= ENGAGE_RESUME_TEMP`（默认 `480` = `48.0°C`）后自动恢复 `lcf_enable=1` 并重新接管。

3. **电芯过压红线与状态安全**
   - `FAILSAFE=4575 mV` 对全协议保持一致（不会因 PPS 的 `4480 mV` 目标降低锁存门限）。连续 `FAILSAFE_HOLD_TICKS=3` 拍达标后置 `CHG_DISABLE=1` 锁存，直到单芯回落 `< FAILSAFE_RECOVER_MV`（默认 `4200 mV`）或物理拔线恢复；**锁存优先级高于高温退出**。
   - `CV_ONLY`：`SOC >= 85%` 或单芯 `>= 4560 mV`（PPS 按 `4480 mV`）起只降不升。
   - `TIMER_RESET`（仅 UFCS/SVOOC，不对 PPS 触发）：按 `TIMER_RESET_INTERVAL=180s` 触发 `mmi` 脉冲（默认 `2000ms`），复位后含 `renegotiate_until_ms` 宽限检测，避免重协商瞬间被误判为 `BUS_DROP`。
   - **Fail-Closed**：`lcffix.ko` 未加载或非高温退回场景下 `lcf_enable=0` 时，自动强制恢复 `UFCS_ENABLE=1`，防止无 LCF 屏蔽时关闭 UFCS 造成断充。

4. **公共库与 MIUIX WebUI（全部 43 项参数）**
   - `lib/common.sh` 统一封装 `VOT_NODES` 清理、sysfs 读值、协议功率查表 `cap_from_power`、折线限流 `derate_ceiling_calc`、`read_battery_log` 与 43 项配置解析。
   - WebUI 支持总览（实时功率/协议/温度/动态温限、4 档预设 + SVG 50°C 截断预览、`UFCS` / `SVOOC 步进` / `SVOOC 曲线解锁` / `Timer Reset` 开关）、调参（全 43 项持久化，原子 `awk` 就地更新 `zwcv1.conf`，不丢失注释、未知键与未修改项）及诊断（PID / `lcffix` & SVOOC 统计 / 12 节点实时状态 / CSV 预览卡片及 MIUIX 详细交互分析弹窗 / 日志过滤与导出）。

---

## 模块结构

```text
zwcv2_lcffix/
├── module.prop         # 模块元信息 (v1.4.2-timer, versionCode=19)
├── customize.sh        # 安装权限设置与已有 zwcv1.conf 保留
├── service.sh          # 开机延迟后预设 UFCS_DISABLE 并循环启动 charger_wait -> zwcv2.sh
├── post-fs-data.sh     # 启动早期清理残留强制节点与 mmi=1
├── uninstall.sh        # 卸载前按 PID 停服并释放全部强制节点
├── zwcv1.conf          # 主配置文件（43 项，默认保留可选覆盖注释）
├── lib/common.sh       # 公共函数库（votable / sysfs / 曲线 / 配置解析 / 安全释放）
├── bin/
│   ├── charger_wait    # Netlink uevent 零轮询阻塞等插电
│   ├── lcffix.ko       # 内核 kretprobe 模块（lcf / svooc_cool_down / svooc_curve）
│   ├── watchdog.sh     # 守护监控（service 异常退出时清场）
│   ├── webui.sh        # KSU WebUI 后端 CLI
│   └── zwcv2.sh        # 主充电控制器
└── webroot/            # MIUIX WebUI 前端 (index.html, style.css, app.js)
```

---

## 配置说明（`模块目录/zwcv1.conf`，共 43 项）

通过 WebUI 保存或在 `zwcv1.conf` 手动取消注释即可生效（除 `UFCS_ENABLE` 需物理重新拔插外，其余通常在 2~5s 内热重载生效）：

| 分组 | 键名 | 默认值 | 说明与校验范围 |
|---|---|---:|---|
| 基础预设 | `TEMP_PRESET` | `balanced` | `comfort` / `balanced` / `aggressive` / `custom` |
| 基础开关 | `UFCS_ENABLE` | `1` | `1`=优先 UFCS；`0`=禁 UFCS（需 `lcffix` 激活，切后拔插） |
| 曲线拐点 | `TEMP_DERATE_TLO` / `TMID` / `THI` | `410` / `450` / `500` | 单位 `0.1°C`；`200<=TLO<TMID<THI<=500`（`<=50°C`） |
| 曲线电流 | `DERATE_I_STAR` / `DERATE_FLOOR_MA` | `4877` / `910` | `FLOOR` `300..2000`，`I*` `FLOOR..13700` |
| 高温交还 | `ENGAGE_MAX_TEMP` / `ENGAGE_RESUME_TEMP` | `500` / `480` | 退回门限 `350..500`，恢复门限 `300..<MAX` |
| 电流上限 | `CAP_MAX` / `PPS_CAP_MAX` | `12500` / `5000` | `CAP_MAX` `500..13700`（叠加 `UFCS<=9100`/`PPS<=PPS_CAP_MAX`/`SVOOC<=SVOOC_MAX_MA`），`PPS_CAP_MAX` `500..5000` |
| CV_ONLY | `SOC_CV_ONLY` / `VBAT_CV_ONLY` | `85` / `4560` | `0..100` / `4000..4600 mV` |
| 恒压目标 | `SETPOINT` / `PPS_SETPOINT` / `FV_TARGET` | `4560` / `4480` / `4500` | `4300..4585` / `4200..4495` / `4000..4600` |
| 过压保护 | `WARN_ZONE` / `STOP_ZONE` / `VOLT_MAX` | `4500` / `4530` / `4565` | `4200<=WARN<STOP<SETPOINT<=VOLT_MAX<=4600` |
| 红线锁存 | `HARD_RED` / `FAILSAFE` / `HOLD_TICKS` / `RECOVER` | `4570` / `4575` / `3` / `4200` | `SETPOINT<HARD_RED<FAILSAFE<=4600`，`1..10`，`3800..<=WARN` |
| SVOOC | `SVOOC_CV_ENABLE` / `SVOOC_CURVE_UNLOCK` | `1` / `1` | 步进恒压开关 / 高 SOC 曲线解锁 |
| SVOOC 步进 | `SVOOC_PID_INTERVAL_MS` / `STEP_MA` / `MAX_MA` | `6000` / `100` / `9500` | `2000..15000` / `50..500` / `300..12500` |
| Timer Reset | `TIMER_RESET_ENABLE` / `INTERVAL` / `SOC` / `MAX` / `PULSE_MS` / `VBAT_MARGIN` | `1` / `180` / `80` / `8` / `2000` / `50` | 间隔 `30..3600`s，SOC `1..100`，次数 `0..20`，脉冲 `1000..5000`ms，余量 `0..200`mV |
| 重接管 | `MAX_REENGAGE` | `3` | 单会话掉 5V 后最大重接管次数（`0..10`） |
| 进阶 PID | `KP` / `KI` / `KD` | `2` / `1` / `6` | 各 `0..100` |
| 满充终止 | `TERM_CURR` / `TERM_SOC` / `TERM_COUNT` | `1100` / `100` / `3` | `100..3000` / `90..100` / `1..10` |
| 底层分频 | `GAUGE_RATE` / `VOTABLE_DIV` | `1000` / `1` | `100..1000` / `1..10` |

---

## 安装与日志

1. 在 KernelSU / Magisk 中刷入 `zwcv2_lcffix-v1.4.2-timer.zip` 并重启（升级刷入自动保留已有 `zwcv1.conf`）。
2. 主日志路径：`/data/adb/modules/zwcv2_lcffix/logs/zwcv2_lcffix.log`；每次会话采样保存于 `logs/zwcv2-run-<epoch>.csv`（保留最近 10 份）。
3. 关键日志事件：`CAP`、`ENGAGE`、`RE-ENGAGE`、`CV_ONLY`、`HARD_RED`、`EMERG`、`FAILSAFE`、`HIGH_TEMP_RELEASE`、`HIGH_TEMP_HOLD`、`HIGH_TEMP_RESUME`、`TIMER_RESET`、`BUS_DROP`、`TERMINATE`、`RELEASE_ALL`、`CLEANUP`。
4. 如需回滚或停用，可在 WebUI 点击「停用并释放节点」立即恢复原厂，或直接在 KSU 管理器禁用/卸载模块（卸载脚本会自动停止进程并清零强控节点）。
