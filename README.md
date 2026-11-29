# 一加 13（PJZ110）多协议恒压充电控制模块 `cvchg`

适用设备：一加 13（`PJZ110` / ColorOS C15–C17 / KernelSU & Magisk），当前版本 `v1.24.4`（`versionCode=89`）。

不刷分区、不改 `dtbo`、不修改原厂 `oplus_chg_v2.ko` 镜像文件：通过 **用户态 `/proc/oplus-votable` 恒压与闭环温控控制器 + 运行期可逆内核辅助模块 `cvchg.ko`**，在运行期接管 **UFCS（`15`）与 PPS（`8`）**；**SVOOC（`14`）与 PD（`6`）旁路交还原厂**。停用、卸载、开启系统旁路充电（PLC）或触发 `>= 50.0°C` 高温退回时无残留交还原厂（电芯过压红线 `FAILSAFE=4575 mV` 锁存除外）。

> 模块使用、完整 44 项配置说明与操作指南见：[产物/cvchg/README.md](产物/cvchg/README.md)

---

## 目录结构

```text
.
├── src/                        源码（构建唯一输入）
│   ├── cvchg.c                 内核辅助模块源码（full_hook + ladder_hook + warm_hook + pdo_hook）
│   ├── charger_wait.c          静态无 libc 的 netlink uevent 零轮询插电监听源码
│   ├── cvchg.sh                用户态主控脚本（打包门禁强制与产物副本字节一致）
│   ├── cvchg.symvers           内核导出符号 CRC 表（modpost 强校验）
│   └── build.sh                唯一编译与打包入口
├── 产物/
│   ├── cvchg/                  KernelSU / Magisk 模块根目录
│   │   ├── module.prop         模块元信息（v1.24.4 / versionCode=89）
│   │   ├── customize.sh        安装权限设置；覆盖升级保留 cvchg.conf 与 logs/
│   │   ├── service.sh          开机自启守护（进程表+锁双防双开、日志轮转、charger_wait -> cvchg.sh）
│   │   ├── post-fs-data.sh     启动早期清理残留实例、强控节点、锁与瞬态状态文件
│   │   ├── uninstall.sh        停服、清钩子、还原壳温、rmmod cvchg、释放全部节点
│   │   ├── cvchg.conf          默认配置文件（44 项）
│   │   ├── README.md           模块侧配置与使用文档
│   │   ├── lib/common.sh       公共库（9+3 votable、.conf.lock、壳温注入、功率封顶、44 项校验/原子写）
│   │   ├── bin/
│   │   │   ├── charger_wait    预编译插电监听二进制（0755）
│   │   │   ├── cvchg.ko        预编译内核辅助模块（0644）
│   │   │   ├── cvchg.sh        主控脚本副本（与 src/cvchg.sh 字节一致）
│   │   │   └── webui.sh        WebUI 后端 CLI
│   │   └── webroot/            MIUIX 风格三页 WebUI（index.html / style.css / app.js）
│   ├── cvchg.ko                顶层编译产物副本
│   └── charger_wait            顶层编译产物副本
├── 归档/
│   └── lcffix-legacy/lcffix.c  早期 LCF 修复内核模块历史源码归档（不参与当前构建）
└── .gitignore                  忽略编译目录 build/、打包产物 产物/*.zip 等
```

---

## 构建与打包

唯一构建与打包入口为 [src/build.sh](src/build.sh)：

```bash
./src/build.sh                   # 仅编译 cvchg.c -> 产物/cvchg.ko & 产物/cvchg/bin/cvchg.ko (0644)
./src/build.sh --charger-wait    # 仅编译 charger_wait.c -> 产物/charger_wait & 产物/cvchg/bin/charger_wait
./src/build.sh --all --pack      # 编译 cvchg.ko + charger_wait，并打包 产物/cvchg-<version>.zip
./src/build.sh --pack-only       # 跳过编译，执行全套门禁后直接打包 产物/cvchg-<version>.zip
```

常用环境变量（按本机环境配置）：

- `KT` / `KB`：编译 `cvchg.ko` 时必填；通过 `KT` 直接指定内核源码/构建树目录（须包含 `Module.symvers`），或通过 `KB` 指定上级目录。
- `LLVM_BIN`：LLVM 工具链目录（默认优先使用 `/usr/lib/llvm-18/bin`，`charger_wait` 需要 `clang` 与 `ld.lld`）。
- `PYTHON_ELF`：安装有 `pyelftools` 的 `python3` 路径（默认 `python3`），用于校验 `.ko` ELF 结构。
- `EXTRA_SYMVERS`：额外符号 CRC 表路径（默认自动匹配 `src/cvchg.symvers`）。
- `ZIP_NAME`：自定义导出 zip 文件名（默认从 `module.prop` 读取 `version`，生成 `产物/cvchg-<version>.zip`）。

打包门禁强制检查：

1. `src/cvchg.sh` 与 `产物/cvchg/bin/cvchg.sh` 必须存在且 `cmp -s` 字节一致；
2. `pyelftools` 校验 `cvchg.ko` 的 `__versions` 节完整（非空、64 字节对齐、全部 CRC 非零）且 `.gnu.linkonce.this_module` 大小为 `0x600`；
3. 若存在顶层 `产物/cvchg.ko` / `产物/charger_wait`，校验其与 `产物/cvchg/bin/` 下对应副本字节一致；
4. 对模块内全部 7 个 `.sh` 脚本执行 `mksh -n`（宿主机无 `mksh` 时回退 `sh -n` 并警告）；若存在 `node`，同时执行 `node -c webroot/app.js`；
5. 打包时排除 `logs` / `logs/*` / `*.bak` / `*.swp`，生成的 `产物/*.zip` 已被 `.gitignore` 忽略。

---

## 核心架构

### 1. 内核辅助（[src/cvchg.c](src/cvchg.c) → `bin/cvchg.ko`）

提供 4 套运行期可逆内核钩子（默认加载时全关，仅由用户态按生命周期同步开关）：

- **`vote` kprobe（`full_hook`）**：
  - 通过 `kaddr_valid()` 与逐字节短路 `kname_eq()` 严格过滤 `votable->name`，**只放行 `PPS_DISABLE` / `PPS_NOT_ALLOW` / `UFCS_DISABLE` / `UFCS_NOT_ALLOW`**，绝不触碰 `CHG_DISABLE`、`VOOC_DISABLE` 等节点。
  - 命中 `CHG_FULL_VOTER` 置 `en(x2) = 0`，命中 `CHG_FULL_COOL_VOTER` 或 `CHG_FULL_WARM_VOTER` 置 `en(x2) = 0` 且 `val(x3) = 0`；保留同 votable 内其余温度/超时安全票，且刻意不拦截 `SWITCH_TEMP_RANGE`。
- **`puc_strategy_get_data` kprobe（`ladder_hook`）**：
  - 初始化时以全局符号 `puc2_strategy_register` 为锚点自动解码并定位实际调用的 `puc_strategy_get_data` 实现与结构偏移（不硬编码小版本偏移，亦支持 `ladder_dup_delta` 手工兜底）。
  - 运行期先校验整张阶梯表的值域与单调性，再在锁内保存原值并将末档 `target_vbat` 抬高到 `ladder_vbat`（默认 `4570 mV`）；关闭钩子或 `rmmod` 时按原值写回。原值表满（256 项）或校验异常时 fail-closed 拒写（状态见 `puc_stat`，可用 `ladder_reset=1` 复位）。
- **WARM 温区运行期改写（`warm_hook`，固定 `44.0 → 50.0°C`）**：
  - 跨 C15–C17 自动扫描 `oplus_{ufcs,pps}_monitor_work`（辅以 `oplus_ufcs_gauge_update_work` / `oplus_pps_charge_allow_check`）指纹，经四重连续字段值域校验（强校验保留 `51.0°C+` 原厂过温保护）后，将 UFCS/PPS WARM 门槛抬至 `50.0°C`，消除 `44.5°C` `SWITCH_TEMP_RANGE` 退出与 `43.0°C` `BATT_TEMP_VOTER` 锁 5V。
  - 关闭钩子、高温退回、切 SVOOC、拔线或卸载模块时原子写回原值 `440`（状态见 `warm_stat`）。
- **UFCS PDO 就绪位超时自愈（`pdo_hook`）**：
  - 加载期跨 C15–C17 零硬编码扫描 `oplus_chg_adsp_ufcs_pdo_set`，定位 `ufcs_power_ready` 与超时返回点 `mov w0, #-1`（`0x12800000`）；仅在 UFCS 接管期启用，拦截因 ADSP 回包竞态导致 `ufcs_power_ready` 永久清 0 的死锁并复位就绪位，配合用户态 UFCS 50 mA 量化去重根治温控微步刷写引发的 `ibat` 冻结撞高压掉 5V（状态见 `pdo_stat`）。
- **并发与符号最小化**：使用内联 `local_irq_save` + `atomic_cmpxchg_acquire` / `atomic_set_release` 自旋锁，日志输出全部移出关中断临界区；调试探针 `ufcs_probe` 默认由 `#ifdef CVCHG_ENABLE_UFCS_PROBE` 编译期剔除。

### 2. 用户态主控（[src/cvchg.sh](src/cvchg.sh) → `bin/cvchg.sh`）

主控按协议接管 `UFCS(15)` 与 `PPS(8)`，`SVOOC(14)`、`PD(6)` 或无效功率旁路交还原厂：

- **功率自适应封顶**：结合 `min(adapter_power, cpa_power)`、11V 单调查表与 `ADAPTER_IMAX_VOTER`，受 `CAP_MAX`（默认 `13700 mA`）与 `PPS_CAP_MAX`（默认 `5000 mA`）约束；UFCS 按充电器实际协商功率自适应，最高可达 `13636 mA`。
- **临界阻尼速度型 PI 温控（外环）**：以 30s 滑动窗计算温升速率，采用匹配 $I^2 R$ 的电流缩放速度型 PI 律、非对称稳态死区（`[target-0.4°C, target+0.1°C]` 锁流）、极缓升流（`<= 22 mA/s`）与 Anti-Windup；温度达到 `ENGAGE_MAX_TEMP`（默认 `500` = `50.0°C`）时清空全部活动与交接节点、关闭内核钩子并写入 `logs/.ht_hold` 完整交还原厂，回落至 `<= 48.0°C` 恢复。
- **恒压、红线锁存与异常恢复**：低端压段在电量计新鲜采样门控下按 `RAMP_COARSE_MA` 粗调爬升；针对三方 PPS 内核 `±40 mV` 步进与 `±200 mA` 死区启用跟流包络上限、停升区快冲预刹车、死区防互锁与 5s 慢刷自动重触发/保守钳流（PPS 默认 `PPS_SETPOINT=4550 mV`、`LADDER_MV_MARGIN=15 mV`，阶梯末档上限 `FAILSAFE-5` 即 PPS `4565 mV` / UFCS `4570 mV`）；达到 `SOC_CV_ONLY`（`85%`）或 `VBAT_CV_ONLY` 切入只降不升的 `CV_ONLY`；`FAILSAFE`（`4575 mV`）首拍即快速降流（PPS 逐级降 `600 mA` 满足内核 `now_curr==target_curr` 门控并解锁 `-100 mV` 快降，UFCS 直降 `DERATE_FLOOR_MA`），跨有效新采样累计 3 拍（极端过压 `>= min(FAILSAFE+25, 4610) mV` 零延迟瞬锁）锁存 `CHG_DISABLE=1`（锁存期遇瞬时 `PROTO_LOST` 亦保持锁存，优先级高于高温退出），回落 `< 4200 mV` 解锁后完整释放待高压重协商再重新接管；`BUS_DROP` 熔断后支持降温 `>= 3.0°C`、SOC `+10` 或 5 分钟自动衰减恢复；满充终止后电量跌至 `< TERM_SOC - 5` 自动复充。
- **按需 `TIMER_RESET`（仅 UFCS）**：仅在非 CV、`< 48.0°C`、30s 内未温控降流、电流与上限余量充足且连续 3 拍检测到适配器真实降档时才执行伪插拔复位（另保留 180 分钟兜底），触发前临时屏蔽 `VOOC_DISABLE=1` 防止双协议头切至 SVOOC。
- **内核钩子与壳温注入统一收口**：`full_hook`/`ladder_hook` 仅在 `ENGAGE` 接管期开启，`pdo_hook` 仅在 UFCS 接管期开启；`warm_hook` 与可选 `shell_back` 壳温注入（默认关闭，仅写 `shell_back/emul_temp` `35.0–45.0°C`，每拍回读自愈，不触碰 `horae` 与电池/CPU 热区）在插电在线、`< 50.0°C`、非 `FAILSAFE`、非满充且非 SVOOC 时生效；待机、高温、切 SVOOC、释放、停服或卸载一律清 `0` 还原。

### 3. 零轮询监听、守护与 WebUI

- **零轮询插电等待（[src/charger_wait.c](src/charger_wait.c)）**：裸 `svc #0` 系统调用的静态 aarch64 二进制，绑定 `NETLINK_KOBJECT_UEVENT` 并复核 `/sys/class/power_supply/usb/online`；未插电时阻塞在 `recvfrom()` 上几乎零 CPU 占用（已移除轮询型 `watchdog.sh`）。
- **守护与生命周期（`service.sh` / `post-fs-data.sh` / `uninstall.sh` / `customize.sh`）**：进程表互斥 + 原子 `.service.lock` 双防双实例（绝不清活跃实例节点）；`cvchg.log` 按 512KB 轮转并保留 3 份；`.csv`/`.csv.gz` 会话曲线永久保留；覆盖升级自动保留 `cvchg.conf` 与 `logs/`；卸载时自动停服、清钩子、还原壳温、`rmmod cvchg` 并释放全部节点。
- **公共库与 WebUI（`lib/common.sh` / `bin/webui.sh` / `webroot/`）**：收敛 9 个活动 votable + 3 个交接防御节点、`.conf.lock` 互斥锁、`shell_back` 壳温注入与 44 项配置校验；MIUIX 三页 WebUI（总览、调参、诊断）支持增量保存、壳温注入开关与自定义温限卡片、钩子实时状态徽标、充电曲线降采样可视化与会话记录管理。

---

## 快速安装

1. 直接使用仓库内已打包或通过 `./src/build.sh --all --pack`（或 `--pack-only`）生成的 `产物/cvchg-<version>.zip`。
2. 在 KernelSU / Magisk 管理器中刷入 zip 并重启设备；覆盖升级会自动保留既有 `cvchg.conf` 与 `logs/`。
3. 在模块 WebUI 中调整参数并查看实时状态与历史曲线；详细配置表见 [产物/cvchg/README.md](产物/cvchg/README.md)。

---

## 开发与维护备忘

1. **`/proc/oplus-votable/*` 是投票上限，不是电流驱动**：写入 `force_val` 只是限制天花板，实际电流仍受原厂 CV、电池内阻与温控制约，不能把「目标电流 - 实测电流」直接当作控制误差。
2. **Android `/system/bin/sh` 为 `mksh`（32 位有符号整数）**：epoch 毫秒直接算术会溢出；时间差统一通过 `now_ms()` 读 `/proc/uptime` 换算开机毫秒，且一律使用差值比较（避免开机超 24.85 天回绕问题）。`is_num()` 已限制数字长度 `<= 9` 位。
3. **2S 串联电池口径**：配置中的所有电压阈值均为**单芯 mV**（如 `4560 mV`），整包功率按 `2 × vbat × ibat` 计算。
4. **内核 `bool` 参数回读为 `Y`/`N`**：`/sys/module/cvchg/parameters/full_hook` 等节点写入接受 `0`/`1`，但读回为 `Y`/`N`，状态比对前须归一化。
5. **Android Toybox `ps -o args` 会剥离无参二进制路径**：检测 `charger_wait` 等进程须优先使用 `ps -A -o pid,cmdline` 并兼容短名匹配。
6. **双副本同步约束**：修改 [src/cvchg.sh](src/cvchg.sh) 后须同步到 [产物/cvchg/bin/cvchg.sh](产物/cvchg/bin/cvchg.sh)，否则打包门禁会拒绝通过。

---

## 许可证

本项目以 **GNU General Public License v2.0（GPL-2.0-only）** 发布，许可证全文见 [LICENSE](LICENSE)。

Copyright (C) 2025 aapplle

- **你可以**：自由运行、研究、修改与再分发本模块，包括商业用途。
- **你必须**：分发本模块或其衍生作品时，继续以 GPL-2.0 授权，附带完整对应源码与许可证全文，并保留版权声明；不得附加比 GPL-2.0 更严格的额外限制。
- **不提供担保**：依据 GPL-2.0 第 15、16 条，本模块按「原样」提供，不附带任何明示或默示担保。本模块会加载内核辅助模块 `cvchg.ko`、写入 `/proc/oplus-votable` 并接管充电控制，存在损坏电池、充电 IC 或导致设备变砖的风险，由此产生的后果由使用者自行承担。

内核辅助模块 `src/cvchg.c` 声明 `MODULE_LICENSE("GPL")`，与 GPL-2.0 一致；源码文件均以 `SPDX-License-Identifier: GPL-2.0` 标注。
