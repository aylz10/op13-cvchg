# zwcv2 恒压 + LCF 屏蔽（KSU/Magisk 模块）v1.2.1

一加13 PJZ110 / ColorOS 17 / 内核 6.6.118 实测验证（2026-10-15 与 2026-10-16 两次全程 1%→100%）。

## 做了什么
1. **lcffix.ko**：kretprobe 挂 __lcf_strategy_get_data，return handler 把出参 *ret_val 写回 0
   ⇒ LCF（STRATEGY_LOW_CURR_FULL）永不投 CHG_FULL_VOTER ⇒ 快充不会因「低电流充满」提前退出。
2. **zwcv2.sh**：用户态 UFCS_CURR force 接管 + PID 恒压（setpoint 4560 mV），
   让 9 V 会话持续到 100%，后段走 9 V CV 而不是 5 V 涓流。

## v1.2.1 热修（2026-10-17）

- **问题**：`pseudo_plug()` 会置 `UFCS_DISABLE/VOOC_DISABLE/PPS_DISABLE/CHG_DISABLE` 四个 force；旧 `cleanup()` 只清 4 个控制节点。伪插拔窗口（3–6 s）内收到 SIGTERM/SIGINT，或进程被 SIGKILL，会残留 `disable=1`，充电可能被一直禁用；正常 service 停止/重启也不会清。
- **修复**：`release_all` 清全部 8 个 force；`cleanup` 加 EXIT trap（保留原退出码）；启动时先清一次；`service.sh` 启动前/子进程退出后再清一次。
- **不改充电控制行为**：v1.2 的配置、温控曲线、阈值、伪插拔时序完全不变。
- **回滚**：卸载 v1.2.1，重刷 `zwcv2_lcffix-v1.2.zip`。

## v1.2 变更（温控重做）

### 1. 三档热平衡温控（核心）

旧版降速带是「41→44.5 ℃ 线性压到 50%，之后**恒定 4550 mA**」——问题在于
**50% 地板在高温段变成「下限绑架」**：45 ℃ 到 70 ℃ 输出恒定 4550 mA，
等于把「高温失控」路径留着（安全天花板高达 42–51 ℃）。

新版改为**单调下降 + 绝对值地板**，并按热平衡理论标定三档：

    平衡温度是 T→限流→发热→T 反馈环的不动点。
    让曲线在 T_MID 处与「热中性线」相交，平衡温度即锁定在 T_MID：
      I_neutral(T) = 1000 * sqrt( (T - T_amb) / (R_th * 2 * R_eff) )
      T_amb=27.8C, R_th=9.00 K/W, R_eff≈40 mΩ

| 预设 | 折线（温度℃→电流mA） | 平衡温度 | 0→80% | 安全天花板 |
|---|---|---|---|---|
| comfort | (38,9100)→(40,4109)→(48,910) | **40.0 ℃** | 26.7 min | 28.4 ℃ |
| balanced（默认） | (41,9100)→(45,4877)→(52,910) | **45.0 ℃** | 21.3 min | 28.7 ℃ |
| aggressive | (42,9100)→(48,5453)→(55,910) | **48.0 ℃** | 19.0 min | 28.4 ℃ |

> 旧版地板 4550 mA 对应天花板 **42–51 ℃**；三档地板 910 mA 对应 **28.4–28.7 ℃**。
> **地板不改变平衡温度，只决定「温度失控时最多能烧到多少」** —— 这是三档最重要的安全改进。

### 2. 删除空操作温度墙（P2）

原 TEMP_STOP=450（45 ℃）分支的动作是「降到触发瞬间 target 的 50%」，
而 derate 在 44.5 ℃ 已压到地板 ⇒ 2026-10-16 实测温度最高 44.5 ℃、**该分支从未触发**。
现已删除，由降速带统一承担。

### 3. 高温释放 COOL_DOWN force

旧版在任何温度都写 COOL_DOWN/force_val=0 + force_active=1，把平台降速路径关掉。
新版**超过 COOL_DOWN_FORCE_TMAX（默认 45 ℃）就释放**，让平台降速作为后备；低温段仍屏蔽以保速度。

### 4. 接管闸门语义反转（关键安全修复）

旧版 ENGAGE_MAX_TEMP=445（44.5 ℃）的语义是「**超过则不接管**」——
一旦原厂温控被去温控类模块破坏，**高温时模块完全不接管 = 放任原厂 9100 mA**。
新版反转为「**高温仍然接管**，只是起始电流 = 该温度对应的降速带值」，
仅超过极端上界 ENGAGE_MAX_TEMP（默认 56 ℃）才拒绝。

### 5. 修复 conf 白名单（P1）

旧版 load_conf 白名单漏了温控参数 ⇒ 往 conf 写会被**静默忽略**。
现已补全，并新增 6 个 v1.2 参数。

## 实测成绩（原厂满充阈值一字未改）

| 指标 | 有风扇（2026-10-15） | 无散热（2026-10-16，环温 27.8 ℃，起点 34.6 ℃） |
|---|---|---|
| 0 → 80% | **14.20 min** | 22.10 min |
| 80 → 100% | 17.52 min | 14.89 min |
| 母线 >8 V | **100%**（5557/5557） | 98.6%（706/716，唯一缺口是伪插拔的 5 V 窗口） |
| LCF 断言 / 挡下 / 漏挡 | 109 / 109 / 0 | 111 / 111 / **0** |
| max 电池温度 | 42.4 ℃ | 44.5 ℃（全程零平台介入） |

## 安装
KernelSU / Magisk 管理器直接刷入本 ZIP，重启生效。

## 日志与回滚
- 日志：/data/adb/modules/zwcv2_lcffix/logs/
  - zwcv2_lcffix.log（服务事件 + zwcv2 stdout）
  - zwcv2-run-<epoch>.csv（逐拍控制采样，保留最近 10 份）
- 临时停用屏蔽：echo 0 > /sys/module/lcffix/parameters/lcf_enable
- 完全回滚：卸载模块（uninstall.sh 自动 rmmod + 清空所有 force）

## 可调参数

<模块目录>/zwcv1.conf 或 /data/local/tmp/zwcv1.conf（KEY=VAL，每循环热读）：

    # 温控档位（三选一）
    TEMP_PRESET=balanced      # comfort | balanced | aggressive | custom

    # 选 custom 时下面 5 个值生效（也可在预设基础上覆盖）
    TEMP_DERATE_TLO=410       # 起始温度(0.1C)
    TEMP_DERATE_TMID=450      # 目标平衡温度(0.1C)
    TEMP_DERATE_THI=520       # 到达地板温度(0.1C)
    DERATE_I_STAR=4877        # T_MID 处限流(mA)
    DERATE_FLOOR_MA=910       # 地板(mA)

    COOL_DOWN_FORCE_TMAX=450  # 超过此温度(0.1C)释放 COOL_DOWN force
    ENGAGE_MAX_TEMP=560       # 极端上界(0.1C)，超过则不接管

    # 恒压与安全红线（一般不动）
    SETPOINT=4560
    VOLT_MAX=4565
    HARD_RED=4570
    FAILSAFE=4575

> **温度口径提醒**：以上温度都是**电池表贴传感器**读数。电芯核心可能比表贴高 1–2 ℃，
> 因此 comfort 的「平衡 40 ℃」按核心温度算可能是 41–42 ℃。
