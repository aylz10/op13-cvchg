#!/system/bin/sh
# =============================================================================
# zwcv2.sh — 一加13 PJZ110 用户态恒压 + 伪插拔会话重置控制器 v2.0（自研）
# v1.2.1 热修（2026-10-17）：
#   pseudo_plug 会置 UFCS/VOOC/PPS/CHG_DISABLE 四个 force；原 cleanup 只清 4 个控制节点，
#   伪插拔窗口内被杀会残留 disable=1，导致充电被禁用。本版：
#   - release_all 清全部 8 个 force；
#   - cleanup 加 EXIT trap（保留原退出码），信号 trap 先 cleanup 再 exit 0；
#   - 启动时先清一次残留，service.sh 启动前/子进程退出后再清一次。
# v1.3（依据 2026-10-13 全程实测的 FAILSAFE 4576 事件）：
#   9) BUS_DROP 时立即 release_all（v1.x 的"冻结写"会把最后写值 9100 留在 votable 上，
#      重新 9V 协商时内核带着这个帽裸奔，实测冲到 4576 被 FAILSAFE 接住——教训），
#      重接管由 RE-ENGAGE 路径重新施加全部 force。
# v1.2 变更（依据 2026-10-13 全程实测的热拍击事件）：
#   6) 温度提前降速带：TEMP_DERATE=410 起线性缩 target 上限，450 全停、440 恢复
#      —— 实测平台在 batt_temp≈44.2C 会硬性断开 UFCS 会话（COOL_DOWN 绕不开 SMART_CHG 温控路径）
#   7) BUS_DROP 新增重接管路径：vin 复升 >8000 且在安全窗内 -> 重新 apply+PID（最多 3 次/会话）
#   8) 接管闸门收紧：temp >= 445 不新接管
# v1.1 变更（依据 AX 首测，数据见 报告/AX-zwcv1-首测报告.md）：
#   1) 接管爬升改启发式：target = ibat + (SETPOINT-vbat)*1000/R(SOC)，封顶 ibat+2000
#      —— 消除 v1 初始盲目爬升到 9100 导致的 4571mV 瞬态
#   2) 分区收紧：WARN 4500 / STOP 4530（原 4480/4540）；节奏 <4500:1s, 4500+:0.5s, 4530+:0.2s
#   3) HARD_RED 解冻门槛从 STOP_ZONE 改为 <4500
#   4) 掉档(BUS_DROP)后冻结对 UFCS_CURR 的写入（5V 路径不消费该投票），仅保留终止/安全监控
#   5) fetch 连续失败 3 次 -> 全量释放退出（防盲控）
#   用户决策：深尾段不挖（不做 UFCS_DISABLE 覆盖），97% 前后掉档后走原厂 5V 收尾
#
# 机制复刻自社区恒压模块 3.1.6.1（已完整逆向，见 报告/AR、AS、AO、AP、AQ），
# 按本机实测数据重新设计与标定：
#   - 纯 /proc/oplus-votable 用户态写入，不加载内核模块、不刷分区、不改 dtbo
#   - 被控量 = 电量计带载电芯电压 battery_log_content: vbat_mv
#   - 执行器 = UFCS_CURR/force_val + force_active=1（电池侧 mA）
#   - 旁路  = COOL_DOWN=0、FV_MAX=4500（用户选择 spec 值）、GAUGE_UPDATE=1000
#   - 明确不做：PLC_FORCE_BUCK（语义未明）、SOC>=90 门禁、伪插拔、fv 4515、52C 温度墙
#
# 安全层（自内向外）：
#   SETPOINT   4560   控制目标（带载 mV）
#   WARN_ZONE  4500   (SETPOINT-60) 升流步长减半
#   STOP_ZONE  4530   (SETPOINT-30) 停止升流
#   VOLT_MAX   4565   清积分 + 紧急降流循环
#   HARD_RED   4570   用户红线：立即 -8% 并冻结升流（直至回落到 STOP_ZONE 以下）
#   FAILSAFE   4575   失控线：全量释放所有 force 并退出
#   TEMP       470/455 电池温度墙（battery/temp 口径，比阶梯传感器低 3-7C）
#
# 终止：ui_soc>=100 且 ibat<=1100mA 连续 3 次 -> 全量释放（交还系统）
# 掉档：vbus<6V（如 LCF 仍触发）-> 记日志、保持现状转入观察（保守 v1）
#
# 时钟防御：所有 dt 用 date 实测墙钟，不用 sleep 标称值（AT/AV 记录过 hrtimer 异常）
#
# 用法：
#   DRY_RUN=1 sh zwcv1.sh        # 影子模式：只算只记，不写任何节点
#   sh zwcv1.sh                  # 实际控制
#   配置文件热更新： /data/local/tmp/zwcv1.conf  (KEY=VAL, 每循环重读)
# =============================================================================

# ---------- 默认配置（可被 zwcv1.conf 覆盖，每循环热读） ----------
SETPOINT=4560
VOLT_MAX=4565
WARN_ZONE=4500
STOP_ZONE=4530
HARD_RED=4570
FAILSAFE=4575
# ===== v1.2 温控：三档热平衡降速带 =====
# 原理（报告/BQ-三档热平衡标定.md）：
#   平衡温度是 T→限流→发热→T 反馈环的不动点。让曲线在 T_MID 处与"热中性线"相交，
#   平衡温度即锁定在 T_MID。热中性线 I_neutral(T) = 1000*sqrt((T-T_amb)/(R_th*2*R_eff))
#   T_amb=27.8C, R_th=9.00 K/W, R_eff≈40 mΩ（闭环时间加权，不要用 55）
#   地板 DERATE_FLOOR_MA 不改变平衡温度，只决定"安全天花板"
#     T_ceiling = T_amb + R_th*(I_floor/1000)^2*2R
TEMP_PRESET=balanced     # comfort | balanced | aggressive | custom
# 以下 5 个值在 TEMP_PRESET=custom 时生效；选预设时被自动覆盖（也可在 conf 里显式指定）
TEMP_DERATE_TLO=410      # 起始温度(0.1C)，此温度以下不降速
TEMP_DERATE_TMID=450     # 目标平衡温度(0.1C)，曲线在此穿过热中性线
TEMP_DERATE_THI=520      # 到达地板的温度(0.1C)
DERATE_I_STAR=4877       # T_MID 处限流(mA，绝对值)
DERATE_FLOOR_MA=910      # 地板(mA，绝对值)
# v1.2: ENGAGE_MAX_TEMP 语义反转 —— 不再是"超过则不接管"，而是接管闸门的安全上界。
#   高温时模块**仍然接管**，只是起始电流 = 该温度对应的降速带值（避免"高温时无人限流"）。
ENGAGE_MAX_TEMP=560      # 56.0C：超过此温度连接管都不做（仅极端兜底）
COOL_DOWN_FORCE_TMAX=450 # 45.0C：超过此温度**释放** COOL_DOWN force，让平台降速路径作为后备
MAX_REENGAGE=3
# ---- v2 新增：伪插拔（会话重置）----
RESET_ENABLE=1
RESET_INTERVAL=180      # CC 段每多少秒重置一次（秒）
MAX_RESET=4             # 一次插线会话最多重置次数
RESET_CC_MARGIN=50      # vbat < SETPOINT-该值 才允许重置（mV）
# v1.2 废弃（保留仅为兼容旧 conf，不再参与计算）：DERATE_FLOOR_PCT / TEMP_STOP / TEMP_RESUME / TEMP_STEP_PCT / TEMP_FLOOR_PCT
KP=2; KI=1; KD=6
INTEGRAL_CLAMP=200
MAX_STEP_EMERG_PCT=8
TERM_CURR=1100
TERM_SOC=100
TERM_COUNT=3
FV_TARGET=4500
GAUGE_RATE=1000
ENGAGE_MAX_SOC=96
ENGAGE_MAX_VBAT=4565
DRY_RUN=${DRY_RUN:-0}
VOTABLE_DIV=${VOTABLE_DIV:-1}

CONF=/data/local/tmp/zwcv1.conf
VOT=/proc/oplus-votable
PSB=/sys/class/power_supply/battery
PSU=/sys/class/power_supply/usb
BATTDIR=/sys/devices/virtual/oplus_chg/battery
HEADFILE=$BATTDIR/battery_log_head
CONTENTFILE=$BATTDIR/battery_log_content
# v1.1: 日志目录可由 LOG_DIR 覆盖（KSU 模块传模块目录），默认沿用 /data/local/tmp
LOG_DIR=${LOG_DIR:-/data/local/tmp}
mkdir -p "$LOG_DIR" 2>/dev/null
LOGCSV=$LOG_DIR/zwcv2-run-$(date +%s).csv

# ---------- 初始状态 ----------
pid_integral=0
pid_last_error=0
pid_last_ms=0
target_current=0
freeze_raise=0
engaged=0
term_hits=0
cool_down_forced=0
dropped_to_5v=0
warn_tick=0
saw_9v=0
done_full=0
fetch_fail=0
drop_count=0
reset_count=0
last_reset_ms=0
backoff_cnt=0
cap_current=9100    # 会话电流帽（适配器档；本机 9100）

now_ms() {
    local s
    s=$(date +%s%3N 2>/dev/null)
    case "$s" in *N*|"") echo $(( $(date +%s) * 1000 )) ;; *) echo "$s" ;; esac
}

log() { echo "[$(date +%H:%M:%S)] $*"; }
csv() { echo "$*" >> "$LOGCSV"; }

fetch() {
    [ -f "$CONTENTFILE" ] || return 1
    eval $(awk -F, '
        NR==FNR { for(i=1;i<=NF;i++) h[i]=$i; next }
        { for(i=1;i<=NF;i++) {
            if (h[i] == "") continue;
            val = $i;
            gsub(/^[ \t,]+|[ \t,]+$/, "", val);
            print h[i] "=" val;
        } }
    ' "$HEADFILE" "$CONTENTFILE" 2>/dev/null)
    g_vbat_mv=${vbat_mv:-0}
    g_ibat_ma=${ibat_ma:-0}; g_ibat_ma=${g_ibat_ma#-}
    g_soc=${ui_soc:-0}
    g_temp=${batt_temp:-0}
    g_online=${wired_online:-0}
    g_chgtype=${charge_type:-0}
    g_vbus_mv=${wired_vbus_mv:-0}
    case "$g_vbat_mv" in ''|*[!0-9]*) return 1 ;; esac
    [ "$g_vbat_mv" -gt 0 ]
}

vset() {
    if [ "$DRY_RUN" = "1" ]; then log "DRY  write $1 = $2"; return 0; fi
    [ -e "$1" ] || return 1
    chmod 0644 "$1" 2>/dev/null
    echo "$2" >"$1" 2>/dev/null
    chmod 0444 "$1" 2>/dev/null
}

apply_forces() {
    vset $VOT/COOL_DOWN/force_val 0
    vset $VOT/COOL_DOWN/force_active 1
    vset $VOT/FV_MAX/force_val $FV_TARGET
    vset $VOT/FV_MAX/force_active 1
    vset $VOT/GAUGE_UPDATE/force_val $GAUGE_RATE
    vset $VOT/GAUGE_UPDATE/force_active 1
}

release_all() {
    log "RELEASE_ALL forces"
    # v1.2.1: 必须清全部 8 个。pseudo_plug 会置位 4 个 *_DISABLE，
    # 旧版只清 4 个控制节点，伪插拔窗口内被杀会留下 disable=1。
    for v in UFCS_CURR COOL_DOWN FV_MAX GAUGE_UPDATE \
             UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE; do
        vset $VOT/$v/force_active 0
        vset $VOT/$v/force_val 0
    done
    engaged=0
    cool_down_forced=0
}

write_current() {
    local val=$(( $1 / VOTABLE_DIV ))
    vset $VOT/UFCS_CURR/force_val "$val"
    vset $VOT/UFCS_CURR/force_active 1
}

# v2：伪插拔（会话重置）——复刻社区 restart_charging() 最小序列
pseudo_plug() {
    log "PSEUDO_PLUG #$((reset_count+1)) start soc=$g_soc vbat=$g_vbat_mv ibat=$g_ibat_ma vbus=$g_vbus_mv"
    csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,PLUG_START"
    for v in UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE; do
        vset $VOT/$v/force_val 1
        vset $VOT/$v/force_active 1
    done
    t_plug=$(now_ms)
    j=0; cur=""
    while [ $j -lt 60 ]; do
        sleep 0.1
        cur=$(cat $PSB/status 2>/dev/null)
        [ "$cur" != "Charging" ] && [ $(( $(now_ms) - t_plug )) -ge 3000 ] && break
        j=$((j+1))
    done
    log "PSEUDO_PLUG disabled status=$cur hold=$(($(now_ms)-t_plug))ms j=$j"
    for v in UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE; do
        vset $VOT/$v/force_val 0
        vset $VOT/$v/force_active 0
    done
    j=0; cur=""; vb=0
    while [ $j -lt 150 ]; do
        sleep 0.1
        cur=$(cat $PSB/status 2>/dev/null)
        vb=$(cat $PSU/voltage_now 2>/dev/null)
        case "$vb" in ''|*[!0-9]*) vb=0;; esac
        [ "$cur" = "Charging" ] && [ "$vb" -gt 8000000 ] && break
        j=$((j+1))
    done
    log "PSEUDO_PLUG recovered status=$cur vbus=$vb j=$j"
    csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,PLUG_DONE"
    reset_count=$((reset_count + 1))
    last_reset_ms=$(now_ms)
    backoff_cnt=0
    release_all
    if [ "$vb" -gt 8000000 ]; then
        sleep 1
        apply_forces
        target_current=$g_ibat_ma
        [ "$target_current" -lt 1200 ] && target_current=1200
        [ "$target_current" -gt 9100 ] && target_current=9100
        pid_integral=0; pid_last_error=0; pid_last_ms=$(now_ms)
        write_current "$target_current"
        engaged=1
        saw_9v=0
        log "PSEUDO_PLUG re-engaged target=$target_current count=$reset_count"
    else
        engaged=0
        log "PSEUDO_PLUG no 9V (vbus=$vb) -> released, wait re-engage count=$reset_count"
    fi
}

cleanup_done=0
cleanup() {
    # v1.2.1: EXIT trap 与信号 trap 可能先后触发，用 guard 保证只清一次；
    # 不在 cleanup 内部 exit，避免把 FETCH_FAIL/FAILSAFE 的 exit 1 改成 0。
    [ "$cleanup_done" = "1" ] && return 0
    cleanup_done=1
    log "CLEANUP"
    release_all
    vset $BATTDIR/mmi_charging_enable 1
}
trap 'cleanup; exit 0' INT TERM HUP
trap cleanup EXIT

load_conf() {
    [ -f "$CONF" ] || return 0
    while IFS='=' read -r k v; do
        case "$k" in
            SETPOINT|VOLT_MAX|WARN_ZONE|STOP_ZONE|HARD_RED|FAILSAFE|TEMP_PRESET|TEMP_DERATE_TLO|TEMP_DERATE_TMID|TEMP_DERATE_THI|DERATE_I_STAR|DERATE_FLOOR_MA|COOL_DOWN_FORCE_TMAX|ENGAGE_MAX_TEMP|TEMP_STOP|TEMP_RESUME|TEMP_STEP_PCT|KP|KI|KD|TERM_CURR|FV_TARGET|VOTABLE_DIV|RESET_ENABLE|RESET_INTERVAL|MAX_RESET|RESET_CC_MARGIN|DERATE_FLOOR_PCT|TEMP_FLOOR_PCT)
                eval "$k=$v" ;;
        esac
    done < "$CONF"
    apply_temp_preset
}

# v1.2 三档预设（报告/BQ-三档热平衡标定.md，闭环仿真标定，偏差 <=0.04C）
#   comfort    平衡 40.0C  0->80% 26.73min  峰值 40.84C
#   balanced   平衡 44.96C 0->80% 21.30min  峰值 45.47C   <-- 推荐
#   aggressive 平衡 47.99C 0->80% 19.02min  峰值 48.61C
apply_temp_preset() {
    case "$TEMP_PRESET" in
        comfort)    TEMP_DERATE_TLO=380; TEMP_DERATE_TMID=400; TEMP_DERATE_THI=480; DERATE_I_STAR=4109; DERATE_FLOOR_MA=910 ;;
        balanced)   TEMP_DERATE_TLO=410; TEMP_DERATE_TMID=450; TEMP_DERATE_THI=520; DERATE_I_STAR=4877; DERATE_FLOOR_MA=910 ;;
        aggressive) TEMP_DERATE_TLO=420; TEMP_DERATE_TMID=480; TEMP_DERATE_THI=550; DERATE_I_STAR=5453; DERATE_FLOOR_MA=910 ;;
        *)          : ;;   # custom: 使用 conf/默认中的显式值
    esac
}

# v1.2 三档热平衡降速带：给定电池温度(0.1C)返回限流上限(mA)
#   T<=T_LO: cap | T_LO..T_MID: cap->I_star | T_MID..T_HI: I_star->FLOOR | T>T_HI: FLOOR
derate_ceiling() {
    local t=$1
    if [ "$t" -le "$TEMP_DERATE_TLO" ]; then
        echo "$cap_current"
    elif [ "$t" -le "$TEMP_DERATE_TMID" ]; then
        echo $(( cap_current + (DERATE_I_STAR - cap_current) * (t - TEMP_DERATE_TLO) / (TEMP_DERATE_TMID - TEMP_DERATE_TLO) ))
    elif [ "$t" -le "$TEMP_DERATE_THI" ]; then
        echo $(( DERATE_I_STAR + (DERATE_FLOOR_MA - DERATE_I_STAR) * (t - TEMP_DERATE_TMID) / (TEMP_DERATE_THI - TEMP_DERATE_TMID) ))
    else
        echo "$DERATE_FLOOR_MA"
    fi
}

log "zwcv2 v1.2.1 start DRY_RUN=$DRY_RUN setpoint=$SETPOINT max=$VOLT_MAX red=$HARD_RED fv=$FV_TARGET preset=$TEMP_PRESET TLO=$TEMP_DERATE_TLO TMID=$TEMP_DERATE_TMID THI=$TEMP_DERATE_THI ISTAR=$DERATE_I_STAR FLOOR=$DERATE_FLOOR_MA cdtmax=$COOL_DOWN_FORCE_TMAX div=$VOTABLE_DIV"
echo "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note" > "$LOGCSV"
csv "$(date +%s.%N),init,,,,,,,,start"

# v1.2.1: 启动时清一次上一次崩溃/伪插拔残留（8 个 force 全部归零）
log "STARTUP_CLEANUP stale forces"
release_all

while true; do
    load_conf
    if ! fetch; then
        fetch_fail=$((fetch_fail + 1))
        log "FETCH_FAIL x$fetch_fail"
        if [ "$fetch_fail" -ge 3 ]; then
            log "FETCH_FAIL x3 -> release all & exit (防盲控)"
            release_all
            exit 1
        fi
        sleep 2
        continue
    fi
    fetch_fail=0

    # 未接入 UFCS 快充 -> 空闲等待（期间确保无残留 force）
    # ZWCV_FORCE_ENGAGE=1 仅供 DRY_RUN 影子测试在无快充时跑通控制路径
    if [ "$ZWCV_FORCE_ENGAGE" = "1" ] && [ "$DRY_RUN" = "1" ] && [ "$g_online" = "1" ]; then
        g_chgtype=15
    fi
    if [ "$g_online" != "1" ] || [ "$g_chgtype" != "15" ]; then
        if [ "$engaged" = "1" ]; then
            log "charger/protocol changed (online=$g_online type=$g_chgtype) -> release"
            release_all
        fi
        sleep 5
        continue
    fi

    # v1.2 重接管路径：掉档后若恢复到 9V+UFCS，尝试重接管（限 MAX_REENGAGE 次）
    if [ "$engaged" = "0" ] && [ "$dropped_to_5v" = "1" ] && [ "$g_vbus_mv" -gt 8000 ] \
       && [ "$g_soc" -lt "$ENGAGE_MAX_SOC" ] && [ "$g_vbat_mv" -lt "$STOP_ZONE" ] \
       && [ "$g_temp" -lt "$ENGAGE_MAX_TEMP" ] && [ "$drop_count" -lt "$MAX_REENGAGE" ]; then
        log "RE-ENGAGE(after drop #$drop_count, max $MAX_REENGAGE) soc=$g_soc vbat=$g_vbat_mv temp=$g_temp"
        apply_forces
        target_current=$g_ibat_ma
        re_ceiling=$(derate_ceiling "$g_temp")
        [ "$target_current" -gt "$re_ceiling" ] && target_current=$re_ceiling
        [ "$target_current" -lt 1200 ] && target_current=1200
        pid_integral=0; pid_last_error=0; pid_last_ms=$(now_ms)
        write_current "$target_current"
        engaged=1
        cool_down_forced=1
        dropped_to_5v=0
        freeze_raise=0
        last_reset_ms=$(now_ms); backoff_cnt=0
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,REENGAGE"
    fi

    # 接管闸门
    if [ "$engaged" = "0" ]; then
        if [ "$done_full" = "1" ]; then sleep 5; continue; fi
        if [ "$g_soc" -ge "$ENGAGE_MAX_SOC" ]; then sleep 5; continue; fi
        # v1.2: ENGAGE_MAX_TEMP 语义反转 —— 高温时**仍然接管**（否则原厂温控被破坏后无人限流），
        #        仅超过极端上界(默认 56C)才拒绝；接管后的起始电流由 derate_ceiling 决定。
        if [ "$g_temp" -ge "$ENGAGE_MAX_TEMP" ]; then
            log "REFUSE engage: t=$g_temp >= $ENGAGE_MAX_TEMP (extreme)"
            sleep 5
            continue
        fi
        if [ "$g_vbus_mv" -lt 8000 ]; then sleep 2; continue; fi
        if [ "$g_vbat_mv" -ge "$ENGAGE_MAX_VBAT" ]; then
            log "vbat $g_vbat_mv >= $ENGAGE_MAX_VBAT, no engage"
            sleep 5
            continue
        fi
        apply_forces
        # v1.1 爬升启发式：按内阻分段模型估计平衡点，不再盲目爬 9100
        # R(SOC) 由基线相邻平台法拟合（mΩ），mos_node_impedance 78-104 同口径
        r_mohm=86
        [ "$g_soc" -lt 89 ] && r_mohm=72
        [ "$g_soc" -lt 85 ] && r_mohm=62
        [ "$g_soc" -lt 80 ] && r_mohm=50
        [ "$g_soc" -lt 75 ] && r_mohm=45
        [ "$g_soc" -lt 70 ] && r_mohm=40
        [ "$g_soc" -lt 65 ] && r_mohm=38
        [ "$g_soc" -lt 55 ] && r_mohm=40
        # v2.1: 取消 headroom 跳跃（高 SOC 时 vbat 已接近 setpoint，跳跃会触发 FAILSAFE）
        # 起始目标 = 当前实测电流，由 PID 以 ±1%/拍 渐进逼近
        target_current=$g_ibat_ma
        # v1.2: 起始电流还受当前温度对应的降速带约束（高温首次接管时直接以低电流起充）
        eng_ceiling=$(derate_ceiling "$g_temp")
        if [ "$target_current" -gt "$eng_ceiling" ]; then
            target_current=$eng_ceiling
            log "ENGAGE capped by derate: t=$g_temp ceiling=${eng_ceiling}mA"
        fi
        [ "$target_current" -lt 1200 ] && target_current=1200
        [ "$target_current" -gt 9100 ] && target_current=9100
        pid_integral=0; pid_last_error=0; pid_last_ms=$(now_ms)
        write_current "$target_current"
        engaged=1
        cool_down_forced=1
        term_hits=0; dropped_to_5v=0; saw_9v=0
        last_reset_ms=$(now_ms); reset_count=0; backoff_cnt=0
        log "ENGAGE soc=$g_soc vbat=$g_vbat_mv ibat=$g_ibat_ma target0=$target_current"
    fi
    # ---- v2 伪插拔：CC 段重置会话（背压检测 + 周期兜底）----
    if [ "$RESET_ENABLE" = "1" ] && [ "$engaged" = "1" ] && [ "$done_full" = "0" ] \
       && [ "$g_vbat_mv" -lt $((SETPOINT - RESET_CC_MARGIN)) ] && [ "$g_vbus_mv" -gt 8000 ] \
       && [ "$reset_count" -lt "$MAX_RESET" ]; then
        if [ $(( $(now_ms) - last_reset_ms )) -ge 30000 ]; then
            if [ "$target_current" -ge $((cap_current * 90 / 100)) ] && [ "$g_ibat_ma" -lt $((cap_current * 85 / 100)) ]; then
                backoff_cnt=$((backoff_cnt + 1))
            else
                backoff_cnt=0
            fi
        else
            backoff_cnt=0
        fi
        if [ "$backoff_cnt" -ge 3 ] || { [ "$target_current" -ge $((cap_current * 90 / 100)) ] && [ $(( $(now_ms) - last_reset_ms )) -ge $((RESET_INTERVAL * 1000)) ]; }; then
            pseudo_plug
            continue
        fi
    fi
    # wired_vbus_mv 单位是 mV（实测 4866 @ SDP 5V；UFCS 9V 时 ~9000）
    [ "$g_vbus_mv" -gt 8000 ] && saw_9v=1

    # ---- 每拍安全闸 ----
    if [ "$g_vbat_mv" -ge "$FAILSAFE" ]; then
        log "FAILSAFE vbat=$g_vbat_mv >= $FAILSAFE"
        release_all
        exit 1
    fi
    if [ "$g_vbat_mv" -ge "$HARD_RED" ]; then
        target_current=$(( target_current * (100 - MAX_STEP_EMERG_PCT) / 100 ))
        write_current "$target_current"
        pid_integral=0
        freeze_raise=1
        log "HARD_RED vbat=$g_vbat_mv -> target=$target_current (raise frozen)"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,HARD_RED"
        sleep 0.5
        continue
    fi
    # v1.1: 解冻门槛从 STOP_ZONE 收窄到 WARN_ZONE(4500)
    if [ "$freeze_raise" = "1" ] && [ "$g_vbat_mv" -lt "$WARN_ZONE" ]; then
        freeze_raise=0
        log "unfreeze raise, vbat=$g_vbat_mv"
    fi

    # ---- 掉档观察（仅在见过 9V 后才判定） ----
    if [ "$g_vbus_mv" -lt 6000 ] && [ "$dropped_to_5v" = "0" ] && [ "$saw_9v" = "1" ]; then
        dropped_to_5v=1
        drop_count=$((drop_count + 1))
        log "BUS_DROP 9V->5V at soc=$g_soc -> RELEASE_ALL (re-engage if 9V returns)"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,BUS_DROP"
        release_all
        sleep 2
        continue
    fi

    # ---- 温度墙：v1.2 已删除（P2）----
    # 原 TEMP_STOP/TEMP_RESUME 分支经 2026-10-16 无散热实测确认是空操作：
    # 它的动作是"降到触发瞬间 target 的 50%"，而 derate 在 44.5C 已压到地板，
    # 温度最高 44.5C 时该分支从未触发；且其百分比语义与 v1.2 的绝对地板冲突。
    # 现由 derate_ceiling() 统一承担：单调下降 + 绝对值地板（高温安全性由地板决定）。

    # ---- 终止判定 ----
    if [ "$g_soc" -ge "$TERM_SOC" ] && [ "$g_ibat_ma" -le "$TERM_CURR" ]; then
        term_hits=$((term_hits + 1))
        if [ "$term_hits" -ge "$TERM_COUNT" ]; then
            log "TERMINATE soc=$g_soc ibat=$g_ibat_ma -> release all"
            done_full=1
            release_all
            while true; do
                sleep 5
                fetch || break
                [ "$g_online" != "1" ] && { log "unplugged, exit"; exit 0; }
            done
        fi
    else
        term_hits=0
    fi

    # ---- v1.2 三档热平衡降速带（单调下降 + 绝对值地板）----
    ceiling=$(derate_ceiling "$g_temp")
    if [ "$target_current" -gt "$ceiling" ]; then
        target_current=$ceiling
        write_current "$target_current"
        log "TEMP_DERATE t=$g_temp -> ceiling=${ceiling}mA target=$target_current"
    fi
    # v1.2: 高温时**释放** COOL_DOWN force，让平台降速路径作为后备（低温段仍屏蔽以保速度）
    if [ "$g_temp" -ge "$COOL_DOWN_FORCE_TMAX" ]; then
        if [ "$cool_down_forced" = "1" ]; then
            cool_down_forced=0
            vset $VOT/COOL_DOWN/force_active 0
            vset $VOT/COOL_DOWN/force_val 0
            log "COOL_DOWN force RELEASED at t=$g_temp (platform derate as backstop)"
        fi
    elif [ "$engaged" = "1" ] && [ "$cool_down_forced" = "0" ]; then
        cool_down_forced=1
        vset $VOT/COOL_DOWN/force_val 0
        vset $VOT/COOL_DOWN/force_active 1
    fi

    # ---- 控制律（PID, dt 实测） ----
    now=$(now_ms)
    dt_ms=$(( now - pid_last_ms ))
    [ "$dt_ms" -le 0 ] && dt_ms=1
    pid_last_ms=$now
    error=$(( SETPOINT - g_vbat_mv ))

    if [ "$g_vbat_mv" -gt "$VOLT_MAX" ]; then
        exceed=$(( g_vbat_mv - VOLT_MAX ))
        step_pct=$(( 1 + exceed / 3 ))
        [ "$step_pct" -lt 1 ] && step_pct=1
        [ "$step_pct" -gt 8 ] && step_pct=8
        target_current=$(( target_current * (100 - step_pct) / 100 ))
        pid_integral=0
        write_current "$target_current"
        log "EMERG vbat=$g_vbat_mv exceed=${exceed}mV step=${step_pct}% -> $target_current"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,EMERG"
        sleep 0.5
        continue
    fi

    if [ "$error" -gt 0 ] && [ "$freeze_raise" = "0" ]; then
        pid_integral=$(awk -v i="$pid_integral" -v e="$error" -v dt="$dt_ms" 'BEGIN{printf "%d", i + e*dt/1000}')
        [ "$pid_integral" -gt $INTEGRAL_CLAMP ] && pid_integral=$INTEGRAL_CLAMP
        [ "$pid_integral" -lt -$INTEGRAL_CLAMP ] && pid_integral=-$INTEGRAL_CLAMP
    fi

    deriv=$(awk -v e="$error" -v l="$pid_last_error" -v dt="$dt_ms" 'BEGIN{printf "%d", (e-l)*10000/dt}')
    pid_last_error=$error

    adjust=$(awk -v kp="$KP" -v ki="$KI" -v kd="$KD" -v e="$error" -v i="$pid_integral" -v d="$deriv" 'BEGIN{
        p = kp*e + ki*i + kd*d;
        if (p > 1) p = 1;
        if (p < -1) p = -1;
        printf "%d", p;
    }')

    [ "$g_vbat_mv" -gt "$SETPOINT" ] && [ "$adjust" -gt 0 ] && adjust=0
    [ "$g_vbat_mv" -lt "$SETPOINT" ] && [ "$adjust" -lt 0 ] && adjust=0

    if [ "$adjust" -gt 0 ]; then
        [ "$g_vbat_mv" -ge "$STOP_ZONE" ] && adjust=0
        if [ "$g_vbat_mv" -ge "$WARN_ZONE" ] && [ "$freeze_raise" = "0" ]; then
            warn_tick=$(( (warn_tick + 1) % 2 ))
            [ "$warn_tick" = "1" ] && adjust=0
        fi
        [ "$freeze_raise" = "1" ] && adjust=0
    fi

    if [ "$adjust" != "0" ]; then
        target_current=$(( target_current * (100 + adjust) / 100 ))
        [ "$target_current" -lt 500 ] && target_current=500
        [ "$target_current" -gt "$ceiling" ] && target_current=$ceiling
        [ "$target_current" -gt 9100 ] && target_current=9100
        write_current "$target_current"
    fi

    csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,adj=$adjust err=$error int=$pid_integral"

    # v1.1 节奏分级：STOP 区附近 0.2s，WARN 区 0.5s，其他 1s
    if [ "$g_vbat_mv" -ge "$STOP_ZONE" ]; then
        sleep 0.2
    elif [ "$g_vbat_mv" -ge "$WARN_ZONE" ]; then
        sleep 0.5
    else
        sleep 1
    fi
done
