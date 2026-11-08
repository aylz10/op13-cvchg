#!/system/bin/sh
# =============================================================================
# zwcv2.sh v1.4.0-timer — 一加13 PJZ110 多协议用户态恒压控制器（timer reset 实验分支）
#   UFCS(15) / PPS(8) / SVOOC(14)；动态 cap；主动 CV_ONLY；FAILSAFE 地板保持。
#   控制节点：UFCS_CURR / PPS_CURR / VOOC_CURR+WIRED_FCC+WIRED_ICL
#   清理节点：上述 5 个 + COOL_DOWN/FV_MAX/GAUGE_UPDATE + 4 个 DISABLE = 12
#   UFCS_ENABLE=1 默认：UFCS 优先；=0：UFCS_DISABLE=1，PPS/SVOOC 由充电器选择。
#   协议切换必须物理拔插；模块只置 disable，不能替用户拔线。
#   电压统一官方：SETPOINT 4560 / FV_MAX 4500 / VOLT_MAX 4565 / HARD_RED 4570 / FAILSAFE 4575
#   CV_ONLY：SOC>=85 或 vbat>=4560 时接管但只降不升；0mA 时给 300mA 维护地板。
#   FAILSAFE：先压 910mA 地板；连续 FAILSAFE_HOLD_TICKS 拍后置 CHG_DISABLE 锁存，
#             不 release/exit；vbat<FAILSAFE_RECOVER_MV 或拔线才恢复/释放。
#   SVOOC 直接写目标；PPS/UFCS 走 PID ramp。
#   v1.3.2：PPS 的 vbus 跟随 2×vbat（低 SOC 7–8V），高压门限按协议；
#           伪插拔恢复只看 Charging；PPS 不做 180s 时间驱动 reset；
#           BUS_DROP 对 PPS 用 <5.5V；伪插拔后恢复 saved_target，不再砸回 1200。
#   v1.3.3：PPS 4.50V 满充退出后不 RELEASE_ALL，进入 5V 接管（WIRED_FCC/ICL
#           限流，vbat>=4560 或 temp>=45C 时 CHG_DISABLE）；仅 type=8 生效。
#   v1.3.4：5V 接管默认上限 3000mA（1000 会把 80→100% 拖慢 2–3 倍）。
#   v1.3.5：5V 接管改用与 UFCS 相同的 derate_ceiling（53C -> 910mA），
#           不再 45C 停充；只在 vbat>=4560 时 CHG_DISABLE。
#   v1.3.6：高温（temp>=44C）PPS 满充门限按 DTBO warm 档 4130mV 提前接管，
#           入口阈值用 4100mV；常温仍 4460mV。
#   v1.3.7：FAILSAFE 改 CHG_DISABLE 锁存（不再 release/exit）；CV_ONLY 0mA 给
#           300mA 维护地板；SVOOC CV 只降不升；写后读回 + 缺节点 fail-closed；
#           协议切换清旧 CURR；lcffix 未 armed 强制 UFCS_ENABLE=1；
#           VOTABLE_DIV 先 cap 后 div；post-fs-data 启动清 12 节点。
#   v1.3.8：仅 service 增加 runtime watchdog（SIGKILL 后清 12 节点）；控制器逻辑不变。
#   v1.3.9：误把 pseudo-plug 当 anti-stall，阈值改成 <30% cap；已回滚。
#   v1.3.10：恢复 pseudo-plug 85% 阶梯重置（target>=90% cap 且 ibat<85% cap）；
#            它用于高功率 CC 阶梯掉级时重置阶梯，最多 MAX_RESET=4 次；
#            ICL 稳定测量应设 RESET_ENABLE=0，而不是改生产判据。
#   v1.3.11：FAILSAFE 锁存恢复阈值改为 FAILSAFE_RECOVER_MV=4200；
#            不能用 WARN_ZONE=4500，否则 CHG_DISABLE 后 vbat 回落到 4.3–4.4V
#            会立即 recover，锁存无法保持。
#   v1.4.0-timer（实验分支 exp/timer-reset-pseudo）：
#            PSEUDO_MODE=timer 默认；每 TIMER_RESET_INTERVAL 秒、SOC<TIMER_RESET_SOC、
#            仅 UFCS/SVOOC，单节点 mmi_charging_enable 0 -> 2s -> 1；不拆协议、不改 target。
#            旧 ladder 逻辑保留在 PSEUDO_MODE=ladder 供 A/B。未真机安装。
# =============================================================================

SETPOINT=4560
VOLT_MAX=4565
WARN_ZONE=4500
# FAILSAFE 锁存恢复阈值：不能用 WARN_ZONE 4500；CHG_DISABLE 后 vbat 会快速回落到 4.3–4.4V
FAILSAFE_RECOVER_MV=4200
STOP_ZONE=4530
HARD_RED=4570
FAILSAFE=4575
FAILSAFE_HOLD_TICKS=3
TEMP_PRESET=balanced
TEMP_DERATE_TLO=410
TEMP_DERATE_TMID=450
TEMP_DERATE_THI=520
DERATE_I_STAR=4877
DERATE_FLOOR_MA=910
MAX_REENGAGE=3
RESET_ENABLE=1
RESET_INTERVAL=180
MAX_RESET=4
RESET_CC_MARGIN=50
# v1.4.0-timer 实验：参考模块的 timer reset（默认替换 ladder）
PSEUDO_MODE=timer
TIMER_RESET_ENABLE=1
TIMER_RESET_INTERVAL=180
TIMER_RESET_SOC=80
TIMER_RESET_MAX=8
TIMER_RESET_PULSE_MS=2000
KP=2
KI=1
KD=6
INTEGRAL_CLAMP=200
MAX_STEP_EMERG_PCT=8
TERM_CURR=1100
TERM_SOC=100
TERM_COUNT=3
FV_TARGET=4500
GAUGE_RATE=1000
SOC_CV_ONLY=85
VBAT_CV_ONLY=4560
PPS_FULL_VBAT=4460
# DTBO warm 档 pps_full_warm_vbat=4130；高温时提前接管，留 30mV 余量
PPS_FULL_WARM_VBAT=4100
PPS_5V_MA=3000
UFCS_ENABLE=1
CAP_MAX=9100
DRY_RUN=$DRY_RUN
[ -n "$DRY_RUN" ] || DRY_RUN=0
VOTABLE_DIV=$VOTABLE_DIV
[ -n "$VOTABLE_DIV" ] || VOTABLE_DIV=1

CONF=$CONF
[ -n "$CONF" ] || CONF=/data/local/tmp/zwcv1.conf
VOT=$VOT
[ -n "$VOT" ] || VOT=/proc/oplus-votable
PSB=$PSB
[ -n "$PSB" ] || PSB=/sys/class/power_supply/battery
PSU=$PSU
[ -n "$PSU" ] || PSU=/sys/class/power_supply/usb
BATTDIR=$BATTDIR
[ -n "$BATTDIR" ] || BATTDIR=/sys/devices/virtual/oplus_chg/battery
ADP=$ADP
[ -n "$ADP" ] || ADP=/sys/devices/virtual/oplus_chg/common/adapter_power
CPA=$CPA
[ -n "$CPA" ] || CPA=/sys/class/oplus_chg/common/cpa_power
UIP=$UIP
[ -n "$UIP" ] || UIP=/sys/devices/virtual/oplus_chg/common/ui_power
HEADFILE=$BATTDIR/battery_log_head
CONTENTFILE=$BATTDIR/battery_log_content
LOG_DIR=$LOG_DIR
[ -n "$LOG_DIR" ] || LOG_DIR=/data/local/tmp
mkdir -p "$LOG_DIR" 2>/dev/null
LOGCSV=$LOG_DIR/zwcv2-run-$(date +%s).csv

pid_integral=0
pid_last_error=0
pid_last_ms=0
target_current=0
freeze_raise=0
engaged=0
pps_5v_mode=0
active_proto=0
term_hits=0
cool_down_forced=0
dropped_to_5v=0
warn_tick=0
saw_high_v=0
saved_target=0
done_full=0
fetch_fail=0
drop_count=0
reset_count=0
last_reset_ms=0
backoff_cnt=0
last_timer_reset_ms=0
timer_reset_count=0
cap_current=0
cap_valid=0
cv_only=0
failsafe_hits=0
failsafe_latched=0
zero_ibat_hits=0
write_fail=0
last_chgtype=0
ufcs_last=$UFCS_ENABLE
preset_override=0

now_ms() {
    local s
    s=$(date +%s%3N 2>/dev/null)
    case "$s" in *N*|"") echo $(( $(date +%s) * 1000 )) ;; *) echo "$s" ;; esac
}

log() { echo "[$(date +%H:%M:%S)] $*"; }
csv() { echo "$*" >> "$LOGCSV"; }

is_num() {
    case "$1" in ''|*[!0-9]*) return 1 ;; *) return 0 ;; esac
}

read_num_file() {
    local v
    v=$(cat "$1" 2>/dev/null)
    case "$v" in ''|*[!0-9]*) echo 0 ;; *) echo "$v" ;; esac
}

fetch() {
    [ -f "$HEADFILE" ] || return 1
    [ -f "$CONTENTFILE" ] || return 1
    vals=$(awk -F, '
        NR==FNR { for (i=1;i<=NF;i++) h[$i]=i; next }
        {
            v=$h["vbat_mv"]; gsub(/[[:space:]]/, "", v);
            a=$h["ibat_ma"]; gsub(/[[:space:]]/, "", a);
            s=$h["ui_soc"]; gsub(/[[:space:]]/, "", s);
            t=$h["batt_temp"]; gsub(/[[:space:]]/, "", t);
            o=$h["wired_online"]; gsub(/[[:space:]]/, "", o);
            c=$h["charge_type"]; gsub(/[[:space:]]/, "", c);
            b=$h["wired_vbus_mv"]; gsub(/[[:space:]]/, "", b);
            print v "|" a "|" s "|" t "|" o "|" c "|" b
        }
    ' "$HEADFILE" "$CONTENTFILE" 2>/dev/null)
    [ -n "$vals" ] || return 1
    IFS='|' read -r g_vbat_mv g_ibat_ma g_soc g_temp g_online g_chgtype g_vbus_mv <<EOF
$vals
EOF
    g_adapter_power=$(read_num_file "$ADP")
    g_cpa_power=$(read_num_file "$CPA")
    g_ui_power=$(read_num_file "$UIP")
    case "$g_ibat_ma" in -*) g_ibat_ma=$(echo "$g_ibat_ma" | tr -d '-') ;; esac
    is_num "$g_vbat_mv" || return 1
    is_num "$g_ibat_ma" || return 1
    is_num "$g_soc" || return 1
    is_num "$g_temp" || return 1
    is_num "$g_online" || return 1
    is_num "$g_chgtype" || return 1
    is_num "$g_vbus_mv" || return 1
    [ "$g_vbat_mv" -gt 0 ] || return 1
    [ "$g_temp" -gt 0 ] && [ "$g_temp" -lt 1000 ] || return 1
    [ "$g_soc" -ge 0 ] && [ "$g_soc" -le 100 ] || return 1
    [ "$g_online" -eq 0 ] || [ "$g_online" -eq 1 ] || return 1
    return 0
}

vset() {
    if [ "$DRY_RUN" = "1" ]; then log "DRY write $1 = $2"; return 0; fi
    [ -e "$1" ] || return 1
    chmod 0644 "$1" 2>/dev/null
    echo "$2" >"$1" 2>/dev/null || { chmod 0444 "$1" 2>/dev/null; return 1; }
    chmod 0444 "$1" 2>/dev/null
    local rv
    rv=$(cat "$1" 2>/dev/null | tr -d ' \r\n')
    [ "$rv" = "$2" ] || return 1
    return 0
}

check_nodes() {
    local v miss=0
    for v in UFCS_CURR PPS_CURR VOOC_CURR WIRED_FCC WIRED_ICL COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE; do
        [ -e "$VOT/$v/force_active" ] || { log "NODE_MISSING $v/force_active"; miss=1; }
        [ -e "$VOT/$v/force_val" ] || { log "NODE_MISSING $v/force_val"; miss=1; }
    done
    return $miss
}

cap_from_power() {
    local mw=$1 w
    is_num "$mw" || { echo 0; return; }
    [ "$mw" -gt 0 ] || { echo 0; return; }
    w=$(( (mw + 500) / 1000 ))
    case "$w" in
        10) echo 1000 ;;
        15) echo 1500 ;;
        20) echo 2000 ;;
        22) echo 2200 ;;
        25) echo 2500 ;;
        30) echo 3000 ;;
        35) echo 3500 ;;
        40) echo 4000 ;;
        45) echo 4500 ;;
        50) echo 5000 ;;
        65) echo 6500 ;;
        75) echo 7000 ;;
        80|88) echo 7300 ;;
        100) echo 9100 ;;
        120) echo 10900 ;;
        150) echo 13700 ;;
        *) echo $(( mw / 11 )) ;;
    esac
}

update_cap() {
    local a=$g_adapter_power c=$g_cpa_power p cap
    if ! is_num "$a" || ! is_num "$c"; then
        cap_current=0
        cap_valid=0
        return 1
    fi
    if [ "$a" -le 0 ] || [ "$c" -le 0 ]; then
        cap_current=0
        cap_valid=0
        return 1
    fi
    p=$a
    [ "$c" -lt "$p" ] && p=$c
    cap=$(cap_from_power "$p")
    [ "$cap" -gt "$CAP_MAX" ] && cap=$CAP_MAX
    if [ "$cap" -le 0 ]; then
        cap_current=0
        cap_valid=0
        return 1
    fi
    if [ "$cap" -ne "$cap_current" ]; then
        log "CAP power=$p mW -> $cap mA"
    fi
    cap_current=$cap
    cap_valid=1
    return 0
}

apply_ufcs_switch() {
    if [ "$UFCS_ENABLE" = "1" ]; then
        vset $VOT/UFCS_DISABLE/force_active 0
        vset $VOT/UFCS_DISABLE/force_val 0
    else
        vset $VOT/UFCS_DISABLE/force_val 1
        vset $VOT/UFCS_DISABLE/force_active 1
    fi
    vset $VOT/PPS_DISABLE/force_active 0
    vset $VOT/PPS_DISABLE/force_val 0
    vset $VOT/VOOC_DISABLE/force_active 0
    vset $VOT/VOOC_DISABLE/force_val 0
}

apply_forces() {
    vset $VOT/COOL_DOWN/force_val 0
    vset $VOT/COOL_DOWN/force_active 1
    vset $VOT/FV_MAX/force_val $FV_TARGET
    vset $VOT/FV_MAX/force_active 1
    vset $VOT/GAUGE_UPDATE/force_val $GAUGE_RATE
    vset $VOT/GAUGE_UPDATE/force_active 1
    apply_ufcs_switch
}

release_all() {
    log "RELEASE_ALL forces"
    for v in UFCS_CURR PPS_CURR VOOC_CURR WIRED_FCC WIRED_ICL COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE; do
        vset $VOT/$v/force_active 0
        vset $VOT/$v/force_val 0
    done
    engaged=0
    cool_down_forced=0
    cv_only=0
    failsafe_hits=0
    failsafe_latched=0
    zero_ibat_hits=0
    write_fail=0
    last_chgtype=0
    pps_5v_mode=0
    active_proto=0
}

write_current() {
    local val=$1 ok=1
    [ "$val" -lt 0 ] && val=0
    if [ "$cap_current" -gt 0 ] && [ "$val" -gt "$cap_current" ]; then
        val=$cap_current
    fi
    val=$(( val / VOTABLE_DIV ))
    case "$g_chgtype" in
        8)
            vset $VOT/PPS_CURR/force_val "$val" || ok=0
            vset $VOT/PPS_CURR/force_active 1 || ok=0
            ;;
        15)
            vset $VOT/UFCS_CURR/force_val "$val" || ok=0
            vset $VOT/UFCS_CURR/force_active 1 || ok=0
            ;;
        14)
            vset $VOT/VOOC_CURR/force_val "$val" || ok=0
            vset $VOT/VOOC_CURR/force_active 1 || ok=0
            vset $VOT/WIRED_FCC/force_val "$val" || ok=0
            vset $VOT/WIRED_FCC/force_active 1 || ok=0
            vset $VOT/WIRED_ICL/force_val "$val" || ok=0
            vset $VOT/WIRED_ICL/force_active 1 || ok=0
            ;;
        *)
            log "WRITE unsupported chgtype=$g_chgtype"
            return 1
            ;;
    esac
    if [ "$ok" != "1" ]; then
        log "WRITE_FAIL chgtype=$g_chgtype val=$val"
        write_fail=1
        return 1
    fi
    return 0
}

write_5v_current() {
    local val=$(( $1 / VOTABLE_DIV )) ok=1
    [ "$val" -lt 0 ] && val=0
    vset $VOT/PPS_CURR/force_active 0 || ok=0
    vset $VOT/PPS_CURR/force_val 0 || ok=0
    vset $VOT/WIRED_FCC/force_val "$val" || ok=0
    vset $VOT/WIRED_FCC/force_active 1 || ok=0
    vset $VOT/WIRED_ICL/force_val "$val" || ok=0
    vset $VOT/WIRED_ICL/force_active 1 || ok=0
    if [ "$ok" != "1" ]; then
        log "WRITE_5V_FAIL val=$val"
        write_fail=1
        return 1
    fi
    return 0
}

derate_ceiling() {
    local t=$1 istar=$DERATE_I_STAR
    if [ "$istar" -gt "$cap_current" ]; then
        istar=$cap_current
    fi
    if [ "$t" -le "$TEMP_DERATE_TLO" ]; then
        echo "$cap_current"
    elif [ "$t" -le "$TEMP_DERATE_TMID" ]; then
        echo $(( cap_current + (istar - cap_current) * (t - TEMP_DERATE_TLO) / (TEMP_DERATE_TMID - TEMP_DERATE_TLO) ))
    elif [ "$t" -le "$TEMP_DERATE_THI" ]; then
        echo $(( istar + (DERATE_FLOOR_MA - istar) * (t - TEMP_DERATE_TMID) / (TEMP_DERATE_THI - TEMP_DERATE_TMID) ))
    else
        echo "$DERATE_FLOOR_MA"
    fi
}

# PPS 的 vbus 跟随 2×vbat（低 SOC 只有 7–8V），不能要求 8V；
# UFCS/SVOOC 才是固定 ~9V。
high_v_mv() {
    case "$g_chgtype" in
        8) echo 5500 ;;
        14|15) echo 8000 ;;
        *) echo 5000 ;;
    esac
}

v_high_ok() {
    [ "$g_vbus_mv" -gt "$(high_v_mv)" ]
}

set_cv_only() {
    if [ "$cv_only" = "1" ]; then
        return 0
    fi
    if [ "$g_soc" -ge "$SOC_CV_ONLY" ] || [ "$g_vbat_mv" -ge "$VBAT_CV_ONLY" ]; then
        cv_only=1
        if [ "$engaged" = "1" ]; then
            if [ "$target_current" -gt "$g_ibat_ma" ]; then
                target_current=$g_ibat_ma
            fi
            if [ "$target_current" -gt "$cap_current" ]; then
                target_current=$cap_current
            fi
            if [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$SETPOINT" ]; then
                target_current=300
            fi
            write_current "$target_current"
        fi
        if [ "$engaged" = "1" ]; then
            log "CV_ONLY soc=$g_soc vbat=$g_vbat_mv target=$target_current (no raise)"
        else
            log "CV_ONLY soc=$g_soc vbat=$g_vbat_mv (no raise; initial target follows)"
        fi
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,CV_ONLY"
    fi
}

set_initial_target() {
    local ceiling
    ceiling=$(derate_ceiling "$g_temp")
    if [ "$g_chgtype" = "14" ]; then
        target_current=$ceiling
        if [ "$target_current" -gt "$cap_current" ]; then
            target_current=$cap_current
        fi
        if [ "$cv_only" = "1" ]; then
            target_current=$g_ibat_ma
            if [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$SETPOINT" ]; then
                target_current=300
            fi
            if [ "$target_current" -gt "$cap_current" ]; then
                target_current=$cap_current
            fi
            if [ "$target_current" -gt "$ceiling" ]; then
                target_current=$ceiling
            fi
        fi
    else
        target_current=$g_ibat_ma
        if [ "$cv_only" = "0" ] && [ "$target_current" -lt 1200 ]; then
            target_current=1200
        fi
        if [ "$cv_only" = "1" ] && [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$SETPOINT" ]; then
            target_current=300
        fi
        if [ "$target_current" -gt "$cap_current" ]; then
            target_current=$cap_current
        fi
        if [ "$target_current" -gt "$ceiling" ]; then
            target_current=$ceiling
        fi
    fi
    [ "$target_current" -lt 0 ] && target_current=0
}

timer_reset() {
    log "TIMER_RESET #$((timer_reset_count+1)) start type=$g_chgtype soc=$g_soc vbat=$g_vbat_mv ibat=$g_ibat_ma vbus=$g_vbus_mv"
    csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,TIMER_START"
    if ! vset $BATTDIR/mmi_charging_enable 0; then
        log "TIMER_RESET write0 failed"
        last_timer_reset_ms=$(now_ms)
        vset $BATTDIR/mmi_charging_enable 1
        return 1
    fi
    rb=$(cat $BATTDIR/mmi_charging_enable 2>/dev/null)
    if [ "$rb" != "0" ]; then
        log "TIMER_RESET readback0=$rb"
        last_timer_reset_ms=$(now_ms)
        vset $BATTDIR/mmi_charging_enable 1
        return 1
    fi
    pulse_s=$((TIMER_RESET_PULSE_MS / 1000))
    [ "$pulse_s" -lt 1 ] && pulse_s=2
    sleep $pulse_s
    if ! vset $BATTDIR/mmi_charging_enable 1; then
        log "TIMER_RESET write1 failed"
        last_timer_reset_ms=$(now_ms)
        vset $BATTDIR/mmi_charging_enable 1
        return 1
    fi
    rb=$(cat $BATTDIR/mmi_charging_enable 2>/dev/null)
    if [ "$rb" != "1" ]; then
        log "TIMER_RESET readback1=$rb"
        last_timer_reset_ms=$(now_ms)
        vset $BATTDIR/mmi_charging_enable 1
        return 1
    fi
    timer_reset_count=$((timer_reset_count + 1))
    last_timer_reset_ms=$(now_ms)
    log "TIMER_RESET done pulse=${pulse_s}s count=$timer_reset_count"
    csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,TIMER_DONE"
    return 0
}

pseudo_plug() {
    saved_target=$target_current
    log "PSEUDO_PLUG #$((reset_count+1)) start type=$g_chgtype soc=$g_soc vbat=$g_vbat_mv ibat=$g_ibat_ma vbus=$g_vbus_mv"
    csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,PLUG_START"
    for v in UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE; do
        vset $VOT/$v/force_val 1
        vset $VOT/$v/force_active 1
    done
    t_plug=$(now_ms)
    j=0
    cur=""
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
    j=0
    cur=""
    vb=0
    while [ $j -lt 100 ]; do
        sleep 0.1
        cur=$(cat $PSB/status 2>/dev/null)
        vb=$(cat $PSU/voltage_now 2>/dev/null)
        case "$vb" in ''|*[!0-9]*) vb=0 ;; esac
        [ "$cur" = "Charging" ] && break
        j=$((j+1))
    done
    log "PSEUDO_PLUG recovered status=$cur vbus=$vb j=$j"
    csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,PLUG_DONE"
    reset_count=$((reset_count + 1))
    last_reset_ms=$(now_ms)
    backoff_cnt=0
    release_all
    if ! fetch; then
        log "PSEUDO_PLUG fetch failed after replug"
        return 1
    fi
    update_cap
    case "$g_chgtype" in 8|14|15) ;; *) log "PSEUDO_PLUG unsupported type=$g_chgtype"; return 1 ;; esac
    if [ "$cap_valid" != "1" ] || [ "$g_online" != "1" ] || ! v_high_ok; then
        log "PSEUDO_PLUG no valid cap/highV type=$g_chgtype cap=$cap_current vbus=$g_vbus_mv"
        return 1
    fi
    apply_forces
    set_cv_only
    set_initial_target
    if [ "$saved_target" -gt "$target_current" ]; then
        target_current=$saved_target
        [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
        ceiling=$(derate_ceiling "$g_temp")
        [ "$target_current" -gt "$ceiling" ] && target_current=$ceiling
    fi
    pid_integral=0
    pid_last_error=0
    pid_last_ms=$(now_ms)
    write_current "$target_current"
    engaged=1
    active_proto=$g_chgtype
    cool_down_forced=1
    saw_high_v=0
    failsafe_hits=0
    log "PSEUDO_PLUG re-engaged type=$g_chgtype cap=$cap_current cv=$cv_only target=$target_current count=$reset_count"
    return 0
}

cleanup_done=0
cleanup() {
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
    preset_override=0
    local k v
    while IFS='=' read -r k v; do
        case "$k" in
            TEMP_PRESET)
                case "$v" in
                    comfort|balanced|aggressive|custom) TEMP_PRESET=$v ;;
                    *) log "CONF_IGNORE $k=$v" ;;
                esac
                ;;
            PSEUDO_MODE)
                case "$v" in
                    timer|ladder|off) PSEUDO_MODE=$v ;;
                    *) log "CONF_IGNORE $k=$v" ;;
                esac
                ;;
            RESET_ENABLE|UFCS_ENABLE|TIMER_RESET_ENABLE)
                case "$v" in
                    0|1)
                        case "$k" in
                            RESET_ENABLE) RESET_ENABLE=$v ;;
                            UFCS_ENABLE) UFCS_ENABLE=$v ;;
                            TIMER_RESET_ENABLE) TIMER_RESET_ENABLE=$v ;;
                        esac
                        ;;
                    *) log "CONF_IGNORE $k=$v" ;;
                esac
                ;;
            SETPOINT|VOLT_MAX|WARN_ZONE|STOP_ZONE|HARD_RED|FAILSAFE|FAILSAFE_HOLD_TICKS|TEMP_DERATE_TLO|TEMP_DERATE_TMID|TEMP_DERATE_THI|DERATE_I_STAR|DERATE_FLOOR_MA|MAX_REENGAGE|RESET_INTERVAL|MAX_RESET|RESET_CC_MARGIN|KP|KI|KD|TERM_CURR|TERM_SOC|TERM_COUNT|FV_TARGET|GAUGE_RATE|VOTABLE_DIV|SOC_CV_ONLY|VBAT_CV_ONLY|PPS_FULL_VBAT|PPS_5V_MA|CAP_MAX|FAILSAFE_RECOVER_MV|TIMER_RESET_INTERVAL|TIMER_RESET_SOC|TIMER_RESET_MAX|TIMER_RESET_PULSE_MS)
                case "$v" in
                    ''|*[!0-9]*) log "CONF_IGNORE $k=$v" ;;
                    *)
                        case "$k" in
                            SETPOINT) SETPOINT=$v ;;
                            VOLT_MAX) VOLT_MAX=$v ;;
                            WARN_ZONE) WARN_ZONE=$v ;;
                            FAILSAFE_RECOVER_MV) FAILSAFE_RECOVER_MV=$v ;;
                            STOP_ZONE) STOP_ZONE=$v ;;
                            HARD_RED) HARD_RED=$v ;;
                            FAILSAFE) FAILSAFE=$v ;;
                            FAILSAFE_HOLD_TICKS) FAILSAFE_HOLD_TICKS=$v ;;
                            TEMP_DERATE_TLO) TEMP_DERATE_TLO=$v; preset_override=1 ;;
                            TEMP_DERATE_TMID) TEMP_DERATE_TMID=$v; preset_override=1 ;;
                            TEMP_DERATE_THI) TEMP_DERATE_THI=$v; preset_override=1 ;;
                            DERATE_I_STAR) DERATE_I_STAR=$v; preset_override=1 ;;
                            DERATE_FLOOR_MA) DERATE_FLOOR_MA=$v; preset_override=1 ;;
                            MAX_REENGAGE) MAX_REENGAGE=$v ;;
                            RESET_INTERVAL) RESET_INTERVAL=$v ;;
                            MAX_RESET) MAX_RESET=$v ;;
                            RESET_CC_MARGIN) RESET_CC_MARGIN=$v ;;
                            TIMER_RESET_INTERVAL) TIMER_RESET_INTERVAL=$v ;;
                            TIMER_RESET_SOC) TIMER_RESET_SOC=$v ;;
                            TIMER_RESET_MAX) TIMER_RESET_MAX=$v ;;
                            TIMER_RESET_PULSE_MS) TIMER_RESET_PULSE_MS=$v ;;
                            KP) KP=$v ;;
                            KI) KI=$v ;;
                            KD) KD=$v ;;
                            TERM_CURR) TERM_CURR=$v ;;
                            TERM_SOC) TERM_SOC=$v ;;
                            TERM_COUNT) TERM_COUNT=$v ;;
                            FV_TARGET) FV_TARGET=$v ;;
                            GAUGE_RATE) GAUGE_RATE=$v ;;
                            VOTABLE_DIV) VOTABLE_DIV=$v ;;
                            SOC_CV_ONLY) SOC_CV_ONLY=$v ;;
                            VBAT_CV_ONLY) VBAT_CV_ONLY=$v ;;
                            PPS_FULL_VBAT) PPS_FULL_VBAT=$v ;;
                            PPS_5V_MA) PPS_5V_MA=$v ;;
                            CAP_MAX) CAP_MAX=$v ;;
                        esac
                        ;;
                esac
                ;;
            *) : ;;
        esac
    done < "$CONF"
    if [ "$SETPOINT" -lt 4300 ] || [ "$SETPOINT" -gt 4600 ]; then SETPOINT=4560; fi
    if [ "$VOLT_MAX" -lt 4400 ] || [ "$VOLT_MAX" -gt 4600 ]; then VOLT_MAX=4565; fi
    if [ "$STOP_ZONE" -lt 4300 ] || [ "$STOP_ZONE" -ge "$SETPOINT" ]; then STOP_ZONE=$((SETPOINT - 30)); fi
    if [ "$WARN_ZONE" -lt 4300 ] || [ "$WARN_ZONE" -ge "$STOP_ZONE" ]; then WARN_ZONE=$((STOP_ZONE - 30)); fi
    if [ "$FAILSAFE_RECOVER_MV" -lt 3800 ] || [ "$FAILSAFE_RECOVER_MV" -gt "$WARN_ZONE" ]; then FAILSAFE_RECOVER_MV=4200; fi
    if [ "$HARD_RED" -le "$SETPOINT" ] || [ "$HARD_RED" -gt 4600 ]; then HARD_RED=$((SETPOINT + 10)); fi
    if [ "$FAILSAFE" -le "$HARD_RED" ] || [ "$FAILSAFE" -gt 4600 ]; then FAILSAFE=$((HARD_RED + 5)); fi
    if [ "$FAILSAFE_HOLD_TICKS" -lt 1 ] || [ "$FAILSAFE_HOLD_TICKS" -gt 10 ]; then FAILSAFE_HOLD_TICKS=3; fi
    if [ "$VOTABLE_DIV" -lt 1 ] || [ "$VOTABLE_DIV" -gt 10 ]; then VOTABLE_DIV=1; fi
    if [ "$SOC_CV_ONLY" -gt 100 ]; then SOC_CV_ONLY=85; fi
    if [ "$VBAT_CV_ONLY" -lt 4000 ] || [ "$VBAT_CV_ONLY" -gt 4600 ]; then VBAT_CV_ONLY=4560; fi
    if [ "$PPS_FULL_VBAT" -lt 4400 ] || [ "$PPS_FULL_VBAT" -gt 4560 ]; then PPS_FULL_VBAT=4460; fi
    if [ "$PPS_5V_MA" -lt 300 ] || [ "$PPS_5V_MA" -gt 3000 ]; then PPS_5V_MA=3000; fi
    if [ "$UFCS_ENABLE" = "0" ]; then
        if ! grep -q '^lcffix ' /proc/modules 2>/dev/null || [ "$(cat /sys/module/lcffix/parameters/lcf_enable 2>/dev/null)" != "Y" ]; then
            log "LCFFIX_MISSING fail-closed -> UFCS_ENABLE=1"
            UFCS_ENABLE=1
        fi
    fi
    if [ "$CAP_MAX" -lt 500 ] || [ "$CAP_MAX" -gt 9100 ]; then CAP_MAX=9100; fi
    if [ "$MAX_REENGAGE" -gt 10 ]; then MAX_REENGAGE=3; fi
    if [ "$RESET_INTERVAL" -lt 10 ]; then RESET_INTERVAL=180; fi
    if [ "$MAX_RESET" -gt 10 ]; then MAX_RESET=4; fi
    if [ "$RESET_CC_MARGIN" -gt 200 ]; then RESET_CC_MARGIN=50; fi
    case "$PSEUDO_MODE" in timer|ladder|off) ;; *) PSEUDO_MODE=timer ;; esac
    if [ "$TIMER_RESET_INTERVAL" -lt 30 ] || [ "$TIMER_RESET_INTERVAL" -gt 3600 ]; then TIMER_RESET_INTERVAL=180; fi
    if [ "$TIMER_RESET_SOC" -lt 1 ] || [ "$TIMER_RESET_SOC" -gt 100 ]; then TIMER_RESET_SOC=80; fi
    if [ "$TIMER_RESET_MAX" -lt 0 ] || [ "$TIMER_RESET_MAX" -gt 20 ]; then TIMER_RESET_MAX=8; fi
    if [ "$TIMER_RESET_PULSE_MS" -lt 1000 ] || [ "$TIMER_RESET_PULSE_MS" -gt 5000 ]; then TIMER_RESET_PULSE_MS=2000; fi
    if [ "$TERM_SOC" -lt 90 ] || [ "$TERM_SOC" -gt 100 ]; then TERM_SOC=100; fi
    if [ "$TERM_COUNT" -lt 1 ] || [ "$TERM_COUNT" -gt 10 ]; then TERM_COUNT=3; fi
    if [ "$FV_TARGET" -lt 4000 ] || [ "$FV_TARGET" -gt 4600 ]; then FV_TARGET=4500; fi
    if [ "$GAUGE_RATE" -lt 100 ] || [ "$GAUGE_RATE" -gt 1000 ]; then GAUGE_RATE=1000; fi
    if [ "$TEMP_DERATE_TLO" -ge "$TEMP_DERATE_TMID" ] || [ "$TEMP_DERATE_TMID" -ge "$TEMP_DERATE_THI" ]; then
        TEMP_PRESET=balanced
        preset_override=0
    fi
    if [ "$DERATE_FLOOR_MA" -lt 300 ] || [ "$DERATE_FLOOR_MA" -gt 2000 ]; then DERATE_FLOOR_MA=910; fi
    if [ "$DERATE_I_STAR" -lt "$DERATE_FLOOR_MA" ]; then DERATE_I_STAR=$DERATE_FLOOR_MA; fi
    apply_temp_preset
}

apply_temp_preset() {
    if [ "$TEMP_PRESET" = "custom" ]; then
        return 0
    fi
    if [ "$preset_override" = "1" ]; then
        return 0
    fi
    case "$TEMP_PRESET" in
        comfort)
            TEMP_DERATE_TLO=380
            TEMP_DERATE_TMID=400
            TEMP_DERATE_THI=480
            DERATE_I_STAR=4109
            DERATE_FLOOR_MA=910
            ;;
        balanced)
            TEMP_DERATE_TLO=410
            TEMP_DERATE_TMID=450
            TEMP_DERATE_THI=520
            DERATE_I_STAR=4877
            DERATE_FLOOR_MA=910
            ;;
        aggressive)
            TEMP_DERATE_TLO=420
            TEMP_DERATE_TMID=480
            TEMP_DERATE_THI=550
            DERATE_I_STAR=5453
            DERATE_FLOOR_MA=910
            ;;
    esac
}

load_conf

if ! check_nodes; then
    log "NODE_CHECK failed -> exit"
    exit 1
fi

log "zwcv2 v1.4.0-timer start DRY_RUN=$DRY_RUN setpoint=$SETPOINT fv=$FV_TARGET red=$HARD_RED failsafe=$FAILSAFE hold=$FAILSAFE_HOLD_TICKS cv_soc=$SOC_CV_ONLY cv_vbat=$VBAT_CV_ONLY ufcs=$UFCS_ENABLE div=$VOTABLE_DIV"
echo "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note" > "$LOGCSV"
csv "$(date +%s.%N),init,,,,,,,,start"

log "STARTUP_CLEANUP stale forces"
release_all
apply_ufcs_switch
log "UFCS_ENABLE=$UFCS_ENABLE (replug required after change)"

while true; do
    load_conf
    if [ "$UFCS_ENABLE" != "$ufcs_last" ]; then
        ufcs_last=$UFCS_ENABLE
        apply_ufcs_switch
        log "UFCS_ENABLE=$UFCS_ENABLE changed -> replug required"
    fi
    if ! fetch; then
        fetch_fail=$((fetch_fail + 1))
        log "FETCH_FAIL x$fetch_fail"
        if [ "$fetch_fail" -ge 3 ]; then
            log "FETCH_FAIL x3 -> release all & exit"
            release_all
            exit 1
        fi
        sleep 2
        continue
    fi
    fetch_fail=0
    update_cap

    if [ "$write_fail" = "1" ]; then
        log "WRITE_FAIL -> release/exit"
        release_all
        exit 1
    fi

    if [ "$g_online" != "1" ]; then
        if [ "$engaged" = "1" ]; then
            release_all
        fi
        log "unplugged, exit"
        exit 0
    fi

    if [ "$last_chgtype" = "0" ]; then
        last_chgtype=$g_chgtype
    elif [ "$g_chgtype" != "$last_chgtype" ]; then
        case "$last_chgtype" in
            8)
                vset $VOT/PPS_CURR/force_active 0
                vset $VOT/PPS_CURR/force_val 0
                ;;
            15)
                vset $VOT/UFCS_CURR/force_active 0
                vset $VOT/UFCS_CURR/force_val 0
                ;;
            14)
                vset $VOT/VOOC_CURR/force_active 0
                vset $VOT/VOOC_CURR/force_val 0
                vset $VOT/WIRED_FCC/force_active 0
                vset $VOT/WIRED_FCC/force_val 0
                vset $VOT/WIRED_ICL/force_active 0
                vset $VOT/WIRED_ICL/force_val 0
                ;;
        esac
        log "PROTO_SWITCH $last_chgtype -> $g_chgtype; old CURR cleared"
        last_chgtype=$g_chgtype
    fi

    if [ "$failsafe_latched" = "1" ]; then
        if [ "$g_vbat_mv" -lt "$FAILSAFE_RECOVER_MV" ]; then
            vset $VOT/CHG_DISABLE/force_val 0
            vset $VOT/CHG_DISABLE/force_active 0
            failsafe_latched=0
            failsafe_hits=0
            freeze_raise=0
            log "FAILSAFE recover vbat=$g_vbat_mv"
        else
            vset $VOT/CHG_DISABLE/force_val 1
            vset $VOT/CHG_DISABLE/force_active 1
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,FAILSAFE_HOLD"
            sleep 1
            continue
        fi
    fi

    # PPS 满充 4.50V 退出后，适配器回落 5V；保持接管而不是 RELEASE_ALL。
    if [ "$pps_5v_mode" = "1" ]; then
        if [ "$g_vbus_mv" -gt 6000 ]; then
            log "PPS_5V vbus=$g_vbus_mv renegotiated -> normal"
            release_all
            sleep 1
            continue
        fi
        if [ "$g_vbat_mv" -ge 4560 ]; then
            vset $VOT/CHG_DISABLE/force_val 1
            vset $VOT/CHG_DISABLE/force_active 1
            log "PPS_5V full vbat=$g_vbat_mv -> CHG_DISABLE"
        else
            v5_target=$PPS_5V_MA
            v5_ceiling=$(derate_ceiling "$g_temp")
            [ "$v5_target" -gt "$v5_ceiling" ] && v5_target=$v5_ceiling
            write_5v_current "$v5_target"
        fi
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$PPS_5V_MA,PPS_5V"
        sleep 1
        continue
    fi

    enter5=0
    [ "$g_vbus_mv" -lt 6000 ] && enter5=1
    [ "$cap_valid" != "1" ] && enter5=1
    pps_full_eff=$PPS_FULL_VBAT
    [ "$g_temp" -ge 440 ] && pps_full_eff=$PPS_FULL_WARM_VBAT
    if [ "$engaged" = "1" ] && [ "$active_proto" = "8" ] && [ "$g_vbat_mv" -ge "$pps_full_eff" ] && [ "$enter5" = "1" ]; then
        v5_target=$PPS_5V_MA
        v5_ceiling=$(derate_ceiling "$g_temp")
        [ "$v5_target" -gt "$v5_ceiling" ] && v5_target=$v5_ceiling
        pps_5v_mode=1
        log "PPS_5V_TAKEOVER soc=$g_soc vbat=$g_vbat_mv vbus=$g_vbus_mv ibat=$g_ibat_ma target=$v5_target full=$pps_full_eff"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$v5_target,PPS_5V_ENTER"
        apply_forces
        write_5v_current "$v5_target"
        sleep 1
        continue
    fi

    case "$g_chgtype" in
        8|14|15) : ;;
        *)
            if [ "$engaged" = "1" ]; then
                log "unsupported protocol type=$g_chgtype -> release"
                release_all
            fi
            sleep 5
            continue
            ;;
    esac

    if [ "$cap_valid" != "1" ]; then
        if [ "$engaged" = "1" ]; then
            log "cap invalid -> release"
            release_all
        fi
        sleep 1
        continue
    fi

    if [ "$engaged" = "0" ] && [ "$dropped_to_5v" = "1" ] && v_high_ok && [ "$drop_count" -lt "$MAX_REENGAGE" ]; then
        log "RE-ENGAGE drop=$drop_count max=$MAX_REENGAGE type=$g_chgtype soc=$g_soc vbat=$g_vbat_mv"
        apply_forces
        set_cv_only
        set_initial_target
        pid_integral=0
        pid_last_error=0
        pid_last_ms=$(now_ms)
        write_current "$target_current"
        engaged=1
        active_proto=$g_chgtype
        cool_down_forced=1
        dropped_to_5v=0
        freeze_raise=0
        failsafe_hits=0
        last_reset_ms=$(now_ms)
        backoff_cnt=0
        last_timer_reset_ms=$(now_ms)
        timer_reset_count=0
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,REENGAGE"
    fi

    if [ "$engaged" = "0" ]; then
        if [ "$done_full" = "1" ]; then
            sleep 5
            continue
        fi
        if ! v_high_ok; then
            sleep 2
            continue
        fi
        if [ "$drop_count" -ge "$MAX_REENGAGE" ]; then
            log "drop limit reached $drop_count >= $MAX_REENGAGE, no engage"
            sleep 5
            continue
        fi
        apply_forces
        set_cv_only
        set_initial_target
        pid_integral=0
        pid_last_error=0
        pid_last_ms=$(now_ms)
        write_current "$target_current"
        engaged=1
        active_proto=$g_chgtype
        cool_down_forced=1
        term_hits=0
        dropped_to_5v=0
        saw_high_v=0
        freeze_raise=0
        failsafe_hits=0
        last_reset_ms=$(now_ms)
        reset_count=0
        backoff_cnt=0
        last_timer_reset_ms=$(now_ms)
        timer_reset_count=0
        log "ENGAGE type=$g_chgtype soc=$g_soc vbat=$g_vbat_mv ibat=$g_ibat_ma cap=$cap_current cv=$cv_only target=$target_current"
    fi

    set_cv_only

    if [ "$cv_only" = "1" ] && [ "$g_ibat_ma" -le 10 ]; then
        zero_ibat_hits=$((zero_ibat_hits + 1))
        if [ "$zero_ibat_hits" -ge 10 ]; then
            log "CV_ZERO ibat=$g_ibat_ma vbat=$g_vbat_mv target=$target_current"
            zero_ibat_hits=0
        fi
    else
        zero_ibat_hits=0
    fi

    if [ "$PSEUDO_MODE" = "timer" ]; then
        # v1.4.0-timer 实验：参考自动伪插拔的 timer reset。
        # 每 TIMER_RESET_INTERVAL 秒、SOC<TIMER_RESET_SOC、仅 UFCS/SVOOC，
        # 单节点 mmi 0 -> 2s -> 1；不拆协议、不改 target、不做 status 伪装。
        if [ "$TIMER_RESET_ENABLE" = "1" ] && [ "$engaged" = "1" ] && [ "$g_online" = "1" ] && [ "$done_full" = "0" ] && [ "$cv_only" = "0" ] && [ "$failsafe_latched" = "0" ] && [ "$g_vbat_mv" -lt $((SETPOINT - RESET_CC_MARGIN)) ] && v_high_ok && [ "$g_soc" -lt "$TIMER_RESET_SOC" ] && [ "$g_chgtype" != "8" ] && [ "$timer_reset_count" -lt "$TIMER_RESET_MAX" ]; then
            if [ $(( $(now_ms) - last_timer_reset_ms )) -ge $((TIMER_RESET_INTERVAL * 1000)) ]; then
                timer_reset
            fi
        fi
    elif [ "$PSEUDO_MODE" = "ladder" ]; then
        # 旧 ladder 逻辑：保留给 A/B 和回滚；默认 timer 模式不走这里。
        # pseudo-plug 是高功率 CC 阶梯重置，不是 anti-stall：
        # 充电器从一级掉到下一级（target 仍 >=90% cap，但 ibat <85% cap）时，
        # 短暂 disable 协议让适配器重新协商/恢复阶梯；最多 MAX_RESET 次。
        # 稳定 ICL 测量请设 RESET_ENABLE=0。
        if [ "$RESET_ENABLE" = "1" ] && [ "$engaged" = "1" ] && [ "$done_full" = "0" ] && [ "$g_vbat_mv" -lt $((SETPOINT - RESET_CC_MARGIN)) ] && v_high_ok && [ "$reset_count" -lt "$MAX_RESET" ]; then
            if [ $(( $(now_ms) - last_reset_ms )) -ge 30000 ]; then
                if [ "$target_current" -ge $((cap_current * 90 / 100)) ] && [ "$g_ibat_ma" -lt $((cap_current * 85 / 100)) ]; then
                    backoff_cnt=$((backoff_cnt + 1))
                else
                    backoff_cnt=0
                fi
            else
                backoff_cnt=0
            fi
            if [ "$backoff_cnt" -ge 3 ] || { [ "$g_chgtype" != "8" ] && [ "$target_current" -ge $((cap_current * 90 / 100)) ] && [ $(( $(now_ms) - last_reset_ms )) -ge $((RESET_INTERVAL * 1000)) ]; }; then
                if pseudo_plug; then
                    continue
                fi
                release_all
                sleep 2
                continue
            fi
        fi
    fi

    v_high_ok && saw_high_v=1

    if [ "$g_vbat_mv" -ge "$FAILSAFE" ]; then
        failsafe_hits=$((failsafe_hits + 1))
        target_current=$DERATE_FLOOR_MA
        if [ "$target_current" -gt "$cap_current" ]; then
            target_current=$cap_current
        fi
        write_current "$target_current"
        pid_integral=0
        freeze_raise=1
        log "FAILSAFE vbat=$g_vbat_mv hits=$failsafe_hits target=$target_current"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,FAILSAFE"
        if [ "$failsafe_hits" -ge "$FAILSAFE_HOLD_TICKS" ] && [ "$failsafe_latched" = "0" ]; then
            failsafe_latched=1
            vset $VOT/CHG_DISABLE/force_val 1
            vset $VOT/CHG_DISABLE/force_active 1
            log "FAILSAFE latch $failsafe_hits >= $FAILSAFE_HOLD_TICKS -> CHG_DISABLE (no release)"
        fi
        sleep 0.2
        continue
    else
        failsafe_hits=0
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

    if [ "$freeze_raise" = "1" ] && [ "$g_vbat_mv" -lt "$WARN_ZONE" ]; then
        freeze_raise=0
        log "unfreeze raise, vbat=$g_vbat_mv"
    fi

    drop_now=0
    if [ "$g_chgtype" = "8" ]; then
        [ "$g_vbus_mv" -lt 5500 ] && drop_now=1
    else
        [ "$g_vbus_mv" -lt 6000 ] && [ "$saw_high_v" = "1" ] && drop_now=1
    fi
    if [ "$drop_now" = "1" ] && [ "$dropped_to_5v" = "0" ]; then
        dropped_to_5v=1
        drop_count=$((drop_count + 1))
        log "BUS_DROP high->5V at type=$g_chgtype soc=$g_soc -> RELEASE_ALL"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,BUS_DROP"
        release_all
        sleep 2
        continue
    fi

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

    ceiling=$(derate_ceiling "$g_temp")
    if [ "$target_current" -gt "$ceiling" ]; then
        target_current=$ceiling
        write_current "$target_current"
        log "TEMP_DERATE t=$g_temp -> ceiling=$ceiling mA target=$target_current"
    fi

    if [ "$engaged" = "1" ] && [ "$cool_down_forced" = "0" ]; then
        cool_down_forced=1
        vset $VOT/COOL_DOWN/force_val 0
        vset $VOT/COOL_DOWN/force_active 1
    fi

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
        freeze_raise=1
        write_current "$target_current"
        log "EMERG vbat=$g_vbat_mv exceed=$exceed mV step=$step_pct percent -> $target_current"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,EMERG"
        sleep 0.5
        continue
    fi

    if [ "$g_chgtype" = "14" ]; then
        if [ "$cv_only" = "1" ]; then
            if [ "$g_ibat_ma" -lt "$target_current" ]; then
                target_current=$g_ibat_ma
            fi
            if [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$SETPOINT" ]; then
                target_current=300
            fi
            if [ "$target_current" -gt "$cap_current" ]; then
                target_current=$cap_current
            fi
            if [ "$target_current" -gt "$ceiling" ]; then
                target_current=$ceiling
            fi
        elif [ "$freeze_raise" = "1" ]; then
            :
        else
            target_current=$ceiling
            if [ "$target_current" -gt "$cap_current" ]; then
                target_current=$cap_current
            fi
        fi
        write_current "$target_current"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,SVOOC_DIRECT"
    else
        if [ "$error" -gt 0 ] && [ "$freeze_raise" = "0" ]; then
            pid_integral=$(awk -v i="$pid_integral" -v e="$error" -v dt="$dt_ms" 'BEGIN{printf "%d", i + e*dt/1000}')
            [ "$pid_integral" -gt $INTEGRAL_CLAMP ] && pid_integral=$INTEGRAL_CLAMP
            [ "$pid_integral" -lt -$INTEGRAL_CLAMP ] && pid_integral=-$INTEGRAL_CLAMP
        fi
        deriv=$(awk -v e="$error" -v l="$pid_last_error" -v dt="$dt_ms" 'BEGIN{printf "%d", (e-l)*10000/dt}')
        pid_last_error=$error
        adjust=$(awk -v kp="$KP" -v ki="$KI" -v kd="$KD" -v e="$error" -v i="$pid_integral" -v d="$deriv" 'BEGIN{p = kp*e + ki*i + kd*d; if (p > 1) p = 1; if (p < -1) p = -1; printf "%d", p}')
        [ "$g_vbat_mv" -gt "$SETPOINT" ] && [ "$adjust" -gt 0 ] && adjust=0
        [ "$g_vbat_mv" -lt "$SETPOINT" ] && [ "$adjust" -lt 0 ] && adjust=0
        if [ "$adjust" -gt 0 ]; then
            [ "$g_vbat_mv" -ge "$STOP_ZONE" ] && adjust=0
            if [ "$g_vbat_mv" -ge "$WARN_ZONE" ] && [ "$freeze_raise" = "0" ]; then
                warn_tick=$(( (warn_tick + 1) % 2 ))
                [ "$warn_tick" = "1" ] && adjust=0
            fi
            [ "$freeze_raise" = "1" ] && adjust=0
            [ "$cv_only" = "1" ] && adjust=0
        fi
        if [ "$adjust" != "0" ]; then
            target_current=$(( target_current * (100 + adjust) / 100 ))
            if [ "$cv_only" = "0" ] && [ "$target_current" -lt 500 ]; then
                target_current=500
            fi
            if [ "$target_current" -gt "$ceiling" ]; then
                target_current=$ceiling
            fi
            if [ "$target_current" -gt "$cap_current" ]; then
                target_current=$cap_current
            fi
            [ "$target_current" -lt 0 ] && target_current=0
            write_current "$target_current"
        fi
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,adj=$adjust err=$error int=$pid_integral"
    fi

    if [ "$g_vbat_mv" -ge "$STOP_ZONE" ]; then
        sleep 0.2
    elif [ "$g_vbat_mv" -ge "$WARN_ZONE" ]; then
        sleep 0.5
    else
        sleep 1
    fi
done
