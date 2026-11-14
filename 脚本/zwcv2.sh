#!/system/bin/sh
# =============================================================================
# zwcv2.sh v1.4.2-timer — 一加13 PJZ110 多协议用户态恒压控制器（timer reset）
#   UFCS(15) / PPS(8) / SVOOC(14)；动态 cap；主动 CV_ONLY；FAILSAFE 地板锁存。
#   控制节点：UFCS_CURR / PPS_CURR / VOOC_CURR+WIRED_FCC+WIRED_ICL
#   清理节点：上述 5 个 + COOL_DOWN/FV_MAX/GAUGE_UPDATE + 4 个 DISABLE = 12
#   UFCS_ENABLE=1 默认：UFCS 优先；=0：UFCS_DISABLE=1，PPS/SVOOC 由充电器选择。
#   功率自适应：按 min(adapter_power, cpa_power) 计算上限，受全局 CAP_MAX(默认12500, 500..13700)
#   及协议封顶约束：PPS<=PPS_CAP_MAX(5000)、UFCS<=9100、SVOOC<=SVOOC_MAX_MA(默认9500)。
#   UFCS/SVOOC 目标 4560mV；PPS 目标 PPS_SETPOINT=4480mV（<4500mV DT 回落点，已移除 PPS 5V）。
#   温控模型：<=50°C 走可定制折线降流；>=50°C(ENGAGE_MAX_TEMP=500) 释放全部节点并
#   置 lcf_enable=0 完整交还原厂，降至 <=ENGAGE_RESUME_TEMP(480) 后恢复接管。
#   FAILSAFE(4575mV)：电芯安全红线对全协议保持 4575mV，锁存优先级高于高温退出。
# =============================================================================

DRY_RUN=$DRY_RUN
[ -n "$DRY_RUN" ] || DRY_RUN=0
VOTABLE_DIV=$VOTABLE_DIV
[ -n "$VOTABLE_DIV" ] || VOTABLE_DIV=1
DEFAULT_VOTABLE_DIV=$VOTABLE_DIV

if [ -z "$MODDIR" ] || [ ! -f "$MODDIR/lib/common.sh" ]; then
    case "$0" in
        */*) _zdir=${0%/*} ;;
        *)   _zdir=. ;;
    esac
    _zdir=$(cd "$_zdir" 2>/dev/null && pwd)
    if [ -f "$_zdir/../lib/common.sh" ]; then
        MODDIR=$(cd "$_zdir/.." 2>/dev/null && pwd)
    elif [ -f "$_zdir/../产物/zwcv2_lcffix/lib/common.sh" ]; then
        MODDIR=$(cd "$_zdir/../产物/zwcv2_lcffix" 2>/dev/null && pwd)
    elif [ -f /data/adb/modules/zwcv2_lcffix/lib/common.sh ]; then
        MODDIR=/data/adb/modules/zwcv2_lcffix
    fi
fi
if [ -n "$MODDIR" ] && [ -f "$MODDIR/lib/common.sh" ]; then
    . "$MODDIR/lib/common.sh"
else
    echo "FATAL: missing lib/common.sh (MODDIR=$MODDIR)" >&2
    exit 1
fi

if [ -z "$CONF" ]; then
    if [ -n "$MODDIR" ] && [ -f "$MODDIR/zwcv1.conf" ]; then
        CONF="$MODDIR/zwcv1.conf"
    else
        CONF=/data/local/tmp/zwcv1.conf
    fi
fi
LOG_DIR=$LOG_DIR
[ -n "$LOG_DIR" ] || LOG_DIR=/data/local/tmp
mkdir -p "$LOG_DIR" 2>/dev/null
LOGCSV=$LOG_DIR/zwcv2-run-$(date +%s).csv

INTEGRAL_CLAMP=200
MAX_STEP_EMERG_PCT=8

pid_integral=0
pid_last_error=0
pid_last_ms=0
svooc_pid_ms=0
target_current=0
freeze_raise=0
engaged=0
active_proto=0
term_hits=0
dropped_to_5v=0
warn_tick=0
saw_high_v=0
done_full=0
fetch_fail=0
drop_count=0
drop_limit_logged=0
last_timer_reset_ms=0
timer_reset_count=0
renegotiate_until_ms=0
cap_current=0
cap_valid=0
cv_only=0
failsafe_hits=0
failsafe_latched=0
zero_ibat_hits=0
write_fail=0
last_chgtype=0
ufcs_last=""
svooc_cv_last=""
svooc_unlock_last=""
svooc_max_last=""
fv_last=""
gauge_last=""
preset_override=0
lcf_missing_logged=0
high_temp_hold=0
high_temp_logged=0

eff_setpoint=4560
eff_warn=4500
eff_stop=4530
eff_volt_max=4565
eff_hard_red=4570
eff_vbat_cv_only=4560

now_ms() {
    local s
    s=$(date +%s%3N 2>/dev/null)
    case "$s" in *N*|"") echo $(( $(date +%s) * 1000 )) ;; *) echo "$s" ;; esac
}

log() { echo "[$(date +%H:%M:%S)] $*"; }
csv() { echo "$*" >> "$LOGCSV"; }

fetch() {
    local _b_bsoc _b_stemp _b_rest
    read_battery_log || return 1
    IFS='|' read -r g_vbat_mv g_ibat_ma g_soc _b_bsoc g_temp _b_stemp g_online g_chgtype g_vbus_mv _b_rest <<EOF
$_blog
EOF
    read_num_val "$ADP"; g_adapter_power=$_rv
    read_num_val "$CPA"; g_cpa_power=$_rv
    g_ibat_ma=${g_ibat_ma#-}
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

check_nodes() {
    local v miss=0
    for v in $VOT_NODES; do
        [ -e "$VOT/$v/force_active" ] || { log "NODE_MISSING $v/force_active"; miss=1; }
        [ -e "$VOT/$v/force_val" ] || { log "NODE_MISSING $v/force_val"; miss=1; }
    done
    return $miss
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
    cap_from_power "$p"
    cap=$_cap
    case "$g_chgtype" in
        8)
            [ "$cap" -gt "$CAP_MAX" ] && cap=$CAP_MAX
            [ "$cap" -gt "$PPS_CAP_MAX" ] && cap=$PPS_CAP_MAX
            ;;
        15)
            [ "$cap" -gt "$CAP_MAX" ] && cap=$CAP_MAX
            [ "$cap" -gt 9100 ] && cap=9100
            ;;
        14)
            [ "$cap" -gt "$CAP_MAX" ] && cap=$CAP_MAX
            [ "$cap" -gt "$SVOOC_MAX_MA" ] && cap=$SVOOC_MAX_MA
            ;;
        *)
            [ "$cap" -gt "$CAP_MAX" ] && cap=$CAP_MAX
            ;;
    esac
    if [ "$cap" -le 0 ]; then
        cap_current=0
        cap_valid=0
        return 1
    fi
    if [ "$cap" -ne "$cap_current" ]; then
        log "CAP proto=$g_chgtype power=$p mW -> $cap mA"
    fi
    cap_current=$cap
    cap_valid=1
    return 0
}

compute_eff_thresholds() {
    if [ "$g_chgtype" = "8" ]; then
        eff_setpoint=$PPS_SETPOINT
        [ "$eff_setpoint" -gt "$SETPOINT" ] && eff_setpoint=$SETPOINT
        eff_warn=$((eff_setpoint - 35))
        [ "$eff_warn" -gt "$WARN_ZONE" ] && eff_warn=$WARN_ZONE
        eff_stop=$((eff_setpoint - 15))
        [ "$eff_stop" -gt "$STOP_ZONE" ] && eff_stop=$STOP_ZONE
        eff_volt_max=$((eff_setpoint + 5))
        [ "$eff_volt_max" -gt "$VOLT_MAX" ] && eff_volt_max=$VOLT_MAX
        eff_hard_red=$((eff_setpoint + 10))
        [ "$eff_hard_red" -gt "$HARD_RED" ] && eff_hard_red=$HARD_RED
        eff_vbat_cv_only=$VBAT_CV_ONLY
        [ "$eff_vbat_cv_only" -gt "$eff_setpoint" ] && eff_vbat_cv_only=$eff_setpoint
    else
        eff_setpoint=$SETPOINT
        eff_warn=$WARN_ZONE
        eff_stop=$STOP_ZONE
        eff_volt_max=$VOLT_MAX
        eff_hard_red=$HARD_RED
        eff_vbat_cv_only=$VBAT_CV_ONLY
    fi
}

apply_ufcs_switch() {
    if [ "$UFCS_ENABLE" = "1" ]; then
        set_disable_node UFCS_DISABLE 0 || true
    else
        set_disable_node UFCS_DISABLE 1 || true
    fi
    set_disable_node PPS_DISABLE 0 || true
    set_disable_node VOOC_DISABLE 0 || true
    if [ "$SVOOC_CURVE_UNLOCK" = "1" ] && [ "$high_temp_hold" = "0" ]; then
        lcf_set svooc_curve_soc0 1 || true
    else
        lcf_set svooc_curve_soc0 0 || true
    fi
}

apply_forces() {
    vset $VOT/COOL_DOWN/force_val 0 || write_fail=1
    vset $VOT/COOL_DOWN/force_active 1 || write_fail=1
    vset $VOT/FV_MAX/force_val "$FV_TARGET" || write_fail=1
    vset $VOT/FV_MAX/force_active 1 || write_fail=1
    vset $VOT/GAUGE_UPDATE/force_val "$GAUGE_RATE" || write_fail=1
    vset $VOT/GAUGE_UPDATE/force_active 1 || write_fail=1
    apply_ufcs_switch
}

release_all() {
    log "RELEASE_ALL forces"
    clear_all_forces
    engaged=0
    cv_only=0
    failsafe_hits=0
    failsafe_latched=0
    zero_ibat_hits=0
    write_fail=0
    last_chgtype=0
    active_proto=0
    drop_limit_logged=0
    svooc_pid_ms=0
    saw_high_v=0
    renegotiate_until_ms=0
}

write_current() {
    local val=$1 raw_val ok=1
    [ "$val" -lt 0 ] && val=0
    if [ "$cap_current" -gt 0 ] && [ "$val" -gt "$cap_current" ]; then
        val=$cap_current
    fi
    raw_val=$val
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
            if [ "$SVOOC_CV_ENABLE" = "1" ]; then
                lcf_set svooc_curr_ma "$raw_val" || true
            else
                lcf_set svooc_curr_ma 0 || true
            fi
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

derate_ceiling() {
    local t=$1 cap=${2:-$cap_current}
    derate_ceiling_calc "$t" "$cap" "$CAP_MAX" "$TEMP_DERATE_TLO" "$TEMP_DERATE_TMID" "$TEMP_DERATE_THI" "$DERATE_I_STAR" "$DERATE_FLOOR_MA"
    echo "$_ceil"
}

# PPS 的 vbus 跟随 2×vbat（低 SOC 只有 7–8V）；UFCS/SVOOC 为 ~9–11V。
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
    if [ "$g_soc" -ge "$SOC_CV_ONLY" ] || [ "$g_vbat_mv" -ge "$eff_vbat_cv_only" ]; then
        cv_only=1
        if [ "$engaged" = "1" ]; then
            if [ "$target_current" -gt "$g_ibat_ma" ]; then
                if [ "$g_chgtype" = "14" ] && [ "$SVOOC_CV_ENABLE" = "1" ]; then
                    target_current=$(( (g_ibat_ma / SVOOC_STEP_MA) * SVOOC_STEP_MA ))
                else
                    target_current=$g_ibat_ma
                fi
            fi
            if [ "$target_current" -gt "$cap_current" ]; then
                target_current=$cap_current
            fi
            if [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$eff_setpoint" ]; then
                target_current=300
            fi
            write_current "$target_current"
            svooc_pid_ms=$(now_ms)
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
    derate_ceiling_calc "$g_temp" "$cap_current" "$CAP_MAX" "$TEMP_DERATE_TLO" "$TEMP_DERATE_TMID" "$TEMP_DERATE_THI" "$DERATE_I_STAR" "$DERATE_FLOOR_MA"
    ceiling=$_ceil
    if [ "$g_chgtype" = "14" ] && [ "$SVOOC_CV_ENABLE" = "0" ]; then
        if [ "$cv_only" = "0" ]; then
            target_current=$ceiling
        else
            target_current=$g_ibat_ma
            [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$eff_setpoint" ] && target_current=300
        fi
    else
        target_current=$g_ibat_ma
        if [ "$g_chgtype" = "14" ]; then
            target_current=$(( (target_current / SVOOC_STEP_MA) * SVOOC_STEP_MA ))
        fi
        [ "$cv_only" = "0" ] && [ "$target_current" -lt 1200 ] && target_current=1200
        [ "$cv_only" = "1" ] && [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$eff_setpoint" ] && target_current=300
    fi
    [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
    [ "$target_current" -gt "$ceiling" ] && target_current=$ceiling
    [ "$target_current" -lt 0 ] && target_current=0
}

# Shared PID step: pid_step <dt_ms> <mode: svooc|pct> -> updates target_current, sets _pid_adjust & _pid_write
pid_step() {
    local dt_s=$1 mode=$2 deriv p adjust next_curr
    _pid_adjust=0
    _pid_write=0
    [ "$dt_s" -le 0 ] && dt_s=1
    if [ "$error" -gt 0 ] && [ "$freeze_raise" = "0" ]; then
        pid_integral=$(( pid_integral + error * dt_s / 1000 ))
        [ "$pid_integral" -gt "$INTEGRAL_CLAMP" ] && pid_integral=$INTEGRAL_CLAMP
        [ "$pid_integral" -lt "-$INTEGRAL_CLAMP" ] && pid_integral=-$INTEGRAL_CLAMP
    fi
    deriv=$(( (error - pid_last_error) * 10000 / dt_s ))
    pid_last_error=$error
    p=$(( KP * error + KI * pid_integral + KD * deriv ))
    adjust=0
    [ "$p" -gt 0 ] && adjust=1
    [ "$p" -lt 0 ] && adjust=-1
    [ "$g_vbat_mv" -gt "$eff_setpoint" ] && [ "$adjust" -gt 0 ] && adjust=0
    [ "$g_vbat_mv" -lt "$eff_setpoint" ] && [ "$adjust" -lt 0 ] && adjust=0
    if [ "$adjust" -gt 0 ]; then
        [ "$g_vbat_mv" -ge "$eff_stop" ] && adjust=0
        if [ "$g_vbat_mv" -ge "$eff_warn" ] && [ "$freeze_raise" = "0" ]; then
            warn_tick=$(( (warn_tick + 1) % 2 ))
            [ "$warn_tick" = "1" ] && adjust=0
        fi
        [ "$freeze_raise" = "1" ] && adjust=0
        [ "$cv_only" = "1" ] && adjust=0
    fi
    _pid_adjust=$adjust
    if [ "$cv_only" = "1" ] && [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$eff_setpoint" ] && [ "$adjust" = "0" ]; then
        target_current=300
        [ "$target_current" -gt "$ceiling" ] && target_current=$ceiling
        [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
        _pid_write=1
        return 0
    elif [ "$adjust" != "0" ]; then
        if [ "$mode" = "svooc" ]; then
            if [ "$adjust" -gt 0 ]; then
                next_curr=$(( target_current + SVOOC_STEP_MA ))
                if [ ! -w "$LCF_PARAM_DIR/svooc_curr_ma" ] && [ "$next_curr" -gt 7300 ] && [ "$next_curr" -le 7500 ]; then
                    next_curr=7600
                fi
            else
                next_curr=$(( target_current - SVOOC_STEP_MA ))
            fi
        else
            next_curr=$(( target_current * (100 + adjust) / 100 ))
            [ "$adjust" -gt 0 ] && [ "$next_curr" -le "$target_current" ] && next_curr=$((target_current + 1))
            [ "$adjust" -lt 0 ] && [ "$next_curr" -ge "$target_current" ] && [ "$target_current" -gt 0 ] && next_curr=$((target_current - 1))
        fi
        target_current=$next_curr
        if [ "$cv_only" = "0" ] && [ "$target_current" -lt 500 ]; then
            target_current=500
        elif [ "$cv_only" = "1" ] && [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$eff_setpoint" ]; then
            target_current=300
        fi
        [ "$target_current" -gt "$ceiling" ] && target_current=$ceiling
        [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
        [ "$target_current" -lt 0 ] && target_current=0
        _pid_write=1
    fi
}

timer_reset() {
    local pulse_s poll=0 renego_ok=0
    log "TIMER_RESET #$((timer_reset_count+1)) start type=$g_chgtype soc=$g_soc vbat=$g_vbat_mv ibat=$g_ibat_ma vbus=$g_vbus_mv"
    csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,TIMER_START"
    if ! vset "$MMI" 0; then
        log "TIMER_RESET write0 failed"
        last_timer_reset_ms=$(now_ms)
        mmi_restore
        return 1
    fi
    pulse_s=$((TIMER_RESET_PULSE_MS / 1000))
    [ "$pulse_s" -lt 1 ] && pulse_s=2
    if [ "$DRY_RUN" != "1" ]; then
        sleep "$pulse_s"
    fi
    if ! mmi_restore; then
        log "TIMER_RESET write1 failed -> retry"
        if ! mmi_restore; then
            log "TIMER_RESET write1 retry failed -> write_fail"
            write_fail=1
            return 1
        fi
    fi
    timer_reset_count=$((timer_reset_count + 1))
    last_timer_reset_ms=$(now_ms)
    saw_high_v=0
    renegotiate_until_ms=$((last_timer_reset_ms + 15000))
    if [ "$DRY_RUN" != "1" ]; then
        while [ "$poll" -lt 12 ]; do
            sleep 1
            poll=$((poll + 1))
            if fetch; then
                [ "$g_online" = "0" ] && break
                case "$g_chgtype" in
                    8|14|15)
                        if v_high_ok; then
                            renego_ok=1
                            saw_high_v=1
                            renegotiate_until_ms=0
                            break
                        fi
                        ;;
                esac
            fi
        done
    else
        renego_ok=1
        renegotiate_until_ms=0
    fi
    if [ "$renego_ok" = "0" ] && [ "$g_online" = "1" ]; then
        renegotiate_until_ms=$(( $(now_ms) + 8000 ))
    fi
    last_timer_reset_ms=$(now_ms)
    log "TIMER_RESET done pulse=${pulse_s}s poll=${poll}s renego=$renego_ok count=$timer_reset_count vbus=$g_vbus_mv type=$g_chgtype"
    csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,TIMER_DONE"
    return 0
}

cleanup_done=0
cleanup() {
    [ "$cleanup_done" = "1" ] && return 0
    cleanup_done=1
    log "CLEANUP"
    release_all
    mmi_restore
    if [ "$high_temp_hold" = "1" ]; then
        lcf_set lcf_enable 1 || true
        high_temp_hold=0
    fi
}
trap 'cleanup; exit 0' INT TERM HUP
trap cleanup EXIT

enforce_ufcs_failclosed() {
    if [ "$UFCS_ENABLE" = "0" ] && [ "$high_temp_hold" = "0" ]; then
        if ! lcffix_armed; then
            if [ "$lcf_missing_logged" = "0" ]; then
                log "LCFFIX_MISSING fail-closed -> UFCS_ENABLE=1"
                lcf_missing_logged=1
            fi
            UFCS_ENABLE=1
        else
            lcf_missing_logged=0
        fi
    elif [ "$UFCS_ENABLE" != "0" ]; then
        lcf_missing_logged=0
    fi
}

load_conf() {
    conf_parse_file "$CONF"
    preset_override=$PRESET_OVERRIDE
    enforce_ufcs_failclosed
}

load_conf
ufcs_last=$UFCS_ENABLE
svooc_cv_last=$SVOOC_CV_ENABLE
svooc_unlock_last=$SVOOC_CURVE_UNLOCK
svooc_max_last=$SVOOC_MAX_MA
fv_last=$FV_TARGET
gauge_last=$GAUGE_RATE
lcf_set svooc_max_ma "$SVOOC_MAX_MA" || true

if ! check_nodes; then
    log "NODE_CHECK failed -> exit"
    exit 1
fi

log "zwcv2 v1.4.2-timer start DRY_RUN=$DRY_RUN setpoint=$SETPOINT pps_sp=$PPS_SETPOINT fv=$FV_TARGET red=$HARD_RED failsafe=$FAILSAFE hold=$FAILSAFE_HOLD_TICKS max_temp=$ENGAGE_MAX_TEMP resume_temp=$ENGAGE_RESUME_TEMP cv_soc=$SOC_CV_ONLY cv_vbat=$VBAT_CV_ONLY ufcs=$UFCS_ENABLE cap_max=$CAP_MAX pps_cap=$PPS_CAP_MAX svooc_cv=$SVOOC_CV_ENABLE svooc_unlock=$SVOOC_CURVE_UNLOCK svooc_max=$SVOOC_MAX_MA svooc_int_ms=$SVOOC_PID_INTERVAL_MS svooc_step=$SVOOC_STEP_MA div=$VOTABLE_DIV"
echo "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note" > "$LOGCSV"
csv "$(date +%s.%N),init,,,,,,,,start"

log "STARTUP_CLEANUP stale forces"
release_all
mmi_restore
apply_ufcs_switch
log "UFCS_ENABLE=$UFCS_ENABLE (replug required after change)"

while true; do
    load_conf
    if [ "$UFCS_ENABLE" != "$ufcs_last" ]; then
        ufcs_last=$UFCS_ENABLE
        if [ "$high_temp_hold" = "0" ]; then
            apply_ufcs_switch
            log "UFCS_ENABLE=$UFCS_ENABLE changed -> replug required"
        else
            log "UFCS_ENABLE=$UFCS_ENABLE changed during high_temp_hold (deferred)"
        fi
    fi
    if [ "$SVOOC_CURVE_UNLOCK" != "$svooc_unlock_last" ]; then
        svooc_unlock_last=$SVOOC_CURVE_UNLOCK
        if [ "$high_temp_hold" = "0" ]; then
            apply_ufcs_switch
        fi
        log "SVOOC_CURVE_UNLOCK=$SVOOC_CURVE_UNLOCK changed"
    fi
    if [ "$SVOOC_CV_ENABLE" != "$svooc_cv_last" ]; then
        svooc_cv_last=$SVOOC_CV_ENABLE
        if [ "$SVOOC_CV_ENABLE" = "0" ]; then
            lcf_set svooc_curr_ma 0 || true
        else
            svooc_pid_ms=$(now_ms)
        fi
        log "SVOOC_CV_ENABLE=$SVOOC_CV_ENABLE changed"
    fi
    if [ "$SVOOC_MAX_MA" != "$svooc_max_last" ]; then
        svooc_max_last=$SVOOC_MAX_MA
        lcf_set svooc_max_ma "$SVOOC_MAX_MA" || true
        log "SVOOC_MAX_MA=$SVOOC_MAX_MA synced"
    fi
    if [ "$FV_TARGET" != "$fv_last" ]; then
        fv_last=$FV_TARGET
        if [ "$engaged" = "1" ]; then
            vset $VOT/FV_MAX/force_val "$FV_TARGET" || write_fail=1
            vset $VOT/FV_MAX/force_active 1 || write_fail=1
            log "FV_TARGET=$FV_TARGET hot-applied"
        fi
    fi
    if [ "$GAUGE_RATE" != "$gauge_last" ]; then
        gauge_last=$GAUGE_RATE
        if [ "$engaged" = "1" ]; then
            vset $VOT/GAUGE_UPDATE/force_val "$GAUGE_RATE" || write_fail=1
            vset $VOT/GAUGE_UPDATE/force_active 1 || write_fail=1
            log "GAUGE_RATE=$GAUGE_RATE hot-applied"
        fi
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
    compute_eff_thresholds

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

    if [ "$done_full" = "1" ]; then
        sleep 5
        continue
    fi

    now=$(now_ms)
    if [ "$engaged" = "1" ] && [ "$now" -lt "$renegotiate_until_ms" ]; then
        case "$g_chgtype" in
            8|14|15)
                if [ "$cap_valid" != "1" ]; then
                    sleep 1
                    continue
                fi
                ;;
            *)
                sleep 1
                continue
                ;;
        esac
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
                lcf_set svooc_curr_ma 0 || true
                svooc_pid_ms=$(now_ms)
                ;;
        esac
        log "PROTO_SWITCH $last_chgtype -> $g_chgtype; old CURR cleared"
        last_chgtype=$g_chgtype
        if [ "$engaged" = "1" ]; then
            active_proto=$g_chgtype
            case "$g_chgtype" in
                8|14|15)
                    [ "$cap_valid" = "1" ] && { write_current "$target_current" || continue; }
                    ;;
            esac
        fi
    fi

    if [ "$failsafe_latched" = "1" ]; then
        if [ "$g_vbat_mv" -lt "$FAILSAFE_RECOVER_MV" ]; then
            vset $VOT/CHG_DISABLE/force_val 0
            vset $VOT/CHG_DISABLE/force_active 0
            failsafe_latched=0
            failsafe_hits=0
            freeze_raise=0
            pid_last_ms=$(now_ms)
            log "FAILSAFE recover vbat=$g_vbat_mv"
        else
            vset $VOT/CHG_DISABLE/force_val 1
            vset $VOT/CHG_DISABLE/force_active 1
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,FAILSAFE_HOLD"
            sleep 1
            continue
        fi
    fi

    if [ "$g_temp" -ge "$ENGAGE_MAX_TEMP" ]; then
        if [ "$engaged" = "1" ]; then
            log "HIGH_TEMP_RELEASE temp=$g_temp >= $ENGAGE_MAX_TEMP (proto=$active_proto) -> stock"
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,HIGH_TEMP_RELEASE"
            release_all
            high_temp_hold=1
            lcf_set lcf_enable 0 || true
            high_temp_logged=1
        elif [ "$high_temp_logged" = "0" ]; then
            log "HIGH_TEMP_HOLD temp=$g_temp >= $ENGAGE_MAX_TEMP -> wait <= $ENGAGE_RESUME_TEMP"
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,HIGH_TEMP_HOLD"
            release_all
            high_temp_hold=1
            lcf_set lcf_enable 0 || true
            high_temp_logged=1
        fi
        high_temp_hold=1
        sleep 5
        continue
    elif [ "$high_temp_hold" = "1" ]; then
        if [ "$g_temp" -le "$ENGAGE_RESUME_TEMP" ]; then
            high_temp_hold=0
            high_temp_logged=0
            lcf_set lcf_enable 1 || true
            enforce_ufcs_failclosed
            apply_ufcs_switch
            log "HIGH_TEMP_RESUME temp=$g_temp <= $ENGAGE_RESUME_TEMP"
        else
            if [ "$engaged" = "1" ]; then
                release_all
                lcf_set lcf_enable 0 || true
            fi
            sleep 5
            continue
        fi
    fi

    case "$g_chgtype" in
        8|14|15) : ;;
        *)
            if [ "$engaged" = "1" ]; then
                log "unsupported protocol type=$g_chgtype -> release"
                release_all
                apply_ufcs_switch
            fi
            sleep 5
            continue
            ;;
    esac

    if [ "$cap_valid" != "1" ]; then
        if [ "$engaged" = "1" ]; then
            log "cap invalid -> release"
            release_all
            apply_ufcs_switch
        fi
        sleep 1
        continue
    fi

    if [ "$engaged" = "0" ]; then
        if ! v_high_ok; then
            sleep 2
            continue
        fi
        if [ "$drop_count" -ge "$MAX_REENGAGE" ]; then
            if [ "$drop_limit_logged" = "0" ]; then
                log "drop limit reached $drop_count >= $MAX_REENGAGE, no engage"
                drop_limit_logged=1
            fi
            sleep 5
            continue
        fi
        apply_forces
        set_cv_only
        set_initial_target
        pid_integral=0
        pid_last_error=0
        pid_last_ms=$(now_ms)
        svooc_pid_ms=$pid_last_ms
        write_current "$target_current" || continue
        engaged=1
        active_proto=$g_chgtype
        term_hits=0
        saw_high_v=0
        freeze_raise=0
        failsafe_hits=0
        last_timer_reset_ms=$pid_last_ms
        if [ "$dropped_to_5v" = "1" ]; then
            dropped_to_5v=0
            log "RE-ENGAGE drop=$drop_count max=$MAX_REENGAGE type=$g_chgtype soc=$g_soc vbat=$g_vbat_mv target=$target_current"
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,REENGAGE"
        else
            log "ENGAGE type=$g_chgtype soc=$g_soc vbat=$g_vbat_mv ibat=$g_ibat_ma cap=$cap_current sp=$eff_setpoint cv=$cv_only target=$target_current"
        fi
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

    # timer reset：每 TIMER_RESET_INTERVAL 秒、SOC<TIMER_RESET_SOC、仅 UFCS/SVOOC，
    # mmi_charging_enable 0 -> pulse -> 1 后等待快速充电恢复，不误记 BUS_DROP。
    if [ "$TIMER_RESET_ENABLE" = "1" ] && [ "$engaged" = "1" ] && [ "$g_online" = "1" ] && [ "$done_full" = "0" ] && [ "$cv_only" = "0" ] && [ "$failsafe_latched" = "0" ] && [ "$g_vbat_mv" -lt $((eff_setpoint - TIMER_RESET_VBAT_MARGIN)) ] && v_high_ok && [ "$g_soc" -lt "$TIMER_RESET_SOC" ] && [ "$g_chgtype" != "8" ] && [ "$timer_reset_count" -lt "$TIMER_RESET_MAX" ]; then
        if [ $(( $(now_ms) - last_timer_reset_ms )) -ge $((TIMER_RESET_INTERVAL * 1000)) ]; then
            timer_reset
            pid_last_ms=$(now_ms)
            svooc_pid_ms=$pid_last_ms
            continue
        fi
    fi

    v_high_ok && saw_high_v=1

    # FAILSAFE 对全协议保持电芯安全红线 $FAILSAFE(4575mV)，不降档到 PPS_SETPOINT。
    if [ "$g_vbat_mv" -ge "$FAILSAFE" ]; then
        failsafe_hits=$((failsafe_hits + 1))
        [ "$target_current" -gt "$DERATE_FLOOR_MA" ] && target_current=$DERATE_FLOOR_MA
        [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
        write_current "$target_current" || continue
        pid_integral=0
        freeze_raise=1
        svooc_pid_ms=$(now_ms)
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

    derate_ceiling_calc "$g_temp" "$cap_current" "$CAP_MAX" "$TEMP_DERATE_TLO" "$TEMP_DERATE_TMID" "$TEMP_DERATE_THI" "$DERATE_I_STAR" "$DERATE_FLOOR_MA"
    ceiling=$_ceil

    if [ "$g_vbat_mv" -ge "$eff_hard_red" ]; then
        next_curr=$(( target_current * (100 - MAX_STEP_EMERG_PCT) / 100 ))
        [ "$next_curr" -ge "$target_current" ] && [ "$target_current" -gt 0 ] && next_curr=$((target_current - 1))
        target_current=$next_curr
        [ "$target_current" -gt "$ceiling" ] && target_current=$ceiling
        [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
        [ "$target_current" -lt 0 ] && target_current=0
        write_current "$target_current" || continue
        pid_integral=0
        freeze_raise=1
        svooc_pid_ms=$(now_ms)
        log "HARD_RED vbat=$g_vbat_mv red=$eff_hard_red -> target=$target_current (raise frozen)"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,HARD_RED"
        sleep 0.5
        continue
    fi

    if [ "$freeze_raise" = "1" ] && [ "$g_vbat_mv" -lt "$eff_warn" ]; then
        freeze_raise=0
        log "unfreeze raise, vbat=$g_vbat_mv"
    fi

    now=$(now_ms)
    drop_now=0
    if [ "$now" -ge "$renegotiate_until_ms" ]; then
        if [ "$g_chgtype" = "8" ]; then
            [ "$g_vbus_mv" -lt 5500 ] && drop_now=1
        else
            [ "$g_vbus_mv" -lt 6000 ] && [ "$saw_high_v" = "1" ] && drop_now=1
        fi
    fi
    if [ "$drop_now" = "1" ] && [ "$dropped_to_5v" = "0" ]; then
        dropped_to_5v=1
        drop_count=$((drop_count + 1))
        log "BUS_DROP high->5V at type=$g_chgtype soc=$g_soc vbus=$g_vbus_mv -> RELEASE_ALL"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,BUS_DROP"
        release_all
        apply_ufcs_switch
        sleep 2
        continue
    fi

    if [ "$g_soc" -ge "$TERM_SOC" ] && [ "$g_ibat_ma" -le "$TERM_CURR" ]; then
        term_hits=$((term_hits + 1))
        if [ "$term_hits" -ge "$TERM_COUNT" ]; then
            log "TERMINATE soc=$g_soc ibat=$g_ibat_ma -> release all"
            done_full=1
            release_all
            apply_ufcs_switch
            continue
        fi
    else
        term_hits=0
    fi

    if [ "$target_current" -gt "$ceiling" ]; then
        target_current=$ceiling
        write_current "$target_current" || continue
        svooc_pid_ms=$(now_ms)
        log "TEMP_DERATE t=$g_temp -> ceiling=$ceiling mA target=$target_current"
    fi

    now=$(now_ms)
    dt_ms=$(( now - pid_last_ms ))
    [ "$dt_ms" -le 0 ] && dt_ms=1
    pid_last_ms=$now
    error=$(( eff_setpoint - g_vbat_mv ))

    if [ "$g_vbat_mv" -gt "$eff_volt_max" ]; then
        exceed=$(( g_vbat_mv - eff_volt_max ))
        step_pct=$(( 1 + exceed / 3 ))
        [ "$step_pct" -lt 1 ] && step_pct=1
        [ "$step_pct" -gt 8 ] && step_pct=8
        next_curr=$(( target_current * (100 - step_pct) / 100 ))
        [ "$next_curr" -ge "$target_current" ] && [ "$target_current" -gt 0 ] && next_curr=$((target_current - 1))
        target_current=$next_curr
        [ "$target_current" -lt 0 ] && target_current=0
        pid_integral=0
        freeze_raise=1
        svooc_pid_ms=$now
        write_current "$target_current" || continue
        log "EMERG vbat=$g_vbat_mv vmax=$eff_volt_max exceed=$exceed mV step=$step_pct percent -> $target_current"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,EMERG"
        sleep 0.5
        continue
    fi

    if [ "$g_chgtype" = "14" ]; then
        if [ "$SVOOC_CV_ENABLE" = "1" ]; then
            if [ "$target_current" -gt "$cap_current" ]; then
                target_current=$cap_current
                write_current "$target_current" || continue
                svooc_pid_ms=$now
            fi
            svooc_dt_ms=$(( now - svooc_pid_ms ))
            if [ "$svooc_dt_ms" -ge "$SVOOC_PID_INTERVAL_MS" ]; then
                [ "$svooc_dt_ms" -le 0 ] && svooc_dt_ms=1
                svooc_pid_ms=$now
                pid_step "$svooc_dt_ms" svooc
                if [ "$_pid_write" = "1" ]; then
                    write_current "$target_current" || continue
                fi
                csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,svooc_adj=$_pid_adjust err=$error int=$pid_integral"
            else
                csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,SVOOC_HOLD dt=$svooc_dt_ms"
            fi
        else
            if [ "$cv_only" = "1" ]; then
                [ "$g_ibat_ma" -lt "$target_current" ] && target_current=$g_ibat_ma
                [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$eff_setpoint" ] && target_current=300
                [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
                [ "$target_current" -gt "$ceiling" ] && target_current=$ceiling
            elif [ "$freeze_raise" = "0" ]; then
                target_current=$ceiling
                [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
            fi
            write_current "$target_current" || continue
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,SVOOC_DIRECT"
        fi
    else
        pid_step "$dt_ms" pct
        if [ "$_pid_write" = "1" ]; then
            write_current "$target_current" || continue
        fi
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,adj=$_pid_adjust err=$error int=$pid_integral"
    fi

    if [ "$g_vbat_mv" -ge "$eff_stop" ]; then
        sleep 0.2
    elif [ "$g_vbat_mv" -ge "$eff_warn" ]; then
        sleep 0.5
    else
        sleep 1
    fi
done
