#!/system/bin/sh
# =============================================================================
# zwcv2.sh v1.4.2-timer — 一加13 PJZ110 非 SVOOC 多协议用户态恒压控制器（timer reset）
#   UFCS(15) / PPS(8) 恒压控流；动态 cap；主动 CV_ONLY；FAILSAFE 地板锁存；SVOOC(14) 旁路交还原厂。
#   控制节点：UFCS_CURR / PPS_CURR（外加 COOL_DOWN/FV_MAX/GAUGE_UPDATE/UFCS_DISABLE/VOOC_DISABLE/PPS_DISABLE/CHG_DISABLE）
#   清理节点：9 个模块活动节点 (VOT_NODES) + 3 个原厂交接防御清理节点 (STOCK_HANDOVER_NODES)
#   协议开关：UFCS_ENABLE / VOOC_ENABLE / PPS_ENABLE（均默认 1，不可同时为 0；禁用对应置 *_DISABLE=1，
#   需物理重新拔插生效；模块仅对 UFCS(15) 与 PPS(8) 调流，SVOOC(14) 开启时仍旁路交还原厂控制）。
#   功率自适应：按 min(adapter_power, cpa_power) 计算上限，受全局 CAP_MAX(默认12500, 500..13700)
#   及协议封顶约束：PPS<=PPS_CAP_MAX(5000)、UFCS 原厂 100W DTBO 下封顶 9100（150W DTBO 下 <=UFCS_CAP_MAX=13700）。
#   UFCS 目标 4560mV；PPS 目标 PPS_SETPOINT=4480mV（<4500mV DT 回落点，已移除 PPS 5V）。
#   温控模型：<=50°C 走可定制折线降流；>=50°C(ENGAGE_MAX_TEMP=500) 释放全部节点、置位 $HT_HOLD_FILE 并
#   置 lcf_enable=0 完整交还原厂（高温退出/重启均保持挂起），降至 <=ENGAGE_RESUME_TEMP(480) 后恢复接管。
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
cv_unlock_hits=0
failsafe_hits=0
failsafe_latched=0
zero_ibat_hits=0
write_fail=0
last_chgtype=0
ufcs_last=""
vooc_last=""
pps_last=""
fv_last=""
gauge_last=""
proto_safety_logged=0
high_temp_hold=0
full_hook_on=0
ladder_hook_on=0
LADDER_MV=4570
LADDER_VBAT_SHIFT=40      # 非末档行 target_vbat 上移（4490->4530）
LADDER_IBUS_FLOOR=0       # 非末档行最小电流（0=不改）
# ---- APDO 自适应（默认关闭；方案待定）----
# APDO_AUTO=0：不做任何自动降档/学习；只认 APDO_LEARN_FILE 里人工 pin 的值
# APDO_AUTO=1：启用"深度塌陷单拍退档"（会话内生效，不落盘）
APDO_AUTO=0
apdo_cap=0                 # 本次会话动态电流上限；0=不钳制
apdo_hits=0                # 连续异常 tick
apdo_backoffs=0            # 本会话退档次数
apdo_learn_key=""
apdo_peak=0                # 滚动峰值电流（仅日志）
APDO_DEEP_SAG_MV=120       # 深度塌陷：resid < -120mV
APDO_BACKOFF_MA=250
APDO_FLOOR_MA=3000
APDO_LEARN_FILE="$MODDIR/logs/.apdo_learn"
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

# ---- 单实例锁：原子 mkdir + 写 pid 后回读校验 ----
# 要点：① 抢锁失败时不得直接 rm 掉对方的锁（对方可能刚 mkdir 还没写 pid）
#       ② 抢到后必须回读确认 pid == $，否则说明被另一个实例覆盖，主动退出
#       ③ 锁的释放统一由 cleanup() 负责（trap 只注册一次）
LOCKD="$MODDIR/logs/.zwcv2.lock"
if ! mkdir "$LOCKD" 2>/dev/null; then
    _lp=""
    for _li in 1 2 3 4; do
        _lp=$(cat "$LOCKD/pid" 2>/dev/null)
        [ -n "$_lp" ] && break
        sleep 0.3
    done
    # 只有"pid 活着 且 cmdline 确实是 zwcv2.sh"才算别人在跑；
    # 否则一律视为陈旧锁（覆盖：进程已死 / pid 被复用 / 1.2s 内没写 pid）
    if [ -n "$_lp" ] && kill -0 "$_lp" 2>/dev/null; then
        if tr '\0' ' ' < "/proc/$_lp/cmdline" 2>/dev/null | grep -q 'zwcv2'; then
            log "ALREADY_RUNNING pid=$_lp, exit"
            exit 0
        fi
        log "STALE_LOCK pid=$_lp alive but not zwcv2 (pid reused) -> reclaim"
    elif [ -n "$_lp" ]; then
        log "STALE_LOCK pid=$_lp dead -> reclaim"
    fi
    rm -rf "$LOCKD" 2>/dev/null
    mkdir "$LOCKD" 2>/dev/null || { log "LOCK_FAIL, exit"; exit 0; }
fi
printf "%s\n" "$$" > "$LOCKD/pid" 2>/dev/null
sleep 0.3
if [ "$(cat "$LOCKD/pid" 2>/dev/null)" != "$$" ]; then
    log "LOCK_LOST to pid=$(cat "$LOCKD/pid" 2>/dev/null), exit"
    exit 0
fi
csv() { echo "$*" >> "$LOGCSV"; }

fetch() {
    local _b_bsoc _b_stemp _b_rest
    read_battery_log || return 1
    IFS='|' read -r g_vbat_mv g_ibat_ma g_soc _b_bsoc g_temp _b_stemp g_online g_chgtype g_vbus_mv _b_ibus _b_fv _b_fcc _b_icl _b_mmi _b_rm _b_fcc2 _b_soh g_adapter_id <<EOF
$_blog
EOF
    read_num_val "$ADP"; g_adapter_power=$_rv
    read_num_val "$CPA"; g_cpa_power=$_rv
    g_ibat_ma=${g_ibat_ma#-}
    is_num "$g_adapter_id" || g_adapter_id=0
    # 滚动峰值：每拍衰减 100mA，用于"塌陷后瞬时值已掉"的场景
    if [ "${apdo_peak:-0}" -gt "$g_ibat_ma" ]; then apdo_peak=$(( apdo_peak - 100 )); [ "$apdo_peak" -lt 0 ] && apdo_peak=0; else apdo_peak=$g_ibat_ma; fi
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
    if ! cap_for_proto "$g_chgtype" "$g_adapter_power" "$g_cpa_power" "$CAP_MAX" "$PPS_CAP_MAX"; then
        cap_current=0
        cap_valid=0
        return 1
    fi
    cap_current=$_proto_cap
    if [ "$apdo_cap" -gt 0 ] && [ "$cap_current" -gt "$apdo_cap" ]; then
        cap_current=$apdo_cap
    fi
    # 只在"有效 cap 变化"时记录，避免每 loop 刷屏
    if [ "$cap_current" -ne "${cap_logged:-0}" ]; then
        log "CAP proto=$g_chgtype power=$_proto_pow mW -> $cap_current mA (cap_max=$CAP_MAX pps_cap=$PPS_CAP_MAX apdo=$PPS_APDO_MAX apdo_cap=$apdo_cap)"
        cap_logged=$cap_current
    fi
    cap_valid=1
    return 0
}


# 钩子健康检查：puc_stat="calls patched kprobe_ok poisoned"
# poisoned=1 表示内核侧校验失败已永久停写 —— 此时必须显式关闭钩子，
# 否则会出现"LADDER_HOOK on 但实际没改写"的假成功。
ladder_health() {
    [ "$ladder_hook_on" = "1" ] || return 0
    _ps=$(cat /sys/module/lcffix/parameters/puc_stat 2>/dev/null)
    [ -n "$_ps" ] || return 0
    _poison=$(echo "$_ps" | awk '{print $4}')
    if [ "$_poison" = "1" ]; then
        log "LADDER_HOOK_DEAD poisoned=1 puc_stat=[$_ps] -> off; 需 echo 1 > /sys/module/lcffix/parameters/ladder_reset 后拔插"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,LADDER_DEAD"
        lcf_set ladder_hook 0 || true
        ladder_hook_on=0
    fi
}

# 初始化 APDO 动态上限（PPS 会话开始时调用）
init_apdo_cap() {
    apdo_hits=0; apdo_backoffs=0; apdo_cap=0; apdo_learn_key=""; apdo_peak=$g_ibat_ma
    [ "$g_chgtype" = "8" ] || return 0
    [ "$cap_current" -gt 0 ] || return 0
    apdo_cap=$cap_current
    if is_num "$g_adapter_id" && [ "$g_adapter_id" -gt 0 ]; then
        apdo_learn_key="adp${g_adapter_id}_${g_adapter_power}"
    else
        apdo_learn_key="adp0_${g_adapter_power}"
    fi
    if [ -f "$APDO_LEARN_FILE" ]; then
        lv=$(grep -m1 "^${apdo_learn_key}=" "$APDO_LEARN_FILE" 2>/dev/null | cut -d= -f2)
        if is_num "$lv" && [ "$lv" -ge "$APDO_FLOOR_MA" ] && [ "$lv" -lt "$apdo_cap" ]; then
            apdo_cap=$lv
            log "APDO_PIN key=$apdo_learn_key cap=$apdo_cap (人工 pin, 来自 .apdo_learn)"
        fi
    fi
    log "APDO_INIT cap=$apdo_cap key=$apdo_learn_key (pps_apdo_static=$PPS_APDO_MAX)"
}

# 塌陷闭环：残差 vbus-2*vbat 与 17.5mOhm*I 比较；连续异常 -> 退档并锁存
apdo_check() {
    # 默认关闭（APDO_AUTO=0）。历史问题（已被审查确认）：
    #  1) 旧判据 resid < 60%x(17.5mohm x I) 在 PPS 下结构性失真 —— 实测等效 4.5mohm，
    #     PPS 的 vbus 是 ADSP 主动跟随 2xvbat 的稳压余量，不是 IR 压降 -> 满电流恒误判；
    #  2) 旧判据还要求 vbus > 7000，而真塌陷时 vbus 掉到 5000 -> 恰好看不见要防的事件。
    # 现仅保留"深度塌陷"单拍退档，且只在会话内生效、不落盘。
    [ "$APDO_AUTO" = "1" ] || return 0
    [ "$g_chgtype" = "8" ] || return 0
    [ "$apdo_cap" -gt 0 ] || return 0
    [ "$g_ibat_ma" -gt 2000 ] || { apdo_hits=0; return 0; }
    resid=$(( g_vbus_mv - 2 * g_vbat_mv ))
    if [ "$resid" -lt $(( 0 - APDO_DEEP_SAG_MV )) ]; then
        apdo_hits=$((apdo_hits + 1))
        if [ "$target_current" -ge 3500 ]; then
            new_cap=$(( apdo_cap - APDO_BACKOFF_MA ))
            [ "$new_cap" -lt "$APDO_FLOOR_MA" ] && new_cap=$APDO_FLOOR_MA
            if [ "$new_cap" -lt "$apdo_cap" ]; then
                apdo_cap=$new_cap; apdo_backoffs=$((apdo_backoffs + 1))
                [ "$cap_current" -gt "$apdo_cap" ] && cap_current=$apdo_cap
                [ "$target_current" -gt "$apdo_cap" ] && target_current=$apdo_cap
                log "APDO_SAG resid=${resid}mV ibat=$g_ibat_ma -> cap=$apdo_cap (session only, n=$apdo_backoffs)"
                csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,APDO_SAG"
            fi
            apdo_hits=0
        fi
    else
        apdo_hits=0
    fi
    return 0
}

# 跳闸学习：协议从 PPS 掉出且当时电流较高 -> 本会话退档并持久化
apdo_learn_trip() {
    # 默认关闭（APDO_AUTO=0）。历史问题（已被审查确认）：
    #  1) 触发条件曾写成"任何 8->x"，导致 用户拔线(8->0) / 切协议(8->15) 也被记成跳闸；
    #  2) 跳闸的真实原因是充电头热保护（实测：外部散热后 20.2min 零跳闸，4.9A/5.15A 都跳），
    #     与请求电流无因果 -> "因跳闸而降档"是错误归因，且原实现是单向棘轮（只降不升）。
    # 现：仅在"PPS -> DCP 且电压塌到 5V"时记一条日志，不写学习表。
    [ "$APDO_AUTO" = "1" ] || return 0
    [ "$last_chgtype" = "8" ] || return 0
    [ "$g_chgtype" = "2" ] || return 0
    [ "$g_vbus_mv" -le 5500 ] || return 0
    { [ "${apdo_peak:-0}" -ge 3500 ] || [ "$target_current" -ge 3500 ]; } || return 0
    log "ADAPTER_HICCUP peak=$apdo_peak target=$target_current vbus=$g_vbus_mv soc=$g_soc (thermal? recorded only)"
    csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,HICCUP"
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
    # 阶梯末档目标：SETPOINT + margin，钳在 4400..4590
    LADDER_MV=$((eff_setpoint + LADDER_MV_MARGIN))
    [ "$LADDER_MV" -gt 4590 ] && LADDER_MV=4590
    [ "$LADDER_MV" -lt 4400 ] && LADDER_MV=4400
}

apply_protocol_switches() {
    sync_protocol_disables "$UFCS_ENABLE" "$VOOC_ENABLE" "$PPS_ENABLE"
}

apply_forces() {
    vset $VOT/COOL_DOWN/force_val 0 || write_fail=1
    vset $VOT/COOL_DOWN/force_active 1 || write_fail=1
    vset $VOT/FV_MAX/force_val "$FV_TARGET" || write_fail=1
    vset $VOT/FV_MAX/force_active 1 || write_fail=1
    vset $VOT/GAUGE_UPDATE/force_val "$GAUGE_RATE" || write_fail=1
    vset $VOT/GAUGE_UPDATE/force_active 1 || write_fail=1
    apply_protocol_switches
}

release_all() {
    if [ "$full_hook_on" = "1" ]; then
        lcf_set full_hook 0 || true
        full_hook_on=0
    fi
    if [ "$ladder_hook_on" = "1" ]; then
        lcf_set ladder_hook 0 || true
        ladder_hook_on=0
    fi
    apdo_cap=0; apdo_hits=0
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
    saw_high_v=0
    renegotiate_until_ms=0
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

# PPS 的 vbus 跟随 2×vbat（低 SOC 约 7–8V）；UFCS 低 SOC 约 7.3–7.7V、中高段 ~9–11V。
high_v_mv() {
    case "$g_chgtype" in
        8) echo 5500 ;;
        15) echo 6500 ;;
        *) echo 5000 ;;
    esac
}

v_high_ok() {
    [ "$g_vbus_mv" -gt "$(high_v_mv)" ]
}

set_cv_only() {
    if [ "$cv_only" = "1" ]; then
        # 回滞解锁：高电流时端压被 IR 抬高会过早锁 CV，之后 EMERG 降流会把电压拉回，
        # 若不解锁就一直"no raise"导致后 25% 极慢（实测 soc75 卡在 1.1A）
        if [ "$g_vbat_mv" -lt $((eff_setpoint - 30)) ]; then
            cv_unlock_hits=$((cv_unlock_hits + 1))
            if [ "$cv_unlock_hits" -ge 10 ]; then
                cv_only=0; cv_unlock_hits=0
                log "CV_UNLATCH vbat=$g_vbat_mv < $((eff_setpoint - 30)) -> resume raise"
            fi
        else
            cv_unlock_hits=0
        fi
        return 0
    fi
    if [ "$g_soc" -ge "$SOC_CV_ONLY" ] || [ "$g_vbat_mv" -ge "$eff_vbat_cv_only" ]; then
        cv_only=1
        if [ "$engaged" = "1" ]; then
            if [ "$target_current" -gt "$g_ibat_ma" ]; then
                target_current=$g_ibat_ma
            fi
            if [ "$target_current" -gt "$cap_current" ]; then
                target_current=$cap_current
            fi
            if [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$eff_setpoint" ]; then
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
    derate_ceiling_calc "$g_temp" "$cap_current" "$CAP_MAX" "$TEMP_DERATE_TLO" "$TEMP_DERATE_TMID" "$TEMP_DERATE_THI" "$DERATE_I_STAR" "$DERATE_FLOOR_MA"
    ceiling=$_ceil
    target_current=$g_ibat_ma
    [ "$cv_only" = "0" ] && [ "$target_current" -lt 1200 ] && target_current=1200
    [ "$cv_only" = "1" ] && [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$eff_setpoint" ] && target_current=300
    [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
    [ "$target_current" -gt "$ceiling" ] && target_current=$ceiling
    [ "$target_current" -lt 0 ] && target_current=0
}

# Shared PID step: pid_step <dt_ms> -> updates target_current, sets _pid_adjust & _pid_write
pid_step() {
    local dt_s=$1 deriv p adjust next_curr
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
        next_curr=$(( target_current * (100 + adjust) / 100 ))
        [ "$adjust" -gt 0 ] && [ "$next_curr" -le "$target_current" ] && next_curr=$((target_current + 1))
        [ "$adjust" -lt 0 ] && [ "$next_curr" -ge "$target_current" ] && [ "$target_current" -gt 0 ] && next_curr=$((target_current - 1))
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
                    8|15)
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
    lcf_set full_hook 0 || true
    full_hook_on=0
    lcf_set ladder_hook 0 || true
    ladder_hook_on=0
    [ "$cleanup_done" = "1" ] && return 0
    cleanup_done=1
    log "CLEANUP"
    release_all
    mmi_restore
    rm -rf "$LOCKD" 2>/dev/null
}
trap 'cleanup; exit 0' INT TERM HUP
trap cleanup EXIT

check_protocol_safety() {
    if ! enforce_protocol_safety; then
        if [ "$proto_safety_logged" = "0" ]; then
            log "ALL_PROTOCOLS_DISABLED fail-closed -> PPS_ENABLE=1"
            proto_safety_logged=1
        fi
    else
        proto_safety_logged=0
    fi
}

load_conf() {
    conf_parse_file "$CONF"
    check_protocol_safety
}

load_conf
ufcs_last=$UFCS_ENABLE
vooc_last=$VOOC_ENABLE
pps_last=$PPS_ENABLE
fv_last=$FV_TARGET
gauge_last=$GAUGE_RATE

if ! check_nodes; then
    log "NODE_CHECK failed -> exit"
    exit 1
fi

log "zwcv2 v1.5.0-ladder start DRY_RUN=$DRY_RUN setpoint=$SETPOINT pps_sp=$PPS_SETPOINT fv=$FV_TARGET red=$HARD_RED failsafe=$FAILSAFE hold=$FAILSAFE_HOLD_TICKS max_temp=$ENGAGE_MAX_TEMP resume_temp=$ENGAGE_RESUME_TEMP cv_soc=$SOC_CV_ONLY cv_vbat=$VBAT_CV_ONLY ufcs=$UFCS_ENABLE vooc=$VOOC_ENABLE pps=$PPS_ENABLE ladder=$LADDER_HOOK_ENABLE/+${LADDER_MV_MARGIN}mv full_hook=$FULL_HOOK_ENABLE cap_max=$CAP_MAX pps_cap=$PPS_CAP_MAX div=$VOTABLE_DIV"
echo "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note" > "$LOGCSV"
csv "$(date +%s.%N),init,,,,,,,,start"

_init_temp=""
if read_batt_temp; then
    _init_temp=$_batt_temp
    ht_hold_is_active "$_init_temp" "$ENGAGE_MAX_TEMP" "$ENGAGE_RESUME_TEMP"
    _ht_active=$?
else
    ht_hold_is_active
    _ht_active=$?
fi

log "STARTUP_CLEANUP stale forces"
if [ "$_ht_active" = "0" ]; then
    high_temp_hold=1
    high_temp_logged=1
    if is_num "$_init_temp" && [ "$_init_temp" -ge "$ENGAGE_MAX_TEMP" ]; then
        ht_hold_set
    fi
    lcf_set lcf_enable 0 || true
    release_all
    mmi_restore
    log "STARTUP_HIGH_TEMP_HOLD temp=${_init_temp:-NA} max=$ENGAGE_MAX_TEMP resume=$ENGAGE_RESUME_TEMP -> stock (protocol switches deferred)"
elif ht_hold_exists; then
    ht_hold_clear
    lcf_set lcf_enable 1 || true
    release_all
    mmi_restore
    apply_protocol_switches
    log "HIGH_TEMP_RESUME_STARTUP temp=${_init_temp:-NA} <= $ENGAGE_RESUME_TEMP ufcs=$UFCS_ENABLE vooc=$VOOC_ENABLE pps=$PPS_ENABLE"
else
    release_all
    mmi_restore
    apply_protocol_switches
    log "PROTO_SWITCHES ufcs=$UFCS_ENABLE vooc=$VOOC_ENABLE pps=$PPS_ENABLE (replug required after change)"
fi

while true; do
    load_conf
    if [ "$UFCS_ENABLE" != "$ufcs_last" ] || [ "$VOOC_ENABLE" != "$vooc_last" ] || [ "$PPS_ENABLE" != "$pps_last" ]; then
        ufcs_last=$UFCS_ENABLE
        vooc_last=$VOOC_ENABLE
        pps_last=$PPS_ENABLE
        if [ "$high_temp_hold" = "0" ]; then
            apply_protocol_switches
            log "PROTO_SWITCHES changed ufcs=$UFCS_ENABLE vooc=$VOOC_ENABLE pps=$PPS_ENABLE -> replug required"
        else
            log "PROTO_SWITCHES changed ufcs=$UFCS_ENABLE vooc=$VOOC_ENABLE pps=$PPS_ENABLE during high_temp_hold (deferred)"
        fi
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

    # 钩子健康检查（每 60s 一次）
    if [ "$ladder_hook_on" = "1" ]; then
        _nowh=$(now_ms)
        if [ $(( _nowh - ${ladder_health_ms:-0} )) -ge 60000 ]; then
            ladder_health_ms=$_nowh
            ladder_health
        fi
    fi

    # FULL_HOOK 安全阀：温度超限 / 端压到顶 / 协议不再受控 -> 立刻把满充判定还给内核
    if [ "$full_hook_on" = "1" ]; then
        # 注意：这里**不再**用 vbat 触发。端压越限由 HARD_RED(冻升) / EMERG(降流) / FAILSAFE(锁存) 处理；
        # 一旦在此处关钩子，内核满充票立刻生效 -> PPS 直接退 5V（实测 4565mV 就掉），属于自伤。
        if [ "$g_temp" -ge "$FULL_HOOK_MAX_TEMP" ] || { [ "$g_chgtype" != "8" ] && [ "$g_chgtype" != "15" ]; }; then
            lcf_set full_hook 0 || true
            full_hook_on=0
            log "FULL_HOOK off temp=$g_temp vbat=$g_vbat_mv type=$g_chgtype (kernel full-vote restored)"
        fi
    fi

    # LADDER_HOOK 安全阀：温度超限 / 端压到顶 / 协议不再受控 -> 把阶梯表末档还给内核
    if [ "$ladder_hook_on" = "1" ]; then
        if [ "$g_temp" -ge "$FULL_HOOK_MAX_TEMP" ] || { [ "$g_chgtype" != "8" ] && [ "$g_chgtype" != "15" ]; }; then
            lcf_set ladder_hook 0 || true
            ladder_hook_on=0
            log "LADDER_HOOK off temp=$g_temp vbat=$g_vbat_mv type=$g_chgtype (ladder table restored)"
        fi
    fi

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
            8|15)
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
        esac
        # 若从 PPS 掉出且当时电流较高，视为适配器跳闸 -> 本会话退档并学习
        [ "$last_chgtype" = "8" ] && [ "$g_chgtype" = "2" ] && apdo_learn_trip
        log "PROTO_SWITCH $last_chgtype -> $g_chgtype; old CURR cleared"
        last_chgtype=$g_chgtype
        if [ "$engaged" = "1" ]; then
            active_proto=$g_chgtype
            case "$g_chgtype" in
                8|15)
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
            high_temp_logged=0
        fi
        if [ "$high_temp_logged" = "0" ]; then
            [ "$engaged" = "1" ] || {
                log "HIGH_TEMP_HOLD temp=$g_temp >= $ENGAGE_MAX_TEMP -> wait <= $ENGAGE_RESUME_TEMP"
                csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,HIGH_TEMP_HOLD"
            }
            release_all
            ht_hold_set
            lcf_set lcf_enable 0 || true
            high_temp_logged=1
        elif ! ht_hold_exists; then
            log "HIGH_TEMP_HOLD temp=$g_temp >= $ENGAGE_MAX_TEMP -> wait <= $ENGAGE_RESUME_TEMP (re-hold)"
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,HIGH_TEMP_HOLD"
            release_all
            ht_hold_set
            lcf_set lcf_enable 0 || true
        else
            read_val "$LCF_PARAM_DIR/lcf_enable"
            if [ "$_rv" = "1" ] || [ "$_rv" = "Y" ]; then
                lcf_set lcf_enable 0 || true
            fi
        fi
        high_temp_hold=1
        sleep 5
        continue
    elif [ "$high_temp_hold" = "1" ]; then
        if [ "$g_temp" -le "$ENGAGE_RESUME_TEMP" ]; then
            ht_hold_clear
            high_temp_hold=0
            high_temp_logged=0
            lcf_set lcf_enable 1 || true
            check_protocol_safety
            apply_protocol_switches
            log "HIGH_TEMP_RESUME temp=$g_temp <= $ENGAGE_RESUME_TEMP ufcs=$UFCS_ENABLE vooc=$VOOC_ENABLE pps=$PPS_ENABLE"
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
        8|15) : ;;
        *)
            if [ "$engaged" = "1" ]; then
                log "unsupported protocol type=$g_chgtype -> release"
                release_all
                [ "$high_temp_hold" = "0" ] && apply_protocol_switches
            fi
            sleep 5
            continue
            ;;
    esac

    if [ "$cap_valid" != "1" ]; then
        if [ "$engaged" = "1" ]; then
            log "cap invalid -> release"
            release_all
            [ "$high_temp_hold" = "0" ] && apply_protocol_switches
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
        if [ "$FULL_HOOK_ENABLE" = "1" ] && { [ "$g_chgtype" = "8" ] || [ "$g_chgtype" = "15" ]; } && [ "$full_hook_on" = "0" ]; then
            if lcf_set full_hook 1; then
                full_hook_on=1
                log "FULL_HOOK on type=$g_chgtype target=$FULL_HOOK_MV max_temp=$FULL_HOOK_MAX_TEMP (kernel full-vote suppressed)"
            fi
        fi
        # APDO 动态上限初始化（含学习值）
        init_apdo_cap
        # 阶梯末档改写：把三方 PPS/UFCS 曲线末档从 4500 抬到 SETPOINT+margin（默认 4570）
        if [ "$LADDER_HOOK_ENABLE" = "1" ] && { [ "$g_chgtype" = "8" ] || [ "$g_chgtype" = "15" ]; } \
           && [ "$eff_setpoint" -ge 4500 ] && [ "$ladder_hook_on" = "0" ]; then
            if lcf_set ladder_vbat "$LADDER_MV" && lcf_set ladder_shift "$LADDER_VBAT_SHIFT" \
               && lcf_set ladder_ibus_floor "$LADDER_IBUS_FLOOR" && lcf_set ladder_hook 1; then
                ladder_hook_on=1
                log "LADDER_HOOK on type=$g_chgtype last_level=$LADDER_MV shift=$LADDER_VBAT_SHIFT floor=$LADDER_IBUS_FLOOR setpoint=$eff_setpoint"
                ladder_health
            else
                log "LADDER_HOOK on FAILED type=$g_chgtype（ko 缺 ladder_vbat/shift/ibus_floor 参数或写入失败）"
            fi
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

    # timer reset：每 TIMER_RESET_INTERVAL 秒、SOC<TIMER_RESET_SOC、仅 UFCS（禁止对 PPS 触发），
    # mmi_charging_enable 0 -> pulse -> 1 后等待快速充电恢复，不误记 BUS_DROP。
    if [ "$TIMER_RESET_ENABLE" = "1" ] && [ "$engaged" = "1" ] && [ "$g_online" = "1" ] && [ "$done_full" = "0" ] && [ "$cv_only" = "0" ] && [ "$failsafe_latched" = "0" ] && [ "$g_vbat_mv" -lt $((eff_setpoint - TIMER_RESET_VBAT_MARGIN)) ] && v_high_ok && [ "$g_soc" -lt "$TIMER_RESET_SOC" ] && [ "$g_chgtype" = "15" ] && [ "$timer_reset_count" -lt "$TIMER_RESET_MAX" ]; then
        if [ $(( $(now_ms) - last_timer_reset_ms )) -ge $((TIMER_RESET_INTERVAL * 1000)) ]; then
            timer_reset
            pid_last_ms=$(now_ms)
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

    # APDO 塌陷闭环（在端压降流之前判断，避免把"电压顶到"误判成塌陷）
    apdo_check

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
        [ "$high_temp_hold" = "0" ] && apply_protocol_switches
        sleep 2
        continue
    fi

    if [ "$g_soc" -ge "$TERM_SOC" ] && [ "$g_ibat_ma" -le "$TERM_CURR" ]; then
        term_hits=$((term_hits + 1))
        if [ "$term_hits" -ge "$TERM_COUNT" ]; then
            log "TERMINATE soc=$g_soc ibat=$g_ibat_ma -> release all"
            done_full=1
            release_all
            [ "$high_temp_hold" = "0" ] && apply_protocol_switches
            continue
        fi
    else
        term_hits=0
    fi

    if [ "$target_current" -gt "$ceiling" ]; then
        target_current=$ceiling
        write_current "$target_current" || continue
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
        write_current "$target_current" || continue
        log "EMERG vbat=$g_vbat_mv vmax=$eff_volt_max exceed=$exceed mV step=$step_pct percent -> $target_current"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,EMERG"
        sleep 0.5
        continue
    fi

    pid_step "$dt_ms"
    if [ "$_pid_write" = "1" ]; then
        write_current "$target_current" || continue
    fi
    csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,adj=$_pid_adjust err=$error int=$pid_integral"

    if [ "$g_vbat_mv" -ge "$eff_stop" ]; then
        sleep 0.2
    elif [ "$g_vbat_mv" -ge "$eff_warn" ]; then
        sleep 0.5
    else
        sleep 1
    fi
done
