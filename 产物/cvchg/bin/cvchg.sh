#!/system/bin/sh
# =============================================================================
# cvchg.sh v1.4.2-timer — 一加13 PJZ110 非 SVOOC 多协议用户态恒压控制器（timer reset）
#   UFCS(15) / PPS(8) 恒压控流；动态 cap；主动 CV_ONLY；FAILSAFE 地板锁存；SVOOC(14) 旁路交还原厂。
#   控制节点：UFCS_CURR / PPS_CURR（外加 COOL_DOWN/FV_MAX/GAUGE_UPDATE/UFCS_DISABLE/VOOC_DISABLE/PPS_DISABLE/CHG_DISABLE）
#   清理节点：9 个模块活动节点 (VOT_NODES) + 3 个原厂交接防御清理节点 (STOCK_HANDOVER_NODES)
#   协议开关：UFCS_ENABLE / VOOC_ENABLE / PPS_ENABLE（均默认 1，不可同时为 0；禁用对应置 *_DISABLE=1，
#   需物理重新拔插生效；模块仅对 UFCS(15) 与 PPS(8) 调流，SVOOC(14) 开启时仍旁路交还原厂控制）。
#   功率自适应：按 min(adapter_power, cpa_power) 计算上限，受全局 CAP_MAX(默认12500, 500..13700)
#   及协议封顶约束：PPS<=PPS_CAP_MAX(5000)、UFCS 原厂 100W DTBO 下封顶 9100（150W DTBO 下 <=UFCS_CAP_MAX=13700）。
#   UFCS 目标 4560mV；PPS 目标 PPS_SETPOINT=4480mV（<4500mV DT 回落点，已移除 PPS 5V）。
#   温控模型：<=50°C 走可定制折线降流；>=50°C(ENGAGE_MAX_TEMP=500) 释放全部节点、置位 $HT_HOLD_FILE 并
#   高温退出/重启时释放全部 force 交还原厂（保持挂起），降至 <=ENGAGE_RESUME_TEMP(480) 后恢复接管。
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
    elif [ -f "$_zdir/../产物/cvchg/lib/common.sh" ]; then
        MODDIR=$(cd "$_zdir/../产物/cvchg" 2>/dev/null && pwd)
    elif [ -f /data/adb/modules/cvchg/lib/common.sh ]; then
        MODDIR=/data/adb/modules/cvchg
    fi
fi
if [ -n "$MODDIR" ] && [ -f "$MODDIR/lib/common.sh" ]; then
    . "$MODDIR/lib/common.sh"
else
    echo "FATAL: missing lib/common.sh (MODDIR=$MODDIR)" >&2
    exit 1
fi
if [ -z "$CONF" ]; then
    if [ -n "$MODDIR" ] && [ -f "$MODDIR/cvchg.conf" ]; then
        CONF="$MODDIR/cvchg.conf"
    else
        CONF=/data/local/tmp/cvchg.conf
    fi
fi
LOG_DIR=$LOG_DIR
[ -n "$LOG_DIR" ] || LOG_DIR=/data/local/tmp
mkdir -p "$LOG_DIR" 2>/dev/null
LOGCSV=$LOG_DIR/cvchg-run-$(date +%s).csv
INTEGRAL_CLAMP=200
# 粗调段参数 RAMP_COARSE_MA / RAMP_COARSE_BELOW_PCT 由 cvchg.conf 提供（见 common.sh）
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
thermal_init=0
ith_cur=0
t_prev=0
dt_ema=0
_th_ceil=0
proto_lost_hits=0
warn_tick=0
saw_high_v=0
done_full=0
fetch_fail=0
drop_count=0
drop_limit_logged=0
last_drop_ms=0
drop_soc_ref=0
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
high_temp_logged=0
eff_setpoint=4560
eff_warn=4500
eff_stop=4530
eff_volt_max=4565
eff_hard_red=4570
eff_vbat_cv_only=4560
# 重要：本机 sh 的 $(( )) 是 32 位算术（实测 epoch 毫秒 1795049020137 -> -247309591），
# 直接把 epoch 毫秒拿去做差值会溢出成负数，导致"永远不到 60s"——
# 这就是健康检查/定时器复位从来不触发的真因。
# 改用开机毫秒数（/proc/uptime），只有几十亿分之几，32 位足够（开机 24 天内安全）。
now_ms() {
    local up frac
    up=$(cut -d. -f1 /proc/uptime 2>/dev/null)
    frac=$(cut -d. -f2 /proc/uptime 2>/dev/null | cut -c1-3)
    if [ -z "$up" ]; then
        up=$(date +%s)
        frac=000
    fi
    while [ "${#frac}" -lt 3 ]; do frac="${frac}0"; done
    echo $(( up * 1000 + 10#$frac ))
}
log() { echo "[$(date +%H:%M:%S)] $*"; }
# ---- 单实例锁：原子 mkdir + 写 pid 后回读校验 ----
# 要点：① 抢锁失败时不得直接 rm 掉对方的锁（对方可能刚 mkdir 还没写 pid）
#       ② 抢到后必须回读确认 pid == $，否则说明被另一个实例覆盖，主动退出
#       ③ 锁的释放统一由 cleanup() 负责（trap 只注册一次）
LOCKD="$MODDIR/logs/.cvchg.lock"
if ! mkdir "$LOCKD" 2>/dev/null; then
    _lp=""
    for _li in 1 2 3 4; do
        _lp=$(cat "$LOCKD/pid" 2>/dev/null)
        [ -n "$_lp" ] && break
        sleep 0.3
    done
    # 只有"pid 活着 且 cmdline 确实是 cvchg.sh"才算别人在跑；
    # 否则一律视为陈旧锁（覆盖：进程已死 / pid 被复用 / 1.2s 内没写 pid）
    if [ -n "$_lp" ] && kill -0 "$_lp" 2>/dev/null; then
        if tr '\0' ' ' < "/proc/$_lp/cmdline" 2>/dev/null | grep -q 'cvchg'; then
            log "ALREADY_RUNNING pid=$_lp, exit"
            exit 0
        fi
        log "STALE_LOCK pid=$_lp alive but not cvchg (pid reused) -> reclaim"
    elif [ -n "$_lp" ]; then
        log "STALE_LOCK pid=$_lp dead -> reclaim"
    fi
    # 原子重夺：mv 是原子的，两个实例同时抢时只有一个能把旧锁搬走，
    # 避免 "A 删锁->建锁, B 再删掉 A 的新锁->又建" 导致双实例同时写 votable
    if mv "$LOCKD" "$LOCKD.stale.$" 2>/dev/null; then
        rm -rf "$LOCKD.stale.$" 2>/dev/null
    fi
    mkdir "$LOCKD" 2>/dev/null || { log "LOCK_FAIL, exit"; exit 0; }
fi
printf "%s\n" "$$" > "$LOCKD/pid" 2>/dev/null
sleep 0.3
if [ "$(cat "$LOCKD/pid" 2>/dev/null)" != "$$" ]; then
    log "LOCK_LOST to pid=$(cat "$LOCKD/pid" 2>/dev/null), exit"
    exit 0
fi
csv() { echo "$*" >> "$LOGCSV"; }

# 关段自动压缩：把已关闭的历史会话压成 .gz（约省 84% 空间）；绝不压当前正在写的文件
if command -v gzip >/dev/null 2>&1; then
    for _old in "$LOG_DIR"/cvchg-run-*.csv; do
        [ -f "$_old" ] || continue
        [ "$_old" = "$LOGCSV" ] && continue
        gzip -9 "$_old" 2>/dev/null || true
    done
fi
fetch() {
    local _b_bsoc _b_stemp _b_rest
    read_battery_log || return 1
    IFS='|' read -r g_vbat_mv g_ibat_ma g_soc _b_bsoc g_temp _b_stemp g_online g_chgtype g_vbus_mv _b_ibus _b_fv _b_fcc _b_icl _b_mmi _b_rm _b_fcc2 _b_soh _b_aid <<EOF
$_blog
EOF
    read_num_val "$ADP"; g_adapter_power=$_rv
    read_num_val "$CPA"; g_cpa_power=$_rv
    g_ibat_ma=${g_ibat_ma#-}
    # 取电流绝对值（放电为负）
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
    # 只在"有效 cap 变化"时记录，避免每 loop 刷屏
    if [ "$cap_current" -ne "${cap_logged:-0}" ]; then
        log "CAP proto=$g_chgtype power=$_proto_pow mW -> $cap_current mA (cap_max=$CAP_MAX pps_cap=$PPS_CAP_MAX)"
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
    _ps=$(cat /sys/module/cvchg/parameters/puc_stat 2>/dev/null)
    [ -n "$_ps" ] || return 0
    _poison=$(echo "$_ps" | awk '{print $4}')
    _kp=$(echo "$_ps" | awk '{print $3}')
    # kprobe_ok=0 表示钩子根本没挂上（锚点解析失败 / register_kprobe 失败），
    # 此时 poison 仍是 0，只看 poison 会漏判成"健康"。
    if [ "$_kp" = "0" ]; then
        log "LADDER_HOOK_DEAD kprobe_ok=0 puc_stat=[$_ps] -> off（锚点解析/注册失败，见 dmesg cvchg）"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,LADDER_NOHOOK"
        cv_set ladder_hook 0 || true
        ladder_hook_on=0
        return 0
    fi
    if [ "$_poison" = "1" ]; then
        log "LADDER_HOOK_DEAD poisoned=1 puc_stat=[$_ps] -> off; 需 echo 1 > /sys/module/cvchg/parameters/ladder_reset 后拔插"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,LADDER_DEAD"
        cv_set ladder_hook 0 || true
        ladder_hook_on=0
    fi
}
# 计算本拍生效的阈值（纯计算，无状态、无学习、无持久化）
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
        cv_set full_hook 0 || true
        full_hook_on=0
    fi
    if [ "$ladder_hook_on" = "1" ]; then
        cv_set ladder_hook 0 || true
        ladder_hook_on=0
    fi

    log "RELEASE_ALL forces"
    clear_all_forces
    thermal_init=0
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
# ============================================================================
# 智能温控闭环（外环）：把充电中的电池温度稳定在 THERMAL_TARGET
#   输入 $1=batt_temp(0.1C) $2=cap_current $3=floor $4=target(0.1C)
#   输出 $_th_ceil（交给电压环当做电流上限）
# 与"高温交接"(ENGAGE_MAX_TEMP)完全解耦：这里只降流，不交出控制权。
# 原理：电池热惯性 3~10 分钟，纯反馈必然过冲，因此用温升速率做"预测温度"提前收油门。
# ============================================================================
thermal_step() {
    local t=$1 cap=$2 floor=$3 target=$4
    local d pred margin delta
    local k_up=20 k_dn=60 pred_s=60 dead=3 up_max=300 dn_max=800

    is_num "$t" || { _th_ceil=$cap; return 0; }
    is_num "$cap" || cap=0
    [ "$cap" -le 0 ] && { _th_ceil=0; return 0; }
    is_num "$floor" || floor=910
    is_num "$target" || target=450
    [ "$cap" -lt "$floor" ] && { _th_ceil=$cap; return 0; }

    if [ "$thermal_init" != "1" ]; then
        ith_cur=$cap
        t_prev=$t
        dt_ema=0
        thermal_init=1
    fi
    # 温升速率 EMA（单位 0.001 * 0.1C/s；约 32 拍窗口 ≈ 半分钟，抗 0.1C 量化噪声）
    d=$(( (t - t_prev) * 1000 ))
    # EMA 分档：升温用 /32 平滑（抗 0.1C 量化噪声）；
    # 平台/回落用 /8 快速收敛。否则电流已经砍下去、温度因热惯性还没反应时，
    # 预测值会长期虚高 -> 每拍都在降流 -> 26 秒内从 9100 砍到 4360（实测事故）。
    if [ "$d" -le 0 ]; then
        dt_ema=$(( dt_ema + (d - dt_ema) / 8 ))
    else
        dt_ema=$(( dt_ema + (d - dt_ema) / 32 ))
    fi
    t_prev=$t
    # 预测温度(0.1C)：当前温度 + 平均温升速率 * 预测时域
    pred=$(( t + dt_ema * pred_s / 1000 ))
    # 防跑飞：60s 内预测升温最多 +1.5C。实测满流温升约 0.8C/min，
    # 上限给到 1.5C 既保留提前收油门的能力，又不让陈旧速率把预测吹到 +2.3C。
    [ "$pred" -gt $(( t + 15 )) ] && pred=$(( t + 15 ))
    _th_pred=$pred
    margin=$(( target - pred ))
    if [ "$margin" -gt "$dead" ]; then
        delta=$(( margin * k_up ))
    elif [ "$margin" -lt $(( 0 - dead )) ]; then
        delta=$(( margin * k_dn ))
    else
        delta=0
    fi
    [ "$delta" -gt "$up_max" ] && delta=$up_max
    [ "$delta" -lt $(( 0 - dn_max )) ] && delta=$(( 0 - dn_max ))
    ith_cur=$(( ith_cur + delta ))
    [ "$ith_cur" -gt "$cap" ] && ith_cur=$cap
    [ "$ith_cur" -lt "$floor" ] && ith_cur=$floor
    _th_ceil=$ith_cur
    _th_pred=$pred
}

set_initial_target() {
    local ceiling
    thermal_step "$g_temp" "$cap_current" "$DERATE_FLOOR_MA" "$THERMAL_TARGET"
    ceiling=$_th_ceil
    printf '%s %s %s %s\n' "$g_temp" "${_th_pred:-0}" "$ith_cur" "$ceiling" > "$MODDIR/logs/.thermal" 2>/dev/null
    # 5V 握手期 ibat 只有几百 mA，直接拿来当目标会得到 1200 这种荒谬值。
    if [ "$saw_high_v" = "1" ] && [ "$g_vbus_mv" -ge 6500 ]; then
        target_current=$g_ibat_ma
    else
        target_current=${target_current:-0}
        [ "$target_current" -lt 2000 ] && target_current=2000
    fi
    [ "$cv_only" = "0" ] && [ "$target_current" -lt 2000 ] && target_current=2000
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
        if [ "$adjust" -gt 0 ] && [ "${RAMP_COARSE_MA:-0}" -gt 0 ] && [ "$cap_current" -gt 0 ] \
           && [ "$target_current" -lt $(( cap_current * ${RAMP_COARSE_BELOW_PCT:-85} / 100 )) ] \
           && [ "$g_vbat_mv" -lt $(( eff_setpoint - 120 )) ]; then
            next_curr=$(( target_current + RAMP_COARSE_MA ))
        else
            next_curr=$(( target_current * (100 + adjust) / 100 ))
        fi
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
    cv_set full_hook 0 || true
    full_hook_on=0
    cv_set ladder_hook 0 || true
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
log "cvchg v1.5.0-ladder start DRY_RUN=$DRY_RUN setpoint=$SETPOINT pps_sp=$PPS_SETPOINT fv=$FV_TARGET red=$HARD_RED failsafe=$FAILSAFE hold=$FAILSAFE_HOLD_TICKS max_temp=$ENGAGE_MAX_TEMP resume_temp=$ENGAGE_RESUME_TEMP cv_soc=$SOC_CV_ONLY cv_vbat=$VBAT_CV_ONLY ufcs=$UFCS_ENABLE vooc=$VOOC_ENABLE pps=$PPS_ENABLE ladder=$LADDER_HOOK_ENABLE/+${LADDER_MV_MARGIN}mv full_hook=$FULL_HOOK_ENABLE cap_max=$CAP_MAX pps_cap=$PPS_CAP_MAX div=$VOTABLE_DIV"
# 启动时按 conf 恢复钩子节点：service.sh 会先清零内核节点，
# 否则"满充票拦截/阶梯改写"在重启控制服务后会静默失效（且控制器只在充电中才重新打开）
if [ "${FULL_HOOK_ENABLE:-0}" = "1" ]; then cv_set full_hook 1 >/dev/null 2>&1 && full_hook_on=1; fi
if [ "${LADDER_HOOK_ENABLE:-0}" = "1" ]; then cv_set ladder_hook 1 >/dev/null 2>&1 && ladder_hook_on=1; fi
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
    release_all
    mmi_restore
    log "STARTUP_HIGH_TEMP_HOLD temp=${_init_temp:-NA} max=$ENGAGE_MAX_TEMP resume=$ENGAGE_RESUME_TEMP -> stock (protocol switches deferred)"
elif ht_hold_exists; then
    ht_hold_clear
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
# now_ms 正向性自检：本机 $(( )) 是 32 位，epoch 毫秒会溢出成负数，
# 而"与 0 比较"的绝对时间门（如 renegotiate_until_ms）会因此恒假 ->
# BUS_DROP / 定时器整段静默不执行（v1.4.2~v1.22.0 实际发生过 5 天）。
_nowchk=$(now_ms)
if [ -z "$_nowchk" ] || [ "$_nowchk" -lt 60000 ]; then
    log "NOW_MS_SANITY_FAIL now=$_nowchk -> 时间门可能失效，请检查 now_ms 实现"
fi
log "NOW_MS ok now=$_nowchk (开机毫秒)"

while true; do
    _tick=$(( ${_tick:-0} + 1 ))
    _tlog=0; { [ "$_tick" -le 5 ] || [ $(( _tick % 10 )) -eq 0 ]; } && _tlog=1
    [ "$_tlog" = "1" ] && log "TICK $_tick phase=loop_enter online=$(cat /sys/class/power_supply/usb/online 2>/dev/null)"
    load_conf
    [ "$_tlog" = "1" ] && log "TICK $_tick phase=conf_loaded engaged=${engaged:-0} target=${target_current:-0}"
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
    [ "$_tlog" = "1" ] && log "TICK $_tick phase=fetched type=${g_chgtype:-?} temp=${g_temp:-?} soc=${g_soc:-?} ibat=${g_ibat_ma:-?} vbat=${g_vbat_mv:-?}"
    update_cap
    compute_eff_thresholds
    [ "$_tlog" = "1" ] && log "TICK $_tick phase=computed target=${target_current:-?} ceiling=${ceiling_ma:-?} engaged=${engaged:-0}"
    # 心跳 + 钩子健康检查（每 60s 一次）
    # 心跳改成【无条件】：之前它被 if ladder_hook_on=1 包着，
    # 一旦钩子没开就完全看不到任何输出，无法判断"是健康检查没跑"还是"钩子没开"。
    _nowh=$(now_ms)
    if [ $(( _nowh - ${ladder_health_ms:-0} )) -ge 60000 ]; then
        ladder_health_ms=$_nowh
        _ps=$(cat /sys/module/cvchg/parameters/puc_stat 2>/dev/null)
        log "HEALTH tick hook_on=$ladder_hook_on full_on=$full_hook_on type=$g_chgtype temp=$g_temp soc=$g_soc puc_stat=[$_ps]"
        if [ "$ladder_hook_on" = "1" ]; then
            ladder_health
        fi
    fi
    # FULL_HOOK 安全阀：温度超限 / 端压到顶 / 协议不再受控 -> 立刻把满充判定还给内核
    if [ "$full_hook_on" = "1" ]; then
        # 注意：这里**不再**用 vbat 触发。端压越限由 HARD_RED(冻升) / EMERG(降流) / FAILSAFE(锁存) 处理；
        # 一旦在此处关钩子，内核满充票立刻生效 -> PPS 直接退 5V（实测 4565mV 就掉），属于自伤。
        if [ "$g_temp" -ge "$FULL_HOOK_MAX_TEMP" ] || { [ "$g_chgtype" != "8" ] && [ "$g_chgtype" != "15" ]; }; then
            cv_set full_hook 0 || true
            full_hook_on=0
            log "FULL_HOOK off temp=$g_temp vbat=$g_vbat_mv type=$g_chgtype (kernel full-vote restored)"
        fi
    fi
    # LADDER_HOOK 安全阀：温度超限 / 端压到顶 / 协议不再受控 -> 把阶梯表末档还给内核
    if [ "$ladder_hook_on" = "1" ]; then
        if [ "$g_temp" -ge "$FULL_HOOK_MAX_TEMP" ] || { [ "$g_chgtype" != "8" ] && [ "$g_chgtype" != "15" ]; }; then
            cv_set ladder_hook 0 || true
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
        # 区分"真拔线"与"协议掉线"：以 VBUS 是否存在（usb/online）为准。
        # 第三方 PPS 头过热、或请求超过适配器 PDO 时，都会出现 wired_online=0 / type=0
        # 但电缆仍插着（usb/online=1）的情况 —— 此时不能退出，否则要等 service 60s 才重启。
        read_val "$USB_ONLINE_FILE"; _usb_on=$_rv
        if [ "$_usb_on" = "0" ] || [ -z "$_usb_on" ]; then
            if [ "$engaged" = "1" ]; then
                release_all
            fi
            log "unplugged (usb_online=${_usb_on:-NA}), exit"
            exit 0
        fi
        if [ "$engaged" = "1" ]; then
            release_all
            proto_lost_hits=$((proto_lost_hits + 1))
            log "PROTO_LOST type=$g_chgtype vbat=$g_vbat_mv ibat=$g_ibat_ma usb_online=1 hits=$proto_lost_hits -> wait re-negotiate (not exit)"
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,PROTO_LOST"
        fi
        sleep 2
        continue
    fi
    if [ "$done_full" = "1" ]; then
        sleep 5
        continue
    fi
    now=$(now_ms)
    # 差值比较（绝对值比较在 now 为负时会恒真/恒假）：0 表示窗口未开启
    if [ "$engaged" = "1" ] && [ "$renegotiate_until_ms" -ne 0 ] \
       && [ $(( renegotiate_until_ms - now )) -gt 0 ]; then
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
        # 记录协议切换（仅记录，不退档、不学习）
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
            high_temp_logged=1
        elif ! ht_hold_exists; then
            log "HIGH_TEMP_HOLD temp=$g_temp >= $ENGAGE_MAX_TEMP -> wait <= $ENGAGE_RESUME_TEMP (re-hold)"
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,HIGH_TEMP_HOLD"
            release_all
            ht_hold_set
        fi
        high_temp_hold=1
        sleep 5
        continue
    elif [ "$high_temp_hold" = "1" ]; then
        if [ "$g_temp" -le "$ENGAGE_RESUME_TEMP" ]; then
            ht_hold_clear
            high_temp_hold=0
            high_temp_logged=0
            check_protocol_safety
            apply_protocol_switches
            log "HIGH_TEMP_RESUME temp=$g_temp <= $ENGAGE_RESUME_TEMP ufcs=$UFCS_ENABLE vooc=$VOOC_ENABLE pps=$PPS_ENABLE"
        else
            if [ "$engaged" = "1" ]; then
                release_all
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
# 温控积分不再清零：清零会让重接管后立刻回满功率 → 再降流 → 再掉压（正反馈）
t_prev=0
            log "RE-ENGAGE drop=$drop_count max=$MAX_REENGAGE type=$g_chgtype soc=$g_soc vbat=$g_vbat_mv target=$target_current"
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,REENGAGE"
        else
            log "ENGAGE type=$g_chgtype soc=$g_soc vbat=$g_vbat_mv ibat=$g_ibat_ma cap=$cap_current sp=$eff_setpoint cv=$cv_only target=$target_current"
        fi
        if [ "$FULL_HOOK_ENABLE" = "1" ] && { [ "$g_chgtype" = "8" ] || [ "$g_chgtype" = "15" ]; } && [ "$full_hook_on" = "0" ]; then
            if cv_set full_hook 1; then
                full_hook_on=1
                log "FULL_HOOK on type=$g_chgtype target=$FULL_HOOK_MV max_temp=$FULL_HOOK_MAX_TEMP (kernel full-vote suppressed)"
            fi
        fi
        # 阶梯表钩子开关
        # 阶梯末档改写：把三方 PPS/UFCS 曲线末档从 4500 抬到 SETPOINT+margin（默认 4570）
        if [ "$LADDER_HOOK_ENABLE" = "1" ] && { [ "$g_chgtype" = "8" ] || [ "$g_chgtype" = "15" ]; } \
           && [ "$eff_setpoint" -ge 4500 ] && [ "$ladder_hook_on" = "0" ]; then
            if cv_set ladder_vbat "$LADDER_MV" && cv_set ladder_hook 1; then
                ladder_hook_on=1
                log "LADDER_HOOK on type=$g_chgtype last_level=$LADDER_MV setpoint=$eff_setpoint"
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
    thermal_step "$g_temp" "$cap_current" "$DERATE_FLOOR_MA" "$THERMAL_TARGET"
    ceiling=$_th_ceil
    # HARD_RED 硬红线降流（端压到顶 -> 定点降 8%）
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
    # ---- drop_count 恢复（C+A）：避免"一次抖动 -> 终身熔断" ----
    # C: 工况变了就清零（温度回落到 目标-5℃ 以下，或 SOC 前进 >=10 点）
    # A: 连续 5 分钟没有新 drop 则递减一格，缓慢恢复接管权
    if [ "$drop_count" -gt 0 ]; then
        if [ "$g_temp" -lt $(( THERMAL_TARGET - 50 )) ] || [ $(( g_soc - drop_soc_ref )) -ge 10 ]; then
            log "DROP_RESET drop_count=$drop_count -> 0 (temp=$g_temp soc=$g_soc)"
            drop_count=0
            drop_limit_logged=0
            drop_soc_ref=$g_soc
            last_drop_ms=$now
        elif [ $(( now - last_drop_ms )) -ge 300000 ]; then
            drop_count=$(( drop_count - 1 ))
            last_drop_ms=$now
            log "DROP_DECAY drop_count=$drop_count (no drop for 5min)"
        fi
    else
        drop_soc_ref=$g_soc
    fi
    drop_now=0
    # 防抖：UFCS/PPS 重协商都会短暂经过 5V 基态（实测单采样、1-2s 自愈），
    # 单拍判定会误判成"退出"，曾导致 3 次误判后永久放弃接管。
    if [ "$renegotiate_until_ms" -eq 0 ] || [ $(( renegotiate_until_ms - now )) -le 0 ]; then
        _drop_lo=0
        if [ "$g_chgtype" = "8" ]; then
            [ "$g_vbus_mv" -lt 5500 ] && _drop_lo=1
        else
            [ "$g_vbus_mv" -lt 6000 ] && [ "$saw_high_v" = "1" ] && _drop_lo=1
        fi
        if [ "$_drop_lo" = "1" ]; then
            drop_hits=$(( ${drop_hits:-0} + 1 ))
            [ "$drop_hits" -ge 3 ] && drop_now=1
        else
            drop_hits=0
        fi
    else
        drop_hits=0
        # 可观测性：门控关闭时每 60s 打一行，避免"功能静默不执行"再次查 5 天
        if [ $(( now / 60000 )) -ne $(( ${_gate_log_ms:-0} / 60000 )) ]; then
            _gate_log_ms=$now
            log "DROP_GATE closed now=$now until=$renegotiate_until_ms vbus=$g_vbus_mv"
        fi
    fi
    if [ "$drop_now" = "1" ] && [ "$dropped_to_5v" = "0" ]; then
        drop_hits=0
        dropped_to_5v=1
        drop_count=$((drop_count + 1))
        last_drop_ms=$now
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
        log "THERMAL t=$g_temp pred=$(( g_temp + dt_ema * 60 / 1000 )) tgt=$THERMAL_TARGET ith=$ith_cur ceiling=$ceiling target=$target_current"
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