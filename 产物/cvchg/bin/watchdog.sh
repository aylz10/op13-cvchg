#!/system/bin/sh
# cvchg runtime watchdog: if service.sh dies (e.g. SIGKILL), kill controller/waiter,
# clear active/handover force nodes + kernel hooks + mmi_charging_enable=1.
# usage: watchdog.sh <service_pid> <moddir>
SERVICE_PID=$1
MODDIR=$2

# 严格校验 SERVICE_PID 非空、纯数字（<=9 位防 mksh 32 位回绕）且 > 1
case "$SERVICE_PID" in
    ''|*[!0-9]*) exit 1 ;;
esac
[ "${#SERVICE_PID}" -le 9 ] && [ "$SERVICE_PID" -gt 1 ] || exit 1

if [ -z "$MODDIR" ] || [ ! -f "$MODDIR/lib/common.sh" ]; then
    case "$0" in
        */*) _wdir=${0%/*} ;;
        *)   _wdir=. ;;
    esac
    MODDIR=$(cd "$_wdir/.." 2>/dev/null && pwd)
fi
[ -n "$MODDIR" ] || MODDIR=/data/adb/modules/cvchg

if [ -f "$MODDIR/lib/common.sh" ]; then
    . "$MODDIR/lib/common.sh"
else
    : "${VOT:=/proc/oplus-votable}"
    : "${MMI:=/sys/devices/virtual/oplus_chg/battery/mmi_charging_enable}"
    : "${CVCHG_PARAM_DIR:=/sys/module/cvchg/parameters}"
    : "${VOT_NODES:=UFCS_CURR PPS_CURR COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE}"
    : "${STOCK_HANDOVER_NODES:=VOOC_CURR WIRED_FCC WIRED_ICL}"
    log_ts() { date '+%F %T'; }
    clear_all_forces() {
        local v
        for v in $VOT_NODES $STOCK_HANDOVER_NODES; do
            if [ -e "$VOT/$v/force_val" ] || [ -e "$VOT/$v/force_active" ]; then
                chmod 0644 "$VOT/$v/force_active" "$VOT/$v/force_val" 2>/dev/null
                echo 0 > "$VOT/$v/force_active" 2>/dev/null
                echo 0 > "$VOT/$v/force_val" 2>/dev/null
                chmod 0444 "$VOT/$v/force_active" "$VOT/$v/force_val" 2>/dev/null
            fi
        done
        if [ -e "$MMI" ]; then
            chmod 0644 "$MMI" 2>/dev/null
            echo 1 > "$MMI" 2>/dev/null
        fi
    }
fi

: "${LOG:=/data/local/tmp/cvchg-watchdog.log}"
log() { echo "[$(log_ts)] $*" >> "$LOG"; }

wd_clear_hooks() {
    if command -v clear_kernel_hooks >/dev/null 2>&1; then
        clear_kernel_hooks
    else
        local p
        for p in "${CVCHG_PARAM_DIR:-/sys/module/cvchg/parameters}/full_hook" \
                 "${CVCHG_PARAM_DIR:-/sys/module/cvchg/parameters}/ladder_hook"; do
            [ -w "$p" ] && echo 0 > "$p" 2>/dev/null
        done
    fi
}

wd_read_lock_pid() {
    _lock_pid=""
    if [ -r "$MODDIR/logs/.service.lock/pid" ]; then
        read -r _lock_pid < "$MODDIR/logs/.service.lock/pid" 2>/dev/null
        _lock_pid=${_lock_pid#"${_lock_pid%%[![:space:]]*}"}
        _lock_pid=${_lock_pid%"${_lock_pid##*[![:space:]]}"}
    fi
    case "$_lock_pid" in
        ''|*[!0-9]*) _lock_pid="" ;;
    esac
    if [ -n "$_lock_pid" ] && { [ "${#_lock_pid}" -gt 9 ] || [ "$_lock_pid" -le 1 ]; }; then
        _lock_pid=""
    fi
}

wd_lock_owner_alive() {
    local lp=$1 is_svc=1
    [ -n "$lp" ] && [ "$lp" != "$SERVICE_PID" ] && kill -0 "$lp" 2>/dev/null || return 1
    if [ -r "/proc/$lp/cmdline" ]; then
        case "$(tr '\0' ' ' < "/proc/$lp/cmdline" 2>/dev/null)" in
            *service.sh*) is_svc=1 ;;
            *) is_svc=0 ;;
        esac
    fi
    [ "$is_svc" = "1" ]
}

wd_find_other_service() {
    _other_svc=""
    if command -v find_module_pids >/dev/null 2>&1; then
        find_module_pids "$MODDIR"
        if [ -n "$SVC_PID" ] && [ "$SVC_PID" != "0" ] && [ "$SVC_PID" != "$SERVICE_PID" ] && kill -0 "$SVC_PID" 2>/dev/null; then
            _other_svc=$SVC_PID
            return 0
        fi
    else
        local sp=""
        sp=$( { ps -A -o pid,cmdline 2>/dev/null || ps -A -o pid,args 2>/dev/null; } | awk -v md="$MODDIR" -v old="$SERVICE_PID" '
            index($0, md "/service.sh") && $1 != old { print $1; exit }
        ')
        case "$sp" in
            ''|*[!0-9]*) sp="" ;;
        esac
        if [ -n "$sp" ] && [ "${#sp}" -le 9 ] && [ "$sp" -gt 1 ] && kill -0 "$sp" 2>/dev/null; then
            _other_svc=$sp
            return 0
        fi
    fi
    return 1
}

log "watchdog start service=$SERVICE_PID moddir=$MODDIR"
while kill -0 "$SERVICE_PID" 2>/dev/null; do sleep 2; done

# 防止服务 SIGKILL 后 2s 内快速重启时误杀新实例：
# 同时检查 .service.lock/pid 与进程表（覆盖锁刚被 mv 重夺或仍在 sleep 0.2 的窗口）
wd_read_lock_pid
if wd_lock_owner_alive "$_lock_pid"; then
    log "service $SERVICE_PID replaced by new service $_lock_pid (lock) -> skip cleanup"
    exit 0
fi
if wd_find_other_service; then
    log "service $SERVICE_PID replaced by new service $_other_svc (proc) -> skip cleanup"
    exit 0
fi

log "service $SERVICE_PID gone -> cleanup"

if command -v kill_module_procs >/dev/null 2>&1; then
    kill_module_procs children "$MODDIR"
else
    pids=$( { ps -A -o pid,cmdline 2>/dev/null || ps -A -o pid,args 2>/dev/null; } | awk -v md="$MODDIR" '
        index($0, md "/bin/cvchg.sh") ||
        index($0, md "/bin/charger_wait") || $2 == "charger_wait" { print $1 }
    ')
    if [ -n "$pids" ]; then
        kill $pids 2>/dev/null
        sleep 1
        kill -9 $pids 2>/dev/null
    fi
fi

clear_all_forces
wd_clear_hooks
rm -rf "$MODDIR/logs/.cvchg.lock" "$MODDIR/logs"/.*.lock.stale.* 2>/dev/null
rm -f "$MODDIR/logs/.thermal" "$MODDIR/logs/.state" \
      "$MODDIR/logs/.thermal.tmp."* "$MODDIR/logs/.state.tmp."* 2>/dev/null
# 重新读取 .service.lock/pid 并复核进程表，防止 kill_module_procs 期间新起 service.sh 的活锁被误删
wd_read_lock_pid
if wd_lock_owner_alive "$_lock_pid"; then
    log "skip removing .service.lock (held by live service $_lock_pid)"
elif wd_find_other_service; then
    log "skip removing .service.lock (live service $_other_svc in proc)"
elif [ -z "$_lock_pid" ] || [ "$_lock_pid" = "$SERVICE_PID" ] || ! kill -0 "$_lock_pid" 2>/dev/null; then
    rm -rf "$MODDIR/logs/.service.lock" 2>/dev/null
fi
log "watchdog cleanup done"
