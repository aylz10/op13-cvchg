#!/system/bin/sh

# fail-safe：看门狗起手先清掉满充钩子，避免服务异常退出后钩子残留
P=/sys/module/lcffix/parameters/full_hook; [ -w "$P" ] && echo 0 > "$P" 2>/dev/null
P=/sys/module/lcffix/parameters/ladder_hook; [ -w "$P" ] && echo 0 > "$P" 2>/dev/null
# zwcv2 runtime watchdog: if service dies (SIGKILL), kill controller/waiter
# and clear active/handover force nodes + mmi_charging_enable=1.
# usage: watchdog.sh <service_pid> <moddir>
SERVICE_PID=$1
MODDIR=$2
if [ -z "$MODDIR" ] || [ ! -f "$MODDIR/lib/common.sh" ]; then
    case "$0" in
        */*) _wdir=${0%/*} ;;
        *)   _wdir=. ;;
    esac
    MODDIR=$(cd "$_wdir/.." 2>/dev/null && pwd)
fi

if [ -f "$MODDIR/lib/common.sh" ]; then
    . "$MODDIR/lib/common.sh"
else
    : "${VOT:=/proc/oplus-votable}"
    : "${MMI:=/sys/devices/virtual/oplus_chg/battery/mmi_charging_enable}"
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

: "${LOG:=/data/local/tmp/zwcv2-watchdog.log}"
log() { echo "[$(log_ts)] $*" >> "$LOG"; }

log "watchdog start service=$SERVICE_PID moddir=$MODDIR"
while kill -0 "$SERVICE_PID" 2>/dev/null; do sleep 2; done
log "service $SERVICE_PID gone -> cleanup"

if command -v kill_module_procs >/dev/null 2>&1; then
    kill_module_procs children "$MODDIR"
else
    pids=$(ps -A -o pid,args 2>/dev/null | awk -v md="$MODDIR" '
        index($0, md "/bin/zwcv2.sh") ||
        index($0, md "/bin/charger_wait") { print $1 }
    ')
    if [ -n "$pids" ]; then
        kill $pids 2>/dev/null
        sleep 1
        kill -9 $pids 2>/dev/null
    fi
fi

clear_all_forces
# watchdog: clear lcffix hooks (zwcv2 被 SIGKILL 时钩子会残留)
P=/sys/module/lcffix/parameters/full_hook; [ -w "$P" ] && echo 0 > "$P" 2>/dev/null
P=/sys/module/lcffix/parameters/ladder_hook; [ -w "$P" ] && echo 0 > "$P" 2>/dev/null
rm -rf "$MODDIR/logs/.zwcv2.lock" 2>/dev/null
log "watchdog cleanup done"
