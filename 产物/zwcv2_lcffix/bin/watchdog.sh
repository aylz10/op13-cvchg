#!/system/bin/sh
# zwcv2 runtime watchdog: if service dies (SIGKILL), kill controller/waiter
# and clear all 12 force nodes + mmi_charging_enable=1 + SVOOC params.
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
    : "${VOT_NODES:=UFCS_CURR PPS_CURR VOOC_CURR WIRED_FCC WIRED_ICL COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE}"
    log_ts() { date '+%F %T'; }
    clear_all_forces() {
        local v
        for v in $VOT_NODES; do
            chmod 0644 "$VOT/$v/force_active" "$VOT/$v/force_val" 2>/dev/null
            echo 0 > "$VOT/$v/force_active" 2>/dev/null
            echo 0 > "$VOT/$v/force_val" 2>/dev/null
            chmod 0444 "$VOT/$v/force_active" "$VOT/$v/force_val" 2>/dev/null
        done
        if [ -e "$MMI" ]; then
            chmod 0644 "$MMI" 2>/dev/null
            echo 1 > "$MMI" 2>/dev/null
        fi
        [ -w /sys/module/lcffix/parameters/svooc_curr_ma ] && echo 0 > /sys/module/lcffix/parameters/svooc_curr_ma 2>/dev/null
        [ -w /sys/module/lcffix/parameters/svooc_curve_soc0 ] && echo 0 > /sys/module/lcffix/parameters/svooc_curve_soc0 2>/dev/null
    }
fi

: "${LOG:=/data/local/tmp/zwcv2-watchdog.log}"
log() { echo "[$(log_ts)] $*" >> "$LOG"; }

log "watchdog start service=$SERVICE_PID moddir=$MODDIR"
while kill -0 "$SERVICE_PID" 2>/dev/null; do sleep 2; done
log "service $SERVICE_PID gone -> cleanup"

pids=$(ps -A -o pid,args 2>/dev/null | awk -v md="$MODDIR" '
    index($0, md "/bin/zwcv2.sh") ||
    index($0, md "/bin/charger_wait") { print $1 }
')
if [ -n "$pids" ]; then
    kill $pids 2>/dev/null
    sleep 1
    kill -9 $pids 2>/dev/null
fi

clear_all_forces
log "watchdog cleanup done"
