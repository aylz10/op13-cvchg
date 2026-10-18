#!/system/bin/sh
# zwcv2 runtime watchdog: if the service dies (SIGKILL), kill the controller
# and clear all 12 force nodes so the stock charger is not left with stale forces.
# usage: watchdog.sh <service_pid> <moddir>
SERVICE_PID=$1
MODDIR=$2
VOT=$VOT
[ -n "$VOT" ] || VOT=/proc/oplus-votable
LOG=$LOG
[ -n "$LOG" ] || LOG=/data/local/tmp/zwcv2-watchdog.log
log() { echo "[$(date '+%F %T')] $*" >> "$LOG"; }
log "watchdog start service=$SERVICE_PID moddir=$MODDIR"
while kill -0 "$SERVICE_PID" 2>/dev/null; do sleep 2; done
log "service $SERVICE_PID gone -> cleanup"
pkill -f "$MODDIR/bin/zwcv2.sh" 2>/dev/null
for v in UFCS_CURR PPS_CURR VOOC_CURR WIRED_FCC WIRED_ICL COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE; do
    chmod 0644 "$VOT/$v/force_active" "$VOT/$v/force_val" 2>/dev/null
    echo 0 > "$VOT/$v/force_active" 2>/dev/null
    echo 0 > "$VOT/$v/force_val" 2>/dev/null
    chmod 0444 "$VOT/$v/force_active" "$VOT/$v/force_val" 2>/dev/null
done
log "watchdog cleanup done"
