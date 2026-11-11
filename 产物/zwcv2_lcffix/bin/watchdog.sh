#!/system/bin/sh
# zwcv2 runtime watchdog: if the service dies (SIGKILL), kill the controller
# and clear all 12 force nodes so the stock charger is not left with stale forces.
# usage: watchdog.sh <service_pid> <moddir>
SERVICE_PID=$1
MODDIR=$2
VOT=$VOT
[ -n "$VOT" ] || VOT=/proc/oplus-votable
VOT_NODES="UFCS_CURR PPS_CURR VOOC_CURR WIRED_FCC WIRED_ICL COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE"
LOG=$LOG
[ -n "$LOG" ] || LOG=/data/local/tmp/zwcv2-watchdog.log
log() { echo "[$(date '+%F %T')] $*" >> "$LOG"; }
log "watchdog start service=$SERVICE_PID moddir=$MODDIR"
while kill -0 "$SERVICE_PID" 2>/dev/null; do sleep 2; done
log "service $SERVICE_PID gone -> cleanup"
pkill -f "$MODDIR/bin/zwcv2.sh" 2>/dev/null
pkill -f "$MODDIR/bin/charger_wait" 2>/dev/null
for v in $VOT_NODES; do
    chmod 0644 "$VOT/$v/force_active" "$VOT/$v/force_val" 2>/dev/null
    echo 0 > "$VOT/$v/force_active" 2>/dev/null
    echo 0 > "$VOT/$v/force_val" 2>/dev/null
    chmod 0444 "$VOT/$v/force_active" "$VOT/$v/force_val" 2>/dev/null
done
# v1.4.0-timer 安全：控制器若在 timer reset 的 mmi=0 窗口被 SIGKILL，恢复充电使能（保持 0644 供系统服务写入）
MMI=/sys/devices/virtual/oplus_chg/battery/mmi_charging_enable
if [ -w "$MMI" ] || [ -e "$MMI" ]; then
    chmod 0644 "$MMI" 2>/dev/null
    echo 1 > "$MMI" 2>/dev/null
    log "watchdog mmi=1"
fi
log "watchdog cleanup done"
