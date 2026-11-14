#!/system/bin/sh
# zwcv2 + lcffix 开机自启服务 v1.4.2-timer（UFCS/PPS/SVOOC 多协议恒压 + >=50°C 交还原厂 + watchdog）
case "$0" in
    */*) _sdir=${0%/*} ;;
    *)   _sdir=. ;;
esac
MODDIR=$(cd "$_sdir" 2>/dev/null && pwd)
[ -n "$MODDIR" ] || MODDIR=/data/adb/modules/zwcv2_lcffix

. "$MODDIR/lib/common.sh"

LOGDIR=$MODDIR/logs
KEEP_CSV=10
KEEP_LOG=2
mkdir -p "$LOGDIR" 2>/dev/null
LOG=$LOGDIR/zwcv2_lcffix.log

if [ -f "$LOG" ]; then
    i=$KEEP_LOG
    while [ $i -ge 1 ]; do
        prev=$((i - 1))
        [ -f "$LOG.$prev" ] && mv -f "$LOG.$prev" "$LOG.$i"
        i=$((i - 1))
    done
    mv -f "$LOG" "$LOG.1"
fi

echo "[$(log_ts)] service start MODDIR=$MODDIR" >> "$LOG"

# runtime watchdog: if this service is SIGKILLed, kill children and clear all forces + mmi=1
LOG="$LOG" setsid sh "$MODDIR/bin/watchdog.sh" $$ "$MODDIR" >> "$LOG" 2>&1 &

apply_protocol_modes() {
    conf_parse_file "$MODDIR/zwcv1.conf"
    if [ "$UFCS_ENABLE" = "0" ] && ! lcffix_armed; then
        echo "[$(log_ts)] lcffix not armed -> fail-closed force UFCS_ENABLE=1" >> "$LOG"
        UFCS_ENABLE=1
    fi
    if [ "$UFCS_ENABLE" = "0" ]; then
        set_disable_node UFCS_DISABLE 1 || true
    else
        set_disable_node UFCS_DISABLE 0 || true
    fi
    set_disable_node PPS_DISABLE 0 || true
    set_disable_node VOOC_DISABLE 0 || true
    lcf_set svooc_curve_soc0 "$SVOOC_CURVE_UNLOCK" || true
    lcf_set svooc_max_ma "$SVOOC_MAX_MA" || true
}

i=0
while [ $i -lt 120 ]; do
    [ "$(getprop sys.boot_completed)" = "1" ] && break
    sleep 2
    i=$((i + 1))
done
sleep 25

if lcffix_loaded; then
    echo "[$(log_ts)] lcffix already loaded" >> "$LOG"
else
    insmod "$MODDIR/bin/lcffix.ko" >> "$LOG" 2>&1
    echo "[$(log_ts)] insmod lcffix rc=$?" >> "$LOG"
fi

if [ -w "$LCF_PARAM_DIR/lcf_enable" ]; then
    lcf_set lcf_enable 1 || true
    read_val "$LCF_PARAM_DIR/lcf_enable"; _en=$_rv
    read_val "$LCF_PARAM_DIR/lcf_stat"; _st=$_rv
    read_val "$LCF_PARAM_DIR/svooc_stat"; _sv=$_rv
    echo "[$(log_ts)] armed: enable=$_en stat=$_st svooc=$_sv" >> "$LOG"
else
    echo "[$(log_ts)] ERROR: lcf_enable 不可写，LCF/SVOOC hooks 未生效" >> "$LOG"
fi

clear_all_forces
apply_protocol_modes
echo "[$(log_ts)] pre-wait UFCS+SVOOC mode applied (max_ma=$SVOOC_MAX_MA)" >> "$LOG"

export MODDIR
export LOG_DIR="$LOGDIR"
export CONF="$MODDIR/zwcv1.conf"
while true; do
    apply_protocol_modes
    if [ -x "$MODDIR/bin/charger_wait" ]; then
        "$MODDIR/bin/charger_wait"
        rc=$?
        if [ $rc -ne 0 ]; then
            echo "[$(log_ts)] charger_wait rc=$rc, fallback 30s" >> "$LOG"
            sleep 30
            continue
        fi
    else
        echo "[$(log_ts)] 缺 charger_wait，回退 30s 轮询" >> "$LOG"
        while true; do
            read_val /sys/class/power_supply/usb/online
            [ "$_rv" = "1" ] && break
            sleep 30
        done
    fi
    sleep 3
    clear_all_forces
    apply_protocol_modes
    echo "[$(log_ts)] pre-start clear 12 forces + UFCS+SVOOC mode" >> "$LOG"
    echo "[$(log_ts)] charger online -> start zwcv2" >> "$LOG"
    sh "$MODDIR/bin/zwcv2.sh" >> "$LOG" 2>&1
    rc=$?
    clear_all_forces
    apply_protocol_modes
    echo "[$(log_ts)] zwcv2 exited rc=$rc" >> "$LOG"
    ls -1t "$LOGDIR"/zwcv2-run-*.csv 2>/dev/null | tail -n +$((KEEP_CSV + 1)) | while IFS= read -r f; do rm -f "$f"; done
    read_val /sys/class/power_supply/usb/online
    [ "$_rv" = "1" ] && sleep 60
done
