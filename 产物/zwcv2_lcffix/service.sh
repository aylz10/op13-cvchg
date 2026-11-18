#!/system/bin/sh
# fail-safe：服务起手清满充钩子
P=/sys/module/lcffix/parameters/full_hook; [ -w "$P" ] && echo 0 > "$P" 2>/dev/null
P=/sys/module/lcffix/parameters/ladder_hook; [ -w "$P" ] && echo 0 > "$P" 2>/dev/null
# 开机自启服务（UFCS/PPS 多协议恒压 + >=50°C 交还原厂 + watchdog）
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
    if ! enforce_protocol_safety; then
        echo "[$(log_ts)] ALL_PROTOCOLS_DISABLED fail-closed -> PPS_ENABLE=1" >> "$LOG"
    fi
    sync_protocol_disables "$UFCS_ENABLE" "$VOOC_ENABLE" "$PPS_ENABLE"
}

service_sync_lifecycle() {
    local force_clear=${1:-0} _bt=""
    conf_parse_file "$MODDIR/zwcv1.conf"
    read_batt_temp && _bt=$_batt_temp
    if ht_hold_is_active "$_bt" "$ENGAGE_MAX_TEMP" "$ENGAGE_RESUME_TEMP"; then
        if is_num "$_bt" && [ "$_bt" -ge "$ENGAGE_MAX_TEMP" ]; then
            if ! ht_hold_exists; then
                echo "[$(log_ts)] HIGH_TEMP_HOLD_SERVICE temp=$_bt >= $ENGAGE_MAX_TEMP -> stock" >> "$LOG"
            fi
            ht_hold_set
        fi
        clear_all_forces
        return 1
    fi
    if ht_hold_exists; then
        ht_hold_clear
        echo "[$(log_ts)] HIGH_TEMP_RESUME_SERVICE temp=${_bt:-NA} <= $ENGAGE_RESUME_TEMP" >> "$LOG"
    fi
    [ "$force_clear" = "1" ] && clear_all_forces
    apply_protocol_modes
    return 0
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

conf_parse_file "$MODDIR/zwcv1.conf"
_boot_bt=""
read_batt_temp && _boot_bt=$_batt_temp
if ht_hold_is_active "$_boot_bt" "$ENGAGE_MAX_TEMP" "$ENGAGE_RESUME_TEMP"; then
    ht_hold_set
    clear_all_forces
    echo "[$(log_ts)] HIGH_TEMP_BOOT_HOLD temp=${_boot_bt:-NA} max=$ENGAGE_MAX_TEMP resume=$ENGAGE_RESUME_TEMP" >> "$LOG"
else
    ht_hold_clear
    if [ -w "$LCF_PARAM_DIR/puc_stat" ]; then
        read_val "$LCF_PARAM_DIR/puc_stat"; _ps=$_rv
        echo "[$(log_ts)] hooks: puc_stat=$_ps" >> "$LOG"
    else
        echo "[$(log_ts)] ERROR: lcffix 参数目录不可写，钩子无法控制" >> "$LOG"
    fi
    clear_all_forces
    apply_protocol_modes
    echo "[$(log_ts)] pre-wait protocol mode applied (UFCS_ENABLE=$UFCS_ENABLE VOOC_ENABLE=$VOOC_ENABLE PPS_ENABLE=$PPS_ENABLE)" >> "$LOG"
fi

export MODDIR
export LOG_DIR="$LOGDIR"
export CONF="$MODDIR/zwcv1.conf"
while true; do
    service_sync_lifecycle 0 || true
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
    if service_sync_lifecycle 1; then
        echo "[$(log_ts)] pre-start clear forces + protocol mode (UFCS_ENABLE=$UFCS_ENABLE VOOC_ENABLE=$VOOC_ENABLE PPS_ENABLE=$PPS_ENABLE)" >> "$LOG"
    else
        echo "[$(log_ts)] pre-start high-temp hold -> keep stock (forces released)" >> "$LOG"
    fi
    echo "[$(log_ts)] charger online -> start zwcv2" >> "$LOG"
    sh "$MODDIR/bin/zwcv2.sh" >> "$LOG" 2>&1
    rc=$?
    service_sync_lifecycle 1 || true
    echo "[$(log_ts)] zwcv2 exited rc=$rc" >> "$LOG"
    ls -1t "$LOGDIR"/zwcv2-run-*.csv 2>/dev/null | tail -n +$((KEEP_CSV + 1)) | while IFS= read -r f; do rm -f "$f"; done
    read_val /sys/class/power_supply/usb/online
    [ "$_rv" = "1" ] && sleep 60
done
