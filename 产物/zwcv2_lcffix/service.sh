#!/system/bin/sh
# zwcv2 + lcffix 开机自启服务 v1.4.2-timer（实验分支；timer-only；UFCS/PPS/SVOOC + PPS 5V + watchdog）
# v1.3.1：UFCS_ENABLE=0 的 UFCS_DISABLE 必须在“未插电”时预置，否则插上后已经握手 UFCS，
#         再置 disable 只会掉 5V，充电器不会重新选 SVOOC/PPS。
# v1.3：启动前/子进程退出后清全部 12 个 force（3 CURR + 2 SVOOC 附加 + 4 DISABLE + 3 公共）。
# v1.4.2-timer：clear_forces 同步恢复 mmi_charging_enable=1 (0644)，防止控制器被单独 SIGKILL 时停充残留。
MODDIR=$(dirname "$0")
LOGDIR=$MODDIR/logs
KEEP_CSV=10
KEEP_LOG=2
VOT_NODES="UFCS_CURR PPS_CURR VOOC_CURR WIRED_FCC WIRED_ICL COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE"
MMI=/sys/devices/virtual/oplus_chg/battery/mmi_charging_enable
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

echo "[$(date '+%F %T')] service start MODDIR=$MODDIR" >> $LOG

# runtime watchdog: if this service is SIGKILLed, clear the 12 force nodes + restore mmi=1
LOG="$LOG" setsid sh "$MODDIR/bin/watchdog.sh" $$ "$MODDIR" >> "$LOG" 2>&1 &

clear_forces() {
    local v
    for v in $VOT_NODES; do
        chmod 0644 /proc/oplus-votable/$v/force_active /proc/oplus-votable/$v/force_val 2>/dev/null
        echo 0 > /proc/oplus-votable/$v/force_active 2>/dev/null
        echo 0 > /proc/oplus-votable/$v/force_val 2>/dev/null
        chmod 0444 /proc/oplus-votable/$v/force_active /proc/oplus-votable/$v/force_val 2>/dev/null
    done
    if [ -e "$MMI" ]; then
        chmod 0644 "$MMI" 2>/dev/null
        echo 1 > "$MMI" 2>/dev/null
    fi
}

set_disable() {
    local n=$1 v=$2
    chmod 0644 /proc/oplus-votable/$n/force_active /proc/oplus-votable/$n/force_val 2>/dev/null
    echo 0 > /proc/oplus-votable/$n/force_active 2>/dev/null
    echo "$v" > /proc/oplus-votable/$n/force_val 2>/dev/null
    if [ "$v" = "1" ]; then
        echo 1 > /proc/oplus-votable/$n/force_active 2>/dev/null
    else
        echo 0 > /proc/oplus-votable/$n/force_active 2>/dev/null
    fi
    chmod 0444 /proc/oplus-votable/$n/force_active /proc/oplus-votable/$n/force_val 2>/dev/null
}

lcffix_ok() {
    grep -q '^lcffix ' /proc/modules 2>/dev/null || return 1
    [ "$(cat /sys/module/lcffix/parameters/lcf_enable 2>/dev/null)" = "Y" ] || return 1
    return 0
}

apply_ufcs_mode() {
    local e k v
    e=1
    if [ -f "$MODDIR/zwcv1.conf" ]; then
        while IFS='=' read -r k v || [ -n "$k" ]; do
            k=${k%%#*}
            k=${k#"${k%%[![:space:]]*}"}
            k=${k%"${k##*[![:space:]]}"}
            [ "$k" = "UFCS_ENABLE" ] || continue
            v=${v%%#*}
            v=${v#"${v%%[![:space:]]*}"}
            v=${v%"${v##*[![:space:]]}"}
            case "$v" in 0|1) e=$v ;; esac
        done < "$MODDIR/zwcv1.conf"
    fi
    if [ "$e" = "0" ] && ! lcffix_ok; then
        echo "[$(date '+%F %T')] lcffix not armed -> fail-closed force UFCS_ENABLE=1" >> $LOG
        e=1
    fi
    if [ "$e" = "0" ]; then
        set_disable UFCS_DISABLE 1
    else
        set_disable UFCS_DISABLE 0
    fi
    set_disable PPS_DISABLE 0
    set_disable VOOC_DISABLE 0
}

i=0
while [ $i -lt 120 ]; do
    [ "$(getprop sys.boot_completed)" = "1" ] && break
    sleep 2
    i=$((i + 1))
done
sleep 25

if grep -q lcffix /proc/modules 2>/dev/null; then
    echo "[$(date '+%F %T')] lcffix already loaded" >> $LOG
else
    insmod $MODDIR/bin/lcffix.ko >> $LOG 2>&1
    echo "[$(date '+%F %T')] insmod lcffix rc=$?" >> $LOG
fi

if [ -w /sys/module/lcffix/parameters/lcf_enable ]; then
    echo 1 > /sys/module/lcffix/parameters/lcf_enable
    echo "[$(date '+%F %T')] armed: enable=$(cat /sys/module/lcffix/parameters/lcf_enable) stat=$(cat /sys/module/lcffix/parameters/lcf_stat)" >> $LOG
else
    echo "[$(date '+%F %T')] ERROR: lcf_enable 不可写，LCF 屏蔽未生效" >> $LOG
fi

clear_forces
apply_ufcs_mode
echo "[$(date '+%F %T')] pre-wait UFCS mode applied" >> $LOG

export LOG_DIR="$LOGDIR"
export CONF="$MODDIR/zwcv1.conf"
while true; do
    apply_ufcs_mode
    if [ -x $MODDIR/bin/charger_wait ]; then
        $MODDIR/bin/charger_wait
        rc=$?
        if [ $rc -ne 0 ]; then
            echo "[$(date '+%F %T')] charger_wait rc=$rc, fallback 30s" >> $LOG
            sleep 30
            continue
        fi
    else
        echo "[$(date '+%F %T')] 缺 charger_wait，回退 30s 轮询" >> $LOG
        while [ "$(cat /sys/class/power_supply/usb/online 2>/dev/null)" != "1" ]; do sleep 30; done
    fi
    sleep 3
    clear_forces
    apply_ufcs_mode
    echo "[$(date '+%F %T')] pre-start clear 12 forces + UFCS mode" >> $LOG
    echo "[$(date '+%F %T')] charger online -> start zwcv2" >> $LOG
    sh $MODDIR/bin/zwcv2.sh >> $LOG 2>&1
    rc=$?
    clear_forces
    apply_ufcs_mode
    echo "[$(date '+%F %T')] zwcv2 exited rc=$rc" >> $LOG
    ls -1t $LOGDIR/zwcv2-run-*.csv 2>/dev/null | tail -n +$((KEEP_CSV + 1)) | while read f; do rm -f "$f"; done
    [ "$(cat /sys/class/power_supply/usb/online 2>/dev/null)" = "1" ] && sleep 60
done
