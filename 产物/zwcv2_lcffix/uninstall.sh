#!/system/bin/sh
case "$0" in
    */*) _udir=${0%/*} ;;
    *)   _udir=. ;;
esac
MODDIR=$(cd "$_udir" 2>/dev/null && pwd)
[ -n "$MODDIR" ] || MODDIR=/data/adb/modules/zwcv2_lcffix

if [ -f "$MODDIR/lib/common.sh" ]; then
    . "$MODDIR/lib/common.sh"
    kill_module_procs all "$MODDIR"
    lcf_set lcf_enable 0 || true
    P=/sys/module/lcffix/parameters/full_hook; [ -w "$P" ] && echo 0 > "$P" 2>/dev/null
    P=/sys/module/lcffix/parameters/ladder_hook; [ -w "$P" ] && echo 0 > "$P" 2>/dev/null
    rmmod lcffix 2>/dev/null
    clear_all_forces
    ht_hold_clear
else
    pids=$(ps -A -o pid,args 2>/dev/null | awk -v md="$MODDIR" '
        index($0, md "/bin/watchdog.sh") ||
        index($0, md "/service.sh") ||
        index($0, md "/bin/charger_wait") ||
        index($0, md "/bin/zwcv2.sh") { print $1 }
    ')
    if [ -n "$pids" ]; then
        kill $pids 2>/dev/null
        sleep 1
        kill -9 $pids 2>/dev/null
    fi
    echo 0 > /sys/module/lcffix/parameters/lcf_enable 2>/dev/null
    rmmod lcffix 2>/dev/null
    VOT_NODES="UFCS_CURR PPS_CURR COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE"
    STOCK_HANDOVER_NODES="VOOC_CURR WIRED_FCC WIRED_ICL"
    for v in $VOT_NODES $STOCK_HANDOVER_NODES; do
        if [ -e "/proc/oplus-votable/$v/force_val" ] || [ -e "/proc/oplus-votable/$v/force_active" ]; then
            chmod 0644 /proc/oplus-votable/$v/force_active /proc/oplus-votable/$v/force_val 2>/dev/null
            echo 0 > /proc/oplus-votable/$v/force_active 2>/dev/null
            echo 0 > /proc/oplus-votable/$v/force_val 2>/dev/null
            chmod 0444 /proc/oplus-votable/$v/force_active /proc/oplus-votable/$v/force_val 2>/dev/null
        fi
    done
    MMI=/sys/devices/virtual/oplus_chg/battery/mmi_charging_enable
    if [ -e "$MMI" ]; then
        chmod 0644 "$MMI" 2>/dev/null
        echo 1 > "$MMI" 2>/dev/null
    fi
    : "${HT_HOLD_FILE:=$MODDIR/logs/.ht_hold}"
    rm -f "$HT_HOLD_FILE" "$MODDIR/logs/.ht_hold" 2>/dev/null
fi

rm -f "$MODDIR/logs/.apdo_learn" 2>/dev/null || true
rm -rf "$MODDIR/logs/.zwcv2.lock" 2>/dev/null || true