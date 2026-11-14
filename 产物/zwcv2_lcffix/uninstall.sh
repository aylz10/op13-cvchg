#!/system/bin/sh
case "$0" in
    */*) _udir=${0%/*} ;;
    *)   _udir=. ;;
esac
MODDIR=$(cd "$_udir" 2>/dev/null && pwd)
[ -n "$MODDIR" ] || MODDIR=/data/adb/modules/zwcv2_lcffix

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

if [ -f "$MODDIR/lib/common.sh" ]; then
    . "$MODDIR/lib/common.sh"
    lcf_set svooc_curr_ma 0 || true
    lcf_set svooc_curve_soc0 0 || true
    lcf_set lcf_enable 0 || true
    rmmod lcffix 2>/dev/null
    clear_all_forces
else
    echo 0 > /sys/module/lcffix/parameters/svooc_curr_ma 2>/dev/null
    echo 0 > /sys/module/lcffix/parameters/svooc_curve_soc0 2>/dev/null
    echo 0 > /sys/module/lcffix/parameters/lcf_enable 2>/dev/null
    rmmod lcffix 2>/dev/null
    VOT_NODES="UFCS_CURR PPS_CURR VOOC_CURR WIRED_FCC WIRED_ICL COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE"
    for v in $VOT_NODES; do
        chmod 0644 /proc/oplus-votable/$v/force_active /proc/oplus-votable/$v/force_val 2>/dev/null
        echo 0 > /proc/oplus-votable/$v/force_active 2>/dev/null
        echo 0 > /proc/oplus-votable/$v/force_val 2>/dev/null
        chmod 0444 /proc/oplus-votable/$v/force_active /proc/oplus-votable/$v/force_val 2>/dev/null
    done
    MMI=/sys/devices/virtual/oplus_chg/battery/mmi_charging_enable
    if [ -e "$MMI" ]; then
        chmod 0644 "$MMI" 2>/dev/null
        echo 1 > "$MMI" 2>/dev/null
    fi
fi
