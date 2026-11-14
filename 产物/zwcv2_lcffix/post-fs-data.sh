#!/system/bin/sh
# Boot-early stale force cleanup: if the service was SIGKILLed while charging,
# the 12 vote nodes or mmi_charging_enable may still hold stale state until boot.
case "$0" in
    */*) _pdir=${0%/*} ;;
    *)   _pdir=. ;;
esac
MODDIR=$(cd "$_pdir" 2>/dev/null && pwd)
[ -n "$MODDIR" ] || MODDIR=/data/adb/modules/zwcv2_lcffix

if [ -f "$MODDIR/lib/common.sh" ]; then
    . "$MODDIR/lib/common.sh"
    clear_all_forces
else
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
    [ -w /sys/module/lcffix/parameters/svooc_curr_ma ] && echo 0 > /sys/module/lcffix/parameters/svooc_curr_ma 2>/dev/null
    [ -w /sys/module/lcffix/parameters/svooc_curve_soc0 ] && echo 0 > /sys/module/lcffix/parameters/svooc_curve_soc0 2>/dev/null
fi
exit 0
