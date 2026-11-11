#!/system/bin/sh
MODDIR=$(dirname "$0")
pkill -f "$MODDIR/bin/watchdog.sh" 2>/dev/null
pkill -f "$MODDIR/service.sh" 2>/dev/null
pkill -f "$MODDIR/bin/charger_wait" 2>/dev/null
pkill -f zwcv2.sh 2>/dev/null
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
chmod 0644 "$MMI" 2>/dev/null
echo 1 > "$MMI" 2>/dev/null
