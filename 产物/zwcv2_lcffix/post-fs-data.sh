#!/system/bin/sh
# Boot-early stale force cleanup: if the service was SIGKILLed while charging,
# the 12 vote nodes or mmi_charging_enable may still hold stale state until boot.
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
exit 0
