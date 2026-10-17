#!/system/bin/sh
echo 0 > /sys/module/lcffix/parameters/lcf_enable 2>/dev/null
rmmod lcffix 2>/dev/null
pkill -f zwcv2.sh 2>/dev/null
for v in UFCS_CURR PPS_CURR VOOC_CURR WIRED_FCC WIRED_ICL COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE; do
    echo 0 > /proc/oplus-votable/$v/force_active 2>/dev/null
    echo 0 > /proc/oplus-votable/$v/force_val 2>/dev/null
done
echo 1 > /sys/devices/virtual/oplus_chg/battery/mmi_charging_enable 2>/dev/null
