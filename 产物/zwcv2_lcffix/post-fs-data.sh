#!/system/bin/sh
# Boot-early stale force cleanup: if the service was SIGKILLed while charging,
# the 12 vote nodes may still hold force_active=1 until the next boot.
for v in UFCS_CURR PPS_CURR VOOC_CURR WIRED_FCC WIRED_ICL COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE; do
    chmod 0644 /proc/oplus-votable/$v/force_active 2>/dev/null
    chmod 0644 /proc/oplus-votable/$v/force_val 2>/dev/null
    echo 0 > /proc/oplus-votable/$v/force_active 2>/dev/null
    echo 0 > /proc/oplus-votable/$v/force_val 2>/dev/null
    chmod 0444 /proc/oplus-votable/$v/force_active 2>/dev/null
    chmod 0444 /proc/oplus-votable/$v/force_val 2>/dev/null
done
exit 0
