#!/system/bin/sh
# 恒压充电模块 WebUI backend CLI (POSIX/mksh, zero-fork optimized)
# Outputs ASCII KEY=VALUE lines for KernelSU WebUI (window.ksu.exec).

case "$0" in
    */*) _wdir=${0%/*} ;;
    *)   _wdir=. ;;
esac
MODDIR=$(cd "$_wdir/.." 2>/dev/null && pwd)
if [ -z "$MODDIR" ] || [ ! -f "$MODDIR/module.prop" ]; then
    [ -f /data/adb/modules/zwcv2_lcffix/module.prop ] && MODDIR=/data/adb/modules/zwcv2_lcffix
fi
[ -n "$MODDIR" ] || MODDIR=/data/adb/modules/zwcv2_lcffix

CONF="$MODDIR/zwcv1.conf"
LOGDIR="$MODDIR/logs"
LOGFILE="$LOGDIR/zwcv2_lcffix.log"
PROP="$MODDIR/module.prop"
VOT=/proc/oplus-votable
BATTDIR=/sys/devices/virtual/oplus_chg/battery
ADP=/sys/devices/virtual/oplus_chg/common/adapter_power
CPA=/sys/class/oplus_chg/common/cpa_power
MMI="$BATTDIR/mmi_charging_enable"
VOT_NODES="UFCS_CURR PPS_CURR VOOC_CURR WIRED_FCC WIRED_ICL COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE"

is_num() {
    case "$1" in ''|*[!0-9]*) return 1 ;; *) return 0 ;; esac
}

# Zero-fork file read into global $_rv
read_val() {
    _rv=""
    [ -r "$1" ] && read -r _rv < "$1" 2>/dev/null
    _rv=${_rv#"${_rv%%[![:space:]]*}"}
    _rv=${_rv%"${_rv##*[![:space:]]}"}
}

read_num_val() {
    read_val "$1"
    is_num "$_rv" || _rv=0
}

lcffix_loaded() {
    grep -q '^lcffix ' /proc/modules 2>/dev/null
}

lcffix_armed() {
    lcffix_loaded || return 1
    read_val /sys/module/lcffix/parameters/lcf_enable
    [ "$_rv" = "Y" ] || return 1
    return 0
}

set_disable_node() {
    local n=$1 v=$2
    [ -e "$VOT/$n/force_val" ] || return 1
    chmod 0644 "$VOT/$n/force_active" "$VOT/$n/force_val" 2>/dev/null
    echo 0 > "$VOT/$n/force_active" 2>/dev/null
    echo "$v" > "$VOT/$n/force_val" 2>/dev/null
    if [ "$v" = "1" ]; then
        echo 1 > "$VOT/$n/force_active" 2>/dev/null
    else
        echo 0 > "$VOT/$n/force_active" 2>/dev/null
    fi
    chmod 0444 "$VOT/$n/force_active" "$VOT/$n/force_val" 2>/dev/null
    return 0
}

clear_all_forces() {
    local v
    for v in $VOT_NODES; do
        chmod 0644 "$VOT/$v/force_active" "$VOT/$v/force_val" 2>/dev/null
        echo 0 > "$VOT/$v/force_active" 2>/dev/null
        echo 0 > "$VOT/$v/force_val" 2>/dev/null
        chmod 0444 "$VOT/$v/force_active" "$VOT/$v/force_val" 2>/dev/null
    done
    if [ -e "$MMI" ]; then
        chmod 0644 "$MMI" 2>/dev/null
        echo 1 > "$MMI" 2>/dev/null
    fi
}

cap_from_power() {
    local mw=$1 w
    is_num "$mw" || { _cap=0; return; }
    [ "$mw" -gt 0 ] || { _cap=0; return; }
    w=$(( (mw + 500) / 1000 ))
    case "$w" in
        10) _cap=1000 ;;
        15) _cap=1500 ;;
        20) _cap=2000 ;;
        22) _cap=2200 ;;
        25) _cap=2500 ;;
        30) _cap=3000 ;;
        35) _cap=3500 ;;
        40) _cap=4000 ;;
        45) _cap=4500 ;;
        50) _cap=5000 ;;
        65) _cap=6500 ;;
        75) _cap=7000 ;;
        80|88) _cap=7300 ;;
        100) _cap=9100 ;;
        120) _cap=10900 ;;
        150) _cap=13700 ;;
        *) _cap=$(( mw / 11 )) ;;
    esac
}

load_conf_effective() {
    CFG_TEMP_PRESET=balanced
    CFG_UFCS_ENABLE=1
    CFG_SOC_CV_ONLY=85
    CFG_VBAT_CV_ONLY=4560
    CFG_FAILSAFE_HOLD_TICKS=3
    CFG_SETPOINT=4560
    CFG_VOLT_MAX=4565
    CFG_WARN_ZONE=4500
    CFG_STOP_ZONE=4530
    CFG_HARD_RED=4570
    CFG_FAILSAFE=4575
    CFG_FV_TARGET=4500
    CFG_TEMP_DERATE_TLO=410
    CFG_TEMP_DERATE_TMID=450
    CFG_TEMP_DERATE_THI=520
    CFG_DERATE_I_STAR=4877
    CFG_DERATE_FLOOR_MA=910
    CFG_TIMER_RESET_ENABLE=1
    CFG_TIMER_RESET_INTERVAL=180
    CFG_TIMER_RESET_SOC=80
    CFG_TIMER_RESET_MAX=8
    CFG_TIMER_RESET_PULSE_MS=2000
    CFG_TIMER_RESET_VBAT_MARGIN=50
    CFG_PPS_FULL_VBAT=4460
    CFG_PPS_5V_MA=3000
    CFG_CAP_MAX=9100
    CFG_PRESET_OVERRIDE=0

    local k v ov_tlo="" ov_tmid="" ov_thi="" ov_istar="" ov_floor=""
    if [ -f "$CONF" ]; then
        while IFS='=' read -r k v || [ -n "$k" ]; do
            k=${k%%#*}
            k=${k#"${k%%[![:space:]]*}"}
            k=${k%"${k##*[![:space:]]}"}
            [ -n "$k" ] || continue
            v=${v%%#*}
            v=${v#"${v%%[![:space:]]*}"}
            v=${v%"${v##*[![:space:]]}"}
            case "$k" in
                TEMP_PRESET)
                    case "$v" in comfort|balanced|aggressive|custom) CFG_TEMP_PRESET=$v ;; esac
                    ;;
                UFCS_ENABLE)
                    case "$v" in 0|1) CFG_UFCS_ENABLE=$v ;; esac
                    ;;
                TIMER_RESET_ENABLE)
                    case "$v" in 0|1) CFG_TIMER_RESET_ENABLE=$v ;; esac
                    ;;
                SETPOINT|VOLT_MAX|WARN_ZONE|STOP_ZONE|HARD_RED|FAILSAFE|FAILSAFE_HOLD_TICKS|TEMP_DERATE_TLO|TEMP_DERATE_TMID|TEMP_DERATE_THI|DERATE_I_STAR|DERATE_FLOOR_MA|TIMER_RESET_VBAT_MARGIN|TIMER_RESET_INTERVAL|TIMER_RESET_SOC|TIMER_RESET_MAX|TIMER_RESET_PULSE_MS|FV_TARGET|SOC_CV_ONLY|VBAT_CV_ONLY|PPS_FULL_VBAT|PPS_5V_MA|CAP_MAX)
                    if is_num "$v"; then
                        case "$k" in
                            SETPOINT) CFG_SETPOINT=$v ;;
                            VOLT_MAX) CFG_VOLT_MAX=$v ;;
                            WARN_ZONE) CFG_WARN_ZONE=$v ;;
                            STOP_ZONE) CFG_STOP_ZONE=$v ;;
                            HARD_RED) CFG_HARD_RED=$v ;;
                            FAILSAFE) CFG_FAILSAFE=$v ;;
                            FAILSAFE_HOLD_TICKS) CFG_FAILSAFE_HOLD_TICKS=$v ;;
                            TEMP_DERATE_TLO) ov_tlo=$v; CFG_PRESET_OVERRIDE=1 ;;
                            TEMP_DERATE_TMID) ov_tmid=$v; CFG_PRESET_OVERRIDE=1 ;;
                            TEMP_DERATE_THI) ov_thi=$v; CFG_PRESET_OVERRIDE=1 ;;
                            DERATE_I_STAR) ov_istar=$v; CFG_PRESET_OVERRIDE=1 ;;
                            DERATE_FLOOR_MA) ov_floor=$v; CFG_PRESET_OVERRIDE=1 ;;
                            TIMER_RESET_VBAT_MARGIN) CFG_TIMER_RESET_VBAT_MARGIN=$v ;;
                            TIMER_RESET_INTERVAL) CFG_TIMER_RESET_INTERVAL=$v ;;
                            TIMER_RESET_SOC) CFG_TIMER_RESET_SOC=$v ;;
                            TIMER_RESET_MAX) CFG_TIMER_RESET_MAX=$v ;;
                            TIMER_RESET_PULSE_MS) CFG_TIMER_RESET_PULSE_MS=$v ;;
                            FV_TARGET) CFG_FV_TARGET=$v ;;
                            SOC_CV_ONLY) CFG_SOC_CV_ONLY=$v ;;
                            VBAT_CV_ONLY) CFG_VBAT_CV_ONLY=$v ;;
                            PPS_FULL_VBAT) CFG_PPS_FULL_VBAT=$v ;;
                            PPS_5V_MA) CFG_PPS_5V_MA=$v ;;
                            CAP_MAX) CFG_CAP_MAX=$v ;;
                        esac
                    fi
                    ;;
            esac
        done < "$CONF"
    fi

    case "$CFG_TEMP_PRESET" in
        comfort)
            CFG_TEMP_DERATE_TLO=380; CFG_TEMP_DERATE_TMID=400; CFG_TEMP_DERATE_THI=480
            CFG_DERATE_I_STAR=4109; CFG_DERATE_FLOOR_MA=910
            ;;
        aggressive)
            CFG_TEMP_DERATE_TLO=420; CFG_TEMP_DERATE_TMID=480; CFG_TEMP_DERATE_THI=550
            CFG_DERATE_I_STAR=5453; CFG_DERATE_FLOOR_MA=910
            ;;
        balanced|*)
            CFG_TEMP_DERATE_TLO=410; CFG_TEMP_DERATE_TMID=450; CFG_TEMP_DERATE_THI=520
            CFG_DERATE_I_STAR=4877; CFG_DERATE_FLOOR_MA=910
            ;;
    esac
    [ -n "$ov_tlo" ] && CFG_TEMP_DERATE_TLO=$ov_tlo
    [ -n "$ov_tmid" ] && CFG_TEMP_DERATE_TMID=$ov_tmid
    [ -n "$ov_thi" ] && CFG_TEMP_DERATE_THI=$ov_thi
    [ -n "$ov_istar" ] && CFG_DERATE_I_STAR=$ov_istar
    [ -n "$ov_floor" ] && CFG_DERATE_FLOOR_MA=$ov_floor
    if [ "$CFG_TEMP_DERATE_TLO" -ge "$CFG_TEMP_DERATE_TMID" ] || [ "$CFG_TEMP_DERATE_TMID" -ge "$CFG_TEMP_DERATE_THI" ]; then
        CFG_TEMP_PRESET=balanced
        CFG_PRESET_OVERRIDE=0
        CFG_TEMP_DERATE_TLO=410; CFG_TEMP_DERATE_TMID=450; CFG_TEMP_DERATE_THI=520
        CFG_DERATE_I_STAR=4877; CFG_DERATE_FLOOR_MA=910
    fi
    [ "$CFG_DERATE_FLOOR_MA" -lt 300 ] || [ "$CFG_DERATE_FLOOR_MA" -gt 2000 ] && CFG_DERATE_FLOOR_MA=910
    [ "$CFG_DERATE_I_STAR" -lt "$CFG_DERATE_FLOOR_MA" ] && CFG_DERATE_I_STAR=$CFG_DERATE_FLOOR_MA
    [ "$CFG_SETPOINT" -lt 4300 ] || [ "$CFG_SETPOINT" -gt 4585 ] && CFG_SETPOINT=4560
    [ "$CFG_VOLT_MAX" -lt "$CFG_SETPOINT" ] || [ "$CFG_VOLT_MAX" -gt 4600 ] && CFG_VOLT_MAX=$((CFG_SETPOINT + 5))
    [ "$CFG_STOP_ZONE" -lt 4300 ] || [ "$CFG_STOP_ZONE" -ge "$CFG_SETPOINT" ] && CFG_STOP_ZONE=$((CFG_SETPOINT - 30))
    [ "$CFG_WARN_ZONE" -lt 4300 ] || [ "$CFG_WARN_ZONE" -ge "$CFG_STOP_ZONE" ] && CFG_WARN_ZONE=$((CFG_STOP_ZONE - 30))
    [ "$CFG_HARD_RED" -le "$CFG_SETPOINT" ] || [ "$CFG_HARD_RED" -gt 4595 ] && CFG_HARD_RED=$((CFG_SETPOINT + 10))
    [ "$CFG_FAILSAFE" -le "$CFG_HARD_RED" ] || [ "$CFG_FAILSAFE" -gt 4600 ] && CFG_FAILSAFE=$((CFG_HARD_RED + 5))
    [ "$CFG_FAILSAFE_HOLD_TICKS" -lt 1 ] || [ "$CFG_FAILSAFE_HOLD_TICKS" -gt 10 ] && CFG_FAILSAFE_HOLD_TICKS=3
    [ "$CFG_SOC_CV_ONLY" -gt 100 ] && CFG_SOC_CV_ONLY=85
    [ "$CFG_VBAT_CV_ONLY" -lt 4000 ] || [ "$CFG_VBAT_CV_ONLY" -gt 4600 ] && CFG_VBAT_CV_ONLY=4560
    [ "$CFG_PPS_FULL_VBAT" -lt 4400 ] || [ "$CFG_PPS_FULL_VBAT" -gt 4560 ] && CFG_PPS_FULL_VBAT=4460
    [ "$CFG_PPS_5V_MA" -lt 300 ] || [ "$CFG_PPS_5V_MA" -gt 3000 ] && CFG_PPS_5V_MA=3000
    [ "$CFG_CAP_MAX" -lt 500 ] || [ "$CFG_CAP_MAX" -gt 9100 ] && CFG_CAP_MAX=9100
    [ "$CFG_TIMER_RESET_VBAT_MARGIN" -lt 0 ] || [ "$CFG_TIMER_RESET_VBAT_MARGIN" -gt 200 ] && CFG_TIMER_RESET_VBAT_MARGIN=50
    [ "$CFG_TIMER_RESET_INTERVAL" -lt 30 ] || [ "$CFG_TIMER_RESET_INTERVAL" -gt 3600 ] && CFG_TIMER_RESET_INTERVAL=180
    [ "$CFG_TIMER_RESET_SOC" -lt 1 ] || [ "$CFG_TIMER_RESET_SOC" -gt 100 ] && CFG_TIMER_RESET_SOC=80
    [ "$CFG_TIMER_RESET_MAX" -lt 0 ] || [ "$CFG_TIMER_RESET_MAX" -gt 20 ] && CFG_TIMER_RESET_MAX=8
    [ "$CFG_TIMER_RESET_PULSE_MS" -lt 1000 ] || [ "$CFG_TIMER_RESET_PULSE_MS" -gt 5000 ] && CFG_TIMER_RESET_PULSE_MS=2000
}

derate_ceiling_calc() {
    local t=$1 cap=$2 istar=$CFG_DERATE_I_STAR floor=$CFG_DERATE_FLOOR_MA
    [ "$cap" -le 0 ] && cap=$CFG_CAP_MAX
    [ "$cap" -lt "$floor" ] && { _ceil=$cap; return; }
    [ "$istar" -gt "$cap" ] && istar=$cap
    [ "$istar" -lt "$floor" ] && istar=$floor
    if [ "$t" -le "$CFG_TEMP_DERATE_TLO" ]; then
        _ceil=$cap
    elif [ "$t" -le "$CFG_TEMP_DERATE_TMID" ]; then
        _ceil=$(( cap + (istar - cap) * (t - CFG_TEMP_DERATE_TLO) / (CFG_TEMP_DERATE_TMID - CFG_TEMP_DERATE_TLO) ))
    elif [ "$t" -le "$CFG_TEMP_DERATE_THI" ]; then
        _ceil=$(( istar + (floor - istar) * (t - CFG_TEMP_DERATE_TMID) / (CFG_TEMP_DERATE_THI - CFG_TEMP_DERATE_TMID) ))
    else
        _ceil=$floor
    fi
}

find_pids() {
    SVC_PID=0; ZW_PID=0; WD_PID=0; CW_PID=0
    local pvals
    pvals=$(ps -A -o pid,args 2>/dev/null | awk -v md="$MODDIR" '
        BEGIN { s=0; z=0; w=0; c=0 }
        index($0, md "/service.sh")      && s==0 { s=$1 }
        index($0, md "/bin/zwcv2.sh")    && z==0 { z=$1 }
        index($0, md "/bin/watchdog.sh") && w==0 { w=$1 }
        index($0, md "/bin/charger_wait")&& c==0 { c=$1 }
        END { printf "%s|%s|%s|%s\n", s, z, w, c }
    ')
    IFS='|' read -r SVC_PID ZW_PID WD_PID CW_PID <<EOF
$pvals
EOF
    is_num "$SVC_PID" || SVC_PID=0
    is_num "$ZW_PID" || ZW_PID=0
    is_num "$WD_PID" || WD_PID=0
    is_num "$CW_PID" || CW_PID=0
}

cmd_status() {
    local mod_ver="" mod_vcode="" mod_dis=0 k v
    local lcf_ld=0 lcf_en lcf_dbg lcf_stat lcf_seen=0 lcf_forced=0 lcf_nmissed=0
    local batt_vals vbat_mv=0 ibat_ma=0 ui_soc=0 batt_soc=0 batt_temp=0 shell_temp=0
    local online=0 chgtype=0 vbus_mv=0 ibus_ma=0 fv_mv=0 fcc_ma=0 icl_ma=0 mmi_chg=1 batt_rm=0 batt_fcc=0 batt_soh=0
    local adp_pw cpa_pw p_min dyn_cap=0 dyn_ceil curve_ceil mmi_node pack_mw ibat_abs
    local ufcs_dis_act ufcs_dis_val chg_dis_act chg_dis_val
    local latest_csv csv_info last_target=0 last_note="" timer_count=0 ctl_phase="idle" lcf_warn=0 term_active=0

    if [ -f "$PROP" ]; then
        while IFS='=' read -r k v || [ -n "$k" ]; do
            case "$k" in
                version) mod_ver=$v ;;
                versionCode) mod_vcode=$v ;;
            esac
        done < "$PROP"
    fi
    [ -f "$MODDIR/disable" ] && mod_dis=1

    find_pids

    lcffix_loaded && lcf_ld=1
    read_val /sys/module/lcffix/parameters/lcf_enable; lcf_en=${_rv:-N}
    read_val /sys/module/lcffix/parameters/lcf_debug; lcf_dbg=${_rv:-N}
    read_val /sys/module/lcffix/parameters/lcf_stat; lcf_stat=$_rv
    if [ -n "$lcf_stat" ]; then
        set -- $lcf_stat
        is_num "$1" && lcf_seen=$1
        is_num "$2" && lcf_forced=$2
        is_num "$3" && lcf_nmissed=$3
    fi

    if [ -f "$BATTDIR/battery_log_head" ] && [ -f "$BATTDIR/battery_log_content" ]; then
        batt_vals=$(awk -F, '
            NR==FNR { for (i=1;i<=NF;i++) h[$i]=i; next }
            {
                printf "%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s\n",
                    $h["vbat_mv"], $h["ibat_ma"], $h["ui_soc"], $h["batt_soc"],
                    $h["batt_temp"], $h["shell_temp"], $h["wired_online"], $h["charge_type"],
                    $h["wired_vbus_mv"], $h["wired_ibus_ma"], $h["fv_mv"], $h["fcc_ma"],
                    $h["wired_icl_ma"], $h["mmi_chg"], $h["batt_rm"], $h["batt_fcc"], $h["batt_soh"]
            }
        ' "$BATTDIR/battery_log_head" "$BATTDIR/battery_log_content" 2>/dev/null)
        if [ -n "$batt_vals" ]; then
            IFS='|' read -r vbat_mv ibat_ma ui_soc batt_soc batt_temp shell_temp online chgtype vbus_mv ibus_ma fv_mv fcc_ma icl_ma mmi_chg batt_rm batt_fcc batt_soh <<EOF
$batt_vals
EOF
        fi
    fi

    read_num_val "$ADP"; adp_pw=$_rv
    read_num_val "$CPA"; cpa_pw=$_rv
    read_val "$MMI"; mmi_node=${_rv:-NA}

    load_conf_effective

    if [ "$adp_pw" -gt 0 ] && [ "$cpa_pw" -gt 0 ]; then
        p_min=$adp_pw
        [ "$cpa_pw" -lt "$p_min" ] && p_min=$cpa_pw
        cap_from_power "$p_min"
        dyn_cap=$_cap
        [ "$dyn_cap" -gt "$CFG_CAP_MAX" ] && dyn_cap=$CFG_CAP_MAX
    fi
    derate_ceiling_calc "${batt_temp:-250}" "$dyn_cap"; dyn_ceil=$_ceil
    derate_ceiling_calc "${batt_temp:-250}" "$CFG_CAP_MAX"; curve_ceil=$_ceil

    ibat_abs=${ibat_ma#-}
    is_num "$ibat_abs" || ibat_abs=0
    is_num "$vbat_mv" || vbat_mv=0
    pack_mw=$(( 2 * vbat_mv * ibat_abs / 1000 ))

    read_val "$VOT/UFCS_DISABLE/force_active"; ufcs_dis_act=${_rv:-0}
    read_val "$VOT/UFCS_DISABLE/force_val"; ufcs_dis_val=${_rv:-0}
    read_val "$VOT/CHG_DISABLE/force_active"; chg_dis_act=${_rv:-0}
    read_val "$VOT/CHG_DISABLE/force_val"; chg_dis_val=${_rv:-0}

    latest_csv=$(ls -1t "$LOGDIR"/zwcv2-run-*.csv 2>/dev/null | head -n 1)
    if [ -n "$latest_csv" ] && [ -f "$latest_csv" ]; then
        csv_info=$(awk -F, '
            BEGIN { t="0"; n=""; c=0 }
            NR>1 { t=$8; n=$9; if ($9=="TIMER_DONE") c++ }
            END { printf "%s|%s|%d\n", t, n, c }
        ' "$latest_csv" 2>/dev/null)
        IFS='|' read -r last_target last_note timer_count <<EOF
$csv_info
EOF
    fi

    if [ "$CFG_UFCS_ENABLE" = "0" ] && ! lcffix_armed; then
        lcf_warn=1
    fi

    if [ "$SVC_PID" = "0" ] && [ "$ZW_PID" = "0" ]; then
        ctl_phase="stopped"
    elif [ "$CW_PID" != "0" ] && [ "$ZW_PID" = "0" ]; then
        ctl_phase="waiting_plug"
    elif [ "$ZW_PID" != "0" ]; then
        case "$last_note" in
            FAILSAFE_HOLD*|FAILSAFE*) ctl_phase="failsafe" ;;
            HARD_RED*) ctl_phase="hard_red" ;;
            EMERG*) ctl_phase="emerg" ;;
            PPS_5V*) ctl_phase="pps_5v" ;;
            CV_ONLY*) ctl_phase="cv_only" ;;
            BUS_DROP*) ctl_phase="bus_drop" ;;
            *)
                case "$chgtype" in
                    8|14|15)
                        if [ "$dyn_cap" -gt 0 ]; then
                            ctl_phase="engaged"
                        else
                            ctl_phase="no_cap"
                        fi
                        ;;
                    *) ctl_phase="unsupported" ;;
                esac
                ;;
        esac
        if [ -f "$LOGFILE" ]; then
            term_active=$(awk '
                /start zwcv2|STARTUP_CLEANUP/ { t=0 }
                /TERMINATE / { t=1 }
                END { print t+0 }
            ' "$LOGFILE" 2>/dev/null)
            [ "$term_active" = "1" ] && ctl_phase="terminated"
        fi
    else
        ctl_phase="boot_delay"
    fi

    echo 'RESULT=ok'
    echo "MOD_DIR=$MODDIR"
    echo "MOD_VERSION=${mod_ver:-unknown}"
    echo "MOD_VCODE=${mod_vcode:-0}"
    echo "MOD_DISABLED=$mod_dis"
    echo "SVC_PID=$SVC_PID"
    echo "ZW_PID=$ZW_PID"
    echo "WD_PID=$WD_PID"
    echo "CW_PID=$CW_PID"
    echo "CTL_PHASE=$ctl_phase"
    echo "LCF_LOADED=$lcf_ld"
    echo "LCF_ENABLE=$lcf_en"
    echo "LCF_DEBUG=$lcf_dbg"
    echo "LCF_SEEN=$lcf_seen"
    echo "LCF_FORCED=$lcf_forced"
    echo "LCF_NMISSED=$lcf_nmissed"
    echo "LCF_WARN=$lcf_warn"
    echo "VBAT_MV=$vbat_mv"
    echo "IBAT_MA=$ibat_ma"
    echo "IBAT_ABS=$ibat_abs"
    echo "PACK_MW=$pack_mw"
    echo "UI_SOC=$ui_soc"
    echo "BATT_SOC=$batt_soc"
    echo "BATT_TEMP=$batt_temp"
    echo "SHELL_TEMP=$shell_temp"
    echo "WIRED_ONLINE=$online"
    echo "CHARGE_TYPE=$chgtype"
    echo "VBUS_MV=$vbus_mv"
    echo "IBUS_MA=$ibus_ma"
    echo "FV_MV=$fv_mv"
    echo "FCC_MA=$fcc_ma"
    echo "ICL_MA=$icl_ma"
    echo "MMI_CHG=$mmi_chg"
    echo "MMI_NODE=$mmi_node"
    echo "BATT_RM=$batt_rm"
    echo "BATT_FCC=$batt_fcc"
    echo "BATT_SOH=$batt_soh"
    echo "ADAPTER_POWER=$adp_pw"
    echo "CPA_POWER=$cpa_pw"
    echo "DYN_CAP=$dyn_cap"
    echo "DYN_CEILING=$dyn_ceil"
    echo "CURVE_CEILING=$curve_ceil"
    echo "UFCS_DIS_ACTIVE=$ufcs_dis_act"
    echo "UFCS_DIS_VAL=$ufcs_dis_val"
    echo "CHG_DIS_ACTIVE=$chg_dis_act"
    echo "CHG_DIS_VAL=$chg_dis_val"
    echo "LAST_CSV=${latest_csv##*/}"
    echo "LAST_TARGET_MA=${last_target:-0}"
    echo "LAST_NOTE=$last_note"
    echo "TIMER_COUNT=${timer_count:-0}"

    echo "CFG_TEMP_PRESET=$CFG_TEMP_PRESET"
    echo "CFG_PRESET_OVERRIDE=$CFG_PRESET_OVERRIDE"
    echo "CFG_UFCS_ENABLE=$CFG_UFCS_ENABLE"
    echo "CFG_SOC_CV_ONLY=$CFG_SOC_CV_ONLY"
    echo "CFG_VBAT_CV_ONLY=$CFG_VBAT_CV_ONLY"
    echo "CFG_FAILSAFE_HOLD_TICKS=$CFG_FAILSAFE_HOLD_TICKS"
    echo "CFG_SETPOINT=$CFG_SETPOINT"
    echo "CFG_VOLT_MAX=$CFG_VOLT_MAX"
    echo "CFG_WARN_ZONE=$CFG_WARN_ZONE"
    echo "CFG_STOP_ZONE=$CFG_STOP_ZONE"
    echo "CFG_HARD_RED=$CFG_HARD_RED"
    echo "CFG_FAILSAFE=$CFG_FAILSAFE"
    echo "CFG_FV_TARGET=$CFG_FV_TARGET"
    echo "CFG_TEMP_DERATE_TLO=$CFG_TEMP_DERATE_TLO"
    echo "CFG_TEMP_DERATE_TMID=$CFG_TEMP_DERATE_TMID"
    echo "CFG_TEMP_DERATE_THI=$CFG_TEMP_DERATE_THI"
    echo "CFG_DERATE_I_STAR=$CFG_DERATE_I_STAR"
    echo "CFG_DERATE_FLOOR_MA=$CFG_DERATE_FLOOR_MA"
    echo "CFG_TIMER_RESET_ENABLE=$CFG_TIMER_RESET_ENABLE"
    echo "CFG_TIMER_RESET_INTERVAL=$CFG_TIMER_RESET_INTERVAL"
    echo "CFG_TIMER_RESET_SOC=$CFG_TIMER_RESET_SOC"
    echo "CFG_TIMER_RESET_MAX=$CFG_TIMER_RESET_MAX"
    echo "CFG_TIMER_RESET_PULSE_MS=$CFG_TIMER_RESET_PULSE_MS"
    echo "CFG_TIMER_RESET_VBAT_MARGIN=$CFG_TIMER_RESET_VBAT_MARGIN"
    echo "CFG_PPS_FULL_VBAT=$CFG_PPS_FULL_VBAT"
    echo "CFG_PPS_5V_MA=$CFG_PPS_5V_MA"
    echo "CFG_CAP_MAX=$CFG_CAP_MAX"
}

emit_nodes_body() {
    local v fa fv st_files=""
    read_val "$MMI"
    echo "MMI=${_rv:-NA}"
    for v in $VOT_NODES; do
        read_val "$VOT/$v/force_active"; fa=${_rv:-NA}
        read_val "$VOT/$v/force_val"; fv=${_rv:-NA}
        echo "FAV=$v|$fa|$fv"
        [ -f "$VOT/$v/status" ] && st_files="$st_files $VOT/$v/status"
    done
    [ -n "$st_files" ] && awk '
        /effective=/ {
            split($0, a, ":")
            name=a[1]
            sub(/.*effective=/, "", $0)
            printf "EFF=%s|%s\n", name, $0
        }
    ' $st_files 2>/dev/null
}

cmd_nodes() {
    echo 'RESULT=ok'
    emit_nodes_body
}

emit_csv_list_body() {
    local files
    files=$(ls -1t "$LOGDIR"/zwcv2-run-*.csv 2>/dev/null | head -n 10)
    [ -n "$files" ] || return 0
    awk '
        BEGIN { n=0 }
        FNR==1 {
            if (cur != "") {
                sub(/.*\//, "", cur)
                printf "CSV=%s|%d\n", cur, rows
            }
            cur=FILENAME; rows=0
        }
        { rows++ }
        END {
            if (cur != "") {
                sub(/.*\//, "", cur)
                printf "CSV=%s|%d\n", cur, rows
            }
        }
    ' $files 2>/dev/null
}

cmd_csv_list() {
    echo 'RESULT=ok'
    emit_csv_list_body
}

cmd_diag() {
    echo 'RESULT=ok'
    emit_nodes_body
    emit_csv_list_body
    echo '---BEGIN---'
    if [ -f "$LOGFILE" ]; then
        tail -n 120 "$LOGFILE" 2>/dev/null
    else
        echo "(暂无日志)"
    fi
}

write_conf_from_vars() {
    local tmp="$CONF.tmp.$$"
    {
        echo "# 恒压充电模块 v1.4.2-timer 配置（由 WebUI / 手动维护）"
        echo "# 修改后下一轮采样热生效；UFCS_ENABLE 切换需要物理拔插。"
        echo ""
        echo "TEMP_PRESET=$CFG_TEMP_PRESET"
        echo "UFCS_ENABLE=$CFG_UFCS_ENABLE"
        echo "SOC_CV_ONLY=$CFG_SOC_CV_ONLY"
        echo "VBAT_CV_ONLY=$CFG_VBAT_CV_ONLY"
        echo "FAILSAFE_HOLD_TICKS=$CFG_FAILSAFE_HOLD_TICKS"
        echo ""
        echo "# 恒压与安全阈值"
        echo "SETPOINT=$CFG_SETPOINT"
        echo "VOLT_MAX=$CFG_VOLT_MAX"
        echo "WARN_ZONE=$CFG_WARN_ZONE"
        echo "STOP_ZONE=$CFG_STOP_ZONE"
        echo "HARD_RED=$CFG_HARD_RED"
        echo "FAILSAFE=$CFG_FAILSAFE"
        echo "FV_TARGET=$CFG_FV_TARGET"
        echo ""
        echo "# 温控降流曲线（仅 custom 模式显式生效；preset 模式下保留注释避免 preset_override）"
        if [ "$CFG_TEMP_PRESET" = "custom" ]; then
            echo "TEMP_DERATE_TLO=$CFG_TEMP_DERATE_TLO"
            echo "TEMP_DERATE_TMID=$CFG_TEMP_DERATE_TMID"
            echo "TEMP_DERATE_THI=$CFG_TEMP_DERATE_THI"
            echo "DERATE_I_STAR=$CFG_DERATE_I_STAR"
            echo "DERATE_FLOOR_MA=$CFG_DERATE_FLOOR_MA"
        else
            echo "# TEMP_DERATE_TLO=$CFG_TEMP_DERATE_TLO"
            echo "# TEMP_DERATE_TMID=$CFG_TEMP_DERATE_TMID"
            echo "# TEMP_DERATE_THI=$CFG_TEMP_DERATE_THI"
            echo "# DERATE_I_STAR=$CFG_DERATE_I_STAR"
            echo "# DERATE_FLOOR_MA=$CFG_DERATE_FLOOR_MA"
        fi
        echo ""
        echo "# PPS 5V 尾段与总电流上限"
        echo "PPS_FULL_VBAT=$CFG_PPS_FULL_VBAT"
        echo "PPS_5V_MA=$CFG_PPS_5V_MA"
        echo "CAP_MAX=$CFG_CAP_MAX"
        echo ""
        echo "# v1.4.2-timer 实验：timer reset"
        echo "TIMER_RESET_ENABLE=$CFG_TIMER_RESET_ENABLE"
        echo "TIMER_RESET_INTERVAL=$CFG_TIMER_RESET_INTERVAL"
        echo "TIMER_RESET_SOC=$CFG_TIMER_RESET_SOC"
        echo "TIMER_RESET_MAX=$CFG_TIMER_RESET_MAX"
        echo "TIMER_RESET_PULSE_MS=$CFG_TIMER_RESET_PULSE_MS"
        echo "TIMER_RESET_VBAT_MARGIN=$CFG_TIMER_RESET_VBAT_MARGIN"
    } > "$tmp" || { rm -f "$tmp"; return 1; }
    chmod 0644 "$tmp" 2>/dev/null
    mv -f "$tmp" "$CONF" || { rm -f "$tmp"; return 1; }
    return 0
}

cmd_set_conf() {
    load_conf_effective
    local old_ufcs=$CFG_UFCS_ENABLE
    local arg k v replug=0
    for arg in "$@"; do
        case "$arg" in
            *=*)
                k=${arg%%=*}
                v=${arg#*=}
                ;;
            *)
                printf 'RESULT=fail\nCODE=invalid_arg\nDETAIL=%s\n' "$arg"
                return 1
                ;;
        esac
        case "$k" in
            TEMP_PRESET)
                case "$v" in
                    comfort|balanced|aggressive|custom) CFG_TEMP_PRESET=$v ;;
                    *) printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=%s\n' "$k"; return 1 ;;
                esac
                ;;
            UFCS_ENABLE)
                case "$v" in
                    0|1) CFG_UFCS_ENABLE=$v ;;
                    *) printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=%s\n' "$k"; return 1 ;;
                esac
                ;;
            TIMER_RESET_ENABLE)
                case "$v" in
                    0|1) CFG_TIMER_RESET_ENABLE=$v ;;
                    *) printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=%s\n' "$k"; return 1 ;;
                esac
                ;;
            TEMP_DERATE_TLO|TEMP_DERATE_TMID|TEMP_DERATE_THI|DERATE_I_STAR|DERATE_FLOOR_MA|SOC_CV_ONLY|VBAT_CV_ONLY|CAP_MAX|SETPOINT|VOLT_MAX|WARN_ZONE|STOP_ZONE|HARD_RED|FAILSAFE|FAILSAFE_HOLD_TICKS|PPS_FULL_VBAT|PPS_5V_MA|TIMER_RESET_INTERVAL|TIMER_RESET_SOC|TIMER_RESET_MAX|TIMER_RESET_PULSE_MS|TIMER_RESET_VBAT_MARGIN|FV_TARGET)
                if ! is_num "$v"; then
                    printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=%s\n' "$k"
                    return 1
                fi
                case "$k" in
                    TEMP_DERATE_TLO) CFG_TEMP_DERATE_TLO=$v ;;
                    TEMP_DERATE_TMID) CFG_TEMP_DERATE_TMID=$v ;;
                    TEMP_DERATE_THI) CFG_TEMP_DERATE_THI=$v ;;
                    DERATE_I_STAR) CFG_DERATE_I_STAR=$v ;;
                    DERATE_FLOOR_MA) CFG_DERATE_FLOOR_MA=$v ;;
                    SOC_CV_ONLY) CFG_SOC_CV_ONLY=$v ;;
                    VBAT_CV_ONLY) CFG_VBAT_CV_ONLY=$v ;;
                    CAP_MAX) CFG_CAP_MAX=$v ;;
                    SETPOINT) CFG_SETPOINT=$v ;;
                    VOLT_MAX) CFG_VOLT_MAX=$v ;;
                    WARN_ZONE) CFG_WARN_ZONE=$v ;;
                    STOP_ZONE) CFG_STOP_ZONE=$v ;;
                    HARD_RED) CFG_HARD_RED=$v ;;
                    FAILSAFE) CFG_FAILSAFE=$v ;;
                    FAILSAFE_HOLD_TICKS) CFG_FAILSAFE_HOLD_TICKS=$v ;;
                    PPS_FULL_VBAT) CFG_PPS_FULL_VBAT=$v ;;
                    PPS_5V_MA) CFG_PPS_5V_MA=$v ;;
                    TIMER_RESET_INTERVAL) CFG_TIMER_RESET_INTERVAL=$v ;;
                    TIMER_RESET_SOC) CFG_TIMER_RESET_SOC=$v ;;
                    TIMER_RESET_MAX) CFG_TIMER_RESET_MAX=$v ;;
                    TIMER_RESET_PULSE_MS) CFG_TIMER_RESET_PULSE_MS=$v ;;
                    TIMER_RESET_VBAT_MARGIN) CFG_TIMER_RESET_VBAT_MARGIN=$v ;;
                    FV_TARGET) CFG_FV_TARGET=$v ;;
                esac
                ;;
            *)
                printf 'RESULT=fail\nCODE=unknown_key\nDETAIL=%s\n' "$k"
                return 1
                ;;
        esac
    done

    if [ "$CFG_TEMP_PRESET" != "custom" ]; then
        case "$CFG_TEMP_PRESET" in
            comfort)
                CFG_TEMP_DERATE_TLO=380; CFG_TEMP_DERATE_TMID=400; CFG_TEMP_DERATE_THI=480
                CFG_DERATE_I_STAR=4109; CFG_DERATE_FLOOR_MA=910 ;;
            aggressive)
                CFG_TEMP_DERATE_TLO=420; CFG_TEMP_DERATE_TMID=480; CFG_TEMP_DERATE_THI=550
                CFG_DERATE_I_STAR=5453; CFG_DERATE_FLOOR_MA=910 ;;
            balanced)
                CFG_TEMP_DERATE_TLO=410; CFG_TEMP_DERATE_TMID=450; CFG_TEMP_DERATE_THI=520
                CFG_DERATE_I_STAR=4877; CFG_DERATE_FLOOR_MA=910 ;;
        esac
    fi

    if [ "$CFG_UFCS_ENABLE" = "0" ] && ! lcffix_armed; then
        printf 'RESULT=fail\nCODE=lcffix_not_armed\nDETAIL=lcffix_required_for_ufcs_off\n'
        return 1
    fi
    if [ "$CFG_TEMP_DERATE_TLO" -lt 200 ] || [ "$CFG_TEMP_DERATE_TLO" -ge "$CFG_TEMP_DERATE_TMID" ] || [ "$CFG_TEMP_DERATE_TMID" -ge "$CFG_TEMP_DERATE_THI" ] || [ "$CFG_TEMP_DERATE_THI" -gt 700 ]; then
        printf 'RESULT=fail\nCODE=invalid_curve\nDETAIL=TLO_TMID_THI\n'
        return 1
    fi
    if [ "$CFG_DERATE_FLOOR_MA" -lt 300 ] || [ "$CFG_DERATE_FLOOR_MA" -gt 2000 ] || [ "$CFG_DERATE_I_STAR" -lt "$CFG_DERATE_FLOOR_MA" ] || [ "$CFG_DERATE_I_STAR" -gt 9100 ]; then
        printf 'RESULT=fail\nCODE=invalid_curve\nDETAIL=ISTAR_FLOOR\n'
        return 1
    fi
    if [ "$CFG_SETPOINT" -lt 4300 ] || [ "$CFG_SETPOINT" -gt 4585 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=SETPOINT\n'
        return 1
    fi
    if [ "$CFG_VOLT_MAX" -lt "$CFG_SETPOINT" ] || [ "$CFG_VOLT_MAX" -gt 4600 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=VOLT_MAX\n'
        return 1
    fi
    if [ "$CFG_STOP_ZONE" -lt 4300 ] || [ "$CFG_STOP_ZONE" -ge "$CFG_SETPOINT" ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=STOP_ZONE\n'
        return 1
    fi
    if [ "$CFG_WARN_ZONE" -lt 4300 ] || [ "$CFG_WARN_ZONE" -ge "$CFG_STOP_ZONE" ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=WARN_ZONE\n'
        return 1
    fi
    if [ "$CFG_HARD_RED" -le "$CFG_SETPOINT" ] || [ "$CFG_HARD_RED" -gt 4595 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=HARD_RED\n'
        return 1
    fi
    if [ "$CFG_FAILSAFE" -le "$CFG_HARD_RED" ] || [ "$CFG_FAILSAFE" -gt 4600 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=FAILSAFE\n'
        return 1
    fi
    if [ "$CFG_FAILSAFE_HOLD_TICKS" -lt 1 ] || [ "$CFG_FAILSAFE_HOLD_TICKS" -gt 10 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=FAILSAFE_HOLD_TICKS\n'
        return 1
    fi
    if [ "$CFG_SOC_CV_ONLY" -gt 100 ] || [ "$CFG_VBAT_CV_ONLY" -lt 4000 ] || [ "$CFG_VBAT_CV_ONLY" -gt 4600 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=CV_ONLY\n'
        return 1
    fi
    if [ "$CFG_CAP_MAX" -lt 500 ] || [ "$CFG_CAP_MAX" -gt 9100 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=CAP_MAX\n'
        return 1
    fi
    if [ "$CFG_PPS_FULL_VBAT" -lt 4400 ] || [ "$CFG_PPS_FULL_VBAT" -gt 4560 ] || [ "$CFG_PPS_5V_MA" -lt 300 ] || [ "$CFG_PPS_5V_MA" -gt 3000 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=PPS_5V\n'
        return 1
    fi
    if [ "$CFG_TIMER_RESET_INTERVAL" -lt 30 ] || [ "$CFG_TIMER_RESET_INTERVAL" -gt 3600 ] || [ "$CFG_TIMER_RESET_SOC" -lt 1 ] || [ "$CFG_TIMER_RESET_SOC" -gt 100 ] || [ "$CFG_TIMER_RESET_MAX" -lt 0 ] || [ "$CFG_TIMER_RESET_MAX" -gt 20 ] || [ "$CFG_TIMER_RESET_PULSE_MS" -lt 1000 ] || [ "$CFG_TIMER_RESET_PULSE_MS" -gt 5000 ] || [ "$CFG_TIMER_RESET_VBAT_MARGIN" -lt 0 ] || [ "$CFG_TIMER_RESET_VBAT_MARGIN" -gt 200 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=TIMER_RESET\n'
        return 1
    fi

    write_conf_from_vars || { printf 'RESULT=fail\nCODE=write_failed\n'; return 1; }

    if [ "$CFG_UFCS_ENABLE" != "$old_ufcs" ]; then
        if [ "$CFG_UFCS_ENABLE" = "0" ]; then
            set_disable_node UFCS_DISABLE 1
        else
            set_disable_node UFCS_DISABLE 0
        fi
        set_disable_node PPS_DISABLE 0
        set_disable_node VOOC_DISABLE 0
        read_val /sys/class/power_supply/usb/online
        [ "$_rv" = "1" ] && replug=1
    fi

    printf 'RESULT=ok\nCODE=ok\nREPLUG_REQUIRED=%s\n' "$replug"
}

cmd_reset_conf() {
    local tmp="$CONF.tmp.$$"
    cat <<'EOF' > "$tmp" || { rm -f "$tmp"; printf 'RESULT=fail\nCODE=write_failed\n'; return 1; }
# zwcv2 v1.4.2-timer 配置（service.sh 会把它作为 CONF 传给 zwcv2.sh）
# 修改后重启服务，或让脚本下一轮 load_conf 生效；UFCS_ENABLE 切换需要物理拔插。

TEMP_PRESET=balanced
UFCS_ENABLE=1
SOC_CV_ONLY=85
VBAT_CV_ONLY=4560
FAILSAFE_HOLD_TICKS=3

# 可选覆盖（取消注释后生效；会关闭对应预设的自动覆盖）
# SETPOINT=4560
# VOLT_MAX=4565
# WARN_ZONE=4500
# STOP_ZONE=4530
# HARD_RED=4570
# FAILSAFE=4575
# FV_TARGET=4500
# TEMP_DERATE_TLO=410
# TEMP_DERATE_TMID=450
# TEMP_DERATE_THI=520
# DERATE_I_STAR=4877
# DERATE_FLOOR_MA=910
# v1.4.1-timer 实验（默认值在脚本内；取消注释可覆盖）
# TIMER_RESET_ENABLE=1
# TIMER_RESET_INTERVAL=180
# TIMER_RESET_SOC=80
# TIMER_RESET_MAX=8
# TIMER_RESET_PULSE_MS=2000
# TIMER_RESET_VBAT_MARGIN=50
# MAX_REENGAGE=3
# CAP_MAX=9100
# KP=2
# KI=1
# KD=6
EOF
    chmod 0644 "$tmp" 2>/dev/null
    mv -f "$tmp" "$CONF" || { rm -f "$tmp"; printf 'RESULT=fail\nCODE=write_failed\n'; return 1; }
    set_disable_node UFCS_DISABLE 0
    set_disable_node PPS_DISABLE 0
    set_disable_node VOOC_DISABLE 0
    printf 'RESULT=ok\nCODE=ok\n'
}

stop_services_only() {
    pkill -f "$MODDIR/bin/watchdog.sh" 2>/dev/null
    pkill -f "$MODDIR/service.sh" 2>/dev/null
    pkill -f "$MODDIR/bin/charger_wait" 2>/dev/null
    pkill -f "$MODDIR/bin/zwcv2.sh" 2>/dev/null
    sleep 1
    clear_all_forces
}

cmd_stop_and_clear() {
    stop_services_only
    printf 'RESULT=ok\nCODE=ok\n'
}

cmd_clear_forces() {
    clear_all_forces
    printf 'RESULT=ok\nCODE=ok\n'
}

cmd_restart_service() {
    stop_services_only
    setsid sh "$MODDIR/service.sh" >/dev/null 2>&1 < /dev/null &
    printf 'RESULT=ok\nCODE=ok\n'
}

cmd_set_lcf() {
    local param=$1 val=$2
    case "$param" in
        enable|debug) : ;;
        *) printf 'RESULT=fail\nCODE=invalid_arg\n'; return 1 ;;
    esac
    case "$val" in
        0|1) : ;;
        *) printf 'RESULT=fail\nCODE=invalid_value\n'; return 1 ;;
    esac
    if ! lcffix_loaded; then
        printf 'RESULT=fail\nCODE=lcffix_not_loaded\n'
        return 1
    fi
    if [ "$param" = "enable" ] && [ "$val" = "0" ]; then
        load_conf_effective
        if [ "$CFG_UFCS_ENABLE" = "0" ]; then
            CFG_UFCS_ENABLE=1
            write_conf_from_vars
            set_disable_node UFCS_DISABLE 0
        fi
    fi
    echo "$val" > "/sys/module/lcffix/parameters/lcf_$param" 2>/dev/null || {
        printf 'RESULT=fail\nCODE=write_failed\n'
        return 1
    }
    printf 'RESULT=ok\nCODE=ok\n'
}

cmd_logs() {
    local n=$1
    is_num "$n" || n=120
    [ "$n" -gt 300 ] && n=300
    [ "$n" -lt 10 ] && n=10
    printf 'RESULT=ok\n'
    printf 'LOG_PATH=%s\n' "$LOGFILE"
    printf -- '---BEGIN---\n'
    if [ -f "$LOGFILE" ]; then
        tail -n "$n" "$LOGFILE" 2>/dev/null
    else
        echo "(暂无日志)"
    fi
}

safe_csv_path() {
    local bn=$1
    case "$bn" in
        zwcv2-run-[0-9]*.csv)
            case "$bn" in */*|*..*) return 1 ;; esac
            [ -f "$LOGDIR/$bn" ] && { printf '%s/%s' "$LOGDIR" "$bn"; return 0; }
            ;;
    esac
    return 1
}

cmd_csv_read() {
    local bn=$1 f
    f=$(safe_csv_path "$bn") || { printf 'RESULT=fail\nCODE=not_found\n'; return 1; }
    printf 'RESULT=ok\n'
    printf 'FILE=%s\n' "$bn"
    awk -F, '
        BEGIN { n=0; maxp=0; maxt=0; tr=0; proto="" }
        NR>1 && $1 != "init" && $2 != "" {
            n++
            row[n]=$0
            v=$3+0; i=$4+0; if (i<0) i=-i;
            pw=(2*v*i)/1000000.0
            if (pw > maxp) maxp=pw
            if (($5+0) > maxt) maxt=($5+0)
            if ($9 == "TIMER_DONE") tr++
            if ($7 != "" && $7 != "0") proto=$7
        }
        END {
            printf "ROWS=%d\nPEAK_W=%.1f\nPEAK_T=%.1f\nTIMER_DONE=%d\nPROTO=%s\n---BEGIN---\n", n, maxp, maxt/10.0, tr, proto
            if (n == 0) exit
            step=1
            if (n > 120) step=int((n + 119) / 120)
            for (k=1; k<=n; k+=step) print row[k]
            if (n > 1 && ((n-1) % step) != 0) print row[n]
        }
    ' "$f" 2>/dev/null
}

cmd_export() {
    local kind=$1 arg=$2 src dstdir="/sdcard/Download/zwcv2"
    mkdir -p "$dstdir" 2>/dev/null || { printf 'RESULT=fail\nCODE=mkdir_failed\n'; return 1; }
    if [ "$kind" = "log" ]; then
        [ -f "$LOGFILE" ] || { printf 'RESULT=fail\nCODE=not_found\n'; return 1; }
        local out="$dstdir/zwcv2_lcffix-$(date +%Y%m%d-%H%M%S).log"
        cp -f "$LOGFILE" "$out" 2>/dev/null || { printf 'RESULT=fail\nCODE=copy_failed\n'; return 1; }
        printf 'RESULT=ok\nPATH=%s\n' "$out"
    elif [ "$kind" = "csv" ]; then
        src=$(safe_csv_path "$arg") || { printf 'RESULT=fail\nCODE=not_found\n'; return 1; }
        local out="$dstdir/$arg"
        cp -f "$src" "$out" 2>/dev/null || { printf 'RESULT=fail\nCODE=copy_failed\n'; return 1; }
        printf 'RESULT=ok\nPATH=%s\n' "$out"
    else
        printf 'RESULT=fail\nCODE=invalid_arg\n'
        return 1
    fi
}

sub=$1
[ $# -gt 0 ] && shift
case "$sub" in
    status)          cmd_status ;;
    nodes)           cmd_nodes ;;
    diag)            cmd_diag ;;
    set_conf)        cmd_set_conf "$@" ;;
    reset_conf)      cmd_reset_conf ;;
    stop_and_clear)  cmd_stop_and_clear ;;
    clear_forces)    cmd_clear_forces ;;
    restart_service) cmd_restart_service ;;
    set_lcf)         cmd_set_lcf "$1" "$2" ;;
    logs)            cmd_logs "$1" ;;
    csv_list)        cmd_csv_list ;;
    csv_read)        cmd_csv_read "$1" ;;
    export)          cmd_export "$1" "$2" ;;
    *)
        printf 'RESULT=fail\nCODE=unknown_cmd\nDETAIL=%s\n' "$sub"
        exit 1
        ;;
esac
