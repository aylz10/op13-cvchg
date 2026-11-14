#!/system/bin/sh
# 恒压充电模块公共库 (POSIX sh / mksh / ash, zero-fork optimized)
# 用法: caller 先设置 MODDIR，再执行 `. "$MODDIR/lib/common.sh"`

: "${MODDIR:=/data/adb/modules/zwcv2_lcffix}"
: "${VOT:=/proc/oplus-votable}"
: "${BATTDIR:=/sys/devices/virtual/oplus_chg/battery}"
: "${ADP:=/sys/devices/virtual/oplus_chg/common/adapter_power}"
: "${CPA:=/sys/class/oplus_chg/common/cpa_power}"
: "${MMI:=$BATTDIR/mmi_charging_enable}"
: "${HEADFILE:=$BATTDIR/battery_log_head}"
: "${CONTENTFILE:=$BATTDIR/battery_log_content}"
: "${LCF_PARAM_DIR:=/sys/module/lcffix/parameters}"
: "${VOT_NODES:=UFCS_CURR PPS_CURR VOOC_CURR WIRED_FCC WIRED_ICL COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE}"
: "${DRY_RUN:=0}"

log_ts() {
    date '+%F %T'
}

is_num() {
    case "$1" in
        ''|*[!0-9]*) return 1 ;;
        *) return 0 ;;
    esac
}

# Zero-fork whitespace trim into global $_ts
trim_str() {
    _ts=$1
    _ts=${_ts#"${_ts%%[![:space:]]*}"}
    _ts=${_ts%"${_ts##*[![:space:]]}"}
}

# Zero-fork file read into global $_rv
read_val() {
    _rv=""
    [ -r "$1" ] && read -r _rv < "$1" 2>/dev/null
    trim_str "$_rv"
    _rv=$_ts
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
    read_val "$LCF_PARAM_DIR/lcf_enable"
    [ "$_rv" = "Y" ] || [ "$_rv" = "1" ] || return 1
    return 0
}

lcf_set() {
    local p="$LCF_PARAM_DIR/$1"
    [ "$DRY_RUN" = "1" ] && return 0
    [ -w "$p" ] || return 1
    echo "$2" > "$p" 2>/dev/null
}

vset() {
    [ "$DRY_RUN" = "1" ] && return 0
    [ -e "$1" ] || return 1
    chmod 0644 "$1" 2>/dev/null
    echo "$2" > "$1" 2>/dev/null || { chmod 0444 "$1" 2>/dev/null; return 1; }
    chmod 0444 "$1" 2>/dev/null
    read_val "$1"
    [ "$_rv" = "$2" ] || return 1
    return 0
}

set_disable_node() {
    local n=$1 v=$2
    [ "$DRY_RUN" = "1" ] && return 0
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
    read_val "$VOT/$n/force_val"
    [ "$_rv" = "$v" ] || return 1
    return 0
}

mmi_restore() {
    [ "$DRY_RUN" = "1" ] && return 0
    vset "$MMI" 1
    local rc=$?
    chmod 0644 "$MMI" 2>/dev/null
    return $rc
}

clear_all_forces() {
    local v
    [ "$DRY_RUN" = "1" ] && return 0
    for v in $VOT_NODES; do
        if [ -e "$VOT/$v/force_val" ] || [ -e "$VOT/$v/force_active" ]; then
            chmod 0644 "$VOT/$v/force_active" "$VOT/$v/force_val" 2>/dev/null
            echo 0 > "$VOT/$v/force_active" 2>/dev/null
            echo 0 > "$VOT/$v/force_val" 2>/dev/null
            chmod 0444 "$VOT/$v/force_active" "$VOT/$v/force_val" 2>/dev/null
        fi
    done
    if [ -e "$MMI" ]; then
        chmod 0644 "$MMI" 2>/dev/null
        echo 1 > "$MMI" 2>/dev/null
    fi
    lcf_set svooc_curr_ma 0 || true
    lcf_set svooc_curve_soc0 0 || true
}

# Power (mW) -> strictly monotonic 11V-bus current cap (mA) into global $_cap
cap_from_power() {
    local mw=$1 w
    is_num "$mw" || { _cap=0; return 0; }
    [ "$mw" -gt 0 ] || { _cap=0; return 0; }
    w=$(( (mw + 500) / 1000 ))
    case "$w" in
        18) _cap=1636 ;;
        20) _cap=1818 ;;
        25) _cap=2272 ;;
        30) _cap=2727 ;;
        33) _cap=3000 ;;
        40) _cap=3636 ;;
        44) _cap=4000 ;;
        45) _cap=4090 ;;
        50) _cap=4545 ;;
        55) _cap=5000 ;;
        65) _cap=5909 ;;
        67) _cap=6090 ;;
        75) _cap=6818 ;;
        80) _cap=7300 ;;
        88) _cap=8000 ;;
        100) _cap=9100 ;;
        120) _cap=10909 ;;
        150) _cap=13636 ;;
        *) _cap=$(( mw / 11 )) ;;
    esac
}

apply_temp_preset_vars() {
    case "$1" in
        comfort)
            TEMP_DERATE_TLO=380
            TEMP_DERATE_TMID=400
            TEMP_DERATE_THI=480
            DERATE_I_STAR=4109
            DERATE_FLOOR_MA=910
            ;;
        aggressive)
            TEMP_DERATE_TLO=420
            TEMP_DERATE_TMID=460
            TEMP_DERATE_THI=500
            DERATE_I_STAR=5453
            DERATE_FLOOR_MA=910
            ;;
        balanced|*)
            TEMP_DERATE_TLO=410
            TEMP_DERATE_TMID=450
            TEMP_DERATE_THI=500
            DERATE_I_STAR=4877
            DERATE_FLOOR_MA=910
            ;;
    esac
}

# Usage: derate_ceiling_calc <t> <cap> <cap_max> <tlo> <tmid> <thi> <istar> <floor> -> sets $_ceil
derate_ceiling_calc() {
    local t=$1 cap=$2 cap_max=$3 tlo=$4 tmid=$5 thi=$6 istar=$7 floor=$8
    is_num "$t" || t=250
    is_num "$cap" || cap=0
    is_num "$cap_max" || cap_max=12500
    is_num "$tlo" || tlo=410
    is_num "$tmid" || tmid=450
    is_num "$thi" || thi=500
    is_num "$istar" || istar=4877
    is_num "$floor" || floor=910
    [ "$cap" -le 0 ] && cap=$cap_max
    [ "$cap" -lt "$floor" ] && { _ceil=$cap; return 0; }
    [ "$istar" -gt "$cap" ] && istar=$cap
    [ "$istar" -lt "$floor" ] && istar=$floor
    if [ "$t" -le "$tlo" ] || [ "$tmid" -le "$tlo" ]; then
        _ceil=$cap
    elif [ "$t" -le "$tmid" ]; then
        _ceil=$(( cap + (istar - cap) * (t - tlo) / (tmid - tlo) ))
    elif [ "$t" -le "$thi" ] && [ "$thi" -gt "$tmid" ]; then
        _ceil=$(( istar + (floor - istar) * (t - tmid) / (thi - tmid) ))
    else
        _ceil=$floor
    fi
}

# Parse battery_log_head + battery_log_content into global $_blog (17 pipe-separated fields)
read_battery_log() {
    _blog=""
    [ -f "$HEADFILE" ] && [ -f "$CONTENTFILE" ] || return 1
    _blog=$(awk -F, '
        function col(name,   idx, v) {
            idx = h[name]
            if (idx > 0 && idx <= NF) {
                v = $idx
                gsub(/\r|[[:space:]]/, "", v)
                return v
            }
            return ""
        }
        NR == FNR {
            for (i = 1; i <= NF; i++) {
                k = $i
                gsub(/\r|[[:space:]]/, "", k)
                if (k != "") h[k] = i
            }
            next
        }
        NF > 0 {
            printf "%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s\n",
                col("vbat_mv"), col("ibat_ma"), col("ui_soc"), col("batt_soc"),
                col("batt_temp"), col("shell_temp"), col("wired_online"), col("charge_type"),
                col("wired_vbus_mv"), col("wired_ibus_ma"), col("fv_mv"), col("fcc_ma"),
                col("wired_icl_ma"), col("mmi_chg"), col("batt_rm"), col("batt_fcc"),
                col("batt_soh")
            exit
        }
    ' "$HEADFILE" "$CONTENTFILE" 2>/dev/null)
    [ -n "$_blog" ] || return 1
    return 0
}

conf_set_defaults() {
    TEMP_PRESET=balanced
    PRESET_OVERRIDE=0
    apply_temp_preset_vars balanced
    ENGAGE_MAX_TEMP=500
    ENGAGE_RESUME_TEMP=480
    UFCS_ENABLE=1
    CAP_MAX=12500
    PPS_CAP_MAX=5000
    SOC_CV_ONLY=85
    VBAT_CV_ONLY=4560
    SETPOINT=4560
    PPS_SETPOINT=4480
    VOLT_MAX=4565
    WARN_ZONE=4500
    STOP_ZONE=4530
    HARD_RED=4570
    FAILSAFE=4575
    FAILSAFE_HOLD_TICKS=3
    FAILSAFE_RECOVER_MV=4200
    FV_TARGET=4500
    SVOOC_CV_ENABLE=1
    SVOOC_CURVE_UNLOCK=1
    SVOOC_PID_INTERVAL_MS=6000
    SVOOC_STEP_MA=100
    SVOOC_MAX_MA=9500
    TIMER_RESET_ENABLE=1
    TIMER_RESET_INTERVAL=180
    TIMER_RESET_SOC=80
    TIMER_RESET_MAX=8
    TIMER_RESET_PULSE_MS=2000
    TIMER_RESET_VBAT_MARGIN=50
    MAX_REENGAGE=3
    KP=2
    KI=1
    KD=6
    TERM_CURR=1100
    TERM_SOC=100
    TERM_COUNT=3
    GAUGE_RATE=1000
    VOTABLE_DIV=${DEFAULT_VOTABLE_DIV:-1}
}

conf_parse_file() {
    local f=$1 k v ov_tlo="" ov_tmid="" ov_thi="" ov_istar="" ov_floor=""
    conf_set_defaults
    if [ -n "$f" ] && [ -f "$f" ]; then
        while IFS='=' read -r k v || [ -n "$k" ]; do
            k=${k%%#*}
            trim_str "$k"; k=$_ts
            [ -n "$k" ] || continue
            v=${v%%#*}
            trim_str "$v"; v=$_ts
            case "$k" in
                TEMP_PRESET)
                    case "$v" in comfort|balanced|aggressive|custom) TEMP_PRESET=$v ;; esac
                    ;;
                UFCS_ENABLE|TIMER_RESET_ENABLE|SVOOC_CV_ENABLE|SVOOC_CURVE_UNLOCK)
                    case "$v" in
                        0|1)
                            case "$k" in
                                UFCS_ENABLE) UFCS_ENABLE=$v ;;
                                TIMER_RESET_ENABLE) TIMER_RESET_ENABLE=$v ;;
                                SVOOC_CV_ENABLE) SVOOC_CV_ENABLE=$v ;;
                                SVOOC_CURVE_UNLOCK) SVOOC_CURVE_UNLOCK=$v ;;
                            esac
                            ;;
                    esac
                    ;;
                TEMP_DERATE_TLO|TEMP_DERATE_TMID|TEMP_DERATE_THI|DERATE_I_STAR|DERATE_FLOOR_MA|ENGAGE_MAX_TEMP|ENGAGE_RESUME_TEMP|CAP_MAX|PPS_CAP_MAX|SOC_CV_ONLY|VBAT_CV_ONLY|SETPOINT|PPS_SETPOINT|VOLT_MAX|WARN_ZONE|STOP_ZONE|HARD_RED|FAILSAFE|FAILSAFE_HOLD_TICKS|FAILSAFE_RECOVER_MV|FV_TARGET|SVOOC_PID_INTERVAL_MS|SVOOC_STEP_MA|SVOOC_MAX_MA|TIMER_RESET_INTERVAL|TIMER_RESET_SOC|TIMER_RESET_MAX|TIMER_RESET_PULSE_MS|TIMER_RESET_VBAT_MARGIN|MAX_REENGAGE|KP|KI|KD|TERM_CURR|TERM_SOC|TERM_COUNT|GAUGE_RATE|VOTABLE_DIV)
                    if is_num "$v"; then
                        case "$k" in
                            TEMP_DERATE_TLO) ov_tlo=$v; PRESET_OVERRIDE=1 ;;
                            TEMP_DERATE_TMID) ov_tmid=$v; PRESET_OVERRIDE=1 ;;
                            TEMP_DERATE_THI) ov_thi=$v; PRESET_OVERRIDE=1 ;;
                            DERATE_I_STAR) ov_istar=$v; PRESET_OVERRIDE=1 ;;
                            DERATE_FLOOR_MA) ov_floor=$v; PRESET_OVERRIDE=1 ;;
                            ENGAGE_MAX_TEMP) ENGAGE_MAX_TEMP=$v ;;
                            ENGAGE_RESUME_TEMP) ENGAGE_RESUME_TEMP=$v ;;
                            CAP_MAX) CAP_MAX=$v ;;
                            PPS_CAP_MAX) PPS_CAP_MAX=$v ;;
                            SOC_CV_ONLY) SOC_CV_ONLY=$v ;;
                            VBAT_CV_ONLY) VBAT_CV_ONLY=$v ;;
                            SETPOINT) SETPOINT=$v ;;
                            PPS_SETPOINT) PPS_SETPOINT=$v ;;
                            VOLT_MAX) VOLT_MAX=$v ;;
                            WARN_ZONE) WARN_ZONE=$v ;;
                            STOP_ZONE) STOP_ZONE=$v ;;
                            HARD_RED) HARD_RED=$v ;;
                            FAILSAFE) FAILSAFE=$v ;;
                            FAILSAFE_HOLD_TICKS) FAILSAFE_HOLD_TICKS=$v ;;
                            FAILSAFE_RECOVER_MV) FAILSAFE_RECOVER_MV=$v ;;
                            FV_TARGET) FV_TARGET=$v ;;
                            SVOOC_PID_INTERVAL_MS) SVOOC_PID_INTERVAL_MS=$v ;;
                            SVOOC_STEP_MA) SVOOC_STEP_MA=$v ;;
                            SVOOC_MAX_MA) SVOOC_MAX_MA=$v ;;
                            TIMER_RESET_INTERVAL) TIMER_RESET_INTERVAL=$v ;;
                            TIMER_RESET_SOC) TIMER_RESET_SOC=$v ;;
                            TIMER_RESET_MAX) TIMER_RESET_MAX=$v ;;
                            TIMER_RESET_PULSE_MS) TIMER_RESET_PULSE_MS=$v ;;
                            TIMER_RESET_VBAT_MARGIN) TIMER_RESET_VBAT_MARGIN=$v ;;
                            MAX_REENGAGE) MAX_REENGAGE=$v ;;
                            KP) KP=$v ;;
                            KI) KI=$v ;;
                            KD) KD=$v ;;
                            TERM_CURR) TERM_CURR=$v ;;
                            TERM_SOC) TERM_SOC=$v ;;
                            TERM_COUNT) TERM_COUNT=$v ;;
                            GAUGE_RATE) GAUGE_RATE=$v ;;
                            VOTABLE_DIV) VOTABLE_DIV=$v ;;
                        esac
                    fi
                    ;;
            esac
        done < "$f"
    fi

    apply_temp_preset_vars "$TEMP_PRESET"
    [ -n "$ov_tlo" ] && TEMP_DERATE_TLO=$ov_tlo
    [ -n "$ov_tmid" ] && TEMP_DERATE_TMID=$ov_tmid
    [ -n "$ov_thi" ] && TEMP_DERATE_THI=$ov_thi
    [ -n "$ov_istar" ] && DERATE_I_STAR=$ov_istar
    [ -n "$ov_floor" ] && DERATE_FLOOR_MA=$ov_floor
    [ "$TEMP_DERATE_THI" -gt 500 ] && TEMP_DERATE_THI=500
    if [ "$TEMP_DERATE_TLO" -lt 200 ] || [ "$TEMP_DERATE_TLO" -gt 480 ] || \
       [ "$TEMP_DERATE_TLO" -ge "$TEMP_DERATE_TMID" ] || \
       [ "$TEMP_DERATE_TMID" -ge "$TEMP_DERATE_THI" ]; then
        TEMP_PRESET=balanced
        PRESET_OVERRIDE=0
        apply_temp_preset_vars balanced
    fi
    if [ "$DERATE_FLOOR_MA" -lt 300 ] || [ "$DERATE_FLOOR_MA" -gt 2000 ]; then
        DERATE_FLOOR_MA=910
    fi
    [ "$DERATE_I_STAR" -lt "$DERATE_FLOOR_MA" ] && DERATE_I_STAR=$DERATE_FLOOR_MA
    [ "$DERATE_I_STAR" -gt 13700 ] && DERATE_I_STAR=13700

    [ "$ENGAGE_MAX_TEMP" -gt 500 ] && ENGAGE_MAX_TEMP=500
    [ "$ENGAGE_MAX_TEMP" -lt 350 ] && ENGAGE_MAX_TEMP=500
    if [ "$ENGAGE_RESUME_TEMP" -lt 300 ] || [ "$ENGAGE_RESUME_TEMP" -ge "$ENGAGE_MAX_TEMP" ]; then
        ENGAGE_RESUME_TEMP=$((ENGAGE_MAX_TEMP - 20))
    fi

    if [ "$CAP_MAX" -lt 500 ] || [ "$CAP_MAX" -gt 13700 ]; then CAP_MAX=12500; fi
    if [ "$PPS_CAP_MAX" -lt 500 ] || [ "$PPS_CAP_MAX" -gt 5000 ]; then PPS_CAP_MAX=5000; fi
    if [ "$SOC_CV_ONLY" -gt 100 ]; then SOC_CV_ONLY=85; fi
    if [ "$VBAT_CV_ONLY" -lt 4000 ] || [ "$VBAT_CV_ONLY" -gt 4600 ]; then VBAT_CV_ONLY=4560; fi

    if [ "$SETPOINT" -lt 4300 ] || [ "$SETPOINT" -gt 4585 ]; then SETPOINT=4560; fi
    if [ "$PPS_SETPOINT" -lt 4200 ] || [ "$PPS_SETPOINT" -gt 4495 ]; then PPS_SETPOINT=4480; fi
    if [ "$VOLT_MAX" -lt "$SETPOINT" ] || [ "$VOLT_MAX" -gt 4600 ]; then
        VOLT_MAX=$((SETPOINT + 5))
        [ "$VOLT_MAX" -gt 4600 ] && VOLT_MAX=4600
    fi
    if [ "$STOP_ZONE" -lt 4201 ] || [ "$STOP_ZONE" -ge "$SETPOINT" ]; then STOP_ZONE=$((SETPOINT - 30)); fi
    if [ "$WARN_ZONE" -lt 4200 ] || [ "$WARN_ZONE" -ge "$STOP_ZONE" ]; then
        WARN_ZONE=$((STOP_ZONE - 30))
        [ "$WARN_ZONE" -lt 4200 ] && WARN_ZONE=4200
    fi
    if [ "$FAILSAFE_RECOVER_MV" -lt 3800 ] || [ "$FAILSAFE_RECOVER_MV" -gt "$WARN_ZONE" ]; then FAILSAFE_RECOVER_MV=4200; fi
    if [ "$HARD_RED" -le "$SETPOINT" ] || [ "$HARD_RED" -gt 4595 ]; then HARD_RED=$((SETPOINT + 10)); fi
    if [ "$FAILSAFE" -le "$HARD_RED" ] || [ "$FAILSAFE" -gt 4600 ]; then FAILSAFE=$((HARD_RED + 5)); fi
    if [ "$FAILSAFE_HOLD_TICKS" -lt 1 ] || [ "$FAILSAFE_HOLD_TICKS" -gt 10 ]; then FAILSAFE_HOLD_TICKS=3; fi
    if [ "$FV_TARGET" -lt 4000 ] || [ "$FV_TARGET" -gt 4600 ]; then FV_TARGET=4500; fi

    if [ "$SVOOC_PID_INTERVAL_MS" -lt 2000 ] || [ "$SVOOC_PID_INTERVAL_MS" -gt 15000 ]; then SVOOC_PID_INTERVAL_MS=6000; fi
    if [ "$SVOOC_STEP_MA" -lt 50 ] || [ "$SVOOC_STEP_MA" -gt 500 ]; then SVOOC_STEP_MA=100; fi
    if [ "$SVOOC_MAX_MA" -lt 300 ] || [ "$SVOOC_MAX_MA" -gt 12500 ]; then SVOOC_MAX_MA=9500; fi

    if [ "$TIMER_RESET_INTERVAL" -lt 30 ] || [ "$TIMER_RESET_INTERVAL" -gt 3600 ]; then TIMER_RESET_INTERVAL=180; fi
    if [ "$TIMER_RESET_SOC" -lt 1 ] || [ "$TIMER_RESET_SOC" -gt 100 ]; then TIMER_RESET_SOC=80; fi
    if [ "$TIMER_RESET_MAX" -lt 0 ] || [ "$TIMER_RESET_MAX" -gt 20 ]; then TIMER_RESET_MAX=8; fi
    if [ "$TIMER_RESET_PULSE_MS" -lt 1000 ] || [ "$TIMER_RESET_PULSE_MS" -gt 5000 ]; then TIMER_RESET_PULSE_MS=2000; fi
    if [ "$TIMER_RESET_VBAT_MARGIN" -lt 0 ] || [ "$TIMER_RESET_VBAT_MARGIN" -gt 200 ]; then TIMER_RESET_VBAT_MARGIN=50; fi
    if [ "$MAX_REENGAGE" -gt 10 ]; then MAX_REENGAGE=3; fi

    if [ "$KP" -gt 100 ]; then KP=2; fi
    if [ "$KI" -gt 100 ]; then KI=1; fi
    if [ "$KD" -gt 100 ]; then KD=6; fi
    if [ "$TERM_CURR" -lt 100 ] || [ "$TERM_CURR" -gt 3000 ]; then TERM_CURR=1100; fi
    if [ "$TERM_SOC" -lt 90 ] || [ "$TERM_SOC" -gt 100 ]; then TERM_SOC=100; fi
    if [ "$TERM_COUNT" -lt 1 ] || [ "$TERM_COUNT" -gt 10 ]; then TERM_COUNT=3; fi
    if [ "$GAUGE_RATE" -lt 100 ] || [ "$GAUGE_RATE" -gt 1000 ]; then GAUGE_RATE=1000; fi
    if [ "$VOTABLE_DIV" -lt 1 ] || [ "$VOTABLE_DIV" -gt 10 ]; then VOTABLE_DIV=${DEFAULT_VOTABLE_DIV:-1}; fi
}
