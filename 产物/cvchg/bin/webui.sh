#!/system/bin/sh
# 恒压充电模块 WebUI backend CLI (POSIX/mksh/ash)
# Outputs ASCII KEY=VALUE lines for KernelSU WebUI (window.ksu.exec).

case "$0" in
    */*) _wdir=${0%/*} ;;
    *)   _wdir=. ;;
esac
MODDIR=$(cd "$_wdir/.." 2>/dev/null && pwd)
if [ -z "$MODDIR" ] || [ ! -f "$MODDIR/module.prop" ]; then
    [ -f /data/adb/modules/cvchg/module.prop ] && MODDIR=/data/adb/modules/cvchg
fi
[ -n "$MODDIR" ] || MODDIR=/data/adb/modules/cvchg

CONF="$MODDIR/cvchg.conf"
LOGDIR="$MODDIR/logs"
LOGFILE="$LOGDIR/cvchg.log"
PROP="$MODDIR/module.prop"

if [ ! -f "$MODDIR/lib/common.sh" ]; then
    printf 'RESULT=fail\nCODE=missing_common_sh\nDETAIL=%s\n' "$MODDIR/lib/common.sh"
    exit 1
fi
. "$MODDIR/lib/common.sh"

read_log_phase_flags() {
    term_active=0
    ht_active=0
    [ -f "$LOGFILE" ] || return 0
    local flags
    flags=$(awk '
        /start cvchg|cvchg [^ ]* start|STARTUP_CLEANUP|STOP_AND_CLEAR|watchdog cleanup done/ { t=0; ht=0 }
        /HIGH_TEMP_RELEASE|HIGH_TEMP_HOLD|HIGH_TEMP_BOOT_HOLD/ { ht=1 }
        /HIGH_TEMP_RESUME|ENGAGE / { ht=0 }
        /TERMINATE / { t=1 }
        END { printf "%d|%d\n", t+0, ht+0 }
    ' "$LOGFILE" 2>/dev/null)
    IFS='|' read -r term_active ht_active <<EOF
$flags
EOF
    is_num "$term_active" || term_active=0
    is_num "$ht_active" || ht_active=0
}

ht_hold_status() {
    local t=$1 max_t=${ENGAGE_MAX_TEMP:-500} res_t=${ENGAGE_RESUME_TEMP:-480}
    is_num "$max_t" || max_t=500
    is_num "$res_t" || res_t=480
    if [ -z "$t" ]; then
        if read_batt_temp; then
            t=$_batt_temp
        else
            t=""
        fi
    fi
    if is_num "$t"; then
        [ "$t" -ge "$max_t" ] && return 0
        [ "$t" -le "$res_t" ] && return 1
        if ht_hold_is_active "$t" "$max_t" "$res_t"; then
            return 0
        fi
        [ "$ZW_PID" != "0" ] && [ "$ht_active" = "1" ] && return 0
        return 1
    fi
    if ht_hold_is_active; then
        return 0
    fi
    [ "$ZW_PID" != "0" ] && [ "$ht_active" = "1" ] && return 0
    return 1
}

cmd_status() {
    local mod_ver="" mod_vcode="" mod_dis=0 k v
    local SVC_PID=0 ZW_PID=0 WD_PID=0 CW_PID=0
    local hook_ld=0 puc_stat full_stat hook_full=N hook_ladder=N puc_patched=0 puc_skipped=0
    local vbat_mv=0 ibat_ma=0 ui_soc=0 batt_soc=0 batt_temp=0 shell_temp=0 blog_ok=0
    local online=0 chgtype=0 vbus_mv=0 ibus_ma=0 fv_mv=0 fcc_ma=0 icl_ma=0 mmi_chg=1 batt_rm=0 batt_fcc=0 batt_soh=0
    local adp_pw cpa_pw dyn_cap=0 max_cap dyn_ceil curve_ceil mmi_node pack_mw ibat_abs
    local ufcs_dis_act ufcs_dis_val vooc_dis_act vooc_dis_val pps_dis_act pps_dis_val chg_dis_act chg_dis_val
    local latest_csv csv_info last_target=0 last_note="" timer_count=0 ctl_phase="idle" hook_warn=0 term_active=0 ht_active=0 ht_hold=0

    if [ -f "$PROP" ]; then
        while IFS='=' read -r k v || [ -n "$k" ]; do
            case "$k" in
                version) mod_ver=$v ;;
                versionCode) mod_vcode=$v ;;
            esac
        done < "$PROP"
    fi
    [ -f "$MODDIR/disable" ] && mod_dis=1

    find_module_pids "$MODDIR"

    cvchg_loaded && hook_ld=1
    read_val "$CVCHG_PARAM_DIR/full_hook"; hook_full=${_rv:-N}
    read_val "$CVCHG_PARAM_DIR/ladder_hook"; hook_ladder=${_rv:-N}
    read_val "$CVCHG_PARAM_DIR/puc_stat"; puc_stat=$_rv
    read_val "$CVCHG_PARAM_DIR/full_stat"; full_stat=$_rv
    if [ -n "$puc_stat" ]; then
        set -- $puc_stat
        is_num "$2" && puc_patched=$2
        is_num "$7" && puc_skipped=$7
    fi

    if read_battery_log; then
        blog_ok=1
        IFS='|' read -r vbat_mv ibat_ma ui_soc batt_soc batt_temp shell_temp online chgtype vbus_mv ibus_ma fv_mv fcc_ma icl_ma mmi_chg batt_rm batt_fcc batt_soh <<EOF
$_blog
EOF
    fi

    read_num_val "$ADP"; adp_pw=$_rv
    read_num_val "$CPA"; cpa_pw=$_rv
    read_val "$MMI"; mmi_node=${_rv:-NA}

    conf_parse_file "$CONF"

    cap_for_proto "$chgtype" "$adp_pw" "$cpa_pw" "$CAP_MAX" "$PPS_CAP_MAX" || true
    dyn_cap=${_proto_cap:-0}
    max_cap=${_proto_max_cap:-$CAP_MAX}
    derate_ceiling_calc "${batt_temp:-250}" "$dyn_cap" "$max_cap" "$TEMP_DERATE_TLO" "$TEMP_DERATE_TMID" "$TEMP_DERATE_THI" "$DERATE_I_STAR" "$DERATE_FLOOR_MA"
    dyn_ceil=$_ceil
    derate_ceiling_calc "${batt_temp:-250}" "$max_cap" "$max_cap" "$TEMP_DERATE_TLO" "$TEMP_DERATE_TMID" "$TEMP_DERATE_THI" "$DERATE_I_STAR" "$DERATE_FLOOR_MA"
    curve_ceil=$_ceil

    ibat_abs=${ibat_ma#-}
    is_num "$ibat_abs" || ibat_abs=0
    is_num "$vbat_mv" || vbat_mv=0
    pack_mw=$(( 2 * vbat_mv * ibat_abs / 1000 ))

    read_val "$VOT/UFCS_DISABLE/force_active"; ufcs_dis_act=${_rv:-0}
    read_val "$VOT/UFCS_DISABLE/force_val"; ufcs_dis_val=${_rv:-0}
    read_val "$VOT/VOOC_DISABLE/force_active"; vooc_dis_act=${_rv:-0}
    read_val "$VOT/VOOC_DISABLE/force_val"; vooc_dis_val=${_rv:-0}
    read_val "$VOT/PPS_DISABLE/force_active"; pps_dis_act=${_rv:-0}
    read_val "$VOT/PPS_DISABLE/force_val"; pps_dis_val=${_rv:-0}
    read_val "$VOT/CHG_DISABLE/force_active"; chg_dis_act=${_rv:-0}
    read_val "$VOT/CHG_DISABLE/force_val"; chg_dis_val=${_rv:-0}

    latest_csv=$(ls -1t "$LOGDIR"/cvchg-run-*.csv 2>/dev/null | head -n 1)
    if [ -n "$latest_csv" ] && [ -f "$latest_csv" ]; then
        csv_info=$(awk -F, '
            BEGIN { t="0"; n=""; c=0 }
            { sub(/\r$/, "") }
            NR>1 { t=$8; n=$9; if ($9=="TIMER_DONE") c++ }
            END { printf "%s|%s|%d\n", t, n, c }
        ' "$latest_csv" 2>/dev/null)
        IFS='|' read -r last_target last_note timer_count <<EOF
$csv_info
EOF
    fi

    read_log_phase_flags
    ht_hold=0
    if [ "$blog_ok" = "1" ] && is_num "$batt_temp"; then
        ht_hold_status "$batt_temp" && ht_hold=1
    else
        ht_hold_status && ht_hold=1
    fi

    if [ "$SVC_PID" = "0" ] && [ "$ZW_PID" = "0" ]; then
        ctl_phase="stopped"
    elif [ "$CW_PID" != "0" ] && [ "$ZW_PID" = "0" ]; then
        ctl_phase="waiting_plug"
    elif [ "$ZW_PID" != "0" ]; then
        case "$last_note" in
            FAILSAFE_HOLD*|FAILSAFE*) ctl_phase="failsafe" ;;
            *)
                if [ "$ht_active" = "1" ] || [ "$ht_hold" = "1" ]; then
                    ctl_phase="high_temp"
                else
                    case "$last_note" in
                        HARD_RED*) ctl_phase="hard_red" ;;
                        EMERG*) ctl_phase="emerg" ;;
                        CV_ONLY*) ctl_phase="cv_only" ;;
                        BUS_DROP*) ctl_phase="bus_drop" ;;
                        *)
                            case "$chgtype" in
                                8|15)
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
                fi
                ;;
        esac
        [ "$term_active" = "1" ] && ctl_phase="terminated"
    else
        ctl_phase="boot_delay"
    fi

    if [ "$UFCS_ENABLE" = "1" ] && ! cvchg_armed && [ "$ctl_phase" != "high_temp" ] && [ "$ht_hold" != "1" ]; then
        hook_warn=1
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
    echo "HT_HOLD=$ht_hold"
    echo "HOOK_LOADED=$hook_ld"
    echo "FULL_HOOK=$hook_full"
    echo "LADDER_HOOK=$hook_ladder"
    echo "PUC_STAT=${puc_stat:-}"
    echo "FULL_STAT=${full_stat:-}"
    echo "PUC_PATCHED=$puc_patched"
    echo "PUC_SKIPPED=$puc_skipped"
    echo "HOOK_WARN=$hook_warn"
    echo "RAMP_COARSE_MA=$RAMP_COARSE_MA"
    echo "RAMP_COARSE_BELOW_PCT=$RAMP_COARSE_BELOW_PCT"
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
    echo "VOOC_DIS_ACTIVE=$vooc_dis_act"
    echo "VOOC_DIS_VAL=$vooc_dis_val"
    echo "PPS_DIS_ACTIVE=$pps_dis_act"
    echo "PPS_DIS_VAL=$pps_dis_val"
    echo "CHG_DIS_ACTIVE=$chg_dis_act"
    echo "CHG_DIS_VAL=$chg_dis_val"
    echo "LAST_CSV=${latest_csv##*/}"
    echo "LAST_TARGET_MA=${last_target:-0}"
    echo "LAST_NOTE=$last_note"
    echo "TIMER_COUNT=${timer_count:-0}"

    echo "CFG_TEMP_PRESET=$TEMP_PRESET"
    echo "CFG_PRESET_OVERRIDE=$PRESET_OVERRIDE"
    echo "CFG_TEMP_DERATE_TLO=$TEMP_DERATE_TLO"
    echo "CFG_TEMP_DERATE_TMID=$TEMP_DERATE_TMID"
    echo "CFG_TEMP_DERATE_THI=$TEMP_DERATE_THI"
    echo "CFG_DERATE_I_STAR=$DERATE_I_STAR"
    echo "CFG_DERATE_FLOOR_MA=$DERATE_FLOOR_MA"
    echo "CFG_ENGAGE_MAX_TEMP=$ENGAGE_MAX_TEMP"
    echo "CFG_ENGAGE_RESUME_TEMP=$ENGAGE_RESUME_TEMP"
    echo "CFG_UFCS_ENABLE=$UFCS_ENABLE"
    echo "CFG_VOOC_ENABLE=$VOOC_ENABLE"
    echo "CFG_PPS_ENABLE=$PPS_ENABLE"
    echo "CFG_CAP_MAX=$CAP_MAX"
    echo "CFG_PPS_CAP_MAX=$PPS_CAP_MAX"
    echo "CFG_UFCS_CAP_100W=$UFCS_CAP_100W"
    echo "CFG_SOC_CV_ONLY=$SOC_CV_ONLY"
    echo "CFG_VBAT_CV_ONLY=$VBAT_CV_ONLY"
    echo "CFG_SETPOINT=$SETPOINT"
    echo "CFG_PPS_SETPOINT=$PPS_SETPOINT"
    echo "CFG_VOLT_MAX=$VOLT_MAX"
    echo "CFG_WARN_ZONE=$WARN_ZONE"
    echo "CFG_STOP_ZONE=$STOP_ZONE"
    echo "CFG_HARD_RED=$HARD_RED"
    echo "CFG_FAILSAFE=$FAILSAFE"
    echo "CFG_FAILSAFE_HOLD_TICKS=$FAILSAFE_HOLD_TICKS"
    echo "CFG_FAILSAFE_RECOVER_MV=$FAILSAFE_RECOVER_MV"
    echo "CFG_FV_TARGET=$FV_TARGET"
    echo "CFG_TIMER_RESET_ENABLE=$TIMER_RESET_ENABLE"
    echo "CFG_TIMER_RESET_INTERVAL=$TIMER_RESET_INTERVAL"
    echo "CFG_TIMER_RESET_SOC=$TIMER_RESET_SOC"
    echo "CFG_TIMER_RESET_MAX=$TIMER_RESET_MAX"
    echo "CFG_TIMER_RESET_PULSE_MS=$TIMER_RESET_PULSE_MS"
    echo "CFG_TIMER_RESET_VBAT_MARGIN=$TIMER_RESET_VBAT_MARGIN"
    echo "CFG_MAX_REENGAGE=$MAX_REENGAGE"
    echo "CFG_KP=$KP"
    echo "CFG_KI=$KI"
    echo "CFG_KD=$KD"
    echo "CFG_TERM_CURR=$TERM_CURR"
    echo "CFG_TERM_SOC=$TERM_SOC"
    echo "CFG_TERM_COUNT=$TERM_COUNT"
    echo "CFG_FULL_HOOK_MAX_TEMP=$FULL_HOOK_MAX_TEMP"
    echo "CFG_FULL_HOOK_MV=$FULL_HOOK_MV"
    echo "CFG_LADDER_MV_MARGIN=$LADDER_MV_MARGIN"
    echo "CFG_RAMP_COARSE_MA=$RAMP_COARSE_MA"
    echo "CFG_RAMP_COARSE_BELOW_PCT=$RAMP_COARSE_BELOW_PCT"
    echo "CFG_GAUGE_RATE=$GAUGE_RATE"
    echo "CFG_VOTABLE_DIV=$VOTABLE_DIV"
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
    if [ -n "$st_files" ]; then
        awk '
            /effective=/ {
                split($0, a, ":")
                name=a[1]
                sub(/.*effective=/, "", $0)
                printf "EFF=%s|%s\n", name, $0
            }
        ' $st_files 2>/dev/null
    fi
    return 0
}

cmd_nodes() {
    echo 'RESULT=ok'
    emit_nodes_body
}

emit_csv_list_body() {
    local files
    files=$(ls -1t "$LOGDIR"/cvchg-run-*.csv 2>/dev/null | head -n 10)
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

cmd_set_conf() {
    [ $# -gt 0 ] || { printf 'RESULT=fail\nCODE=invalid_arg\nDETAIL=empty_args\n'; return 1; }
    conf_parse_file "$CONF"
    local old_ufcs=$UFCS_ENABLE old_vooc=$VOOC_ENABLE old_pps=$PPS_ENABLE
    local preset_set=0 curve_arg=0 replug=0 deferred_ht=0 term_active=0 ht_active=0 ht_hold=0
    local SVC_PID=0 ZW_PID=0 WD_PID=0 CW_PID=0
    local arg k v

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
        if ! conf_set_var "$k" "$v"; then
            printf 'RESULT=fail\nCODE=%s\nDETAIL=%s\n' "${_conf_err_code:-invalid_value}" "${_conf_err_detail:-$k}"
            return 1
        fi
        [ "$k" = "TEMP_PRESET" ] && preset_set=1
        [ "${_conf_is_curve:-0}" = "1" ] && curve_arg=1
    done

    if [ "$preset_set" = "1" ] && [ "$TEMP_PRESET" != "custom" ] && [ "$curve_arg" = "0" ]; then
        apply_temp_preset_vars "$TEMP_PRESET"
    fi

    if ! conf_validate_vars; then
        printf 'RESULT=fail\nCODE=%s\nDETAIL=%s\n' "${_conf_err_code:-invalid_value}" "${_conf_err_detail:-conf}"
        return 1
    fi

    if [ "$preset_set" = "1" ] && [ "$TEMP_PRESET" != "custom" ] && [ "$curve_arg" = "0" ]; then
        set -- "$@" \
            "!TEMP_DERATE_TLO=$TEMP_DERATE_TLO" \
            "!TEMP_DERATE_TMID=$TEMP_DERATE_TMID" \
            "!TEMP_DERATE_THI=$TEMP_DERATE_THI" \
            "!DERATE_I_STAR=$DERATE_I_STAR" \
            "!DERATE_FLOOR_MA=$DERATE_FLOOR_MA"
    elif [ "$preset_set" = "1" ] && [ "$TEMP_PRESET" = "custom" ]; then
        set -- "$@" \
            "TEMP_DERATE_TLO=$TEMP_DERATE_TLO" \
            "TEMP_DERATE_TMID=$TEMP_DERATE_TMID" \
            "TEMP_DERATE_THI=$TEMP_DERATE_THI" \
            "DERATE_I_STAR=$DERATE_I_STAR" \
            "DERATE_FLOOR_MA=$DERATE_FLOOR_MA"
    fi

    conf_update_keys "$@" || { printf 'RESULT=fail\nCODE=write_failed\n'; return 1; }

    find_module_pids "$MODDIR"
    read_log_phase_flags
    ht_hold_status && ht_hold=1

    if [ "$UFCS_ENABLE" != "$old_ufcs" ] || [ "$VOOC_ENABLE" != "$old_vooc" ] || [ "$PPS_ENABLE" != "$old_pps" ]; then
        if [ "$ht_hold" = "1" ]; then
            deferred_ht=1
        else
            sync_protocol_disables "$UFCS_ENABLE" "$VOOC_ENABLE" "$PPS_ENABLE"
            deferred_ht=0
        fi
        read_val /sys/class/power_supply/usb/online
        [ "$_rv" = "1" ] && replug=1
    fi

    printf 'RESULT=ok\nCODE=ok\nREPLUG_REQUIRED=%s\nDEFERRED_HIGH_TEMP=%s\n' "$replug" "$deferred_ht"
}

cmd_reset_conf() {
    local old_ufcs=1 old_vooc=1 old_pps=1 replug=0 deferred_ht=0 term_active=0 ht_active=0
    local SVC_PID=0 ZW_PID=0 WD_PID=0 CW_PID=0
    if [ -f "$CONF" ]; then
        conf_parse_file "$CONF"
        old_ufcs=$UFCS_ENABLE
        old_vooc=$VOOC_ENABLE
        old_pps=$PPS_ENABLE
    fi
    conf_write_default "$CONF" || { printf 'RESULT=fail\nCODE=write_failed\n'; return 1; }
    conf_parse_file "$CONF"
    find_module_pids "$MODDIR"
    read_log_phase_flags
    if ht_hold_status; then
        deferred_ht=1
    else
        sync_protocol_disables 1 1 1
        deferred_ht=0
    fi
    if [ "$old_ufcs" != "1" ] || [ "$old_vooc" != "1" ] || [ "$old_pps" != "1" ]; then
        read_val /sys/class/power_supply/usb/online
        [ "$_rv" = "1" ] && replug=1
    fi
    printf 'RESULT=ok\nCODE=ok\nREPLUG_REQUIRED=%s\nDEFERRED_HIGH_TEMP=%s\n' "$replug" "$deferred_ht"
}

stop_services_only() {
    kill_module_procs all "$MODDIR"
    clear_all_forces
}

cmd_stop_and_clear() {
    stop_services_only
    ht_hold_clear
    if [ -f "$LOGFILE" ]; then
        echo "[$(log_ts)] STOP_AND_CLEAR" >> "$LOGFILE" 2>/dev/null || true
    fi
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

cmd_set_hook() {
    local param=$1 val=$2 node
    case "$param" in
        full|ladder)
            case "$val" in 0|1) : ;; *) printf 'RESULT=fail\nCODE=invalid_value\n'; return 1 ;; esac
            ;;
        reset)
            [ "$val" = "1" ] || { printf 'RESULT=fail\nCODE=invalid_value\n'; return 1; }
            ;;
        *) printf 'RESULT=fail\nCODE=invalid_arg\n'; return 1 ;;
    esac
    if ! cvchg_loaded; then
        printf 'RESULT=fail\nCODE=cvchg_not_loaded\n'
        return 1
    fi
    case "$param" in
        full)   node=full_hook ;;
        ladder) node=ladder_hook ;;
        reset)  node=ladder_reset ;;
    esac
    echo "$val" > "$CVCHG_PARAM_DIR/$node" 2>/dev/null || {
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
        cvchg-run-[0-9]*.csv)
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
        BEGIN {
            n=0; maxp=0; minp=0; maxi=0; mini=0; maxt=0; mint=0;
            minv=0; maxv=0; maxvbus=0; tr=0; prot=0; proto="";
            cv_soc=-1; ah=0; wh=0;
            start_ts_s="0"; end_ts_s="0"; start_ts=0; end_ts=0;
            start_soc=0; end_soc=0; prev_ts=0; prev_i=0; prev_pw=0;
            idx_maxp=0; idx_minp=0; idx_maxt=0; idx_mint=0;
        }
        { sub(/\r$/, "") }
        NR>1 && $1 != "init" && $2 != "init" && $2 != "" && $3 != "" {
            n++
            row[n]=$0
            ts_s=$1; gsub(/^[[:space:]]+|[[:space:]]+$/, "", ts_s)
            ts=$1+0; soc=$2+0; v=$3+0; i=$4+0; if (i<0) i=-i;
            tp=$5+0; vbus=$6+0;
            note=$9; gsub(/^[[:space:]]+|[[:space:]]+$/, "", note)
            pw=(2.0*v*i)/1000000.0
            if (n == 1) {
                start_ts_s=ts_s; start_ts=ts; start_soc=soc
                maxp=pw; minp=pw; idx_maxp=1; idx_minp=1
                maxi=i; mini=i
                maxt=tp; mint=tp; idx_maxt=1; idx_mint=1
                minv=v; maxv=v; maxvbus=vbus
            } else {
                if (pw > maxp) { maxp=pw; idx_maxp=n }
                if (pw < minp) { minp=pw; idx_minp=n }
                if (i > maxi) maxi=i
                if (i < mini) mini=i
                if (tp > maxt) { maxt=tp; idx_maxt=n }
                if (tp < mint) { mint=tp; idx_mint=n }
                if (v < minv) minv=v
                if (v > maxv) maxv=v
                if (vbus > maxvbus) maxvbus=vbus
                if (prev_ts > 0 && ts > 0) {
                    dt = ts - prev_ts
                    if (dt > 0 && dt <= 60) {
                        ah += ((i + prev_i) * 0.5) * dt / 3600000.0
                        wh += ((pw + prev_pw) * 0.5) * dt / 3600.0
                    }
                }
            }
            end_ts_s=ts_s; end_ts=ts; end_soc=soc
            prev_ts=ts; prev_i=i; prev_pw=pw
            if (note == "TIMER_DONE") tr++
            if (note == "FAILSAFE" || note == "HARD_RED" || note == "EMERG" || note == "HIGH_TEMP_RELEASE" || note == "BUS_DROP") prot++
            if (cv_soc < 0 && note == "CV_ONLY") cv_soc=int(soc + 0.5)
            if ($7 != "" && $7 != "0") proto=$7
        }
        END {
            dur = (n > 0 && end_ts > start_ts) ? int(end_ts - start_ts + 0.5) : 0
            dsoc = end_soc - start_soc
            fcc = (n >= 20 && dsoc >= 20 && ah > 0) ? sprintf("%.2f", ah * 100.0 / dsoc) : "NA"
            cv_s = (cv_soc >= 0) ? sprintf("%d", cv_soc) : "NA"
            printf "ROWS=%d\nSTART_TS=%s\nEND_TS=%s\nDURATION_S=%d\nSTART_SOC=%d\nEND_SOC=%d\n", n, start_ts_s, end_ts_s, dur, int(start_soc+0.5), int(end_soc+0.5)
            printf "PEAK_W=%.1f\nMIN_W=%.1f\nPEAK_MA=%d\nMIN_MA=%d\nPEAK_T=%.1f\nMIN_T=%.1f\n", maxp, minp, int(maxi+0.5), int(mini+0.5), maxt/10.0, mint/10.0
            printf "MIN_VBAT_MV=%d\nMAX_VBAT_MV=%d\nPEAK_VBUS_MV=%d\n", int(minv+0.5), int(maxv+0.5), int(maxvbus+0.5)
            printf "CHARGE_AH=%.3f\nCHARGE_WH=%.2f\nEST_FCC_AH=%s\nPROTECT_HITS=%d\nCV_ONLY_SOC=%s\n", ah, wh, fcc, prot, cv_s
            printf "TIMER_DONE=%d\nPROTO=%s\n---BEGIN---\n", tr, proto
            if (n == 0) exit
            if (n <= 160) {
                for (k=1; k<=n; k++) print row[k]
                exit
            }
            keep[1]=1; keep[n]=1
            if (idx_maxp > 0) keep[idx_maxp]=1
            if (idx_minp > 0) keep[idx_minp]=1
            if (idx_maxt > 0) keep[idx_maxt]=1
            if (idx_mint > 0) keep[idx_mint]=1
            fk=0; for (k in keep) fk++
            need=160-fk
            if (need > 0) {
                for (m=0; m<need; m++) {
                    if (need == 1) idx=int((n+1)/2)
                    else idx=1 + int(m * (n - 1) / (need - 1) + 0.5)
                    if (idx < 1) idx=1
                    if (idx > n) idx=n
                    if (!(idx in keep)) {
                        keep[idx]=1
                    } else {
                        for (d=1; d<=n; d++) {
                            if (idx+d <= n && !((idx+d) in keep)) { keep[idx+d]=1; break }
                            if (idx-d >= 1 && !((idx-d) in keep)) { keep[idx-d]=1; break }
                        }
                    }
                }
            }
            for (k=1; k<=n; k++) {
                if (k in keep) print row[k]
            }
        }
    ' "$f" 2>/dev/null
}

cmd_export() {
    local kind=$1 arg=$2 src dstdir="/sdcard/Download/cvchg"
    mkdir -p "$dstdir" 2>/dev/null || { printf 'RESULT=fail\nCODE=mkdir_failed\n'; return 1; }
    if [ "$kind" = "log" ]; then
        [ -f "$LOGFILE" ] || { printf 'RESULT=fail\nCODE=not_found\n'; return 1; }
        local out="$dstdir/cvchg-$(date +%Y%m%d-%H%M%S).log"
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
    set_hook)        cmd_set_hook "$1" "$2" ;;
    logs)            cmd_logs "$1" ;;
    csv_read)        cmd_csv_read "$1" ;;
    export)          cmd_export "$1" "$2" ;;
    *)
        printf 'RESULT=fail\nCODE=unknown_cmd\nDETAIL=%s\n' "$sub"
        exit 1
        ;;
esac
