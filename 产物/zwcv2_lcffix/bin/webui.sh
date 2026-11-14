#!/system/bin/sh
# 恒压充电模块 WebUI backend CLI (POSIX/mksh/ash)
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

if [ ! -f "$MODDIR/lib/common.sh" ]; then
    printf 'RESULT=fail\nCODE=missing_common_sh\nDETAIL=%s\n' "$MODDIR/lib/common.sh"
    exit 1
fi
. "$MODDIR/lib/common.sh"

find_pids() {
    SVC_PID=0; ZW_PID=0; WD_PID=0; CW_PID=0
    local pvals
    pvals=$(ps -A -o pid,args 2>/dev/null | awk -v md="$MODDIR" '
        BEGIN { s=0; z=0; w=0; c=0 }
        index($0, md "/service.sh")       && s==0 { s=$1 }
        index($0, md "/bin/zwcv2.sh")     && z==0 { z=$1 }
        index($0, md "/bin/watchdog.sh")  && w==0 { w=$1 }
        index($0, md "/bin/charger_wait") && c==0 { c=$1 }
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

read_log_phase_flags() {
    term_active=0
    ht_active=0
    [ -f "$LOGFILE" ] || return 0
    local flags
    flags=$(awk '
        /start zwcv2|zwcv2 [^ ]* start|STARTUP_CLEANUP/ { t=0; ht=0 }
        /HIGH_TEMP_RELEASE|HIGH_TEMP_HOLD/ { ht=1 }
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

# Atomic in-place updater for zwcv1.conf: preserves comments, blank lines,
# formatting, unknown keys, and untouched keys.
# Args: "KEY=VAL" sets active line; "!KEY=VAL" comments out line as "# KEY=VAL".
conf_update_keys() {
    [ $# -gt 0 ] || return 0
    local src="$CONF" tmp="$CONF.tmp.$$" arg payload=""
    [ -f "$src" ] || src="/dev/null"
    for arg in "$@"; do
        case "$arg" in
            !*) payload="${payload}${arg}
" ;;
            *)  payload="${payload}+${arg}
" ;;
        esac
    done
    _CONF_PATCH="$payload" awk '
function ltrim(s) {
    sub(/^[[:space:]]+/, "", s)
    return s
}
function trim(s) {
    gsub(/^[[:space:]]+|[[:space:]]+$/, "", s)
    return s
}
BEGIN {
    n_upd = 0
    n_raw = split(ENVIRON["_CONF_PATCH"], raw_args, "\n")
    for (a = 1; a <= n_raw; a++) {
        arg = raw_args[a]
        if (arg == "") continue
        if (substr(arg, 1, 1) == "!") {
            spec = substr(arg, 2)
            eq = index(spec, "=")
            if (eq > 0) {
                k = substr(spec, 1, eq - 1)
                cmt[k] = substr(spec, eq + 1)
                delete upd[k]
            }
        } else if (substr(arg, 1, 1) == "+") {
            spec = substr(arg, 2)
            eq = index(spec, "=")
            if (eq > 0) {
                k = substr(spec, 1, eq - 1)
                if (!(k in upd)) {
                    order[++n_upd] = k
                }
                upd[k] = substr(spec, eq + 1)
                delete cmt[k]
            }
        }
    }
    n_lines = 0
}
{
    raw = $0
    sub(/\r$/, "", raw)
    n_lines++
    lines[n_lines] = raw
    s = ltrim(raw)
    if (substr(s, 1, 1) == "#") {
        rest = ltrim(substr(s, 2))
        eq = index(rest, "=")
        if (eq > 0) {
            k = trim(substr(rest, 1, eq - 1))
            if (k ~ /^[A-Z][A-Z0-9_]*$/) {
                line_key[n_lines] = k
                line_act[n_lines] = 0
                if (!(k in cmt_idx)) cmt_idx[k] = n_lines
            }
        }
    } else {
        eq = index(s, "=")
        if (eq > 0) {
            k = trim(substr(s, 1, eq - 1))
            if (k ~ /^[A-Z][A-Z0-9_]*$/) {
                line_key[n_lines] = k
                line_act[n_lines] = 1
                act_idx[k] = n_lines
            }
        }
    }
}
END {
    for (k in upd) {
        if (k in act_idx) target[k] = act_idx[k]
        else if (k in cmt_idx) target[k] = cmt_idx[k]
    }
    for (k in cmt) {
        if (k in act_idx) target[k] = act_idx[k]
        else if (k in cmt_idx) target[k] = cmt_idx[k]
    }
    for (i = 1; i <= n_lines; i++) {
        k = (i in line_key) ? line_key[i] : ""
        if (k != "" && (k in upd)) {
            if (i == target[k]) {
                print k "=" upd[k]
                emitted[k] = 1
            } else if (line_act[i]) {
                print "# " lines[i]
            } else {
                print lines[i]
            }
        } else if (k != "" && (k in cmt)) {
            if (i == target[k] || line_act[i]) {
                print "# " k "=" cmt[k]
            } else {
                print lines[i]
            }
        } else {
            print lines[i]
        }
    }
    for (j = 1; j <= n_upd; j++) {
        k = order[j]
        if ((k in upd) && !(k in emitted)) {
            print k "=" upd[k]
        }
    }
}
' "$src" > "$tmp" || { rm -f "$tmp"; return 1; }
    [ -s "$tmp" ] || { rm -f "$tmp"; return 1; }
    chmod 0644 "$tmp" 2>/dev/null
    mv -f "$tmp" "$CONF" || { rm -f "$tmp"; return 1; }
    return 0
}

cmd_status() {
    local mod_ver="" mod_vcode="" mod_dis=0 k v
    local lcf_ld=0 lcf_en lcf_dbg lcf_stat lcf_seen=0 lcf_forced=0 lcf_nmissed=0
    local svooc_curr_ma=0 svooc_curve_soc0=0 svooc_max_ma=9500 svooc_stat=""
    local vbat_mv=0 ibat_ma=0 ui_soc=0 batt_soc=0 batt_temp=0 shell_temp=0
    local online=0 chgtype=0 vbus_mv=0 ibus_ma=0 fv_mv=0 fcc_ma=0 icl_ma=0 mmi_chg=1 batt_rm=0 batt_fcc=0 batt_soh=0
    local adp_pw cpa_pw p_min dyn_cap=0 max_cap dyn_ceil curve_ceil mmi_node pack_mw ibat_abs
    local ufcs_dis_act ufcs_dis_val chg_dis_act chg_dis_val
    local latest_csv csv_info last_target=0 last_note="" timer_count=0 ctl_phase="idle" lcf_warn=0 term_active=0 ht_active=0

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
    read_val "$LCF_PARAM_DIR/lcf_enable"; lcf_en=${_rv:-N}
    read_val "$LCF_PARAM_DIR/lcf_debug"; lcf_dbg=${_rv:-N}
    read_val "$LCF_PARAM_DIR/lcf_stat"; lcf_stat=$_rv
    if [ -n "$lcf_stat" ]; then
        set -- $lcf_stat
        is_num "$1" && lcf_seen=$1
        is_num "$2" && lcf_forced=$2
        is_num "$3" && lcf_nmissed=$3
    fi
    read_num_val "$LCF_PARAM_DIR/svooc_curr_ma"; svooc_curr_ma=$_rv
    read_num_val "$LCF_PARAM_DIR/svooc_curve_soc0"; svooc_curve_soc0=$_rv
    read_val "$LCF_PARAM_DIR/svooc_max_ma"
    is_num "$_rv" && svooc_max_ma=$_rv
    read_val "$LCF_PARAM_DIR/svooc_stat"; svooc_stat=$_rv

    if read_battery_log; then
        IFS='|' read -r vbat_mv ibat_ma ui_soc batt_soc batt_temp shell_temp online chgtype vbus_mv ibus_ma fv_mv fcc_ma icl_ma mmi_chg batt_rm batt_fcc batt_soh <<EOF
$_blog
EOF
    fi

    read_num_val "$ADP"; adp_pw=$_rv
    read_num_val "$CPA"; cpa_pw=$_rv
    read_val "$MMI"; mmi_node=${_rv:-NA}

    conf_parse_file "$CONF"

    max_cap=$CAP_MAX
    case "$chgtype" in
        8)
            [ "$PPS_CAP_MAX" -lt "$max_cap" ] && max_cap=$PPS_CAP_MAX
            ;;
        15)
            [ "$max_cap" -gt 9100 ] && max_cap=9100
            ;;
        14)
            [ "$SVOOC_MAX_MA" -lt "$max_cap" ] && max_cap=$SVOOC_MAX_MA
            ;;
    esac

    if [ "$adp_pw" -gt 0 ] && [ "$cpa_pw" -gt 0 ]; then
        p_min=$adp_pw
        [ "$cpa_pw" -lt "$p_min" ] && p_min=$cpa_pw
        cap_from_power "$p_min"
        dyn_cap=$_cap
        [ "$dyn_cap" -gt "$max_cap" ] && dyn_cap=$max_cap
    fi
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

    read_log_phase_flags

    if [ "$SVC_PID" = "0" ] && [ "$ZW_PID" = "0" ]; then
        ctl_phase="stopped"
    elif [ "$CW_PID" != "0" ] && [ "$ZW_PID" = "0" ]; then
        ctl_phase="waiting_plug"
    elif [ "$ZW_PID" != "0" ]; then
        case "$last_note" in
            FAILSAFE_HOLD*|FAILSAFE*) ctl_phase="failsafe" ;;
            HIGH_TEMP_RELEASE*|HIGH_TEMP_HOLD*) ctl_phase="high_temp" ;;
            *)
                if [ "$ht_active" = "1" ]; then
                    ctl_phase="high_temp"
                else
                    case "$last_note" in
                        HARD_RED*) ctl_phase="hard_red" ;;
                        EMERG*) ctl_phase="emerg" ;;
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
                fi
                ;;
        esac
        [ "$term_active" = "1" ] && ctl_phase="terminated"
    else
        ctl_phase="boot_delay"
    fi

    if [ "$UFCS_ENABLE" = "0" ] && ! lcffix_armed && [ "$ctl_phase" != "high_temp" ]; then
        lcf_warn=1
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
    echo "SVOOC_CURR_MA=$svooc_curr_ma"
    echo "SVOOC_CURVE_SOC0=$svooc_curve_soc0"
    echo "SVOOC_MAX_MA=$svooc_max_ma"
    echo "SVOOC_STAT=$svooc_stat"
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
    echo "CFG_CAP_MAX=$CAP_MAX"
    echo "CFG_PPS_CAP_MAX=$PPS_CAP_MAX"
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
    echo "CFG_SVOOC_CV_ENABLE=$SVOOC_CV_ENABLE"
    echo "CFG_SVOOC_CURVE_UNLOCK=$SVOOC_CURVE_UNLOCK"
    echo "CFG_SVOOC_PID_INTERVAL_MS=$SVOOC_PID_INTERVAL_MS"
    echo "CFG_SVOOC_STEP_MA=$SVOOC_STEP_MA"
    echo "CFG_SVOOC_MAX_MA=$SVOOC_MAX_MA"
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
    conf_parse_file "$CONF"
    local old_ufcs=$UFCS_ENABLE
    local old_svooc_unlock=$SVOOC_CURVE_UNLOCK
    local old_svooc_max=$SVOOC_MAX_MA
    local preset_set=0 curve_arg=0 replug=0 term_active=0 ht_active=0
    local arg k v

    set -- "$@"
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
                    comfort|balanced|aggressive|custom) TEMP_PRESET=$v; preset_set=1 ;;
                    *) printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=%s\n' "$k"; return 1 ;;
                esac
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
                    *) printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=%s\n' "$k"; return 1 ;;
                esac
                ;;
            TEMP_DERATE_TLO|TEMP_DERATE_TMID|TEMP_DERATE_THI|DERATE_I_STAR|DERATE_FLOOR_MA|ENGAGE_MAX_TEMP|ENGAGE_RESUME_TEMP|CAP_MAX|PPS_CAP_MAX|SOC_CV_ONLY|VBAT_CV_ONLY|SETPOINT|PPS_SETPOINT|VOLT_MAX|WARN_ZONE|STOP_ZONE|HARD_RED|FAILSAFE|FAILSAFE_HOLD_TICKS|FAILSAFE_RECOVER_MV|FV_TARGET|SVOOC_PID_INTERVAL_MS|SVOOC_STEP_MA|SVOOC_MAX_MA|TIMER_RESET_INTERVAL|TIMER_RESET_SOC|TIMER_RESET_MAX|TIMER_RESET_PULSE_MS|TIMER_RESET_VBAT_MARGIN|MAX_REENGAGE|KP|KI|KD|TERM_CURR|TERM_SOC|TERM_COUNT|GAUGE_RATE|VOTABLE_DIV)
                if ! is_num "$v"; then
                    printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=%s\n' "$k"
                    return 1
                fi
                case "$k" in
                    TEMP_DERATE_TLO) TEMP_DERATE_TLO=$v; curve_arg=1 ;;
                    TEMP_DERATE_TMID) TEMP_DERATE_TMID=$v; curve_arg=1 ;;
                    TEMP_DERATE_THI) TEMP_DERATE_THI=$v; curve_arg=1 ;;
                    DERATE_I_STAR) DERATE_I_STAR=$v; curve_arg=1 ;;
                    DERATE_FLOOR_MA) DERATE_FLOOR_MA=$v; curve_arg=1 ;;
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
                ;;
            *)
                printf 'RESULT=fail\nCODE=unknown_key\nDETAIL=%s\n' "$k"
                return 1
                ;;
        esac
    done

    if [ "$preset_set" = "1" ] && [ "$TEMP_PRESET" != "custom" ] && [ "$curve_arg" = "0" ]; then
        apply_temp_preset_vars "$TEMP_PRESET"
    fi

    if [ "$UFCS_ENABLE" = "0" ] && ! lcffix_armed; then
        find_pids
        read_log_phase_flags
        if ! { lcffix_loaded && [ "$ZW_PID" != "0" ] && [ "$ht_active" = "1" ]; }; then
            printf 'RESULT=fail\nCODE=lcffix_not_armed\nDETAIL=lcffix_required_for_ufcs_off\n'
            return 1
        fi
    fi

    if [ "$TEMP_DERATE_TLO" -lt 200 ] || [ "$TEMP_DERATE_TLO" -gt 480 ] || \
       [ "$TEMP_DERATE_TLO" -ge "$TEMP_DERATE_TMID" ] || \
       [ "$TEMP_DERATE_TMID" -ge "$TEMP_DERATE_THI" ] || \
       [ "$TEMP_DERATE_THI" -gt 500 ]; then
        printf 'RESULT=fail\nCODE=invalid_curve\nDETAIL=TLO_TMID_THI\n'
        return 1
    fi
    if [ "$DERATE_FLOOR_MA" -lt 300 ] || [ "$DERATE_FLOOR_MA" -gt 2000 ] || \
       [ "$DERATE_I_STAR" -lt "$DERATE_FLOOR_MA" ] || [ "$DERATE_I_STAR" -gt 13700 ]; then
        printf 'RESULT=fail\nCODE=invalid_curve\nDETAIL=ISTAR_FLOOR\n'
        return 1
    fi
    if [ "$ENGAGE_MAX_TEMP" -lt 350 ] || [ "$ENGAGE_MAX_TEMP" -gt 500 ] || \
       [ "$ENGAGE_RESUME_TEMP" -lt 300 ] || [ "$ENGAGE_RESUME_TEMP" -ge "$ENGAGE_MAX_TEMP" ]; then
        printf 'RESULT=fail\nCODE=invalid_temp_bounds\nDETAIL=ENGAGE_TEMP\n'
        return 1
    fi

    if [ "$CAP_MAX" -lt 500 ] || [ "$CAP_MAX" -gt 13700 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=CAP_MAX\n'; return 1
    fi
    if [ "$PPS_CAP_MAX" -lt 500 ] || [ "$PPS_CAP_MAX" -gt 5000 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=PPS_CAP_MAX\n'; return 1
    fi
    if [ "$SOC_CV_ONLY" -gt 100 ] || [ "$VBAT_CV_ONLY" -lt 4000 ] || [ "$VBAT_CV_ONLY" -gt 4600 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=CV_ONLY\n'; return 1
    fi
    if [ "$SETPOINT" -lt 4300 ] || [ "$SETPOINT" -gt 4585 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=SETPOINT\n'; return 1
    fi
    if [ "$PPS_SETPOINT" -lt 4200 ] || [ "$PPS_SETPOINT" -gt 4495 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=PPS_SETPOINT\n'; return 1
    fi
    if [ "$VOLT_MAX" -lt "$SETPOINT" ] || [ "$VOLT_MAX" -gt 4600 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=VOLT_MAX\n'; return 1
    fi
    if [ "$WARN_ZONE" -lt 4200 ] || [ "$WARN_ZONE" -ge "$STOP_ZONE" ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=WARN_ZONE\n'; return 1
    fi
    if [ "$STOP_ZONE" -lt 4201 ] || [ "$STOP_ZONE" -ge "$SETPOINT" ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=STOP_ZONE\n'; return 1
    fi
    if [ "$HARD_RED" -le "$SETPOINT" ] || [ "$HARD_RED" -gt 4595 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=HARD_RED\n'; return 1
    fi
    if [ "$FAILSAFE" -le "$HARD_RED" ] || [ "$FAILSAFE" -gt 4600 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=FAILSAFE\n'; return 1
    fi
    if [ "$FAILSAFE_HOLD_TICKS" -lt 1 ] || [ "$FAILSAFE_HOLD_TICKS" -gt 10 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=FAILSAFE_HOLD_TICKS\n'; return 1
    fi
    if [ "$FAILSAFE_RECOVER_MV" -lt 3800 ] || [ "$FAILSAFE_RECOVER_MV" -gt "$WARN_ZONE" ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=FAILSAFE_RECOVER_MV\n'; return 1
    fi
    if [ "$FV_TARGET" -lt 4000 ] || [ "$FV_TARGET" -gt 4600 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=FV_TARGET\n'; return 1
    fi
    if [ "$SVOOC_PID_INTERVAL_MS" -lt 2000 ] || [ "$SVOOC_PID_INTERVAL_MS" -gt 15000 ] || \
       [ "$SVOOC_STEP_MA" -lt 50 ] || [ "$SVOOC_STEP_MA" -gt 500 ] || \
       [ "$SVOOC_MAX_MA" -lt 300 ] || [ "$SVOOC_MAX_MA" -gt 12500 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=SVOOC\n'; return 1
    fi
    if [ "$TIMER_RESET_INTERVAL" -lt 30 ] || [ "$TIMER_RESET_INTERVAL" -gt 3600 ] || \
       [ "$TIMER_RESET_SOC" -lt 1 ] || [ "$TIMER_RESET_SOC" -gt 100 ] || \
       [ "$TIMER_RESET_MAX" -lt 0 ] || [ "$TIMER_RESET_MAX" -gt 20 ] || \
       [ "$TIMER_RESET_PULSE_MS" -lt 1000 ] || [ "$TIMER_RESET_PULSE_MS" -gt 5000 ] || \
       [ "$TIMER_RESET_VBAT_MARGIN" -lt 0 ] || [ "$TIMER_RESET_VBAT_MARGIN" -gt 200 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=TIMER_RESET\n'; return 1
    fi
    if [ "$MAX_REENGAGE" -gt 10 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=MAX_REENGAGE\n'; return 1
    fi
    if [ "$KP" -gt 100 ] || [ "$KI" -gt 100 ] || [ "$KD" -gt 100 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=PID\n'; return 1
    fi
    if [ "$TERM_CURR" -lt 100 ] || [ "$TERM_CURR" -gt 3000 ] || \
       [ "$TERM_SOC" -lt 90 ] || [ "$TERM_SOC" -gt 100 ] || \
       [ "$TERM_COUNT" -lt 1 ] || [ "$TERM_COUNT" -gt 10 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=TERM\n'; return 1
    fi
    if [ "$GAUGE_RATE" -lt 100 ] || [ "$GAUGE_RATE" -gt 1000 ] || \
       [ "$VOTABLE_DIV" -lt 1 ] || [ "$VOTABLE_DIV" -gt 10 ]; then
        printf 'RESULT=fail\nCODE=invalid_value\nDETAIL=LOWLEVEL\n'; return 1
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

    if [ "$UFCS_ENABLE" != "$old_ufcs" ]; then
        if [ "$UFCS_ENABLE" = "0" ]; then
            set_disable_node UFCS_DISABLE 1
        else
            set_disable_node UFCS_DISABLE 0
        fi
        set_disable_node PPS_DISABLE 0
        set_disable_node VOOC_DISABLE 0
        read_val /sys/class/power_supply/usb/online
        [ "$_rv" = "1" ] && replug=1
    fi

    if lcffix_armed; then
        [ "$SVOOC_CURVE_UNLOCK" != "$old_svooc_unlock" ] && lcf_set svooc_curve_soc0 "$SVOOC_CURVE_UNLOCK"
        [ "$SVOOC_MAX_MA" != "$old_svooc_max" ] && lcf_set svooc_max_ma "$SVOOC_MAX_MA"
    elif lcffix_loaded; then
        [ "$SVOOC_MAX_MA" != "$old_svooc_max" ] && lcf_set svooc_max_ma "$SVOOC_MAX_MA"
    fi

    printf 'RESULT=ok\nCODE=ok\nREPLUG_REQUIRED=%s\n' "$replug"
}

cmd_reset_conf() {
    local tmp="$CONF.tmp.$$"
    cat <<'EOF' > "$tmp" || { rm -f "$tmp"; printf 'RESULT=fail\nCODE=write_failed\n'; return 1; }
# zwcv2 v1.4.2-timer 配置（service.sh 会把它作为 CONF 传给 zwcv2.sh）
# 修改后通常 2~5s 热重载生效（通过 WebUI 保存也会自动通知或更新）；
# 仅在物理插拔时读取一次的 UFCS_ENABLE，切换后需物理重新拔插充电器。

TEMP_PRESET=balanced
UFCS_ENABLE=1
SOC_CV_ONLY=85
VBAT_CV_ONLY=4560
FAILSAFE_HOLD_TICKS=3

# ---- 温度降流曲线（仅 TEMP_PRESET=custom 时以下 5 项生效；<=50°C，I*<=13700）----
# 预设：comfort(380/400/480,4109/910) | balanced(410/450/500,4877/910) | aggressive(420/460/500,5453/910)
# TEMP_DERATE_TLO=410
# TEMP_DERATE_TMID=450
# TEMP_DERATE_THI=500
# DERATE_I_STAR=4877
# DERATE_FLOOR_MA=910

# ---- 50°C 高温退回原厂（滞回窗口；单位 0.1°C）----
# ENGAGE_MAX_TEMP=500
# ENGAGE_RESUME_TEMP=480

# ---- 协议电流上限 & 重接管（CAP_MAX 全局 500..13700；UFCS<=9100，PPS<=PPS_CAP_MAX，SVOOC<=SVOOC_MAX_MA）----
# CAP_MAX=12500
# PPS_CAP_MAX=5000
# MAX_REENGAGE=3

# ---- 恒压目标与过压保护（mV；PPS 专用目标 4480，Failsafe 维持 4575）----
# SETPOINT=4560
# PPS_SETPOINT=4480
# VOLT_MAX=4565
# WARN_ZONE=4500
# STOP_ZONE=4530
# HARD_RED=4570
# FAILSAFE=4575
# FAILSAFE_RECOVER_MV=4200
# FV_TARGET=4500

# ---- SVOOC lcffix 恒压步进 ----
# SVOOC_CV_ENABLE=1
# SVOOC_CURVE_UNLOCK=1
# SVOOC_PID_INTERVAL_MS=6000
# SVOOC_STEP_MA=100
# SVOOC_MAX_MA=9500

# ---- Timer Reset 防 270min 超时断充（仅 UFCS/SVOOC 有效，不对 PPS 触发）----
# TIMER_RESET_ENABLE=1
# TIMER_RESET_INTERVAL=180
# TIMER_RESET_SOC=80
# TIMER_RESET_MAX=8
# TIMER_RESET_PULSE_MS=2000
# TIMER_RESET_VBAT_MARGIN=50

# ---- 进阶控制参数（PID / 满充终止 / 底层频率）----
# KP=2
# KI=1
# KD=6
# TERM_CURR=1100
# TERM_SOC=100
# TERM_COUNT=3
# GAUGE_RATE=1000
# VOTABLE_DIV=1
EOF
    chmod 0644 "$tmp" 2>/dev/null
    mv -f "$tmp" "$CONF" || { rm -f "$tmp"; printf 'RESULT=fail\nCODE=write_failed\n'; return 1; }
    set_disable_node UFCS_DISABLE 0
    set_disable_node PPS_DISABLE 0
    set_disable_node VOOC_DISABLE 0
    if lcffix_loaded; then
        lcf_set svooc_max_ma 9500 || true
    fi
    printf 'RESULT=ok\nCODE=ok\n'
}

stop_services_only() {
    local i=0
    pkill -TERM -f "$MODDIR/bin/watchdog.sh" 2>/dev/null
    pkill -TERM -f "$MODDIR/service.sh" 2>/dev/null
    pkill -TERM -f "$MODDIR/bin/charger_wait" 2>/dev/null
    pkill -TERM -f "$MODDIR/bin/zwcv2.sh" 2>/dev/null

    while [ "$i" -lt 15 ]; do
        find_pids
        if [ "$SVC_PID" = "0" ] && [ "$ZW_PID" = "0" ] && [ "$WD_PID" = "0" ] && [ "$CW_PID" = "0" ]; then
            break
        fi
        i=$((i + 1))
        sleep 0.2 2>/dev/null || sleep 1
    done

    find_pids
    if [ "$SVC_PID" != "0" ] || [ "$ZW_PID" != "0" ] || [ "$WD_PID" != "0" ] || [ "$CW_PID" != "0" ]; then
        pkill -KILL -f "$MODDIR/bin/watchdog.sh" 2>/dev/null
        pkill -KILL -f "$MODDIR/service.sh" 2>/dev/null
        pkill -KILL -f "$MODDIR/bin/charger_wait" 2>/dev/null
        pkill -KILL -f "$MODDIR/bin/zwcv2.sh" 2>/dev/null
        sleep 0.2 2>/dev/null || sleep 1
    fi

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
        conf_parse_file "$CONF"
        if [ "$UFCS_ENABLE" = "0" ]; then
            conf_update_keys "UFCS_ENABLE=1" || {
                printf 'RESULT=fail\nCODE=write_failed\n'
                return 1
            }
            set_disable_node UFCS_DISABLE 0
        fi
    fi
    echo "$val" > "$LCF_PARAM_DIR/lcf_$param" 2>/dev/null || {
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
    csv_read)        cmd_csv_read "$1" ;;
    export)          cmd_export "$1" "$2" ;;
    *)
        printf 'RESULT=fail\nCODE=unknown_cmd\nDETAIL=%s\n' "$sub"
        exit 1
        ;;
esac
