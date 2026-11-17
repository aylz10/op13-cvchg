#!/system/bin/sh
# apdo_pin.sh —— 把"当前插着的充电头"的 PPS 电流上限固定到学习表
#   apdo_pin.sh 4800     # 当前头 -> 4800mA
#   apdo_pin.sh --list   # 查看学习表
#   apdo_pin.sh --del    # 删除当前头的记录
#   apdo_pin.sh --show   # 只显示当前头的指纹
# 学习表: $MODDIR/logs/.apdo_learn   每行 "<key>=<cap_mA>"
#   key = adp<adapter_id>_<adapter_power>（adapter_id=0 时用 adp0_<power>）

MODDIR=${MODDIR:-/data/adb/modules/zwcv2_lcffix}
. "$MODDIR/lib/common.sh"
LEARN="$MODDIR/logs/.apdo_learn"
mkdir -p "$MODDIR/logs" 2>/dev/null
touch "$LEARN" 2>/dev/null

fingerprint() {
    read_battery_log || { echo "ERR: 读不到电池日志"; return 1; }
    IFS='|' read -r _v _i _soc _bsoc _t _st _on _type _vb _ibus _fv _fcc _icl _mmi _rm _f2 _soh _aid <<EOF
$_blog
EOF
    read_num_val "$ADP"; _adp=$_rv
    read_num_val "$CPA"; _cpa=$_rv
    is_num "$_aid" || _aid=0
    if [ "$_aid" -gt 0 ] 2>/dev/null; then KEY="adp${_aid}_${_adp}"; else KEY="adp0_${_adp}"; fi
    echo "online=$_on type=$_type adapter_id=$_aid adapter_power=$_adp cpa_power=$_cpa key=$KEY"
    return 0
}

case "$1" in
    --list|-l)
        echo "学习表 $LEARN:"; cat "$LEARN" 2>/dev/null || echo "(空)"
        ;;
    --del|-d)
        fingerprint >/dev/null || exit 1
        if grep -q "^$KEY=" "$LEARN" 2>/dev/null; then
            grep -v "^$KEY=" "$LEARN" > "$LEARN.tmp.$$" 2>/dev/null; mv -f "$LEARN.tmp.$$" "$LEARN"
            echo "已删除 $KEY"
        else
            echo "无记录: $KEY"
        fi
        ;;
    --show|-s)
        fingerprint
        ;;
    ""|-h|--help)
        echo "用法: $0 <cap_mA> | --list | --del | --show"
        ;;
    *)
        is_num "$1" || { echo "ERR: 需要数字 mA"; exit 1; }
        cap=$1
        [ "$cap" -ge 3000 ] && [ "$cap" -le 5000 ] || { echo "ERR: cap 需在 3000..5000（低于 3000 会被 APDO_FLOOR 忽略）"; exit 1; }
        fingerprint >/dev/null || exit 1
        case "$KEY" in adp0_*) echo "警告: adapter_id=0（可能未插充电器），仍写入 $KEY";; esac
        if grep -q "^$KEY=" "$LEARN" 2>/dev/null; then
            grep -v "^$KEY=" "$LEARN" > "$LEARN.tmp.$$" 2>/dev/null; mv -f "$LEARN.tmp.$$" "$LEARN"
        fi
        echo "$KEY=$cap" >> "$LEARN"
        [ "$(grep -c "^$KEY=" "$LEARN" 2>/dev/null)" -ge 1 ] || { echo "ERR: 写入失败"; exit 1; }
        echo "已记录: $KEY=$cap mA"
        grep -q '^# ' "$LEARN" || sed -i '1i# APDO 学习表: <key>=<cap_mA>  key=adp<adapter_id>_<adapter_power>' "$LEARN" 2>/dev/null
        ;;
esac
