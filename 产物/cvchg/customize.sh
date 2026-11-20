#!/system/bin/sh
SKIPUNZIP=0
_ver=$(awk -F= '$1=="version"{print $2; exit}' "$MODPATH/module.prop" 2>/dev/null | tr -d '\r ')
[ -n "$_ver" ] || _ver="cvchg"
ui_print "- 恒压充电模块 ${_ver} 非 SVOOC 多协议恒压 (一加13 PJZ110)"
ui_print "- 内核模块: bin/cvchg.ko (阶梯末档改写 + 满充票拦截 + WARM 44→50°C 运行期改写)"
ui_print "- 控制器  : bin/cvchg.sh (UFCS 4560mV / PPS 4560mV; SVOOC 交还原厂)"
ui_print "- 协议开关: UFCS_ENABLE / VOOC_ENABLE / PPS_ENABLE (9 活动 + 3 交接节点; WebUI 调参)"
ui_print "- 功率护栏: 100W DTBO 自动封顶 9100mA; 150W DTBO(CPA>100W) 支持至 13700mA(~124W)"
ui_print "- 智能温控: 临界阻尼速度型 PI + 死区/Anti-Windup; >=50°C 交还原厂并 <=48°C 滞回恢复"
ui_print "- 内核钩子: 接管期自动启用，未插电/高温/切 SVOOC/释放自动原子恢复 0"
ui_print "- 回滚    : WebUI 停止接管 或 echo 0 > /sys/module/cvchg/parameters/{full_hook,ladder_hook,warm_hook}"

_modpath_norm=${MODPATH%/}
if [ -n "$_modpath_norm" ] && [ "$_modpath_norm" != "/data/adb/modules/cvchg" ]; then
    if [ -f /data/adb/modules/cvchg/cvchg.conf ]; then
        ui_print "- 保留已有配置: cvchg.conf"
        cp -af /data/adb/modules/cvchg/cvchg.conf "$MODPATH/cvchg.conf"
    fi
    if [ -d /data/adb/modules/cvchg/logs ]; then
        ui_print "- 保留历史日志与充电记录: logs/"
        mkdir -p "$MODPATH/logs"
        cp -af /data/adb/modules/cvchg/logs/. "$MODPATH/logs/" 2>/dev/null
        # 清理瞬态锁与运行期状态文件，保留 cvchg.log* 与全部 .csv/.csv.gz
        rm -rf "$MODPATH/logs/.cvchg.lock" \
               "$MODPATH/logs/.service.lock" \
               "$MODPATH/logs/.conf.lock" \
               "$MODPATH/logs"/.*.lock.stale.* 2>/dev/null
        rm -f "$MODPATH/logs/.ht_hold" \
              "$MODPATH/logs/.thermal" \
              "$MODPATH/logs/.state" \
              "$MODPATH/logs/.thermal.tmp."* \
              "$MODPATH/logs/.state.tmp."* 2>/dev/null
    fi
fi

set_perm_recursive "$MODPATH/bin" 0 0 0755 0755
[ -f "$MODPATH/bin/cvchg.ko" ] && set_perm "$MODPATH/bin/cvchg.ko" 0 0 0644
[ -d "$MODPATH/lib" ] && set_perm_recursive "$MODPATH/lib" 0 0 0755 0644
[ -d "$MODPATH/webroot" ] && set_perm_recursive "$MODPATH/webroot" 0 0 0755 0644
set_perm "$MODPATH/service.sh" 0 0 0755
set_perm "$MODPATH/post-fs-data.sh" 0 0 0755
[ -f "$MODPATH/uninstall.sh" ] && set_perm "$MODPATH/uninstall.sh" 0 0 0755
set_perm "$MODPATH/cvchg.conf" 0 0 0644
