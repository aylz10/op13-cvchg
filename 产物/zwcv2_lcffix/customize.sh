#!/system/bin/sh
SKIPUNZIP=0
ui_print "- 恒压充电模块 v1.4.2-timer 非 SVOOC 多协议恒压 (一加13 PJZ110)"
ui_print "- 内核模块: bin/lcffix.ko (kprobe: 阶梯末档改写 + 满充票拦截)"
ui_print "- 控制器  : bin/zwcv2.sh (UFCS 4560mV / PPS 4480mV<=5000mA; SVOOC 交还原厂)"
ui_print "- 协议开关: UFCS_ENABLE / VOOC_ENABLE / PPS_ENABLE (9 活动 + 3 交接节点; 40 项 WebUI 调参)"
ui_print "- 功率护栏: 100W DTBO 自动封顶 9100mA; 150W DTBO(CPA>100W) 支持至 13700mA(~124W)"
ui_print "- 温控交接: <=50°C 折线调流; >=50°C 完整交还原厂并 <=48°C 滞回恢复 (仅负责交还原厂)"
ui_print "- 回滚    : echo 0 > /sys/module/lcffix/parameters/{full_hook,ladder_hook} 或 WebUI 停止"
if [ -f /data/adb/modules/zwcv2_lcffix/zwcv1.conf ]; then
    ui_print "- 保留已有配置: zwcv1.conf"
    cp -af /data/adb/modules/zwcv2_lcffix/zwcv1.conf "$MODPATH/zwcv1.conf"
fi
set_perm_recursive "$MODPATH/bin" 0 0 0755 0755
[ -d "$MODPATH/lib" ] && set_perm_recursive "$MODPATH/lib" 0 0 0755 0644
[ -d "$MODPATH/webroot" ] && set_perm_recursive "$MODPATH/webroot" 0 0 0755 0644
set_perm "$MODPATH/service.sh" 0 0 0755
set_perm "$MODPATH/post-fs-data.sh" 0 0 0755
[ -f "$MODPATH/uninstall.sh" ] && set_perm "$MODPATH/uninstall.sh" 0 0 0755
set_perm "$MODPATH/zwcv1.conf" 0 0 0644
