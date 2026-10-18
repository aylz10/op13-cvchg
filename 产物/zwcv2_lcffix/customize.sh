#!/system/bin/sh
SKIPUNZIP=0
ui_print "- zwcv2 v1.3 多协议恒压 (一加13 PJZ110)"
ui_print "- 内核模块: bin/lcffix.ko (kretprobe @ __lcf_strategy_get_data)"
ui_print "- 控制器  : bin/zwcv2.sh (UFCS/PPS/SVOOC force + PID/直接写, setpoint 4560mV)"
ui_print "- 开关    : zwcv1.conf 的 UFCS_ENABLE=1/0；切换后物理拔插生效"
ui_print "- 回滚    : echo 0 > /sys/module/lcffix/parameters/lcf_enable 或 rmmod lcffix"
set_perm_recursive $MODPATH/bin 0 0 0755 0755
set_perm $MODPATH/service.sh 0 0 0755
set_perm $MODPATH/bin/watchdog.sh 0 0 0755
set_perm $MODPATH/post-fs-data.sh 0 0 0755
set_perm $MODPATH/zwcv1.conf 0 0 0644
