#!/system/bin/sh
SKIPUNZIP=0
ui_print "- zwcv2 恒压 + LCF 屏蔽 (一加13 PJZ110)"
ui_print "- 内核模块: bin/lcffix.ko (kretprobe @ __lcf_strategy_get_data)"
ui_print "- 控制器  : bin/zwcv2.sh (UFCS_CURR force + PID, setpoint 4560mV)"
ui_print "- 回滚    : echo 0 > /sys/module/lcffix/parameters/lcf_enable  或  rmmod lcffix"
set_perm_recursive $MODPATH/bin 0 0 0755 0755
set_perm $MODPATH/service.sh 0 0 0755
