#!/system/bin/sh
# zwcv2 + lcffix 开机自启服务（v1.2.1：事件驱动 + 日志 A 方案 + 三档热平衡温控）
# v1.2.1 热修：启动前/子进程退出后清全部 8 个 force，覆盖伪插拔窗口被 SIGKILL 的残留。
#  1) 加载 lcffix.ko 并武装（屏蔽 LCF 对 UFCS_DISABLE 的投票）
#  2) 事件驱动监督：charger_wait 阻塞在内核 uevent 上（未插电零唤醒）
#  3) 日志：全部落 MODDIR/logs/，CSV 只保留最近 KEEP_CSV 份，服务日志保留 KEEP_LOG 份
MODDIR=$(dirname "$0")
LOGDIR=$MODDIR/logs
KEEP_CSV=10
KEEP_LOG=2
mkdir -p "$LOGDIR" 2>/dev/null
LOG=$LOGDIR/zwcv2_lcffix.log

# --- 服务日志轮转（保留最近 KEEP_LOG 份）---
if [ -f "$LOG" ]; then
    i=$KEEP_LOG
    while [ $i -ge 1 ]; do
        prev=$((i - 1))
        [ -f "$LOG.$prev" ] && mv -f "$LOG.$prev" "$LOG.$i"
        i=$((i - 1))
    done
    mv -f "$LOG" "$LOG.1"
fi

echo "[$(date '+%F %T')] service start MODDIR=$MODDIR" >> $LOG

# v1.2.1: 清全部 8 个 force（含 4 个 *_DISABLE），覆盖上一次 SIGKILL/伪插拔残留
clear_forces() {
    for v in UFCS_CURR COOL_DOWN FV_MAX GAUGE_UPDATE \
             UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE; do
        chmod 0644 /proc/oplus-votable/$v/force_active 2>/dev/null
        echo 0 > /proc/oplus-votable/$v/force_active 2>/dev/null
        chmod 0644 /proc/oplus-votable/$v/force_val 2>/dev/null
        echo 0 > /proc/oplus-votable/$v/force_val 2>/dev/null
        chmod 0444 /proc/oplus-votable/$v/force_active 2>/dev/null
        chmod 0444 /proc/oplus-votable/$v/force_val 2>/dev/null
    done
}

# --- 等系统启动完成 ---
i=0
while [ $i -lt 120 ]; do
    [ "$(getprop sys.boot_completed)" = "1" ] && break
    sleep 2
    i=$((i + 1))
done
sleep 25

# --- 1) lcffix ---
if grep -q lcffix /proc/modules 2>/dev/null; then
    echo "[$(date '+%F %T')] lcffix already loaded" >> $LOG
else
    insmod $MODDIR/bin/lcffix.ko >> $LOG 2>&1
    echo "[$(date '+%F %T')] insmod lcffix rc=$?" >> $LOG
fi

if [ -w /sys/module/lcffix/parameters/lcf_enable ]; then
    echo 1 > /sys/module/lcffix/parameters/lcf_enable
    echo "[$(date '+%F %T')] armed: enable=$(cat /sys/module/lcffix/parameters/lcf_enable) stat=$(cat /sys/module/lcffix/parameters/lcf_stat)" >> $LOG
else
    echo "[$(date '+%F %T')] ERROR: lcf_enable 不可写，LCF 屏蔽未生效" >> $LOG
fi

# --- 2) 事件驱动监督（未插电时零轮询）---
export LOG_DIR="$LOGDIR"
while true; do
    if [ -x $MODDIR/bin/charger_wait ]; then
        $MODDIR/bin/charger_wait
        rc=$?
        if [ $rc -ne 0 ]; then
            echo "[$(date '+%F %T')] charger_wait rc=$rc, fallback 30s" >> $LOG
            sleep 30
            continue
        fi
    else
        echo "[$(date '+%F %T')] 缺 charger_wait，回退 30s 轮询" >> $LOG
        while [ "$(cat /sys/class/power_supply/usb/online 2>/dev/null)" != "1" ]; do sleep 30; done
    fi
    sleep 3
    clear_forces
    echo "[$(date '+%F %T')] pre-start clear forces" >> $LOG
    echo "[$(date '+%F %T')] charger online -> start zwcv2" >> $LOG
    sh $MODDIR/bin/zwcv2.sh >> $LOG 2>&1
    rc=$?
    clear_forces
    echo "[$(date '+%F %T')] zwcv2 exited rc=$rc" >> $LOG
    # --- 3) A 方案：CSV 只保留最近 KEEP_CSV 份 ---
    ls -1t $LOGDIR/zwcv2-run-*.csv 2>/dev/null | tail -n +$((KEEP_CSV + 1)) | while read f; do rm -f "$f"; done
    # 防热循环：zwcv2 非拔线退出（仍在充电）时多等一会
    [ "$(cat /sys/class/power_supply/usb/online 2>/dev/null)" = "1" ] && sleep 60
done
