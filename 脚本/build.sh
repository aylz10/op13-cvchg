#!/usr/bin/env bash
# ============================================================================
# build.sh —— 编译「免刷写 dtbo」hook 模块（不改 ROM 工作区、不刷任何分区）
#
#   用法：
#     ./build.sh                       # 编译 hook_template.c
#     ./build.sh myhook.c              # 编译任意同目录 .c
#     EXTRA_SYMVERS=./extra.symvers ./build.sh    # 需要新符号时带上自己的 CRC 表
#
#   产物：${REPO_ROOT:-.}/产物/<模块名>.ko
#
#   ★ 关键设计：内核树（ROM 只读区）**只读**使用 —— 所有 .o/.ko 都落在
#     M=<本目录下的构建目录>，不往 ROM 里写任何文件。
# ============================================================================
set -eo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
KB=${KB:-/path/to/kernel_build}
KT="$KB/android_kernel_common_oneplus_sm8750-oneplus-sm8750_b_16.0.0_oneplus_13"
OUT=${REPO_ROOT:-.}/产物

SRC_FILE="$1"
[ -n "$SRC_FILE" ] || SRC_FILE=hook_template.c
MODNAME="$(basename "$SRC_FILE" .c)"
BUILD="$HERE/_build_$MODNAME"

# ---------- 0. 前置检查 ----------
[ -d "$KT" ] || { echo "找不到内核树: $KT"; exit 2; }
[ -f "$HERE/$SRC_FILE" ] || { echo "找不到源码: $HERE/$SRC_FILE"; exit 2; }
[ -f "$KT/Module.symvers" ] || { echo "内核树缺 Module.symvers（手工 CRC 表）"; exit 2; }
[ -x "$KT/scripts/mod/modpost" ] || echo "警告: scripts/mod/modpost 未预编译"

mkdir -p "$BUILD" "$OUT"
cp -f "$HERE/$SRC_FILE" "$BUILD/$SRC_FILE"
printf 'obj-m := %s.o\n' "$MODNAME" > "$BUILD/Makefile"

echo "== 构建 $MODNAME =="
echo "   内核树 : $KT"
echo "   源码   : $BUILD/$SRC_FILE  ($(stat -c%s "$BUILD/$SRC_FILE") B)"

# ---------- 1. 编译 ----------
export PATH=/usr/lib/llvm-18/bin:$PATH
cd "$KT"
if [ -n "$EXTRA_SYMVERS" ] && [ -f "$EXTRA_SYMVERS" ]; then
    echo "   额外CRC: $EXTRA_SYMVERS"
    make ARCH=arm64 LLVM=1 M="$BUILD" KBUILD_EXTRA_SYMBOLS="$EXTRA_SYMVERS" modules 2>&1 | tail -20
else
    make ARCH=arm64 LLVM=1 M="$BUILD" modules 2>&1 | tail -20
fi

KO="$BUILD/$MODNAME.ko"
[ -f "$KO" ] || { echo "编译未产出 .ko"; exit 1; }

# ---------- 2. 自检（这几条就是"能不能 insmod"的判据） ----------
echo ""
echo "== 自检 =="
echo "-- 未定义符号（必须全部在手工 Module.symvers 里，否则 insmod 会失败）--"
/usr/lib/llvm-18/bin/llvm-nm -u "$KO" | sed 's/^/   /'

echo "-- 模块自带 CRC 表（__versions）--"
${PYTHON_ELF:-python3} - "$KO" <<'PY' || echo "   (python3/elftools 不可用，跳过)"
import struct,sys
from elftools.elf.elffile import ELFFile
with open(sys.argv[1],'rb') as f:
    d=ELFFile(f).get_section_by_name('__versions').data()
for i in range(len(d)//64):
    print('   crc=%#010x  %s' % (struct.unpack_from('<Q',d,i*64)[0],
                                 d[i*64+8:i*64+64].split(b'\0')[0].decode()))
PY

echo "-- vermagic / this_module（uv2800 的基线：this_module=000600）--"
VM="$(modinfo "$KO" | awk '/^vermagic/{print $2}')"
TM="$(readelf -S -W "$KO" | awk '$2==".gnu.linkonce.this_module"{print $6}')"
echo "   vermagic=$VM  this_module=$TM"
[ "$TM" = "000600" ] || echo "   警告: this_module 不是 0x600，可能 insmod 失败"

# ---------- 3. 落盘 ----------
llvm-strip --strip-debug "$KO"
cp -f "$KO" "$OUT/$MODNAME.ko"
echo ""
echo "== 产物 =="
echo "   $OUT/$MODNAME.ko  ($(stat -c%s "$OUT/$MODNAME.ko") B)"
md5sum "$OUT/$MODNAME.ko"
echo ""
echo "下一步（真机，需 root + KernelSU）："
echo "   insmod $OUT/$MODNAME.ko ht_symbol=<符号名> ht_offset=<十进制偏移> ht_reg=<0..30> ht_value=<值> ht_want=<期望指令字>"
