#!/usr/bin/env bash
# ============================================================================
# build.sh —— 编译 lcffix.ko、同步至模块目录并可选打包模块 zip
#
#   用法：
#     ./build.sh                       # 编译 lcffix.c 并同步到 产物/zwcv2_lcffix/bin/lcffix.ko
#     ./build.sh --pack                # 编译并打包 产物/zwcv2_lcffix-<version>.zip
#     ./build.sh --pack-only           # 仅打包模块 zip（不重新编译内核模块）
#     ./build.sh mymod.c [--pack]      # 编译同目录其它 .c（若非 lcffix.c 则仅输出 产物/<mod>.ko）
#
#   环境变量：
#     EXTRA_SYMVERS=./lcffix.symvers   # 默认自动匹配 <脚本目录>/<模块名>.symvers（若存在）
#     ZIP_NAME=zwcv2_lcffix-v1.4.2-timer.zip  # 可选覆盖导出 zip 文件名
# ============================================================================
set -eo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$HERE/.." && pwd)"
: "${KB:=${KB:-/path/to/kernel_build}}"
: "${KT:=$KB/android_kernel_common_oneplus_sm8750-oneplus-sm8750_b_16.0.0_oneplus_13}"
: "${OUT:=$REPO_ROOT/产物}"
: "${MODPKG:=$OUT/zwcv2_lcffix}"

DO_BUILD=1
DO_PACK=0
SRC_FILE=""

for arg in "$@"; do
    case "$arg" in
        --pack) DO_PACK=1 ;;
        --pack-only) DO_BUILD=0; DO_PACK=1 ;;
        -h|--help)
            sed -n '2,14p' "$0"
            exit 0
            ;;
        *.c) SRC_FILE="$arg" ;;
        *)
            echo "未知参数: $arg" >&2
            exit 2
            ;;
    esac
done

[ -n "$SRC_FILE" ] || SRC_FILE=lcffix.c
MODNAME="$(basename "$SRC_FILE" .c)"
BUILD="$HERE/_build_$MODNAME"

if [ "$DO_BUILD" = "1" ]; then
    [ -d "$KT" ] || { echo "找不到内核树: $KT" >&2; exit 2; }
    [ -f "$HERE/$SRC_FILE" ] || { echo "找不到源码: $HERE/$SRC_FILE" >&2; exit 2; }
    [ -f "$KT/Module.symvers" ] || { echo "内核树缺 Module.symvers（手工 CRC 表）" >&2; exit 2; }
    [ -x "$KT/scripts/mod/modpost" ] || echo "警告: scripts/mod/modpost 未预编译"

    if [ -n "$EXTRA_SYMVERS" ]; then
        if [ "${EXTRA_SYMVERS#/}" = "$EXTRA_SYMVERS" ]; then
            EXTRA_SYMVERS="$(cd "$(dirname "$EXTRA_SYMVERS")" && pwd)/$(basename "$EXTRA_SYMVERS")"
        fi
        [ -f "$EXTRA_SYMVERS" ] || { echo "找不到 EXTRA_SYMVERS: $EXTRA_SYMVERS" >&2; exit 2; }
    elif [ -f "$HERE/$MODNAME.symvers" ]; then
        EXTRA_SYMVERS="$HERE/$MODNAME.symvers"
    fi

    rm -rf "$BUILD"
    mkdir -p "$BUILD" "$OUT"
    cp -f "$HERE/$SRC_FILE" "$BUILD/$SRC_FILE"
    printf 'obj-m := %s.o\n' "$MODNAME" > "$BUILD/Makefile"

    echo "== 构建 $MODNAME =="
    echo "   内核树 : $KT"
    echo "   输出   : $OUT"
    echo "   源码   : $BUILD/$SRC_FILE  ($(stat -c%s "$BUILD/$SRC_FILE") B)"

    export PATH="/usr/lib/llvm-18/bin:$PATH:/usr/sbin:/sbin"
    cd "$KT"
    if [ -n "$EXTRA_SYMVERS" ]; then
        echo "   额外CRC: $EXTRA_SYMVERS"
        make ARCH=arm64 LLVM=1 M="$BUILD" KBUILD_EXTRA_SYMBOLS="$EXTRA_SYMVERS" modules 2>&1
    else
        make ARCH=arm64 LLVM=1 M="$BUILD" modules 2>&1
    fi

    KO="$BUILD/$MODNAME.ko"
    [ -f "$KO" ] || { echo "编译未产出 .ko" >&2; exit 1; }

    echo ""
    echo "== 自检 =="
    echo "-- 未定义符号（必须全部在 Module.symvers / EXTRA_SYMVERS 里）--"
    /usr/lib/llvm-18/bin/llvm-nm -u "$KO" | sed 's/^/   /'

    echo "-- 模块自带 CRC 表（__versions）--"
    ${PYTHON_ELF:-python3} - "$KO" <<'PY'
import struct, sys
from elftools.elf.elffile import ELFFile
with open(sys.argv[1], 'rb') as f:
    d = ELFFile(f).get_section_by_name('__versions').data()
zero_syms = []
for i in range(len(d) // 64):
    crc = struct.unpack_from('<Q', d, i * 64)[0]
    name = d[i * 64 + 8:i * 64 + 64].split(b'\0')[0].decode()
    print('   crc=%#010x  %s' % (crc, name))
    if crc == 0:
        zero_syms.append(name)
if zero_syms:
    sys.stderr.write('错误: 存在 0 CRC 符号: %s\n' % ', '.join(zero_syms))
    sys.exit(1)
PY

    echo "-- vermagic / this_module（基线: this_module=000600）--"
    VM="$(modinfo "$KO" | awk '/^vermagic/{print $2}')"
    TM="$(readelf -S -W "$KO" | awk '$2==".gnu.linkonce.this_module"{print $6}')"
    echo "   vermagic=$VM  this_module=$TM"
    [ "$TM" = "000600" ] || { echo "错误: this_module 不是 0x600，可能 insmod 失败" >&2; exit 1; }

    llvm-strip --strip-debug "$KO"
    cp -f "$KO" "$OUT/$MODNAME.ko"
    chmod 0644 "$OUT/$MODNAME.ko"
    echo ""
    echo "== 产物 =="
    echo "   $OUT/$MODNAME.ko  ($(stat -c%s "$OUT/$MODNAME.ko") B)"
    md5sum "$OUT/$MODNAME.ko"

    if [ "$MODNAME" = "lcffix" ] && [ -d "$MODPKG/bin" ]; then
        cp -f "$OUT/$MODNAME.ko" "$MODPKG/bin/lcffix.ko"
        chmod 0755 "$MODPKG/bin/lcffix.ko"
        echo "   已同步 -> $MODPKG/bin/lcffix.ko"
        cmp -s "$OUT/$MODNAME.ko" "$MODPKG/bin/lcffix.ko" || { echo "同步校验失败" >&2; exit 1; }
    fi
fi

if [ "$DO_PACK" = "1" ]; then
    [ -d "$MODPKG" ] || { echo "找不到模块目录: $MODPKG" >&2; exit 2; }
    [ -x /usr/bin/zip ] || { echo "找不到 /usr/bin/zip" >&2; exit 2; }
    if [ -f "$HERE/zwcv2.sh" ] && [ -f "$MODPKG/bin/zwcv2.sh" ]; then
        cmp -s "$HERE/zwcv2.sh" "$MODPKG/bin/zwcv2.sh" || {
            echo "错误: 脚本/zwcv2.sh 与 产物/zwcv2_lcffix/bin/zwcv2.sh 不一致，拒绝打包" >&2
            exit 1
        }
    fi
    for shf in \
        "$MODPKG/lib/common.sh" \
        "$MODPKG/service.sh" \
        "$MODPKG/post-fs-data.sh" \
        "$MODPKG/uninstall.sh" \
        "$MODPKG/customize.sh" \
        "$MODPKG/bin/watchdog.sh" \
        "$MODPKG/bin/zwcv2.sh" \
        "$MODPKG/bin/apdo_pin.sh" \
        "$MODPKG/bin/webui.sh"; do
        [ -f "$shf" ] && sh -n "$shf"
    done
    if [ -f "$MODPKG/webroot/app.js" ] && command -v node >/dev/null 2>&1; then
        node -c "$MODPKG/webroot/app.js"
    fi
    VER="$(awk -F= '$1=="version"{print $2; exit}' "$MODPKG/module.prop" 2>/dev/null | tr -d '\r[:space:]')"
    [ -n "$VER" ] || VER=v1.4.2-timer
    [ -n "$ZIP_NAME" ] || ZIP_NAME="zwcv2_lcffix-${VER}.zip"
    echo ""
    echo "== 打包模块 $ZIP_NAME =="
    cd "$MODPKG"
    rm -f "$OUT/$ZIP_NAME"
    /usr/bin/zip -r "$OUT/$ZIP_NAME" . -x 'logs/*' '*.bak' '*.swp' >/dev/null
    echo "   $OUT/$ZIP_NAME  ($(stat -c%s "$OUT/$ZIP_NAME") B)"
    md5sum "$OUT/$ZIP_NAME"
fi
