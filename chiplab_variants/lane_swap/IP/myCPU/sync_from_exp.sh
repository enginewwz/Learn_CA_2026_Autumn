#!/bin/bash
#==============================================================================
# sync_from_exp.sh -- 从 exp/myCPU 重新同步 RTL 到 chiplab 的 IP/myCPU
#
# exp/myCPU 是设计的唯一真源；chiplab 侧使用的是一份拷贝。mycpu_top.v
# 现在自己带有 debug_wb_valid / debug_wb_valid_1 端口，不再需要旧提交队列
# 专用的调试补丁。
#
# 用法：
#   ./sync_from_exp.sh            # 同步
#   ./sync_from_exp.sh --diff     # 只显示差异
#==============================================================================
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
SRC=$(cd "$HERE/../../../exp/myCPU" && pwd)
CACHE_MODEL=$(cd "$HERE/../../../local_testbench" && pwd)/cache_ram_sim.v

if [ ! -d "$SRC" ]; then
    echo "ERROR: $SRC not found" >&2
    exit 1
fi

if [ "$1" = "--diff" ]; then
    echo "--- exp/myCPU      : $SRC"
    echo "--- chiplab IP/myCPU: $HERE"
    for f in "$SRC"/*.v; do
        b=$(basename "$f")
        [ -f "$HERE/$b" ] || { echo "missing: $b"; continue; }
        diff -q "$f" "$HERE/$b" || true
    done
    exit 0
fi

echo "sync $SRC -> $HERE"
cp "$SRC"/*.v "$HERE"/
rm -f "$HERE/alu_slot0.v" "$HERE/alu_slot1.v"
cp "$CACHE_MODEL" "$HERE/cache_ram_sim.v"
echo "done"
