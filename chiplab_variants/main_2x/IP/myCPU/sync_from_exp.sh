#!/bin/bash
#==============================================================================
# sync_from_exp.sh -- 从 exp/myCPU 重新同步 RTL 到 chiplab 的 IP/myCPU
#
# exp/myCPU 是设计的唯一真源；chiplab 侧用的是一份拷贝，并额外给
# mycpu_top.v 加了两个调试输出（debug_wb_valid / debug_wb_valid_1），
# difftest/结束 PC 检测要用。改完 exp/myCPU 后跑一次这个脚本即可。
#
# 用法：
#   ./sync_from_exp.sh            # 同步并打补丁
#   ./sync_from_exp.sh --diff     # 只显示 mycpu_top.v 和补丁后版本的差异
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
cp "$CACHE_MODEL" "$HERE/cache_ram_sim.v"

python3 - "$HERE/mycpu_top.v" <<'PY'
import sys
p = sys.argv[1]
s = open(p).read()
if 'debug_wb_valid' in s:
    print("mycpu_top.v: patch already present")
    sys.exit(0)

old_ports_0 = """    output wire [31:0] debug_wb_rf_wdata,
    // trace debug interface: slot 1 (the younger one, never valid alone)"""
new_ports_0 = """    output wire [31:0] debug_wb_rf_wdata,
    output wire        debug_wb_valid,      // chiplab: an instruction retires in WB
    // trace debug interface: slot 1 (the younger one, never valid alone)"""
if old_ports_0 not in s:
    sys.exit("mycpu_top.v: cannot find slot-0 debug port anchor")

old_ports_1 = """    output wire [31:0] debug_wb_rf_wdata_1
);"""
new_ports_1 = """    output wire [31:0] debug_wb_rf_wdata_1,
    output wire        debug_wb_valid_1
);"""
if old_ports_1 not in s:
    sys.exit("mycpu_top.v: cannot find slot-1 debug port anchor")

old_assign = """assign debug_wb_rf_wdata_1 = cq_retire1 ? cq_wdata[cq_head1] : 32'b0;"""
new_assign = """assign debug_wb_rf_wdata_1 = cq_retire1 ? cq_wdata[cq_head1] : 32'b0;

// commit-valid (chiplab difftest / end-PC detection): the in-order retirement
// queue head, not raw WB, because slot 1 may complete ahead of slot 0.
assign debug_wb_valid      = debug_retire_valid_0;
assign debug_wb_valid_1    = debug_retire_valid_1;"""
if old_assign not in s:
    sys.exit("mycpu_top.v: cannot find debug assign anchor")

s = s.replace(old_ports_0, new_ports_0, 1)
s = s.replace(old_ports_1, new_ports_1, 1)
s = s.replace(old_assign, new_assign, 1)
open(p, 'w').write(s)
print("mycpu_top.v: patch applied")
PY

echo "done"
