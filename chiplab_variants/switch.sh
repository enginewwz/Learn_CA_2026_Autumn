#!/bin/bash
# Switch the active chiplab_testbench between saved clock/RTL variants.
#   ./chiplab_variants/switch.sh main_2x           # main RTL: core=aclk/2, mclk=aclk (2x memory)
#   ./chiplab_variants/switch.sh lane_swap         # main RTL + ALU/MUL <-> mem lane swap
#   ./chiplab_variants/switch.sh samefreq_2clk     # main RTL, cpu_clk=aclk (two clock ports, same freq)
#   ./chiplab_variants/switch.sh samefreq_single   # high-freq RTL: single clock, no mclk
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
DEST="$ROOT/chiplab_testbench"
V="${1:-}"
OVER="$ROOT/chiplab_variants/$V"
if [ ! -d "$OVER/IP/myCPU" ]; then
    echo "usage: $0 {main_2x|lane_swap|samefreq_2clk|samefreq_single|refcore}" >&2
    exit 1
fi

# IP/myCPU: copy the whole saved tree, then drop .v files that belong only to
# the other variants (e.g. decode_full.v vs id_alu_mul_decoder.v).
cp -a "$OVER/IP/myCPU/." "$DEST/IP/myCPU/"
for f in "$DEST"/IP/myCPU/*.v; do
    b=$(basename "$f")
    [ -e "$OVER/IP/myCPU/$b" ] || rm -f "$f"
done

cp -a "$OVER/chip/soc_demo/sim/soc_top.v" "$DEST/chip/soc_demo/sim/soc_top.v"
cp -a "$OVER/sims/verilator/testbench/simu_top.v" "$DEST/sims/verilator/testbench/simu_top.v"
cp -a "$OVER/sims/verilator/testbench/testbench.cpp" "$DEST/sims/verilator/testbench/testbench.cpp"
# Force the next Verilator build to pick up the new RTL/testbench.
rm -rf "$DEST/sims/verilator/run_prog/output" "$DEST/sims/verilator/run_prog/obj_dir"
echo "chiplab_testbench switched to variant: $V"
echo "Next: cd chiplab_testbench/sims/verilator/run_prog && ./configure.sh --run dhrystone --disable-trace-comp --dump-vcd --disable-simu-trace && make"
