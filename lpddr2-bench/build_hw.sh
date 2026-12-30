#!/bin/bash
# Build one benchmark configuration:
#   CROSS=FIFO|HANDSHAKE WIDTH=32|64|128 ./build_hw.sh
# Result SOF is copied to results/lpddr2_bench_<CROSS>_<WIDTH>.sof
set -e
cd "$(dirname "$0")"
source ~/fpga/env.sh
export PATH=/opt/altera/25.1std/quartus/sopc_builder/bin:$PATH
export CROSS=${CROSS:-FIFO}
export WIDTH=${WIDTH:-64}
echo "=== build CROSS=$CROSS WIDTH=$WIDTH ==="
mkdir -p results

printf 'set CROSS %s\nset WIDTH %s\n' "$CROSS" "$WIDTH" > bench_params.tcl
qsys-script --script=create_qsys.tcl > results/qsys_last.log 2>&1
cat results/qsys_last.log
grep -q "create_qsys: CROSS=$CROSS WIDTH=$WIDTH" results/qsys_last.log || {
    echo "ERROR: qsys parameters did not take effect (want CROSS=$CROSS WIDTH=$WIDTH)"
    exit 1
}
qsys-generate bench_system.qsys --synthesis=VERILOG \
    --output-directory=bench_system \
    --family="MAX 10" --part=10M50DAF484C6GES
quartus_sh -t build.tcl
quartus_map lpddr2_bench
quartus_sta -t bench_system/synthesis/submodules/bench_system_mem_p0_pin_assignments.tcl lpddr2_bench
quartus_sh -t compile.tcl
echo "=== timing summary ==="
grep -i -A2 "slack" lpddr2_bench.sta.summary 2>/dev/null || true
cp lpddr2_bench.sof "results/lpddr2_bench_${CROSS}_${WIDTH}.sof"
ls -lh "results/lpddr2_bench_${CROSS}_${WIDTH}.sof"
