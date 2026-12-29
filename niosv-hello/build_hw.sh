#!/bin/bash
# Build Nios V/m hardware: qsys system -> Quartus compile -> .sof
set -e
cd "$(dirname "$0")"
source ~/fpga/env.sh
export PATH=/opt/altera/25.1std/quartus/sopc_builder/bin:$PATH

echo "=== qsys-script: create system ==="
qsys-script --script=create_qsys.tcl

echo "=== qsys-generate: synthesis HDL ==="
qsys-generate niosv_system.qsys --synthesis=VERILOG \
    --output-directory=niosv_system \
    --family="MAX 10" --part=10M50DAF484C6GES

echo "=== quartus compile ==="
quartus_sh -t build.tcl

echo "=== timing summary ==="
grep -i -A2 "slack" niosv_hello.sta.summary 2>/dev/null || true
ls -lh niosv_hello.sof
