#!/bin/bash
# Build HDMI test hardware: qsys system -> Quartus compile -> .sof
set -e
cd "$(dirname "$0")"
source ~/fpga/env.sh
export PATH=/opt/altera/25.1std/quartus/sopc_builder/bin:$PATH

echo "=== qsys-script: create system ==="
qsys-script --script=create_qsys.tcl

echo "=== qsys-generate: synthesis HDL ==="
qsys-generate hdmi_system.qsys --synthesis=VERILOG \
    --output-directory=hdmi_system \
    --family="MAX 10" --part=10M50DAF484C6GES

echo "=== quartus project + UniPHY pin assignments ==="
quartus_sh -t build.tcl
quartus_map max10_ov5640_hdmi
quartus_sta -t hdmi_system/synthesis/submodules/hdmi_system_mem_p0_pin_assignments.tcl max10_ov5640_hdmi

echo "=== quartus compile ==="
quartus_sh -t compile.tcl

echo "=== timing summary ==="
grep -i -A2 "slack" max10_ov5640_hdmi.sta.summary 2>/dev/null || true
ls -lh max10_ov5640_hdmi.sof
