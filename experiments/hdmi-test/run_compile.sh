#!/bin/bash
set -e
cd ~/fpga/projects/max10-ov5640-hdmi/experiments/hdmi-test
source ~/fpga/env.sh
quartus_sh -t build.tcl
quartus_map hdmi_test
quartus_sta -t hdmi_system/synthesis/submodules/hdmi_system_mem_p0_pin_assignments.tcl hdmi_test
quartus_sh -t compile.tcl
grep -i -A2 slack hdmi_test.sta.summary || true
ls -lh hdmi_test.sof
