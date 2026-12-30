# Quartus project creation for lpddr2_bench
# Pin assignments: EK-10M50F484 user guide (same proven pins as
# ov5640-hdmi-raw8-60exp build.tcl, subset used by this design)
package require ::quartus::project
package require ::quartus::flow

project_new lpddr2_bench -overwrite
set_global_assignment -name FAMILY "MAX 10"
set_global_assignment -name DEVICE 10M50DAF484C6GES
set_global_assignment -name TOP_LEVEL_ENTITY top
set_global_assignment -name SYSTEMVERILOG_FILE top.sv
set_global_assignment -name QIP_FILE bench_system/synthesis/bench_system.qip
set_global_assignment -name SDC_FILE lpddr2_bench.sdc
set_global_assignment -name NUM_PARALLEL_PROCESSORS 4

proc pin {p port std} {
    set_location_assignment $p -to $port
    set_instance_assignment -name IO_STANDARD $std -to $port
}
set LVCMOS33 "3.3-V LVCMOS"
set HSUL12   "1.2-V HSUL"
set DHSUL12  "DIFFERENTIAL 1.2-V HSUL"

pin PIN_J10 clk_50m $LVCMOS33
pin PIN_E10 clk_100m_lpddr2 $LVCMOS33
pin PIN_K22 clk_125m $HSUL12
pin PIN_C3 led_n[4] $LVCMOS33
pin PIN_C4 led_n[3] $LVCMOS33
pin PIN_C5 led_n[2] $LVCMOS33
pin PIN_D5 led_n[1] $LVCMOS33
pin PIN_C7 led_n[0] $LVCMOS33
pin PIN_A5 cam_pwdn $LVCMOS33
pin PIN_B5 cam_rst $LVCMOS33

foreach {i p} {0 PIN_J22 1 PIN_J21 2 PIN_F22 3 PIN_H21 4 PIN_H22
               5 PIN_D22 6 PIN_C22 7 PIN_E22 8 PIN_A21 9 PIN_B22} {
    pin $p lpddr2_ca[$i] $HSUL12
}
pin PIN_E21 lpddr2_cke  $HSUL12
pin PIN_G22 lpddr2_cs_n $HSUL12
pin PIN_D18 lpddr2_ck   $DHSUL12
pin PIN_E18 lpddr2_ck_n $DHSUL12
pin PIN_N19 lpddr2_dm[0] $HSUL12
pin PIN_J15 lpddr2_dm[1] $HSUL12
foreach {i p} {0 PIN_N18 1 PIN_N20 2 PIN_M20 3 PIN_M14 4 PIN_M18 5 PIN_M15
               6 PIN_L20 7 PIN_L18 8 PIN_K20 9 PIN_K19 10 PIN_K18 11 PIN_H19
               12 PIN_H20 13 PIN_H18 14 PIN_J14 15 PIN_J18} {
    pin $p lpddr2_dq[$i] $HSUL12
}
pin PIN_L14 lpddr2_dqs[0]   $DHSUL12
pin PIN_L15 lpddr2_dqs_n[0] $DHSUL12
pin PIN_K14 lpddr2_dqs[1]   $DHSUL12
pin PIN_K15 lpddr2_dqs_n[1] $DHSUL12

project_close
