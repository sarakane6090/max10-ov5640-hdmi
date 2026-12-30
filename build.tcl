# Quartus project creation + full compile for max10_ov5640_hdmi
# Pin assignments: EK-10M50F484 user guide
#   clocks Table 3-5, LEDs, HDMI Table 3-13, LPDDR2 Table 3-16
package require ::quartus::project
package require ::quartus::flow

project_new max10_ov5640_hdmi -overwrite
set_global_assignment -name FAMILY "MAX 10"
set_global_assignment -name DEVICE 10M50DAF484C6GES
set_global_assignment -name TOP_LEVEL_ENTITY top
set_global_assignment -name SYSTEMVERILOG_FILE rtl/top.sv
set_global_assignment -name QIP_FILE hdmi_system/synthesis/hdmi_system.qip
set_global_assignment -name SDC_FILE max10_ov5640_hdmi.sdc
set_global_assignment -name NUM_PARALLEL_PROCESSORS 2

proc pin {p port std} {
    set_location_assignment $p -to $port
    set_instance_assignment -name IO_STANDARD $std -to $port
}
set LVCMOS33 "3.3-V LVCMOS"
set HSUL12   "1.2-V HSUL"
set DHSUL12  "DIFFERENTIAL 1.2-V HSUL"

# Clocks / LEDs
pin PIN_J10 clk_50m $LVCMOS33
pin PIN_E10 clk_100m_lpddr2 $LVCMOS33
# PIN_K22 shares bank 6 with LPDDR2 (VCCIO 1.2V)
pin PIN_K22 clk_125m $HSUL12
pin PIN_C3 led_n[4] $LVCMOS33
pin PIN_C4 led_n[3] $LVCMOS33
pin PIN_C5 led_n[2] $LVCMOS33
pin PIN_D5 led_n[1] $LVCMOS33
pin PIN_C7 led_n[0] $LVCMOS33

# ADV7513 HDMI (DIN[23:0], CLK, DE, HSYNC, VSYNC, INTR, SCL, SDA)
foreach {i p} {0 PIN_J12 1 PIN_D13 2 PIN_E12 3 PIN_E13 4 PIN_D12 5 PIN_B16
               6 PIN_A16 7 PIN_C15 8 PIN_B14 9 PIN_A14 10 PIN_A13 11 PIN_B12
               12 PIN_A12 13 PIN_C12 14 PIN_A11 15 PIN_B11 16 PIN_A10 17 PIN_C14
               18 PIN_E14 19 PIN_D14 20 PIN_C13 21 PIN_E15 22 PIN_F15 23 PIN_D15} {
    pin $p hdmi_data[$i] $LVCMOS33
}
pin PIN_D6  hdmi_clk   $LVCMOS33
pin PIN_J13 hdmi_de    $LVCMOS33
pin PIN_H13 hdmi_hsync $LVCMOS33
pin PIN_H14 hdmi_vsync $LVCMOS33
pin PIN_A18 hdmi_intr  $LVCMOS33
pin PIN_C16 hdmi_scl   $LVCMOS33
pin PIN_B17 hdmi_sda   $LVCMOS33

# LPDDR2 (1.2-V HSUL; CK/DQS differential)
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

# OV5640 camera (~/fpga/sensors/ov5640/EK-10M50F484.tcl, proven pinout)
pin PIN_A6 cam_xclk  $LVCMOS33
pin PIN_A4 cam_scl   $LVCMOS33
pin PIN_B4 cam_sda   $LVCMOS33
pin PIN_B7 cam_pclk  $LVCMOS33
pin PIN_E9 cam_vsync $LVCMOS33
pin PIN_E8 cam_href  $LVCMOS33
pin PIN_A5 cam_pwdn  $LVCMOS33
pin PIN_B5 cam_rst   $LVCMOS33
foreach {i p} {0 PIN_C8 1 PIN_B3 2 PIN_D8 3 PIN_C2 4 PIN_A3 5 PIN_B1
               6 PIN_A2 7 PIN_B2} {
    pin $p cam_data[$i] $LVCMOS33
}

project_close
