# LPDDR2 effective-bandwidth benchmark system for EK-10M50F484
# Nios V/m + LPDDR2 (UniPHY) + two saturating Avalon-MM bench engines.
# Run: CROSS=FIFO|HANDSHAKE WIDTH=32|64|128 qsys-script --script=create_qsys.tcl
#
# Build-time axes (need re-synthesis):
#   CROSS  Platform Designer clock-crossing adapter for the whole
#          interconnect (the 2026-12-30 finding: default HANDSHAKE
#          serialised cam/fb transfers and capped each master near
#          ~110-160 MB/s; FIFO let 720p60 pass).
#   WIDTH  Avalon data width of both bench engines (UniPHY side is
#          fixed 64-bit @ AFI 100 MHz = 800 MB/s theoretical).
# Runtime axes (software): burst length, read/write/read+write.
#
# Engine A runs on the 100 MHz LPDDR2 reference clock (same domain as
# cam_capture in ov5640-hdmi-raw8-60exp); engine B runs on the
# 74.1667 MHz pixel clock (same domain as fb_reader).  Read+write
# therefore reproduces the camera-writer + display-reader pairing.
package require -exact qsys 16.1

# NOTE: qsys-script does not propagate the shell environment to Tcl
# (verified 2026-12-30: ::env(CROSS) was unset inside qsys-script),
# so build_hw.sh passes the axes via bench_params.tcl instead.
set CROSS FIFO
set WIDTH 64
if {[file exists bench_params.tcl]} {
    source bench_params.tcl
}
puts "create_qsys: CROSS=$CROSS WIDTH=$WIDTH"

create_system {bench_system}
set_project_property DEVICE_FAMILY {MAX 10}
set_project_property DEVICE {10M50DAF484C6GES}

set_interconnect_requirement {$system} {qsys_mm.clockCrossingAdapter} $CROSS

# ---- Clocks ----
add_instance clk_sys altera_clock_bridge
set_instance_parameter_value clk_sys EXPLICIT_CLOCK_RATE {50000000}
set_instance_parameter_value clk_sys NUM_CLOCK_OUTPUTS {1}

add_instance clk_memref altera_clock_bridge
set_instance_parameter_value clk_memref EXPLICIT_CLOCK_RATE {100000000}
set_instance_parameter_value clk_memref NUM_CLOCK_OUTPUTS {1}

add_instance clk_pix altera_clock_bridge
set_instance_parameter_value clk_pix EXPLICIT_CLOCK_RATE {74166667}
set_instance_parameter_value clk_pix NUM_CLOCK_OUTPUTS {1}

add_instance rst_pix altera_reset_bridge
set_instance_parameter_value rst_pix ACTIVE_LOW_RESET {1}
set_instance_parameter_value rst_pix NUM_RESET_OUTPUTS {1}
set_instance_parameter_value rst_pix SYNCHRONOUS_EDGES {deassert}

add_instance rst_0 altera_reset_bridge
set_instance_parameter_value rst_0 ACTIVE_LOW_RESET {1}
set_instance_parameter_value rst_0 NUM_RESET_OUTPUTS {1}
set_instance_parameter_value rst_0 SYNCHRONOUS_EDGES {deassert}

# ---- CPU ----
add_instance cpu intel_niosv_m
set_instance_parameter_value cpu enableAvalonInterface {true}
set_instance_parameter_value cpu enableDebug {true}
set_instance_parameter_value cpu enableDebugReset {true}
set_instance_parameter_value cpu resetSlave {Absolute}
set_instance_parameter_value cpu resetOffset {0}

add_instance onchip_memory altera_avalon_onchip_memory2
set_instance_parameter_value onchip_memory dataWidth {32}
set_instance_parameter_value onchip_memory memorySize {131072}
set_instance_parameter_value onchip_memory writable {true}
set_instance_parameter_value onchip_memory initMemContent {false}
set_instance_parameter_value onchip_memory dualPort {false}

add_instance jtag_uart altera_avalon_jtag_uart

add_instance led_pio altera_avalon_pio
set_instance_parameter_value led_pio width {5}
set_instance_parameter_value led_pio direction {Output}
set_instance_parameter_value led_pio resetValue {31}

add_instance status_pio altera_avalon_pio
set_instance_parameter_value status_pio width {4}
set_instance_parameter_value status_pio direction {Input}

# ---- LPDDR2 SDRAM Controller with UniPHY (same parameters as the
#      proven ov5640-hdmi-raw8-60exp configuration: AVL_MAX_SIZE
#      default 4, burst merge/interrupt default off) ----
add_instance mem altera_mem_if_lpddr2_emif
set_instance_parameter_value mem MEM_CLK_FREQ {200.0}
set_instance_parameter_value mem REF_CLK_FREQ {100.0}
set_instance_parameter_value mem MEM_DQ_WIDTH {16}
set_instance_parameter_value mem MEM_ROW_ADDR_WIDTH {13}
set_instance_parameter_value mem MEM_COL_ADDR_WIDTH {10}
set_instance_parameter_value mem MEM_BANKADDR_WIDTH {3}
set_instance_parameter_value mem SPEED_GRADE {6}

# ---- Bench engines ----
add_instance eng_a bench_engine$WIDTH
add_instance eng_b bench_engine$WIDTH

# ---- Clock connections ----
add_connection clk_sys.out_clk rst_0.clk
add_connection clk_sys.out_clk cpu.clk
add_connection clk_sys.out_clk onchip_memory.clk1
add_connection clk_sys.out_clk jtag_uart.clk
add_connection clk_sys.out_clk led_pio.clk
add_connection clk_sys.out_clk status_pio.clk
add_connection clk_memref.out_clk eng_a.clk
add_connection clk_memref.out_clk mem.pll_ref_clk
add_connection clk_pix.out_clk rst_pix.clk
add_connection clk_pix.out_clk eng_b.clk

# ---- Reset connections ----
add_connection rst_0.out_reset cpu.reset
add_connection rst_0.out_reset onchip_memory.reset1
add_connection rst_0.out_reset jtag_uart.reset
add_connection rst_0.out_reset led_pio.reset
add_connection rst_0.out_reset status_pio.reset
add_connection rst_0.out_reset eng_a.reset
add_connection rst_0.out_reset mem.global_reset
add_connection rst_0.out_reset mem.soft_reset
add_connection rst_pix.out_reset eng_b.reset

# ---- Avalon-MM connections ----
add_connection cpu.instruction_manager onchip_memory.s1
set_connection_parameter_value cpu.instruction_manager/onchip_memory.s1 baseAddress {0x00000000}
add_connection cpu.data_manager onchip_memory.s1
set_connection_parameter_value cpu.data_manager/onchip_memory.s1 baseAddress {0x00000000}
add_connection cpu.data_manager jtag_uart.avalon_jtag_slave
set_connection_parameter_value cpu.data_manager/jtag_uart.avalon_jtag_slave baseAddress {0x00040000}
add_connection cpu.data_manager led_pio.s1
set_connection_parameter_value cpu.data_manager/led_pio.s1 baseAddress {0x00041000}
add_connection cpu.data_manager status_pio.s1
set_connection_parameter_value cpu.data_manager/status_pio.s1 baseAddress {0x00043000}
add_connection cpu.data_manager eng_a.ctrl
set_connection_parameter_value cpu.data_manager/eng_a.ctrl baseAddress {0x00044000}
add_connection cpu.data_manager eng_b.ctrl
set_connection_parameter_value cpu.data_manager/eng_b.ctrl baseAddress {0x00045000}
add_connection cpu.data_manager cpu.timer_sw_agent
set_connection_parameter_value cpu.data_manager/cpu.timer_sw_agent baseAddress {0x00046000}
add_connection cpu.data_manager cpu.dm_agent
set_connection_parameter_value cpu.data_manager/cpu.dm_agent baseAddress {0x00050000}
add_connection cpu.instruction_manager cpu.dm_agent
set_connection_parameter_value cpu.instruction_manager/cpu.dm_agent baseAddress {0x00050000}
add_connection cpu.dbg_reset_out cpu.ndm_reset_in

# LPDDR2 window (128 MB): CPU + both engines.
# Arbitration priority mirrors cam(1) / fb(2) / cpu(3) of 60exp.
add_connection cpu.data_manager mem.avl
set_connection_parameter_value cpu.data_manager/mem.avl baseAddress {0x10000000}
add_connection eng_a.mem_master mem.avl
set_connection_parameter_value eng_a.mem_master/mem.avl baseAddress {0x10000000}
add_connection eng_b.mem_master mem.avl
set_connection_parameter_value eng_b.mem_master/mem.avl baseAddress {0x10000000}
set_connection_parameter_value eng_a.mem_master/mem.avl arbitrationPriority {1}
set_connection_parameter_value eng_b.mem_master/mem.avl arbitrationPriority {2}
set_connection_parameter_value cpu.data_manager/mem.avl arbitrationPriority {3}

add_connection cpu.platform_irq_rx jtag_uart.irq
set_connection_parameter_value cpu.platform_irq_rx/jtag_uart.irq irqNumber {0}

# ---- Exported interfaces ----
add_interface clk_sys clock sink
set_interface_property clk_sys EXPORT_OF clk_sys.in_clk
add_interface clk_memref clock sink
set_interface_property clk_memref EXPORT_OF clk_memref.in_clk
add_interface reset_n reset sink
set_interface_property reset_n EXPORT_OF rst_0.in_reset
add_interface led_n conduit end
set_interface_property led_n EXPORT_OF led_pio.external_connection
add_interface status_in conduit end
set_interface_property status_in EXPORT_OF status_pio.external_connection
add_interface memory conduit end
set_interface_property memory EXPORT_OF mem.memory
add_interface mem_status conduit end
set_interface_property mem_status EXPORT_OF mem.status
add_interface pix_clk clock sink
set_interface_property pix_clk EXPORT_OF clk_pix.in_clk
add_interface reset_pix_n reset sink
set_interface_property reset_pix_n EXPORT_OF rst_pix.in_reset
add_interface pll_sharing conduit end
set_interface_property pll_sharing EXPORT_OF mem.pll_sharing

save_system {bench_system.qsys}
