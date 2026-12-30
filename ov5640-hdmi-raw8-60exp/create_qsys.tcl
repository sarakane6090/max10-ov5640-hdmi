# HDMI test pattern system for EK-10M50F484 (MAX 10)
# Nios V/m + LPDDR2 (UniPHY) + framebuffer reader + ADV7513 I2C (altera_avalon_i2c IP, as in EK-10M50F484_HDMI sample)
# Run: qsys-script --script=create_qsys.tcl
package require -exact qsys 16.1

create_system {hdmi_system}
set_project_property DEVICE_FAMILY {MAX 10}
set_project_property DEVICE {10M50DAF484C6GES}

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

# Pixel clock PLL is instantiated in top.sv (altpll); fb.clk exported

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

# LPDDR2 status input (local_init_done / local_cal_success / local_cal_fail)
add_instance status_pio altera_avalon_pio
set_instance_parameter_value status_pio width {4}
set_instance_parameter_value status_pio direction {Input}

# ADV7513 I2C master IP (same as past EK-10M50F484_HDMI project;
# bitbang PIO version got no ACK from ADV7513)
add_instance adv7513_i2c altera_avalon_i2c
set_instance_parameter_value adv7513_i2c FIFO_DEPTH {4}
set_instance_parameter_value adv7513_i2c USE_AV_ST {0}
set_instance_parameter_value adv7513_i2c clockRate {50000000}

# ---- LPDDR2 SDRAM Controller with UniPHY ----
# Board: 1 Gbit x16 LPDDR2, 200 MHz, ref clock 100 MHz (CLK100M_LPDDR2, PIN_E10)
add_instance mem altera_mem_if_lpddr2_emif
set_instance_parameter_value mem MEM_CLK_FREQ {200.0}
set_instance_parameter_value mem REF_CLK_FREQ {100.0}
set_instance_parameter_value mem MEM_DQ_WIDTH {16}
set_instance_parameter_value mem MEM_ROW_ADDR_WIDTH {13}
set_instance_parameter_value mem MEM_COL_ADDR_WIDTH {10}
set_instance_parameter_value mem MEM_BANKADDR_WIDTH {3}
set_instance_parameter_value mem SPEED_GRADE {6}
# 720p60 experiment: default AVL_MAX_SIZE=4 splits the 64-beat capture
# and 32-beat display Avalon bursts into 4-beat chunks at the UniPHY
# slave (avl_burstcount is 3 bits), which caps effective LPDDR2
# bandwidth near ~205 MB/s (writer busy 87.5% at 720p60, display
# underflow ~14% of pixels).  Allow 16-beat (64 did not fit: RAM placement) Avalon bursts.
set_instance_parameter_value mem AVL_MAX_SIZE {16}
# Controller burst handling: merge sequential bursts and allow a
# read burst to interrupt a write burst (both default off).  With
# 16-beat Avalon bursts the display still starved at 720p60.
set_instance_parameter_value mem ENABLE_BURST_MERGE {true}
set_instance_parameter_value mem CTL_ENABLE_BURST_INTERRUPT {true}

# OV5640 SCCB master (same altera_avalon_i2c IP + open-drain as ADV7513)
add_instance cam_i2c altera_avalon_i2c
set_instance_parameter_value cam_i2c FIFO_DEPTH {4}
set_instance_parameter_value cam_i2c USE_AV_ST {0}
set_instance_parameter_value cam_i2c clockRate {50000000}

# ---- Framebuffer reader (custom component, see fb_reader_hw.tcl) ----
add_instance fb fb_reader

# ---- OV5640 capture (custom component, see cam_capture_hw.tcl) ----
add_instance cam cam_capture

# ---- Clock connections ----
add_connection clk_sys.out_clk rst_0.clk
add_connection clk_sys.out_clk cpu.clk
add_connection clk_sys.out_clk onchip_memory.clk1
add_connection clk_sys.out_clk jtag_uart.clk
add_connection clk_sys.out_clk led_pio.clk
add_connection clk_sys.out_clk status_pio.clk
add_connection clk_sys.out_clk adv7513_i2c.clock
add_connection clk_sys.out_clk cam_i2c.clock
add_connection clk_memref.out_clk cam.clk
add_connection clk_memref.out_clk mem.pll_ref_clk
add_connection clk_pix.out_clk rst_pix.clk
add_connection clk_pix.out_clk fb.clk

# ---- Reset connections ----
add_connection rst_0.out_reset cpu.reset
add_connection rst_0.out_reset onchip_memory.reset1
add_connection rst_0.out_reset jtag_uart.reset
add_connection rst_0.out_reset led_pio.reset
add_connection rst_0.out_reset status_pio.reset
add_connection rst_0.out_reset adv7513_i2c.reset_sink
add_connection rst_0.out_reset cam_i2c.reset_sink
add_connection rst_0.out_reset cam.reset
add_connection rst_0.out_reset mem.global_reset
add_connection rst_0.out_reset mem.soft_reset
add_connection rst_pix.out_reset fb.reset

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
add_connection cpu.data_manager adv7513_i2c.csr
set_connection_parameter_value cpu.data_manager/adv7513_i2c.csr baseAddress {0x00042000}
add_connection cpu.data_manager fb.ctrl
set_connection_parameter_value cpu.data_manager/fb.ctrl baseAddress {0x00044000}
add_connection cpu.data_manager cam_i2c.csr
set_connection_parameter_value cpu.data_manager/cam_i2c.csr baseAddress {0x00046000}
add_connection cpu.data_manager cam.ctrl
set_connection_parameter_value cpu.data_manager/cam.ctrl baseAddress {0x00047000}
add_connection cpu.data_manager cpu.timer_sw_agent
set_connection_parameter_value cpu.data_manager/cpu.timer_sw_agent baseAddress {0x00045000}
add_connection cpu.data_manager cpu.dm_agent
set_connection_parameter_value cpu.data_manager/cpu.dm_agent baseAddress {0x00050000}
add_connection cpu.instruction_manager cpu.dm_agent
set_connection_parameter_value cpu.instruction_manager/cpu.dm_agent baseAddress {0x00050000}
add_connection cpu.dbg_reset_out cpu.ndm_reset_in

# LPDDR2: CPU data port + framebuffer reader master (128 MB window)
# 720p60 experiment: display reader is hard real-time, capture has a
# 1024-word FIFO; give fb priority over cam (was cam=1, fb=2, which
# starved the display at PCLK 67.2 MHz: underflow counter ran at up
# to the full active-pixel rate and the monitor froze).
add_connection cpu.data_manager mem.avl
set_connection_parameter_value cpu.data_manager/mem.avl baseAddress {0x10000000}
add_connection fb.mem_master mem.avl
set_connection_parameter_value fb.mem_master/mem.avl baseAddress {0x10000000}
add_connection cam.mem_master mem.avl
set_connection_parameter_value cam.mem_master/mem.avl baseAddress {0x10000000}
set_connection_parameter_value cam.mem_master/mem.avl arbitrationPriority {2}
set_connection_parameter_value fb.mem_master/mem.avl arbitrationPriority {1}
set_connection_parameter_value cpu.data_manager/mem.avl arbitrationPriority {3}

# Interrupt
add_connection cpu.platform_irq_rx jtag_uart.irq
set_connection_parameter_value cpu.platform_irq_rx/jtag_uart.irq irqNumber {0}
add_connection cpu.platform_irq_rx adv7513_i2c.interrupt_sender
set_connection_parameter_value cpu.platform_irq_rx/adv7513_i2c.interrupt_sender irqNumber {1}
add_connection cpu.platform_irq_rx cam_i2c.interrupt_sender
set_connection_parameter_value cpu.platform_irq_rx/cam_i2c.interrupt_sender irqNumber {2}
# v2 triple-buffer interrupts: display VSYNC + capture completion
add_connection cpu.platform_irq_rx fb.irq_vsync
set_connection_parameter_value cpu.platform_irq_rx/fb.irq_vsync irqNumber {3}
add_connection cpu.platform_irq_rx cam.irq_capture
set_connection_parameter_value cpu.platform_irq_rx/cam.irq_capture irqNumber {4}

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
add_interface adv7513_i2c conduit end
set_interface_property adv7513_i2c EXPORT_OF adv7513_i2c.i2c_serial
add_interface memory conduit end
set_interface_property memory EXPORT_OF mem.memory
add_interface mem_status conduit end
set_interface_property mem_status EXPORT_OF mem.status
add_interface video conduit end
set_interface_property video EXPORT_OF fb.video
add_interface fb_hwbase conduit end
set_interface_property fb_hwbase EXPORT_OF fb.hwbase
add_interface fb_wrstatus conduit end
set_interface_property fb_wrstatus EXPORT_OF fb.wrstatus
add_interface fb_rdstatus conduit end
set_interface_property fb_rdstatus EXPORT_OF fb.rdstatus
add_interface cam_i2c conduit end
set_interface_property cam_i2c EXPORT_OF cam_i2c.i2c_serial
add_interface cam conduit end
set_interface_property cam EXPORT_OF cam.cam
add_interface pix_clk clock sink
set_interface_property pix_clk EXPORT_OF clk_pix.in_clk
add_interface reset_pix_n reset sink
set_interface_property reset_pix_n EXPORT_OF rst_pix.in_reset
add_interface pll_sharing conduit end
set_interface_property pll_sharing EXPORT_OF mem.pll_sharing

save_system {hdmi_system.qsys}
