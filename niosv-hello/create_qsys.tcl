# Nios V/m minimal system for EK-10M50F484 (MAX 10)
# Run: qsys-script --script=create_qsys.tcl
package require -exact qsys 16.1

create_system {niosv_system}
set_project_property DEVICE_FAMILY {MAX 10}
set_project_property DEVICE {10M50DAF484C6GES}

add_instance clk_0 altera_clock_bridge
set_instance_parameter_value clk_0 EXPLICIT_CLOCK_RATE {50000000}
set_instance_parameter_value clk_0 NUM_CLOCK_OUTPUTS {1}

add_instance rst_0 altera_reset_bridge
set_instance_parameter_value rst_0 ACTIVE_LOW_RESET {1}
set_instance_parameter_value rst_0 NUM_RESET_OUTPUTS {1}
set_instance_parameter_value rst_0 SYNCHRONOUS_EDGES {deassert}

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

# Clock connections
add_connection clk_0.out_clk rst_0.clk
add_connection clk_0.out_clk cpu.clk
add_connection clk_0.out_clk onchip_memory.clk1
add_connection clk_0.out_clk jtag_uart.clk
add_connection clk_0.out_clk led_pio.clk

# Reset connections
add_connection rst_0.out_reset cpu.reset
add_connection rst_0.out_reset onchip_memory.reset1
add_connection rst_0.out_reset jtag_uart.reset
add_connection rst_0.out_reset led_pio.reset

# Avalon-MM connections (base addresses)
add_connection cpu.instruction_manager onchip_memory.s1
set_connection_parameter_value cpu.instruction_manager/onchip_memory.s1 baseAddress {0x00000000}
add_connection cpu.data_manager onchip_memory.s1
set_connection_parameter_value cpu.data_manager/onchip_memory.s1 baseAddress {0x00000000}
add_connection cpu.data_manager jtag_uart.avalon_jtag_slave
set_connection_parameter_value cpu.data_manager/jtag_uart.avalon_jtag_slave baseAddress {0x00040000}
add_connection cpu.data_manager led_pio.s1
set_connection_parameter_value cpu.data_manager/led_pio.s1 baseAddress {0x00041000}
add_connection cpu.data_manager cpu.timer_sw_agent
set_connection_parameter_value cpu.data_manager/cpu.timer_sw_agent baseAddress {0x00042000}
add_connection cpu.data_manager cpu.dm_agent
set_connection_parameter_value cpu.data_manager/cpu.dm_agent baseAddress {0x00050000}

add_connection cpu.instruction_manager cpu.dm_agent
set_connection_parameter_value cpu.instruction_manager/cpu.dm_agent baseAddress {0x00050000}
add_connection cpu.dbg_reset_out cpu.ndm_reset_in

# Interrupt
add_connection cpu.platform_irq_rx jtag_uart.irq
set_connection_parameter_value cpu.platform_irq_rx/jtag_uart.irq irqNumber {0}

# Exported interfaces
add_interface clk clock sink
set_interface_property clk EXPORT_OF clk_0.in_clk
add_interface reset_n reset sink
set_interface_property reset_n EXPORT_OF rst_0.in_reset
add_interface led_n conduit end
set_interface_property led_n EXPORT_OF led_pio.external_connection

save_system {niosv_system.qsys}
