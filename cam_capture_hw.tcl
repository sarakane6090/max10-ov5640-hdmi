# Platform Designer component definition for cam_capture
package require -exact qsys 16.1

set_module_property NAME cam_capture
set_module_property DISPLAY_NAME "OV5640 DVP Capture"
set_module_property VERSION 1.0
set_module_property GROUP "HDMI Test"
set_module_property DESCRIPTION "OV5640 DVP RAW8 capture + demosaic/CCM, async FIFO, Avalon-MM burst write to LPDDR2 triple buffer"
set_module_property AUTHOR "mugi"
set_module_property INSTANTIATE_IN_SYSTEM_MODULE true
set_module_property EDITABLE false
set_module_property REPORT_TO_TALKBACK false
set_module_property ALLOW_GREYBOX_GENERATION false
set_module_property REPORT_HIERARCHY false

add_fileset QUARTUS_SYNTH QUARTUS_SYNTH "" ""
set_fileset_property QUARTUS_SYNTH TOP_LEVEL cam_capture
add_fileset_file cam_capture.sv SYSTEM_VERILOG PATH rtl/capture/cam_capture.sv TOP_LEVEL_FILE
add_fileset_file demosaic.sv SYSTEM_VERILOG PATH rtl/capture/demosaic.sv
add_fileset_file wb_gamma.sv SYSTEM_VERILOG PATH rtl/capture/wb_gamma.sv
add_fileset_file ccm.sv SYSTEM_VERILOG PATH rtl/capture/ccm.sv
add_fileset_file saturation_rgb565.sv SYSTEM_VERILOG PATH rtl/capture/saturation_rgb565.sv
add_fileset_file cam_csr.sv SYSTEM_VERILOG PATH rtl/control/cam_csr.sv
add_fileset_file cam_async_fifo.sv SYSTEM_VERILOG PATH rtl/memory/cam_async_fifo.sv
add_fileset_file cam_burst_writer.sv SYSTEM_VERILOG PATH rtl/memory/cam_burst_writer.sv

add_interface clk clock end
set_interface_property clk clockRate 0
set_interface_property clk ENABLED true
add_interface_port clk clk clk Input 1

add_interface reset reset end
set_interface_property reset associatedClock clk
set_interface_property reset synchronousEdges DEASSERT
set_interface_property reset ENABLED true
add_interface_port reset reset_n reset_n Input 1

add_interface ctrl avalon end
set_interface_property ctrl addressUnits WORDS
set_interface_property ctrl associatedClock clk
set_interface_property ctrl associatedReset reset
set_interface_property ctrl bitsPerSymbol 8
set_interface_property ctrl burstOnBurstBoundariesOnly false
set_interface_property ctrl explicitAddressSpan 0
set_interface_property ctrl holdTime 0
set_interface_property ctrl linewrapBursts false
set_interface_property ctrl maximumPendingReadTransactions 0
set_interface_property ctrl readLatency 0
set_interface_property ctrl readWaitTime 1
set_interface_property ctrl setupTime 0
set_interface_property ctrl timingUnits Cycles
set_interface_property ctrl writeWaitTime 0
set_interface_property ctrl ENABLED true
add_interface_port ctrl ctrl_address address Input 6
add_interface_port ctrl ctrl_write write Input 1
add_interface_port ctrl ctrl_writedata writedata Input 32
add_interface_port ctrl ctrl_read read Input 1
add_interface_port ctrl ctrl_readdata readdata Output 32
add_interface_port ctrl ctrl_waitrequest waitrequest Output 1

add_interface mem_master avalon start
set_interface_property mem_master addressUnits SYMBOLS
set_interface_property mem_master associatedClock clk
set_interface_property mem_master associatedReset reset
set_interface_property mem_master bitsPerSymbol 8
set_interface_property mem_master burstOnBurstBoundariesOnly true
set_interface_property mem_master doStreamReads false
set_interface_property mem_master doStreamWrites false
set_interface_property mem_master linewrapBursts false
set_interface_property mem_master maximumPendingReadTransactions 0
set_interface_property mem_master readLatency 0
set_interface_property mem_master ENABLED true
add_interface_port mem_master mem_address address Output 32
add_interface_port mem_master mem_burstcount burstcount Output 8
add_interface_port mem_master mem_write write Output 1
add_interface_port mem_master mem_writedata writedata Output 64
add_interface_port mem_master mem_waitrequest waitrequest Input 1
add_interface_port mem_master mem_byteenable byteenable Output 8

add_interface cam conduit end
set_interface_property cam associatedClock clk
set_interface_property cam associatedReset reset
set_interface_property cam ENABLED true
add_interface_port cam cam_pclk cam_pclk Input 1
add_interface_port cam cam_vsync cam_vsync Input 1
add_interface_port cam cam_href cam_href Input 1
add_interface_port cam cam_data cam_data Input 8
add_interface_port cam completed_base completed_base Output 32
add_interface_port cam rd_active_onehot rd_active_onehot Input 3
add_interface_port cam rd_valid_in rd_valid_in Input 1
add_interface_port cam wr_active_onehot wr_active_onehot Output 3
add_interface_port cam wr_valid_out wr_valid_out Output 1

add_interface irq_capture interrupt sender
set_interface_property irq_capture associatedAddressablePoint ctrl
set_interface_property irq_capture associatedClock clk
set_interface_property irq_capture associatedReset reset
set_interface_property irq_capture irqScheme NONE
add_interface_port irq_capture irq_capture irq Output 1
