# Platform Designer component definition for fb_reader
package require -exact qsys 16.1

set_module_property NAME fb_reader
set_module_property DISPLAY_NAME "Framebuffer Reader (720p)"
set_module_property VERSION 1.0
set_module_property GROUP "HDMI Test"
set_module_property DESCRIPTION "Reads RGB565 framebuffer via Avalon-MM burst master, outputs 720p video timing + RGB888"
set_module_property AUTHOR "mugi"
set_module_property INSTANTIATE_IN_SYSTEM_MODULE true
set_module_property EDITABLE false
set_module_property REPORT_TO_TALKBACK false
set_module_property ALLOW_GREYBOX_GENERATION false
set_module_property REPORT_HIERARCHY false

add_fileset QUARTUS_SYNTH QUARTUS_SYNTH "" ""
set_fileset_property QUARTUS_SYNTH TOP_LEVEL fb_reader
add_fileset_file fb_reader.sv SYSTEM_VERILOG PATH fb_reader.sv TOP_LEVEL_FILE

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
add_interface_port ctrl ctrl_address address Input 4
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
set_interface_property mem_master maximumPendingReadTransactions 4
set_interface_property mem_master readLatency 0
set_interface_property mem_master ENABLED true
add_interface_port mem_master mem_address address Output 32
add_interface_port mem_master mem_burstcount burstcount Output 7
add_interface_port mem_master mem_read read Output 1
add_interface_port mem_master mem_readdata readdata Input 64
add_interface_port mem_master mem_readdatavalid readdatavalid Input 1
add_interface_port mem_master mem_waitrequest waitrequest Input 1
add_interface_port mem_master mem_byteenable byteenable Output 8

add_interface video conduit end
set_interface_property video associatedClock clk
set_interface_property video associatedReset reset
set_interface_property video ENABLED true
add_interface_port video vid_data vid_data Output 24
add_interface_port video vid_de vid_de Output 1
add_interface_port video vid_hsync vid_hsync Output 1
add_interface_port video vid_vsync vid_vsync Output 1

add_interface hwbase conduit end
set_interface_property hwbase associatedClock clk
set_interface_property hwbase associatedReset reset
set_interface_property hwbase ENABLED true
add_interface_port hwbase hw_fb_base hw_fb_base Input 32
