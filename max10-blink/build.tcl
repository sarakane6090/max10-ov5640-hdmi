package require ::quartus::project
package require ::quartus::flow
project_new blink -overwrite
set_global_assignment -name FAMILY "MAX 10"
set_global_assignment -name DEVICE 10M50DAF484C6GES
set_global_assignment -name TOP_LEVEL_ENTITY blink
set_global_assignment -name SYSTEMVERILOG_FILE blink.sv
set_global_assignment -name SDC_FILE blink.sdc
set_global_assignment -name NUM_PARALLEL_PROCESSORS 2
# CLK50M_MAX10 = J10, USER_LED0..4 = C3 C4 C5 D5 C7 (3.3V, active low)
set_location_assignment PIN_J10 -to clk_50m
set_location_assignment PIN_C3 -to led_n[4]
set_location_assignment PIN_C4 -to led_n[3]
set_location_assignment PIN_C5 -to led_n[2]
set_location_assignment PIN_D5 -to led_n[1]
set_location_assignment PIN_C7 -to led_n[0]
foreach p {clk_50m led_n[0] led_n[1] led_n[2] led_n[3] led_n[4]} {
    set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to $p
}
execute_flow -compile
project_close
