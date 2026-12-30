package require -exact qsys 16.1
create_system {explore}
set_project_property DEVICE_FAMILY {MAX 10}
set_project_property DEVICE {10M50DAF484C6GES}
add_instance pll altera_pll
puts "IF: [get_instance_interfaces pll]"
foreach p [get_instance_parameters pll] {
    if {[string match -nocase "*freq*" $p] || [string match -nocase "*family*" $p] || [string match -nocase "*clock*0*" $p] || [string match -nocase "*number*" $p]} {
        puts "$p = [get_instance_parameter_value pll $p]"
    }
}
