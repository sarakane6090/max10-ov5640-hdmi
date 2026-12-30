project_open hdmi_test
create_timing_netlist -post_fit
read_sdc
set_operating_conditions 6_slow_1200mv_85c
update_timing_netlist
report_timing -setup -npaths 3 -detail summary -file worst_setup.txt
report_timing -recovery -npaths 3 -detail summary -file worst_rec.txt
project_close
