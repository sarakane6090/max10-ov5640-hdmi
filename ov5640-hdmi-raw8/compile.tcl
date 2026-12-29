# Open hdmi_test project and run full compile
package require ::quartus::project
package require ::quartus::flow
project_open hdmi_test
execute_flow -compile
project_close
