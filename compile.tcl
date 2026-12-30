# Open max10_ov5640_hdmi project and run full compile
package require ::quartus::project
package require ::quartus::flow
project_open max10_ov5640_hdmi
execute_flow -compile
project_close
