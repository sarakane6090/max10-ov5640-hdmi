package require ::quartus::project
package require ::quartus::flow
project_open lpddr2_bench
execute_flow -compile
project_close
