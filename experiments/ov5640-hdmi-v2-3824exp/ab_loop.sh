#!/bin/bash
cd ~/fpga/projects/max10-ov5640-hdmi/experiments/ov5640-hdmi-v2-3824exp
: > ab_summary.log
i=0
for cfg in 1 0 1 0 1 0; do
  i=$((i+1))
  sed -i "s/#define EXP_INIT_S2 ./#define EXP_INIT_S2 $cfg/" software/main.c
  ./build_sw.sh > build_ab_$i.log 2>&1 || { echo "build fail $i" >> ab_summary.log; continue; }
  RUN_SECS=75 ./run.sh > run_ab_$i.log 2>&1
  cp uart.log uart_ab_$i.log
  echo "=== boot $i cfg=$cfg ===" >> ab_summary.log
  grep -a "EXP" uart.log >> ab_summary.log
done
echo AB_DONE >> ab_summary.log
