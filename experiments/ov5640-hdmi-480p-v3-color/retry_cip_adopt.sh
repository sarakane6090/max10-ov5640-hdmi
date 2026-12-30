#!/bin/bash
cd ~/fpga/projects/max10-ov5640-hdmi/experiments/ov5640-hdmi-480p-v3-color
for attempt in 1 2 3 4 5 6; do
  echo "attempt $attempt $(date)" >> retry_cip_adopt.log
  RUN_SECS=170 ./run.sh > run_cip_adopt_attempt.out 2>&1
  cp uart.log uart_cip_adopt_attempt$attempt.log
  if grep -qa "COLOR F1" uart.log && grep -qa "mean RGB" uart.log; then
    echo "success attempt $attempt" >> retry_cip_adopt.log
    break
  fi
  sleep 3
done
echo RETRY_DONE >> retry_cip_adopt.log
