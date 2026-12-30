#!/bin/bash
cd ~/fpga/projects/max10-ov5640-hdmi/experiments/ov5640-hdmi-480p-v3-fbdump
source ~/fpga/env.sh
quartus_pgm -c "USB-BlasterII" -m JTAG -o "p;hdmi_test.sof" > pgm_isp3.log 2>&1
sleep 1
rm -f uart_isp3.log
juart-terminal > uart_isp3.log 2>&1 &
JP=$!
sleep 2
echo "niosv-download -g software/app/build/hdmi_test.elf" | niosv-shell > dl_isp3.log 2>&1
for i in $(seq 1 120); do
  if grep -qa "dump experiment done" uart_isp3.log 2>/dev/null; then break; fi
  sleep 3
done
sleep 3
kill $JP 2>/dev/null || true
echo DONE > isp3_done.txt
