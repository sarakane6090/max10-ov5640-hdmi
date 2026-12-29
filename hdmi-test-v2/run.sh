#!/bin/bash
# Program .sof via JTAG, download ELF, capture JTAG UART to uart.log
set -e
cd "$(dirname "$0")"
source ~/fpga/env.sh

quartus_pgm -c "USB-BlasterII" -m JTAG -o "p;hdmi_test.sof"
sleep 1
timeout ${RUN_SECS:-90} juart-terminal > uart.log 2>&1 &
JUART_PID=$!
sleep 2
echo "niosv-download -g software/app/build/hdmi_test.elf" | niosv-shell
wait $JUART_PID || true
echo "=== uart.log ==="
cat uart.log
