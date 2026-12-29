#!/bin/bash
# Program .sof, download dump ELF, capture JTAG UART until FBDUMP_END
set -e
cd "$(dirname "$0")"
source ~/fpga/env.sh
quartus_pgm -c "USB-BlasterII" -m JTAG -o "p;hdmi_test.sof"
sleep 1
rm -f dump_uart.log
juart-terminal > dump_uart.log 2>&1 &
JUART_PID=$!
sleep 2
echo "niosv-download -g software/app/build/hdmi_test.elf" | niosv-shell
for i in $(seq 1 300); do
  if grep -q "FBDUMP_END" dump_uart.log 2>/dev/null; then break; fi
  if grep -q "FBDUMP_ABORT" dump_uart.log 2>/dev/null; then break; fi
  sleep 2
done
sleep 2
kill $JUART_PID 2>/dev/null || true
wait $JUART_PID 2>/dev/null || true
ls -lh dump_uart.log
grep -aE "FBDUMP_META|FBDUMP_END|FBDUMP_ABORT|COLOR F0|mgr good" dump_uart.log | head -20 || true
