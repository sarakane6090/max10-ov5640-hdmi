#!/bin/bash
# Program .sof via JTAG, download ELF, capture JTAG UART to uart.log
# Boot-failure mitigation (2026-12-29 investigation): in ~20-30% of
# starts the CPU traps on an illegal instruction before main() and the
# JTAG UART stays silent (black display).  Re-downloading the ELF
# (without reprogramming the .sof) recovers it, so retry the download
# up to 3 times until the application banner appears in uart.log.
set -e
cd "$(dirname "$0")"
source ~/fpga/env.sh

RUN_SECS=${RUN_SECS:-90}
quartus_pgm -c "USB-BlasterII" -m JTAG -o "p;hdmi_test.sof"
sleep 1
timeout $RUN_SECS juart-terminal > uart.log 2>&1 &
JUART_PID=$!
sleep 2
START=$(date +%s)
for attempt in 1 2 3; do
    echo "niosv-download -g software/app/build/hdmi_test.elf" | niosv-shell
    for t in $(seq 1 12); do
        grep -q "OV5640 RAW8" uart.log && break 2
        sleep 1
    done
    echo "run.sh: no banner after attempt $attempt, retrying ELF download"
done
# Wait out the remaining capture window.
while kill -0 $JUART_PID 2>/dev/null; do
    [ $(( $(date +%s) - START )) -ge $RUN_SECS ] && break
    sleep 2
done
wait $JUART_PID || true
echo "=== uart.log ==="
cat uart.log
