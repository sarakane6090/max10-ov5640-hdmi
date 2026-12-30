#!/bin/bash
# Program .sof via JTAG, download ELF, capture JTAG UART to uart.log
# Boot failure root cause (2026-12-29, see README): the default Ashling
# GDB server load path intermittently drops one 4-byte word inside a
# section, shifting the rest of the section by -4 bytes in on-chip RAM;
# the CPU then traps on an illegal instruction before main().  The
# OpenOCD path (niosv-download -o) was clean in 60/60 trials (45 boots + 15 load-verify), so use it.
# The banner retry loop is kept as a safety net.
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
    echo "niosv-download -g -o software/app/build/hdmi_test.elf" | niosv-shell
    for t in $(seq 1 12); do
        grep -q "OV5640 -> LPDDR2 -> HDMI 720p" uart.log && break 2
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
