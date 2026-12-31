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
quartus_pgm -c "USB-BlasterII" -m JTAG -o "p;max10_ov5640_hdmi.sof"
sleep 1
# Phase 1: stdin from /dev/null.  With a tty stdin juart-terminal
# locks the JTAG chain and the OpenOCD ELF download below fails
# ("Unable to lock chain", verified 2026-12-31).
timeout $RUN_SECS juart-terminal > uart.log 2>&1 < /dev/null &
JUART_PID=$!
sleep 2
START=$(date +%s)
for attempt in 1 2 3; do
    echo "niosv-download -g -o software/app/build/max10_ov5640_hdmi.elf" | niosv-shell
    for t in $(seq 1 12); do
        grep -q "OV5640 RAW8" uart.log && break 2
        sleep 1
    done
    echo "run.sh: no banner after attempt $attempt, retrying ELF download"
done
# Phase 2: ELF is running, so restart juart-terminal with stdin
# attached (<&0; a background job in a non-interactive shell
# would otherwise get /dev/null).  Typed keys now reach the
# firmware: '3' = capture 30 fps, '6' = 60 fps, 't' = toggle.
kill $JUART_PID 2>/dev/null || true
wait $JUART_PID 2>/dev/null || true
REMAIN=$(( RUN_SECS - ($(date +%s) - START) ))
[ $REMAIN -lt 10 ] && REMAIN=10
timeout $REMAIN juart-terminal >> uart.log 2>&1 <&0 &
JUART_PID=$!
# Wait out the remaining capture window.
while kill -0 $JUART_PID 2>/dev/null; do
    [ $(( $(date +%s) - START )) -ge $RUN_SECS ] && break
    sleep 2
done
wait $JUART_PID || true
echo "=== uart.log ==="
cat uart.log
