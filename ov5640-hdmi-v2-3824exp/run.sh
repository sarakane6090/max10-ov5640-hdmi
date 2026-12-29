#!/bin/bash
# Program .sof via JTAG, download ELF, capture JTAG UART to uart.log
set -e
cd "$(dirname "$0")"
source ~/fpga/env.sh

quartus_pgm -c "USB-BlasterII" -m JTAG -o "p;hdmi_test.sof"
sleep 1
RUN_SECS=${RUN_SECS:-150}
timeout $RUN_SECS juart-terminal > uart.log 2>&1 &
JUART_PID=$!
sleep 2
START=$(date +%s)
for attempt in 1 2 3; do
    echo "niosv-download -g -o software/app/build/hdmi_test.elf" | niosv-shell
    for t in $(seq 1 12); do
        grep -q "720p v2" uart.log && break 2
        sleep 1
    done
    echo "run.sh: no banner after attempt $attempt, retrying ELF download"
done
while kill -0 $JUART_PID 2>/dev/null; do
    [ $(( $(date +%s) - START )) -ge $RUN_SECS ] && break
    sleep 2
done
wait $JUART_PID || true
echo "=== uart.log ==="
cat uart.log
