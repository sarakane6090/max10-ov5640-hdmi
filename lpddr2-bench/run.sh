#!/bin/bash
# Program one benchmark SOF, download ELF (OpenOCD path, see
# ov5640-hdmi-raw8-60exp README for the Ashling load-corruption
# root cause), capture JTAG UART.
#   CROSS=FIFO WIDTH=64 ./run.sh
# Output: results/uart_<CROSS>_<WIDTH>.log (also printed)
set -e
cd "$(dirname "$0")"
source ~/fpga/env.sh
CROSS=${CROSS:-FIFO}
WIDTH=${WIDTH:-64}
RUN_SECS=${RUN_SECS:-90}
SOF="results/lpddr2_bench_${CROSS}_${WIDTH}.sof"
LOG="results/uart_${CROSS}_${WIDTH}.log"
[ -f "$SOF" ] || { echo "missing $SOF (run build_hw.sh first)"; exit 1; }
mkdir -p results
quartus_pgm -c "USB-BlasterII" -m JTAG -o "p;$SOF"
sleep 1
timeout $RUN_SECS juart-terminal > "$LOG" 2>&1 &
JUART_PID=$!
sleep 2
START=$(date +%s)
for attempt in 1 2 3; do
    echo "niosv-download -g -o software/app/build/lpddr2_bench.elf" | niosv-shell
    for t in $(seq 1 12); do
        grep -q "LPDDR2 BENCH" "$LOG" && break 2
        sleep 1
    done
    echo "run.sh: no banner after attempt $attempt, retrying ELF download"
done
while kill -0 $JUART_PID 2>/dev/null; do
    grep -q "BENCH DONE" "$LOG" && break
    [ $(( $(date +%s) - START )) -ge $RUN_SECS ] && break
    sleep 2
done
kill $JUART_PID 2>/dev/null || true
wait $JUART_PID 2>/dev/null || true
echo "=== $LOG ==="
cat "$LOG"
