#!/bin/bash
# Build + measure the representative condition set, then restore the
# 720p60 live display (ov5640-hdmi-raw8-60exp).
#   crossing axis: HANDSHAKE vs FIFO at WIDTH=64
#   width axis:    32/64/128 under FIFO
# Burst length and read/write pattern are runtime axes swept by the
# firmware in every configuration.
set -e
cd "$(dirname "$0")"
for cfg in "HANDSHAKE 64" "FIFO 64" "FIFO 32" "FIFO 128"; do
    set -- $cfg
    CROSS=$1 WIDTH=$2 ./build_hw.sh > "results/build_$1_$2.log" 2>&1
    echo "built $1 $2"
done
./build_sw.sh > results/build_sw.log 2>&1
echo "built sw"
for cfg in "HANDSHAKE 64" "FIFO 64" "FIFO 32" "FIFO 128"; do
    set -- $cfg
    CROSS=$1 WIDTH=$2 RUN_SECS=120 ./run.sh > "results/run_$1_$2.log" 2>&1
    echo "measured $1 $2"
    grep "^RESULT" "results/uart_$1_$2.log" || true
done
echo "=== restore 720p60 display ==="
cd ../ov5640-hdmi-raw8-60exp
RUN_SECS=240 ./run.sh > ../lpddr2-bench/results/restore_60exp.log 2>&1
tail -n 30 uart.log
