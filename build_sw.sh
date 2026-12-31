#!/bin/bash
# Build Nios V/m BSP + HDMI test app (CLI, no GUI)
set -e
cd "$(dirname "$0")"
source ~/fpga/env.sh
# Capture fps at boot: CAPTURE_FPS=30 ./build_sw.sh (default 60).
# Runtime switching via JTAG UART keys 3/6/t works either way.
CAPTURE_FPS=${CAPTURE_FPS:-60}
case "$CAPTURE_FPS" in 30|60) ;; *) echo "CAPTURE_FPS must be 30 or 60" >&2; exit 1;; esac
export CAPTURE_FPS
echo "build_sw: CAPTURE_FPS_DEFAULT=$CAPTURE_FPS"

niosv-shell <<'EOS'
set -e
cd ~/fpga/projects/max10-ov5640-hdmi
rm -rf software/bsp software/app
mkdir -p software
# Keep all code/data/stack/heap in on-chip RAM (BSP default puts data
# sections in the largest memory = LPDDR2, which is not calibrated yet
# at startup and would hang the CPU).
niosv-bsp -c --sopcinfo=hdmi_system.sopcinfo --type=hal --bsp-dir=software/bsp \
    --cmd="delete_section_mapping .rodata" \
    --cmd="add_section_mapping .rodata onchip_memory" \
    --cmd="delete_section_mapping .rwdata" \
    --cmd="add_section_mapping .rwdata onchip_memory" \
    --cmd="delete_section_mapping .bss" \
    --cmd="add_section_mapping .bss onchip_memory" \
    --cmd="delete_section_mapping .heap" \
    --cmd="add_section_mapping .heap onchip_memory" \
    --cmd="delete_section_mapping .stack" \
    --cmd="add_section_mapping .stack onchip_memory" \
    software/bsp/settings.bsp
niosv-app --app-dir=software/app --bsp-dir=software/bsp --srcs=software/main.c,software/driver/ov5640.c,software/driver/adv7513.c,software/driver/buffer_manager.c,software/utils/log.c,software/utils/osd.c --elf-name=max10_ov5640_hdmi.elf
cd software/app
cmake -G "Unix Makefiles" -B build -S . -DCMAKE_C_FLAGS="-DCAPTURE_FPS_DEFAULT=$CAPTURE_FPS"
cmake --build build -j2
ls -lh build/max10_ov5640_hdmi.elf
EOS
