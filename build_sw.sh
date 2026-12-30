#!/bin/bash
# Build Nios V/m BSP + HDMI test app (CLI, no GUI)
set -e
cd "$(dirname "$0")"
source ~/fpga/env.sh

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
cmake -G "Unix Makefiles" -B build -S .
cmake --build build -j2
ls -lh build/max10_ov5640_hdmi.elf
EOS
