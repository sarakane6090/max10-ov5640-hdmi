#!/bin/bash
# Build Nios V/m BSP + benchmark app (CLI, no GUI).
# The ELF is width/crossing independent (it reads DATA_W from the
# engine), but the BSP is regenerated from the current sopcinfo.
set -e
cd "$(dirname "$0")"
source ~/fpga/env.sh

niosv-shell <<'EOS'
set -e
cd ~/fpga/projects/max10-ov5640-hdmi/experiments/lpddr2-bench
rm -rf software/bsp software/app
mkdir -p software
niosv-bsp -c --sopcinfo=bench_system.sopcinfo --type=hal --bsp-dir=software/bsp \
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
niosv-app --app-dir=software/app --bsp-dir=software/bsp --srcs=software/main.c --elf-name=lpddr2_bench.elf
cd software/app
cmake -G "Unix Makefiles" -B build -S .
cmake --build build -j2
ls -lh build/lpddr2_bench.elf
EOS
