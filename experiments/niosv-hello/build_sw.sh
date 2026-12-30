#!/bin/bash
# Build Nios V/m BSP + Hello World app (CLI, no GUI)
set -e
cd "$(dirname "$0")"
source ~/fpga/env.sh

# niosv-bsp/app need the Nios V shell environment (toolchain paths);
# run them through niosv-shell by feeding commands on stdin.
niosv-shell <<'EOS'
set -e
cd ~/fpga/projects/max10-ov5640-hdmi/experiments/niosv-hello
rm -rf software/bsp software/app
mkdir -p software
niosv-bsp -c --sopcinfo=niosv_system.sopcinfo --type=hal --bsp-dir=software/bsp software/bsp/settings.bsp
niosv-app --app-dir=software/app --bsp-dir=software/bsp --srcs=software/main.c --elf-name=hello.elf
cd software/app
cmake -G "Unix Makefiles" -B build -S .
cmake --build build -j2
ls -lh build/hello.elf
EOS
