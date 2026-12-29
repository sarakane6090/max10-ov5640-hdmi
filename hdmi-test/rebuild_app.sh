#!/bin/bash
set -e
cd ~/fpga/projects/hdmi-test
source ~/fpga/env.sh
echo "cd software/app && cmake --build build -j2" | niosv-shell
