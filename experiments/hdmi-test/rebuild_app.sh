#!/bin/bash
set -e
cd ~/fpga/projects/max10-ov5640-hdmi/experiments/hdmi-test
source ~/fpga/env.sh
echo "cd software/app && cmake --build build -j2" | niosv-shell
