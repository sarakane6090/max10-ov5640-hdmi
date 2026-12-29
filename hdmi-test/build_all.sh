#!/bin/bash
set -e
cd ~/fpga/projects/hdmi-test
./build_hw.sh
./build_sw.sh
./run.sh
