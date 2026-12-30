#!/bin/bash
set -e
cd ~/fpga/projects/max10-ov5640-hdmi/experiments/hdmi-test
./build_hw.sh
./build_sw.sh
./run.sh
