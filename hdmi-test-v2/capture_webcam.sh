#!/bin/bash
# Capture the debug monitor with the Logitech C270 webcam.
# webcam-view service owns /dev/video0, so stop it, capture, restart.
# Usage: ./capture_webcam.sh <output.jpg> [more outputs...]
# Multiple outputs are captured ~1 s apart in one service stop.
set -u
cd "$(dirname "$0")"
if [ $# -lt 1 ]; then
    echo "usage: $0 <output.jpg> [more...]" >&2
    exit 2
fi
sudo systemctl stop webcam-view
cleanup() { sudo systemctl start webcam-view; }
trap cleanup EXIT
sleep 1
for out in "$@"; do
    # Discard the first 15 frames (auto-exposure settling).
    ffmpeg -hide_banner -loglevel error -f v4l2 -input_format mjpeg \
        -video_size 1280x720 -framerate 30 -i /dev/video0 \
        -vf "select='gte(n\,15)'" -frames:v 1 -y "$out" \
        && echo "captured $out" || echo "FAILED $out"
    sleep 1
done
cleanup
trap - EXIT
systemctl is-active webcam-view
