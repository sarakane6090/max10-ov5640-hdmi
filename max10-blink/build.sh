#!/bin/bash
set -e
cd "$(dirname "$0")"
export PATH=/opt/altera/25.1std/quartus/bin:$PATH
quartus_sh -t build.tcl
echo "=== timing summary ==="
grep -A3 -i "slack" blink.sta.summary 2>/dev/null || true
ls -lh blink.sof
