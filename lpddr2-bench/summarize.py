#!/usr/bin/env python3
"""Summarize lpddr2-bench UART logs into Markdown tables.

Reads results/uart_<CROSS>_<WIDTH>.log RESULT lines (emitted by
software/main.c) and prints, per configuration, a table of
burst x pattern with MB/s (wait% in parentheses for single-engine
rows; read+write shows A-write + B-read = total).
"""
import re
import sys
from pathlib import Path

RESULT = re.compile(
    r"RESULT width=(?P<width>\d+) burst=(?P<burst>\d+) "
    r"pattern=(?P<pattern>\S+) eng=(?P<eng>\S+) "
    r"mbps=(?P<mbps>[\d.]+) wait_pct=(?P<wait>[\d.]+) "
    r"eff_pct=(?P<eff>[\d.]+)")

CONFIGS = [("HANDSHAKE", 64), ("FIFO", 64), ("FIFO", 32), ("FIFO", 128)]


def load(cross, width):
    path = Path(__file__).parent / "results" / f"uart_{cross}_{width}.log"
    rows = {}
    if not path.exists():
        return rows
    for line in path.read_text(errors="replace").splitlines():
        m = RESULT.search(line)
        if m:
            rows[(int(m["burst"]), m["pattern"], m["eng"])] = m.groupdict()
    return rows


def cell(rows, burst, pattern, eng):
    r = rows.get((burst, pattern, eng))
    if not r:
        return "-"
    return f"{r['mbps']} ({r['wait']}%)"


def main():
    for cross, width in CONFIGS:
        rows = load(cross, width)
        print(f"\n### {cross} / {width}bit\n")
        if not rows:
            print("(未計測)")
            continue
        print("| バースト(beats) | ライトのみ | リードのみ | "
              "リード+ライト (W+R=合計) | 合計効率 |")
        print("|---|---|---|---|---|")
        for burst in (4, 8, 16, 32):
            w = cell(rows, burst, "W", "A")
            r = cell(rows, burst, "R", "A")
            rw_a = rows.get((burst, "RW", "A"))
            rw_b = rows.get((burst, "RW", "B"))
            tot = rows.get((burst, "RW_TOTAL", "AB"))
            if rw_a and rw_b and tot:
                rw = (f"{rw_a['mbps']} ({rw_a['wait']}%) + "
                      f"{rw_b['mbps']} ({rw_b['wait']}%) = {tot['mbps']}")
                eff = f"{tot['eff']}%"
            else:
                rw, eff = "-", "-"
            print(f"| {burst} | {w} | {r} | {rw} | {eff} |")
    return 0


if __name__ == "__main__":
    sys.exit(main())
