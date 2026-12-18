"""Measure core-1 wake-up jitter under network load, in fixed windows.

    python tools/jitter_bench.py --port COM5 [--windows 3] [--seconds 60]

Each window: `reset stats` on the robot, wait, then read the loop statistics
from `status`. Run it while the robot is connected to ROS 2 (telemetry flows)
and, for inbound traffic, while something publishes /cmd_vel. The worst
deviation from the 1000 us period is what the README reports.
"""
from __future__ import annotations

import argparse
import re
import time

from esp_console import Console


def grab(text: str, pattern: str) -> float:
    m = re.search(pattern, text)
    return float(m.group(1)) if m else float("nan")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM5")
    ap.add_argument("--windows", type=int, default=3)
    ap.add_argument("--seconds", type=float, default=60)
    args = ap.parse_args()

    with Console(args.port) as con:
        for w in range(1, args.windows + 1):
            con.command("reset stats")
            time.sleep(args.seconds)
            st = con.command("status")
            pmin, pmax = grab(st, r"period (\d+)\.\."), grab(st, r"period \d+\.\.(\d+) us")
            ros = re.search(r"^ros\s+(\S+)", st, re.M)
            print(f"window {w}: worst deviation ±{max(1000 - pmin, pmax - 1000):.0f} us "
                  f"(period {pmin:.0f}..{pmax:.0f}), jitter {grab(st, r'jitter ([\d.]+) us rms'):.2f} us rms, "
                  f"exec max {grab(st, r'/ max (\d+) us'):.0f} us, missed {grab(st, r'missed=(\d+)'):.0f}, "
                  f"ISR core {grab(st, r'timer ISR on core (-?\d+)'):.0f}, ros {ros.group(1) if ros else '?'}",
                  flush=True)


if __name__ == "__main__":
    main()
