#!/usr/bin/env python3
"""On-target smoke test over the serial console (no ROS needed).

Resets the board, checks the boot log, then exercises the control stack:
drive a straight line and an arc, verify odometry, the command-timeout stop,
the e-stop latch and the real-time statistics.

    python tools/smoke_test.py --port COM5
"""
from __future__ import annotations

import argparse
import math
import re
import sys
import time

from esp_console import Console

FAILS: list[str] = []


def check(cond: bool, what: str) -> None:
    print(f"  [{'ok' if cond else 'FAIL'}] {what}")
    if not cond:
        FAILS.append(what)


def parse_status(text: str) -> dict:
    def num(pattern: str) -> float:
        m = re.search(pattern, text)
        return float(m.group(1)) if m else float("nan")

    st = re.search(r"state\s+(\w+)", text)
    return {
        "state": st.group(1) if st else "?",
        "x": num(r"x=(-?[\d.]+) m"),
        "y": num(r"y=(-?[\d.]+) m"),
        "th": num(r"th=(-?[\d.]+) deg"),
        "v": num(r"twist\s+v=(-?[\d.]+)"),
        "jitter": num(r"jitter ([\d.]+) us rms"),
        "pmin": num(r"period (\d+)\.\."),
        "pmax": num(r"period \d+\.\.(\d+) us"),
        "exec_avg": num(r"exec avg ([\d.]+)"),
        "exec_max": num(r"max (\d+) us"),
        "overruns": num(r"overruns=(\d+)"),
        "missed": num(r"missed=(\d+)"),
        "isr_core": num(r"timer ISR on core (-?\d+)"),
        "heap": num(r"free heap (\d+)"),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM5")
    ap.add_argument("--no-reset", action="store_true")
    args = ap.parse_args()

    with Console(args.port) as con:
        if not args.no_reset:
            print("== boot")
            con.ser.rts = True  # EN low
            time.sleep(0.1)
            con.ser.reset_input_buffer()
            con.ser.rts = False
            boot = con.read_until(r"console ready", 15)
            for line in boot.splitlines():
                if re.search(r"\b(I|W|E) \(\d+\) (main|base|hal_sim|net|ros|console):", line):
                    print("   ", line.strip())
            check("control loop running at 1000 Hz" in boot, "control loop started at 1 kHz")
            check(" E (" not in boot, "no errors in boot log")
            # Let the network settle before timing is measured: joining Wi-Fi and
            # opening the micro-ROS session are one-off events at boot.
            try:
                con.read_until(r"connected to ROS 2", 15)
                print("    (Wi-Fi and ROS 2 link up: timing below is measured with live ROS traffic)")
            except TimeoutError:
                print("    (no ROS 2 link within 15 s: timing below is measured without ROS traffic)")
            time.sleep(2.0)

        print("== idle status")
        s0 = parse_status(con.command("status"))
        check(s0["state"] == "IDLE", f"idle after boot (state={s0['state']})")
        con.command("reset odom")
        con.command("reset stats")

        print("== drive straight 0.3 m/s for 2 s")
        con.command("drive 0.3 0 2", timeout=8)
        time.sleep(0.6)  # command timeout + braking
        s1 = parse_status(con.command("status"))
        print(f"    x={s1['x']:.3f} m y={s1['y']:.3f} m th={s1['th']:.2f} deg state={s1['state']}")
        check(0.6 < s1["x"] < 0.75, "travelled ~0.68 m (2 s of commands + 0.3 s dead-man timeout, minus ramps)")
        check(abs(s1["th"]) < 1.0, "drove straight despite the 6% weaker right motor (|heading| < 1 deg)")
        check(s1["state"] == "IDLE", "command timeout stopped the robot and returned to IDLE")

        print("== arc: 0.2 m/s, 1.0 rad/s for pi s (half circle, r = 0.2 m)")
        con.command("reset odom")
        con.command(f"drive 0.2 1.0 {math.pi:.3f}", timeout=10)
        time.sleep(0.6)
        s2 = parse_status(con.command("status"))
        print(f"    x={s2['x']:.3f} m y={s2['y']:.3f} m th={s2['th']:.1f} deg")
        check(150 < abs(s2["th"]) <= 180 or s2["th"] < -150, "turned ~180 deg")
        check(0.3 < s2["y"] < 0.5, "ended ~0.4 m to the left (2 x radius)")

        print("== e-stop")
        con.command("estop on")
        time.sleep(0.1)
        out = con.command("drive 0.3 0 0.5", timeout=5)
        s3 = parse_status(con.command("status"))
        check(s3["state"] == "ESTOP", "commands are rejected while e-stopped")
        check(abs(s3["v"]) < 0.01, "robot not moving in e-stop")
        con.command("estop off")
        time.sleep(0.1)
        s4 = parse_status(con.command("status"))
        check(s4["state"] == "IDLE", "e-stop release -> IDLE (no motion until a new command)")

        print("== real-time health")
        s5 = parse_status(con.command("status"))
        print(f"    period {s5['pmin']:.0f}..{s5['pmax']:.0f} us, jitter {s5['jitter']:.2f} us rms, "
              f"exec avg {s5['exec_avg']:.1f} us max {s5['exec_max']:.0f} us, "
              f"overruns {s5['overruns']:.0f}, missed {s5['missed']:.0f}, heap {s5['heap']:.0f} B")
        check(s5["missed"] == 0, "no missed control periods")
        check(s5["isr_core"] == 1, "control-timer interrupt serviced on core 1 (not behind Wi-Fi on core 0)")
        check(s5["exec_max"] < 800, "worst-case execution time within the 800 us budget")
        # With the timer interrupt on core 1, wake-up latency stays within ~10 us
        # under Wi-Fi and ROS traffic (it was ~150 us with the interrupt on core 0;
        # see README). A flash write stalls core 1 for ~1 ms and an unpinned network
        # task on core 1 caused ~700 us spikes: all caught here.
        check(950 <= s5["pmin"] and s5["pmax"] <= 1050, "every period within 1000 +/- 50 us (no core-1 stalls)")

    print(f"\n{'PASS' if not FAILS else 'FAIL'}: {len(FAILS)} failed check(s)")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
