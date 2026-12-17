#!/usr/bin/env python3
"""Record a wheel-speed step response ON THE ROBOT and plot it.

Runs the firmware's `step` console command (1 kHz trace of reference,
estimated speed and voltage for both wheels), saves the CSV, computes the
step metrics and, if matplotlib is installed, writes a PNG.

    python tools/step_plot.py --port COM5 --speed 15 --ms 600
"""
from __future__ import annotations

import argparse
import csv
import io
import sys
from pathlib import Path

from esp_console import Console


def metrics(t, ref, vel, target):
    peak = max(vel)
    try:
        t10 = next(ti for ti, v in zip(t, vel) if v >= 0.1 * target)
        t90 = next(ti for ti, v in zip(t, vel) if v >= 0.9 * target)
    except StopIteration:
        t10 = t90 = float("nan")
    outside = [ti for ti, v in zip(t, vel) if abs(v - target) > 0.02 * abs(target)]
    tail = vel[-100:]
    return {
        "overshoot_pct": 100.0 * (peak - target) / target,
        "rise_10_90_ms": t90 - t10,
        "settle_2pct_ms": outside[-1] if outside else 0.0,
        "ss_error_pct": 100.0 * abs(sum(tail) / len(tail) - target) / target,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="COM5")
    ap.add_argument("--speed", type=float, default=15.0, help="wheel speed step, rad/s")
    ap.add_argument("--ms", type=int, default=600)
    ap.add_argument("--out", default="docs/step_response")
    args = ap.parse_args()

    with Console(args.port) as con:
        out = con.command(f"step {args.speed} {args.ms}", timeout=args.ms / 1000 + 20, until=r"#TRACE_END")
    if "#TRACE_BEGIN" not in out:
        print(out, file=sys.stderr)
        return 1
    body = out.split("#TRACE_BEGIN", 1)[1].split("\n", 1)[1].split("#TRACE_END", 1)[0]
    rows = [r for r in csv.DictReader(io.StringIO(body.replace("\r", "")))]
    cols = {k: [float(r[k]) for r in rows] for k in rows[0]}

    out_base = Path(args.out)
    out_base.parent.mkdir(parents=True, exist_ok=True)
    out_base.with_suffix(".csv").write_text(body.replace("\r", ""))

    for side in ("l", "r"):
        m = metrics(cols["t_ms"], cols[f"ref_{side}"], cols[f"vel_{side}"], args.speed)
        print(f"{'left ' if side == 'l' else 'right'} wheel: " + "  ".join(f"{k}={v:.1f}" for k, v in m.items()))

    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print(f"CSV saved to {out_base.with_suffix('.csv')} (pip install matplotlib for the PNG)")
        return 0

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9, 6), height_ratios=[2, 1])
    t = cols["t_ms"]
    ax1.plot(t, cols["ref_l"], "k--", lw=1, label="reference (slew-limited)")
    ax1.plot(t, cols["vel_l"], label="left wheel (estimated)")
    ax1.plot(t, cols["vel_r"], label="right wheel (estimated, motor 6% weaker)")
    ax1.set_ylabel("wheel speed [rad/s]")
    ax1.legend(loc="lower right")
    ax1.grid(alpha=0.3)
    ax2.plot(t, cols["volt_l"], label="left")
    ax2.plot(t, cols["volt_r"], label="right")
    ax2.set_ylabel("motor voltage [V]")
    ax2.set_xlabel("time [ms] (1 kHz samples from the control loop)")
    ax2.grid(alpha=0.3)
    ax2.legend(loc="lower right")
    fig.suptitle(f"ESP32 wheel speed loop: step to {args.speed} rad/s")
    fig.tight_layout()
    fig.savefig(out_base.with_suffix(".png"), dpi=120)
    print(f"Saved {out_base.with_suffix('.png')} and .csv")
    return 0


if __name__ == "__main__":
    sys.exit(main())
