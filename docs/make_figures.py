#!/usr/bin/env python3
"""Generate the README figures (light + dark variants) from recorded data.

    python docs/make_figures.py

Inputs:  docs/data/step_response_onboard.csv  (python tools/step_plot.py, on the ESP32)
         docs/data/link_measurements.json     (network bring-up: status console + UDP probes)
         MEASURED below                       (smoke test / status console, see README)
Outputs: docs/img/*.svg
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
matplotlib.rcParams["svg.hashsalt"] = "diffbot"  # stable element ids: regenerating only changes what changed
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parent
IMG = ROOT / "img"
IMG.mkdir(exist_ok=True)

# Measured on the ESP32 (worst wake-up deviation from the 1000 us period, 10 s windows).
MEASURED_WAKE_US = [  # worst deviation; the ROS rows are under telemetry + a 20 Hz /cmd_vel stream
    ("Wi-Fi off (reference)", 6, "ref"),
    ("Network tasks unpinned", 691, "before"),
    ("Network tasks on core 0", 145, "before"),
    ("Timer interrupt on core 1 too", 7, "ship"),
]
SMOKE_LIMIT_US = 50

THEMES = {
    "light": dict(surface="#ffffff", ink="#191919", ink2="#666666", grid="#e7e7e7", axis="#c2c2c2",
                  s1="#257de0", s2="#f47230", ref="#8a8a8a", band="#257de0"),
    "dark": dict(surface="#0d1117", ink="#e6edf3", ink2="#9c9c9c", grid="#262c36", axis="#474747",
                 s1="#338ced", s2="#e76624", ref="#8b949e", band="#338ced"),
}
FONT = "Segoe UI, -apple-system, BlinkMacSystemFont, Helvetica, Arial, sans-serif"


def style(ax, th):
    ax.set_facecolor(th["surface"])
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color(th["axis"])
    ax.tick_params(colors=th["ink2"], labelsize=9, length=0, pad=6)
    ax.grid(axis="y", color=th["grid"], linewidth=0.8)
    ax.set_axisbelow(True)


def read_step():
    with open(ROOT / "data" / "step_response_onboard.csv", newline="") as f:
        rows = list(csv.DictReader(f))
    return {k: [float(r[k]) for r in rows] for k in rows[0]}


def step_response(theme: str):
    th, d = THEMES[theme], read_step()
    t = d["t_ms"]
    plt.rcParams.update({"font.family": "sans-serif", "svg.fonttype": "path"})
    fig, (a1, a2) = plt.subplots(2, 1, sharex=True, figsize=(9, 5.6), height_ratios=[2.2, 1],
                                 facecolor=th["surface"])
    for ax in (a1, a2):
        style(ax, th)

    a1.plot(t, d["ref_l"], color=th["ref"], lw=1.4, ls=(0, (4, 3)))
    a1.plot(t, d["vel_l"], color=th["s1"], lw=2)
    a1.plot(t, d["vel_r"], color=th["s2"], lw=2)
    target = d["ref_l"][-1]
    peak_i = max(range(len(t)), key=lambda i: d["vel_l"][i])
    a1.annotate(f"peak {d['vel_l'][peak_i]:.2f} rad/s\n({100 * (d['vel_l'][peak_i] / target - 1):.1f} % overshoot)",
                xy=(t[peak_i], d["vel_l"][peak_i]), xytext=(t[peak_i] + 70, target - 5.2),
                color=th["ink2"], fontsize=9, arrowprops=dict(arrowstyle="-", color=th["axis"], lw=1))
    a1.text(118, 10.4, "reference\n(acceleration-limited)", color=th["ink2"], fontsize=9, ha="right")
    a1.text(t[-1], d["vel_l"][-1] + 0.6, "left wheel", color=th["s1"], fontsize=9.5, ha="right", weight="bold")
    a1.text(t[-1], d["vel_r"][-1] - 1.6, "right wheel (motor 6 % weaker)", color=th["s2"], fontsize=9.5,
            ha="right", weight="bold")
    a1.set_ylabel("wheel speed  [rad/s]", color=th["ink2"], fontsize=9.5)
    a1.set_ylim(0, 17.5)

    a2.plot(t, d["volt_l"], color=th["s1"], lw=1.8)
    a2.plot(t, d["volt_r"], color=th["s2"], lw=1.8)
    a2.set_ylabel("motor voltage  [V]", color=th["ink2"], fontsize=9.5)
    a2.set_xlabel("time  [ms]   ·   1 kHz samples recorded on the ESP32", color=th["ink2"], fontsize=9.5)
    a2.set_ylim(0, 5.2)
    a2.set_xlim(0, t[-1])

    fig.suptitle("Wheel-speed step to 15 rad/s, recorded on target", x=0.075, ha="left", y=0.975,
                 color=th["ink"], fontsize=13, weight="bold")
    fig.text(0.075, 0.905, "PI + back-EMF / inertia / friction feed-forward · 0.0 % steady-state error on both wheels",
             color=th["ink2"], fontsize=9.5)
    fig.subplots_adjust(left=0.075, right=0.985, top=0.86, bottom=0.1, hspace=0.12)
    fig.savefig(IMG / f"step_response_{theme}.svg", facecolor=th["surface"], metadata={"Date": None})
    plt.close(fig)


def wake_jitter(theme: str):
    th = THEMES[theme]
    plt.rcParams.update({"font.family": "sans-serif", "svg.fonttype": "path"})
    fig, ax = plt.subplots(figsize=(9, 3.6), facecolor=th["surface"])
    style(ax, th)
    ax.grid(axis="y", visible=False)
    ax.grid(axis="x", color=th["grid"], linewidth=0.8)
    labels = [m[0] for m in MEASURED_WAKE_US][::-1]
    vals = [m[1] for m in MEASURED_WAKE_US][::-1]
    kind = {"before": th["s2"], "ship": th["s1"], "ref": th["ref"]}
    cols = [kind[m[2]] for m in MEASURED_WAKE_US][::-1]
    bars = ax.barh(labels, vals, color=cols, height=0.56)
    for b in bars:  # 4 px-ish rounded data end is not available in barh; keep bars thin and flat
        b.set_edgecolor(th["surface"])
        b.set_linewidth(1.5)
    for y, v in enumerate(vals):
        ax.text(v + 12, y, f"±{v} µs", va="center", color=th["ink"], fontsize=10, weight="bold")
    ax.axvline(SMOKE_LIMIT_US, color=th["ink2"], lw=1, ls=(0, (3, 3)))
    ax.text(SMOKE_LIMIT_US + 8, 3.42, "smoke-test limit", color=th["ink2"], fontsize=9)
    ax.set_xlim(0, 820)
    ax.set_xlabel("worst wake-up deviation from the 1000 µs control period  [µs]", color=th["ink2"], fontsize=9.5)
    ax.tick_params(axis="y", labelsize=10, colors=th["ink"])
    fig.suptitle("Core 1 timing under live ROS 2 traffic", x=0.012, ha="left", y=0.97, color=th["ink"], fontsize=13,
                 weight="bold")
    fig.text(0.012, 0.865, "orange = earlier builds · blue = shipping · gray = radio off, for reference · 0 missed periods in every case",
             color=th["ink2"], fontsize=9.5)
    fig.subplots_adjust(left=0.32, right=0.98, top=0.8, bottom=0.17)
    fig.savefig(IMG / f"wake_jitter_{theme}.svg", facecolor=th["surface"], metadata={"Date": None})
    plt.close(fig)


# --------------------------------------------------------------------------------------------
# Hand-drawn SVG diagrams
# --------------------------------------------------------------------------------------------
def banner():
    d = read_step()
    pts = []  # mini step-response trace from the real data
    for i in range(0, len(d["t_ms"]), 6):
        x = 820 + d["t_ms"][i] / 600 * 320
        y = 250 - d["vel_l"][i] / 16 * 150
        pts.append(f"{x:.1f},{y:.1f}")
    ref = " ".join(f"{820 + d['t_ms'][i] / 600 * 320:.1f},{250 - d['ref_l'][i] / 16 * 150:.1f}"
                   for i in range(0, len(d["t_ms"]), 6))
    stats = [("1 kHz", "core-pinned control loop"), ("±7 µs", "worst wake-up, Wi-Fi busy"),
             ("0", "missed periods"), ("ROS 2", "over Wi-Fi via micro-ROS")]
    pills = ""
    for i, (big, small) in enumerate(stats):
        x = 56 + i * 178
        pills += (f'<rect x="{x}" y="270" width="166" height="62" rx="12" fill="#ffffff" fill-opacity="0.06" '
                  f'stroke="#ffffff" stroke-opacity="0.12"/>'
                  f'<text x="{x + 16}" y="298" font-size="21" font-weight="700" fill="url(#accent)">{big}</text>'
                  f'<text x="{x + 16}" y="319" font-size="12" fill="#aab3d6">{small}</text>')
    svg = f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 370" width="1200" height="370" font-family="{FONT}">
  <defs>
    <linearGradient id="bg" x1="0" y1="0" x2="1" y2="1">
      <stop offset="0" stop-color="#0a0f24"/><stop offset="0.55" stop-color="#121a3d"/><stop offset="1" stop-color="#1b1446"/>
    </linearGradient>
    <linearGradient id="accent" x1="0" y1="0" x2="1" y2="0">
      <stop offset="0" stop-color="#4fa3ff"/><stop offset="0.5" stop-color="#2fe0b5"/><stop offset="1" stop-color="#a78bfa"/>
    </linearGradient>
    <radialGradient id="glow" cx="0.82" cy="0.35" r="0.5">
      <stop offset="0" stop-color="#2fe0b5" stop-opacity="0.18"/><stop offset="1" stop-color="#2fe0b5" stop-opacity="0"/>
    </radialGradient>
    <pattern id="dots" width="22" height="22" patternUnits="userSpaceOnUse">
      <circle cx="1.5" cy="1.5" r="1.1" fill="#ffffff" fill-opacity="0.05"/>
    </pattern>
  </defs>
  <rect width="1200" height="370" rx="22" fill="url(#bg)"/>
  <rect width="1200" height="370" rx="22" fill="url(#dots)"/>
  <rect width="1200" height="370" rx="22" fill="url(#glow)"/>
  <text x="56" y="70" font-size="13" letter-spacing="2" fill="#8f9bd0" font-family="Consolas, Menlo, monospace">ESP32 · ESP-IDF 5.5 · FREERTOS SMP · MICRO-ROS · ROS 2 JAZZY</text>
  <text x="56" y="128" font-size="44" font-weight="700" fill="#ffffff">Real-time drive-base controller</text>
  <text x="56" y="172" font-size="22" fill="#c9d1f5">C firmware on FreeRTOS that turns a dual-core ESP32 into</text>
  <text x="56" y="202" font-size="22" fill="#c9d1f5">the motion controller of a ROS 2 differential-drive robot</text>
  <rect x="56" y="224" width="300" height="4" rx="2" fill="url(#accent)"/>
  {pills}
  <rect x="800" y="70" width="360" height="232" rx="16" fill="#ffffff" fill-opacity="0.05" stroke="#ffffff" stroke-opacity="0.12"/>
  <text x="820" y="98" font-size="12" letter-spacing="1.5" fill="#8f9bd0" font-family="Consolas, Menlo, monospace">WHEEL STEP · RECORDED ON TARGET</text>
  <line x1="820" y1="250" x2="1140" y2="250" stroke="#ffffff" stroke-opacity="0.18"/>
  <line x1="820" y1="109.4" x2="1140" y2="109.4" stroke="#ffffff" stroke-opacity="0.08" stroke-dasharray="3 4"/>
  <polyline points="{ref}" fill="none" stroke="#8f9bd0" stroke-width="1.5" stroke-dasharray="5 4"/>
  <polyline points="{' '.join(pts)}" fill="none" stroke="url(#accent)" stroke-width="3" stroke-linecap="round" stroke-linejoin="round"/>
  <text x="1140" y="276" font-size="12" fill="#8f9bd0" text-anchor="end">0 → 15 rad/s · 4 % overshoot · 0 % error</text>
</svg>'''
    (IMG / "banner.svg").write_text(svg, encoding="utf-8")


def architecture(theme: str):
    if theme == "light":
        c = dict(bg="#ffffff", card="#f6f8fa", stroke="#d0d7de", ink="#1f2328", ink2="#59636e",
                 rt="#00a884", rt_t="#e6f7f2", net="#257de0", net_t="#e8f1fc", pc="#6a4ce2", pc_t="#efebfc",
                 wire="#8c959f")
    else:
        c = dict(bg="#0d1117", card="#161b22", stroke="#30363d", ink="#e6edf3", ink2="#9198a1",
                 rt="#2fd6a8", rt_t="#0f2a25", net="#4c9df0", net_t="#11233b", pc="#a594f9", pc_t="#221d3d",
                 wire="#6e7681")

    def pill(x, y, w, text, sub, col, tint, h=50):
        return (f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="{tint}" stroke="{col}" stroke-opacity="0.55"/>'
                f'<text x="{x + w / 2}" y="{y + 21}" text-anchor="middle" font-size="13" font-weight="600" fill="{c["ink"]}">{text}</text>'
                f'<text x="{x + w / 2}" y="{y + 38}" text-anchor="middle" font-size="11" fill="{c["ink2"]}">{sub}</text>')

    def arrow(x1, y1, x2, y2, col):
        return f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{col}" stroke-width="1.6" marker-end="url(#ah-{col[1:]})"/>'

    rt_chain = [("GPTimer ISR", "1 kHz, IRAM"), ("Encoders / sim", "quadrature or plant"),
                ("PLL estimator", "type-2, 30 Hz"), ("Safety FSM", "timeout · e-stop"),
                ("PI + feed-forward", "anti-windup"), ("PWM · H-bridge", "20 kHz LEDC")]
    body = ""
    # ESP32 card
    body += f'<rect x="24" y="64" width="676" height="452" rx="16" fill="{c["card"]}" stroke="{c["stroke"]}"/>'
    body += f'<text x="48" y="96" font-size="16" font-weight="700" fill="{c["ink"]}">ESP32-D0WD-V3 · 240 MHz dual core</text>'
    # core 1 lane
    body += f'<rect x="44" y="114" width="636" height="190" rx="12" fill="{c["rt_t"]}" fill-opacity="0.55" stroke="{c["rt"]}" stroke-opacity="0.45"/>'
    body += f'<text x="62" y="140" font-size="13" font-weight="700" fill="{c["rt"]}">CORE 1 · REAL-TIME</text>'
    body += f'<text x="232" y="140" font-size="12" fill="{c["ink2"]}">control task, priority 20, pinned · ~65 µs per 1000 µs tick</text>'
    for i, (a, b) in enumerate(rt_chain):
        col, row = i % 3, i // 3
        x, y = 62 + col * 206, 156 + row * 70
        body += pill(x, y, 186, a, b, c["rt"], c["bg"])
        if col < 2:
            body += arrow(x + 186, y + 25, x + 204, y + 25, c["rt"])
    body += (f'<path d="M 567 206 C 567 216, 567 216, 557 216 L 165 216 C 155 216, 155 216, 155 222" fill="none" '
             f'stroke="{c["rt"]}" stroke-width="1.6" marker-end="url(#ah-{c["rt"][1:]})"/>')
    # IPC band
    body += f'<rect x="44" y="314" width="636" height="34" rx="8" fill="{c["bg"]}" stroke="{c["stroke"]}" stroke-dasharray="4 4"/>'
    body += (f'<text x="362" y="336" text-anchor="middle" font-size="12" fill="{c["ink2"]}">'
             f'inbox ⇄ snapshot under a spinlock · no allocation, no logging, no blocking on core 1</text>')
    # core 0 lane
    body += f'<rect x="44" y="358" width="636" height="140" rx="12" fill="{c["net_t"]}" fill-opacity="0.55" stroke="{c["net"]}" stroke-opacity="0.45"/>'
    body += f'<text x="62" y="384" font-size="13" font-weight="700" fill="{c["net"]}">CORE 0 · NETWORK &amp; TOOLS</text>'
    body += f'<text x="268" y="384" font-size="12" fill="{c["ink2"]}">Wi-Fi, lwIP, timers and pthreads pinned here</text>'
    for i, (a, b) in enumerate([("UART console", "status · step · gains"), ("Health / OTA", "LED · rollback self-test"),
                                ("Wi-Fi + lwIP", "NVS-provisioned"), ("micro-ROS client", "rclc executor · XRCE")]):
        body += pill(62 + i * 154, 400, 142, a, b, c["net"], c["bg"], h=52)
    # link
    body += f'<text x="784" y="196" text-anchor="middle" font-size="12" font-weight="700" fill="{c["ink"]}">Wi-Fi · UDP 8888</text>'
    body += f'<text x="784" y="212" text-anchor="middle" font-size="11" fill="{c["ink2"]}">XRCE-DDS</text>'
    body += f'<text x="784" y="246" text-anchor="middle" font-size="11" fill="{c["net"]}">↑ /odom /tf /joint_states</text>'
    body += f'<text x="784" y="261" text-anchor="middle" font-size="11" fill="{c["ink2"]}">20 Hz · /diagnostics 1 Hz</text>'
    body += (f'<path d="M 666 414 C 760 414, 760 290, 866 290" fill="none" stroke="{c["net"]}" stroke-width="2" '
             f'marker-end="url(#ah-{c["net"][1:]})"/>')
    body += (f'<path d="M 866 312 C 790 312, 790 438, 672 438" fill="none" stroke="{c["pc"]}" stroke-width="2" '
             f'marker-end="url(#ah-{c["pc"][1:]})"/>')
    body += f'<text x="784" y="486" text-anchor="middle" font-size="11" fill="{c["pc"]}">↓ /cmd_vel · /estop</text>'
    # PC card
    body += f'<rect x="868" y="64" width="308" height="452" rx="16" fill="{c["card"]}" stroke="{c["stroke"]}"/>'
    body += f'<text x="890" y="96" font-size="16" font-weight="700" fill="{c["ink"]}">PC · Windows + Docker Desktop</text>'
    body += pill(890, 118, 264, "ROS 2 Jazzy graph", "DDS · domain 0", c["pc"], c["pc_t"], h=48)
    body += arrow(1022, 212, 1022, 168, c["pc"])
    body += pill(890, 214, 264, "micro-ROS agent", "container · UDP ⇄ DDS · 127.0.0.1:8889", c["pc"], c["pc_t"], h=48)
    body += arrow(1022, 280, 1022, 264, c["pc"])
    # the relay is a native process, not a container: dashed outline
    body += (f'<rect x="890" y="282" width="264" height="48" rx="10" fill="{c["bg"]}" stroke="{c["pc"]}" '
             f'stroke-opacity="0.8" stroke-dasharray="5 3"/>'
             f'<text x="1022" y="303" text-anchor="middle" font-size="13" font-weight="600" fill="{c["ink"]}">UDP relay · native</text>'
             f'<text x="1022" y="320" text-anchor="middle" font-size="11" fill="{c["ink2"]}">:8888 → localhost, past Docker\'s UDP proxy</text>')
    for i, (a, b) in enumerate([("RViz2", "+ robot_state_publisher"), ("Teleop", "teleop_twist_keyboard"),
                                ("ros2 CLI", "e2e test · hz · echo")]):
        body += pill(890, 352 + i * 54, 264, a, b, c["pc"], c["bg"], h=46)

    markers = "".join(
        f'<marker id="ah-{col[1:]}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
        f'<path d="M0,0 L10,5 L0,10 z" fill="{col}"/></marker>' for col in (c["rt"], c["net"], c["pc"]))
    svg = f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 540" width="1200" height="540" font-family="{FONT}">
  <defs>{markers}</defs>
  <rect width="1200" height="540" rx="18" fill="{c["bg"]}"/>
  <text x="24" y="40" font-size="20" font-weight="700" fill="{c["ink"]}">System architecture</text>
  <text x="250" y="40" font-size="13" fill="{c["ink2"]}">one core owns the control loop; everything that can block lives on the other</text>
  {body}
</svg>'''
    (IMG / f"architecture_{theme}.svg").write_text(svg, encoding="utf-8")


# --------------------------------------------------------------------------------------------
# Network bring-up figures (docs/data/link_measurements.json)
# --------------------------------------------------------------------------------------------
def read_link():
    return json.loads((ROOT / "data" / "link_measurements.json").read_text(encoding="utf-8"))


IDLE = {"light": "#d5dae1", "dark": "#30363d"}


def link_timeline(theme: str):
    th, d = THEMES[theme], read_link()["session_timeline"]
    dt = d["sample_s"]
    plt.rcParams.update({"font.family": "sans-serif", "svg.fonttype": "path"})
    fig, ax = plt.subplots(figsize=(9, 2.9), facecolor=th["surface"])
    style(ax, th)
    ax.grid(axis="y", visible=False)
    ax.grid(axis="x", color=th["grid"], linewidth=0.8)
    runs = d["runs"][::-1]
    for y, run in enumerate(runs):
        segs, start = [], 0  # merge consecutive samples with the same state
        st = run["states"]
        for i in range(1, len(st) + 1):
            if i == len(st) or st[i] != st[start]:
                segs.append((start * dt, (i - start) * dt, st[start]))
                start = i
        for x0, w, state in segs:
            up = state == "connected"
            ax.barh(y, w, left=x0, height=0.52, color=th["s1"] if up else IDLE[theme],
                    edgecolor=th["surface"], linewidth=2)
            if w >= (60 if not up else 30):
                ax.text(x0 + w / 2, y, "connected" if up else "waiting for agent", ha="center", va="center",
                        fontsize=9, weight="bold" if up else "normal",
                        color=(th["surface"] if theme == "dark" else th["ink"]) if up else th["ink"])
        drops = sum(1 for a, b in zip(st, st[1:]) if a == "connected" and b != "connected")
        sessions = sum(1 for a, b in zip(["waiting"] + st, st) if b == "connected" and a != "connected")
        ax.text(len(st) * dt + 3, y, f"{sessions} session{'s' * (sessions != 1)}, {drops} lost",
                va="center", fontsize=9.5, color=th["ink"], weight="bold")
    ax.set_yticks(range(len(runs)), [r["label"] for r in runs])
    ax.tick_params(axis="y", labelsize=10, colors=th["ink"])
    ax.set_xlim(0, len(runs[0]["states"]) * dt + 52)
    ax.set_xticks(range(0, len(runs[0]["states"]) * dt + 1, 30))
    ax.set_xlabel("seconds since boot   ·   robot status sampled every 10 s", color=th["ink2"], fontsize=9.5)
    fig.suptitle("ROS 2 link from boot, same Wi-Fi and PC", x=0.012, ha="left", y=0.96, color=th["ink"],
                 fontsize=13, weight="bold")
    fig.text(0.012, 0.83, "only the firmware's session handling differs · wheels stop on their own 300 ms command timeout either way",
             color=th["ink2"], fontsize=9.5)
    fig.subplots_adjust(left=0.3, right=0.985, top=0.74, bottom=0.2)
    fig.savefig(IMG / f"link_timeline_{theme}.svg", facecolor=th["surface"], metadata={"Date": None})
    plt.close(fig)


def udp_latency(theme: str):
    th, d = THEMES[theme], read_link()["udp_latency"]
    plt.rcParams.update({"font.family": "sans-serif", "svg.fonttype": "path"})
    fig, ax = plt.subplots(figsize=(9, 3.7), facecolor=th["surface"])
    style(ax, th)
    ax.grid(axis="y", visible=False)
    ax.grid(axis="x", color=th["grid"], linewidth=0.8, which="major")
    ax.set_xscale("log")
    runs = d["runs"][::-1]
    for y, r in enumerate(runs):
        lan, loc = r["lan"]["p99"], r.get("local", {}).get("p99")
        close = loc is not None and lan / loc < 1.6  # the two dots nearly coincide
        if loc is not None:
            ax.plot([loc, lan], [y, y], color=th["axis"], lw=2, zorder=1)
            ax.scatter([loc], [y], s=90, color=th["s1"], edgecolor=th["surface"], linewidth=2, zorder=3)
            if not close:
                ax.text(loc, y + 0.27, f"{loc:.0f} ms", ha="center", fontsize=9, color=th["ink"])
        ax.scatter([lan], [y], s=90, color=th["s2"], edgecolor=th["surface"], linewidth=2, zorder=3)
        if close:  # one label to the left: localhost / LAN
            ax.text(loc / 1.25, y, f"both slow: {loc:.0f} / {lan:.0f} ms", ha="right", va="center", fontsize=9,
                    color=th["ink"])
        else:
            ax.text(lan, y + 0.27, f"{lan:.0f} ms", ha="center", fontsize=9, color=th["ink"])
    ax.axvline(250, color=th["ink2"], lw=1, ls=(0, (3, 3)))
    ax.text(262, len(runs) - 0.45, "robot gives up\nat 250 ms", fontsize=8.5, color=th["ink2"], va="top")
    ax.axvline(d["native_p99_ms"], color=th["ref"], lw=1, ls=(0, (1, 2)))
    ax.text(d["native_p99_ms"] * 1.12, len(runs) - 0.45, f"native Windows\nsocket {d['native_p99_ms']} ms",
            fontsize=8.5, color=th["ink2"], va="top")
    ax.set_yticks(range(len(runs)), [r["label"] for r in runs])
    ax.tick_params(axis="y", labelsize=10, colors=th["ink"])
    ax.set_ylim(-0.6, len(runs) - 0.25)
    ax.set_xlim(0.3, 700)
    ax.set_xticks([1, 10, 100], ["1 ms", "10 ms", "100 ms"])
    ax.set_xlabel("99th-percentile UDP round trip on the PC, log scale   ·   2,000 probes per run",
                  color=th["ink2"], fontsize=9.5)
    h1 = ax.scatter([], [], s=70, color=th["s2"], label="Docker via the LAN address (robot's old path)")
    h2 = ax.scatter([], [], s=70, color=th["s1"], label="Docker via localhost (what the relay uses)")
    leg = ax.legend(handles=[h1, h2], loc="lower left", bbox_to_anchor=(-0.005, 1.0), ncol=2, frameon=False,
                    fontsize=9.5, handletextpad=0.3, columnspacing=1.4)
    for t in leg.get_texts():
        t.set_color(th["ink"])
    fig.suptitle("Docker Desktop's UDP path on Windows", x=0.012, ha="left", y=0.965, color=th["ink"],
                 fontsize=13, weight="bold")
    fig.subplots_adjust(left=0.22, right=0.985, top=0.76, bottom=0.17)
    fig.savefig(IMG / f"udp_latency_{theme}.svg", facecolor=th["surface"], metadata={"Date": None})
    plt.close(fig)


def scorecard(theme: str):
    if theme == "light":
        c = dict(bg="#ffffff", card="#f6f8fa", stroke="#d0d7de", ink="#1f2328", ink2="#59636e",
                 acc=["#257de0", "#00a884", "#6a4ce2"])
    else:
        c = dict(bg="#0d1117", card="#161b22", stroke="#30363d", ink="#e6edf3", ink2="#9198a1",
                 acc=["#4c9df0", "#2fd6a8", "#a594f9"])
    cards = read_link()["scorecard"]
    w, gap, x0 = 368, 16, 24
    body = ""
    for i, card in enumerate(cards):
        x, a = x0 + i * (w + gap), c["acc"][i]
        body += f'<rect x="{x}" y="64" width="{w}" height="232" rx="14" fill="{c["card"]}" stroke="{c["stroke"]}"/>'
        body += f'<rect x="{x}" y="64" width="{w}" height="5" rx="2.5" fill="{a}"/>'
        body += f'<text x="{x + 20}" y="100" font-size="15" font-weight="700" fill="{c["ink"]}">{i + 1} · {card["fix"]}</text>'
        body += (f'<text x="{x + 20}" y="120" font-size="11.5" fill="{c["ink2"]}" '
                 f'font-family="Consolas, Menlo, monospace">{card["where"]}</text>')
        for j, (label, before, after) in enumerate(card["metrics"]):
            y = 160 + j * 70
            body += f'<text x="{x + 20}" y="{y}" font-size="12" fill="{c["ink2"]}">{label}</text>'
            body += f'<text x="{x + 20}" y="{y + 32}" font-size="17" fill="{c["ink2"]}">{before}</text>'
            bw = 10.4 * len(before)
            body += (f'<line x1="{x + 28 + bw}" y1="{y + 26}" x2="{x + 52 + bw}" y2="{y + 26}" stroke="{a}" '
                     f'stroke-width="2.2" marker-end="url(#sc-{i})"/>')
            body += f'<text x="{x + 64 + bw}" y="{y + 33}" font-size="24" font-weight="700" fill="{c["ink"]}">{after}</text>'
    markers = "".join(f'<marker id="sc-{i}" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" '
                      f'orient="auto"><path d="M0,0 L10,5 L0,10 z" fill="{a}"/></marker>' for i, a in enumerate(c["acc"]))
    svg = f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 316" width="1200" height="316" font-family="{FONT}">
  <defs>{markers}</defs>
  <rect width="1200" height="316" rx="18" fill="{c["bg"]}"/>
  <text x="24" y="40" font-size="20" font-weight="700" fill="{c["ink"]}">Network bring-up: three fixes, measured</text>
  <text x="440" y="40" font-size="13" fill="{c["ink2"]}">same board, same router, same PC · before → after</text>
  {body}
</svg>'''
    (IMG / f"link_scorecard_{theme}.svg").write_text(svg, encoding="utf-8")


if __name__ == "__main__":
    banner()
    for theme in THEMES:
        step_response(theme)
        wake_jitter(theme)
        architecture(theme)
        link_timeline(theme)
        udp_latency(theme)
        scorecard(theme)
    print("wrote", ", ".join(sorted(p.name for p in IMG.glob("*.svg"))))
