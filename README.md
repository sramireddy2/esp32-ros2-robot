<p align="center">
  <img src="docs/img/banner.svg" alt="Real-time drive-base controller: ESP32 firmware for a ROS 2 differential-drive robot" width="100%">
</p>

<p align="center">
  <a href="https://github.com/sramireddy2/esp32-ros2-robot/actions/workflows/ci.yml"><img alt="CI" src="https://github.com/sramireddy2/esp32-ros2-robot/actions/workflows/ci.yml/badge.svg"></a>
  <img alt="ESP-IDF 5.5" src="https://img.shields.io/badge/ESP--IDF-5.5-E7352C?style=flat-square&logo=espressif&logoColor=white">
  <img alt="FreeRTOS SMP" src="https://img.shields.io/badge/FreeRTOS-SMP-00A884?style=flat-square">
  <img alt="ROS 2 Jazzy" src="https://img.shields.io/badge/ROS%202-Jazzy-22314E?style=flat-square&logo=ros&logoColor=white">
  <img alt="micro-ROS" src="https://img.shields.io/badge/micro--ROS-XRCE--DDS-6A4CE2?style=flat-square">
  <img alt="C11" src="https://img.shields.io/badge/C-11-00599C?style=flat-square&logo=c&logoColor=white">
  <img alt="Docker toolchain" src="https://img.shields.io/badge/toolchain-Docker-2496ED?style=flat-square&logo=docker&logoColor=white">
</p>

<p align="center">
  <a href="#what-it-looks-like">What it looks like</a> ·
  <a href="#at-a-glance">At a glance</a> ·
  <a href="#architecture">Architecture</a> ·
  <a href="#results">Results</a> ·
  <a href="#engineering-notes-from-bring-up">Engineering notes</a> ·
  <a href="#quick-start">Quick start</a> ·
  <a href="#repository-layout">Layout</a>
</p>

---

This is the firmware for the motor-control board of a small two-wheeled robot. It's written in C on ESP-IDF
and FreeRTOS, and it does three jobs: it runs each wheel's speed loop 1,000 times a second, it keeps track of
where the robot is (odometry), and it refuses to move unless it's safe to. To the rest of the robot it looks like
an ordinary ROS 2 node over Wi-Fi: send it `/cmd_vel` and watch it drive in RViz from `/odom` and `/tf`.

I built it hardware-in-the-loop style, on a bare ESP32 board. Everything except the motors is real: the chip,
the timer interrupt, the scheduling across both cores, the Wi-Fi link and the ROS 2 graph. The motors are a physics
model running on the ESP32 itself, with the left and right motors deliberately mismatched so the controller has
something to fight. Real motors are one menuconfig switch away (`Robot HAL → Drive backend → TB6612FNG`); that
driver is written and built in CI.

## What it looks like

<table>
<tr>
<td width="50%"><img src="docs/img/robot_figure8.png" alt="RViz view from above: the robot model has just driven a figure eight; its odometry trail, published by the ESP32 at 20 Hz, traces two loops that close neatly back at the start"></td>
<td width="50%"><img src="docs/img/robot_closeup.png" alt="RViz close-up of the robot model mid-turn, with the body, both wheels and their coordinate frames, and the orange odometry trail behind it"></td>
</tr>
<tr>
<td><sub>A figure eight driven from the serial console (two 0.25 m loops at 0.2 m/s). Every orange arrow is an
<code>/odom</code> message from the ESP32; the loops close back on the start point because the odometry
barely drifts.</sub></td>
<td><sub>The same run, up close. The wheel frames turn because the firmware publishes the wheel angles on
<code>/joint_states</code>, and <code>robot_state_publisher</code> turns those into TF.</sub></td>
</tr>
</table>

Both images are straight RViz captures of the live system: the board on USB power, Wi-Fi to the PC, and ROS 2
in Docker.

## At a glance

<table>
<tr>
<td width="33%" valign="top">

### ⏱️ Real-time
A 1 kHz control loop on its own core, woken by a hardware timer. Even with Wi-Fi and ROS 2 traffic flowing,
every wake-up lands within **±7 µs** of schedule, with **zero missed periods**. One tick takes about 50 µs of
its 800 µs budget.

</td>
<td width="33%" valign="top">

### 🎛️ Control
A PI loop with feed-forward for back-EMF, inertia and friction, plus anti-windup and a PLL speed estimator.
Steady-state error is **0.0 %** with about 4 % overshoot, and it stays well behaved with ±20 % motor error.

</td>
<td width="33%" valign="top">

### 🛰️ ROS 2 integration
A micro-ROS node with `/cmd_vel`, `/estop`, `/odom`, `/tf`, `/joint_states` and `/diagnostics`. It syncs
its clock with the agent, reconnects on its own and uses only static memory. Tested end to end from a ROS 2 node.

</td>
</tr>
<tr>
<td valign="top">

### 🛡️ Safety
A five-state safety machine: the robot brakes if commands stop for 300 ms. The e-stop **latches** (from ROS,
the console or the BOOT button), and faults stay put until someone resets them.

</td>
<td valign="top">

### 🚀 Production habits
An A/B **OTA layout with rollback**: a new image has to pass a self-test or the board falls back. Core dumps
to flash, a task watchdog, and Wi-Fi credentials set at runtime and never kept in the repo.

</td>
<td valign="top">

### 🧪 Tested
Host **unit and closed-loop tests** run the real controller against the motor model under ASan/UBSan. There's
also an on-board smoke test, a ROS 2 end-to-end test, and CI that builds both firmware variants.

</td>
</tr>
</table>

## Architecture

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/architecture_dark.svg">
  <img alt="System architecture: core 1 runs the real-time control chain, core 0 runs Wi-Fi, micro-ROS and tools; on the PC a native UDP relay feeds the micro-ROS agent in Docker, which bridges to ROS 2" src="docs/img/architecture_light.svg" width="100%">
</picture>

**One rule shapes the whole design: nothing that can block, allocate memory or log is allowed on core 1.** The
control task never shares data structures with the network side. The two sides swap a small command *inbox*
and a status *snapshot* under a spinlock, roughly 100 bytes each way. Everything else runs on core 0: Wi-Fi,
lwIP, FreeRTOS timers, pthreads, the micro-ROS executor and the console. The control timer's interrupt is
registered from core 1, so it fires there too.

### One control tick (every 1000 µs)

| Step | What happens | Code |
|:--:|---|---|
| 1 | A hardware timer interrupt (in IRAM, on core 1) wakes the control task, which measures its own period and jitter | [base_controller.c](firmware/components/base_controller/src/base_controller.c) |
| 2 | Read the encoders, or step the on-chip DC-motor model in the simulation build | [robot_hal_hw.c](firmware/components/robot_hal/src/robot_hal_hw.c) · [dc_motor_model.c](firmware/components/control_core/src/dc_motor_model.c) |
| 3 | A type-2 PLL tracks wheel angle and speed, instead of differentiating jumpy encoder counts | [velocity_estimator.c](firmware/components/control_core/src/velocity_estimator.c) |
| 4 | Update odometry with midpoint (RK2) integration in double precision | [diff_drive.c](firmware/components/control_core/src/diff_drive.c) |
| 5 | Pick up new commands from the inbox; the safety state machine decides what's allowed | [safety_fsm.c](firmware/components/control_core/src/safety_fsm.c) |
| 6 | Limit how fast the target changes, add feed-forward, run the PI loop, set the PWM | [wheel_controller.c](firmware/components/control_core/src/wheel_controller.c) · [pid.c](firmware/components/control_core/src/pid.c) |
| 7 | Check the time budget, publish the snapshot, feed the watchdog | [base_controller.c](firmware/components/base_controller/src/base_controller.c) |

### Safety state machine

```mermaid
stateDiagram-v2
  direction LR
  [*] --> IDLE
  IDLE --> ACTIVE: /cmd_vel
  ACTIVE --> STOPPING: no command for 300 ms
  STOPPING --> ACTIVE: /cmd_vel
  STOPPING --> IDLE: wheels stopped
  IDLE --> ESTOP: e-stop
  ACTIVE --> ESTOP: e-stop
  STOPPING --> ESTOP: e-stop
  ESTOP --> IDLE: release
  ESTOP --> FAULT: release with a latched fault
  IDLE --> FAULT: deadline miss / overrun
  ACTIVE --> FAULT: deadline miss / overrun
  STOPPING --> FAULT: deadline miss / overrun
  FAULT --> ESTOP: e-stop
  FAULT --> IDLE: reset fault
  classDef idle fill:#e8f1fc,stroke:#257de0,color:#1f2328
  classDef run fill:#e6f7f2,stroke:#00a884,color:#1f2328
  classDef brake fill:#fff4e0,stroke:#f2a600,color:#1f2328
  classDef stop fill:#fdecec,stroke:#dc3c3d,color:#1f2328
  class IDLE idle
  class ACTIVE run
  class STOPPING brake
  class ESTOP,FAULT stop
```

Commands are ignored in `ESTOP` and `FAULT`. Releasing the e-stop never starts the robot moving again by
itself; it waits in `IDLE` for a fresh command.

## Results

### Control performance, recorded on the ESP32

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/step_response_dark.svg">
  <img alt="Wheel-speed step to 15 rad/s recorded on target: both wheels follow the acceleration-limited reference with about 4 percent overshoot and settle at 15 rad/s; motor voltage drops when the ramp ends" src="docs/img/step_response_light.svg" width="100%">
</picture>

| Step to 15 rad/s, recorded on the board | Left wheel | Right wheel (motor 6 % weaker) |
|---|:--:|:--:|
| Overshoot | 3.7 % | 4.3 % |
| Settling time (±2 %) | 297 ms | 317 ms |
| Steady-state error | 0.0 % | 0.0 % |
| 10–90 % rise | 193 ms (set by the 60 rad/s² acceleration limit) | 189 ms |

Raw data: [docs/data/step_response_onboard.csv](docs/data/step_response_onboard.csv). To record your own, run
`python tools/step_plot.py --port COM5`.

The host tests in [tests/host](tests/host) run the same controller code against the motor model at 1 kHz, with a
1320 tick/rev encoder:

| Scenario | Result |
|---|---|
| Unlimited step 0 → 15 rad/s, nominal motor | 5.4 % overshoot · 61 ms rise · 219 ms settle · 0.00 % error |
| Motor 20 % weaker / stronger than the controller expects | 6.3 % / 5.0 % overshoot · 0.00 % error |
| 1 rad/s (about 3 cm/s, where friction dominates) | 0.00 % error |
| Sudden load of 25 % stall torque | 10 % dip, back within ±2 % in 177 ms |
| Tracking a 60 rad/s² ramp | max error 0.58 rad/s (1.68 rad/s before inertia feed-forward) |

### Real-time behaviour under network load

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/wake_jitter_dark.svg">
  <img alt="Worst wake-up deviation of the control task under live ROS 2 traffic: 691 µs with network tasks unpinned, 145 µs with them on core 0, 7 µs once the timer interrupt also moved to core 1; 6 µs with Wi-Fi off for reference; smoke-test limit 50 µs" src="docs/img/wake_jitter_light.svg" width="100%">
</picture>

It took three fixes to get here (notes [2](#engineering-notes-from-bring-up) and
[10](#engineering-notes-from-bring-up) below). Measured with [tools/jitter_bench.py](tools/jitter_bench.py) in
three 60-second windows while the robot streamed telemetry and a ROS 2 node sent `/cmd_vel` at 20 Hz:

| Condition | Control period | RMS jitter | Missed periods |
|---|:--:|:--:|:--:|
| Wi-Fi off, for reference | 994–1006 µs | 0.23 µs | 0 |
| Wi-Fi + ROS 2 traffic (shipping configuration) | 993–1007 µs | 1.0–1.5 µs | 0 |
| Control-task execution time | about 50 µs on average, 175–239 µs worst during the smoke test | budget 800 µs | 0 overruns |

### End to end over ROS 2

| Check (`scripts/ros_e2e.sh`, run from a ROS 2 node in Docker) | Result |
|---|---|
| Drive at 0.3 m/s for exactly 2.0 s on `/cmd_vel` | 0.62–0.66 m forward · **1 mm** sideways · **0.05°** heading change (8 runs) |
| `/odom`, `/tf`, `/joint_states` rate (configured: 20 Hz) | 16–19 Hz, set by how busy the Wi-Fi link is (see [known limits](#known-limits)) |
| `/cmd_vel` delivery (best effort) | 89 of 90 messages once DDS discovery finishes |
| Agent restart or crash | the robot is back on the ROS graph within 20–30 s, with nothing done by hand |
| Link stability | one session through the final test run (three smoke tests and the drive test), 0 publish errors, clock synced |
| Memory | about 120 KB of heap free with Wi-Fi + micro-ROS running · 0.99 MB app image in a 1.875 MB OTA slot |

### The network link on a real home network

The first setup worked fine on my desk, then fell apart as soon as the board was plugged in somewhere else on
a mesh network. Three fixes, each measured before and after on the same board, router and PC (details in
[engineering notes 7–9](#engineering-notes-from-bring-up); data in
[link_measurements.json](docs/data/link_measurements.json)):

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/link_scorecard_dark.svg">
  <img alt="Before and after for three network fixes: joining the strongest mesh node cut packet loss from 21-45 % to 6 % and raised signal from -59 to -50 dBm; retrying failed setup steps took session drops from every 30 s to none in 3 minutes and connection attempts from up to 7 to 1; the UDP relay cut the 99th-percentile round trip on the PC from 165 ms to 25 ms and missed agent pings from about 33 % to 24 %" src="docs/img/link_scorecard_light.svg" width="100%">
</picture>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/link_timeline_dark.svg">
  <img alt="ROS 2 link state for 180 s after boot: rebuilding the whole session on any failure connected twice and lost both sessions; retrying the failed step connected at 40 s and stayed connected" src="docs/img/link_timeline_light.svg" width="100%">
</picture>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/udp_latency_dark.svg">
  <img alt="99th-percentile UDP round trip through Docker Desktop on Windows, log scale: via the LAN address 154, 24, 214 and 165 ms across four runs; via localhost 13 ms and 25 ms in the paired runs, and 206 ms in a run with the PC at 100 % CPU; a native Windows socket 0.46 ms; the robot gives up at 250 ms" src="docs/img/udp_latency_light.svg" width="100%">
</picture>

| UDP path on the PC (2,000 probes per run) | Median | 99th percentile | Max | Lost |
|---|---|---|---|---|
| Native Windows socket, no Docker | 0.22 ms | 0.46 ms | 3 ms | 0 % |
| Docker via the LAN address (the robot's old path), 4 runs | 2–50 ms | 24–214 ms | 97–384 ms | 0–1.8 % |
| Docker via localhost (the relay's path), 3 runs | 1.6–34 ms | 13–206 ms | 36–396 ms | 0–1.1 % |

Docker can still be slow at times (the 206 ms run had the PC at 100 % CPU), so the firmware does the rest: it
rides out gaps instead of tearing the session down.

## Engineering notes from bring-up

I found each of these by measuring on the board, then fixed it and pinned it down with a test or a check.

| | What I saw | Why it happened | What I changed | After |
|:--:|---|---|---|---|
| 1 | Rare execution spikes of 722–799 µs | Reading flash on core 0 (the OTA rollback check) makes ESP-IDF turn off the cache and **pause the other core** for up to ~1 ms. IRAM doesn't help when the whole core is stopped. | Read the OTA state once at boot, confirm a new image only while the robot is standing still, and refuse console commands that write flash while it's moving | 148 µs worst case |
| 2 | Control wake-ups up to **691 µs late** under ROS traffic | lwIP's `tcpip_thread`, the FreeRTOS timer task and pthreads have *no core affinity* by default, so the scheduler ran them on the quiet control core, and their critical sections held up the timer wake-up | Pin them to core 0 in [sdkconfig.defaults](firmware/sdkconfig.defaults) | ±145 µs, 0 missed |
| 3 | `/odom` at **6 Hz** instead of 20 | A reliable micro-ROS publish **waits for the agent's ack**: three Wi-Fi round trips per tick | Keep RELIABLE QoS (that's what most subscribers ask for), but set a zero session timeout so publishing only queues, and stop counting "not acked yet" as an error | 17–19 Hz, 0 errors |
| 4 | Healthy sessions torn down several times a minute | The link check gave up after 3 pings with a 100 ms timeout, but real round trips reach 215 ms | Longer timeout and more patience (relaxed further in 8 and 11); round-trip time and misses show up in `status` and `/diagnostics` | 1 session per run |
| 5 | Robot quietly stopped reaching the agent | After a container swap, Docker Desktop said `8888/udp` was published, but **nothing was listening** on the host | [up.ps1](scripts/up.ps1) checks the host socket and recreates the agent | fixes itself |
| 6 | Robot couldn't join a Wi-Fi network it could clearly hear | The router's name ended in an **invisible space**, and provisioning trimmed it off | Keep spaces, show quoted names in `scan`, and auto-correct names that differ only by spacing or case | connects first time |
| 7 | **21–45 % packet loss** (bursts to 100 %) to the board, while the PC's own link was clean; ROS setup failed at the first publisher | On a **mesh network** (5 access points on one channel), the ESP32's default fast scan joins the *first* node that answers, which here was a farther one at -59 dBm | Scan every channel and join the strongest signal ([net.c](firmware/components/net/src/net.c)) | -50 dBm, 6 % loss |
| 8 | Sessions dropped every ~30 s, and rebuilding one took up to 7 tries | Setting up a session takes ~20 reliable round trips with a 1 s limit each. One lost burst failed a step, and the firmware threw away the **whole** session. Docker Desktop's UDP forwarding also missed ~30 % of agent pings | Allow 3 s per setup step and retry just the failed step; keep the session through silences of up to 10 s (refined in 11; the wheels still stop on the 300 ms command timeout) ([ros_bridge.c](firmware/components/ros_bridge/src/ros_bridge.c)) | 1 session held through 33 % ping loss; drive test PASS |
| 9 | Agent round trips up to ~250 ms on a home LAN | Docker Desktop on Windows sends LAN UDP through a **user-space proxy**. A UDP echo container measured p99 154–214 ms, max 231–384 ms; the same echo as a plain Windows socket: 0.22 ms median, 3 ms max. Kernel UDP forwarding is a Mac-only Docker Desktop setting | A small native relay ([udp_relay.py](tools/udp_relay.py)) owns UDP 8888 and talks to the agent over Docker's steadier localhost path (`127.0.0.1:8889`); [up.ps1](scripts/up.ps1) starts it | echo p99 154–165 → 25 ms; drive test PASS ×2 |
| 10 | Wake-ups still up to **±105–145 µs** late under ROS traffic, ±6 µs with the radio off | ESP-IDF puts an interrupt on the core that *registers* it. `app_main` set the control timer up from core 0, so every 1 kHz wake-up was handled behind the Wi-Fi driver's interrupts and then had to hop over to core 1 | The control task starts its own timer, so the interrupt lives on core 1. `status` reports the interrupt's core and the smoke test checks it | **±7 µs**, RMS 1.0–1.5 µs; smoke-test limit tightened from ±250 to ±50 µs |
| 11 | `/odom` around 17 Hz, with 250–300 ms holes in the robot's **own** timestamps, about 14 every 30 s | The link check (`rmw_uros_ping_agent`) blocks the micro-ROS task. A ping that timed out took 250 ms and swallowed 5 telemetry ticks | Short pings that fit in the gap between two ticks and never delay one. Full-length probes start only after 2 s without an answer, and the session is dropped only after 10 of those fail in a row. Also raised the reliable output buffer from 4 to 16 MTUs, so a burst of late acks doesn't drop telemetry | link-check holes down to a couple a minute, and only while the link is bad; `/joint_states` 13 → 17 Hz after the buffer change |
| 12 | After `docker restart` (which is also what happens when the agent crashes), the robot never came back | Docker Desktop kept reporting the port as published, but the host listener on `127.0.0.1:8889` was gone | The relay spots this (Windows reports it as a connection reset) and recreates the agent container after 5 s | back on the ROS graph within ~20 s, untouched |

### Known limits

- **The telemetry crowds its own Wi-Fi link.** With the robot's ROS traffic switched off, pings to the board come
  back with 0 % loss and a 10 ms median. With 20 Hz telemetry flowing, that becomes 13–30 % loss and a 25–35 ms
  median (every packet also crosses the mesh's wireless backhaul). Some reliable messages then miss their acks
  in time, so `/odom` runs at 16–19 Hz instead of 20. I checked that the link-check pings aren't the cause: 5 or
  20 of them a second made no measurable difference. The next steps would be batching each tick's three messages
  into one packet, or a lower rate for `/joint_states`. None of this touches the 1 kHz loop.
- **The agent crashed twice during bring-up** with `fastcdr BadParamException … deserialize(bool)` (the Jazzy
  agent image). I haven't been able to reproduce it since. If it happens again, Docker restarts the agent, the
  relay repairs the port if needed (note 12), and the robot reconnects on its own.
- **Docker Desktop's UDP path on Windows** still has occasional slow spells (see the latency chart above). On
  Linux, publish the agent's port directly and skip the relay.

## Quick start

You need Windows 11, Docker Desktop and Python. Everything except the small UDP relay runs in containers.

```powershell
./scripts/test.ps1                     # host unit + closed-loop tests
./scripts/build.ps1                    # firmware in the ESP-IDF container -> dist/bin
./scripts/flash.ps1 -Port COM5         # flash with esptool (pip install esptool)
python tools/provision.py --port COM5  # Wi-Fi (2.4 GHz) + agent address, stored on the robot
./scripts/up.ps1                       # micro-ROS agent + UDP relay + RViz
./scripts/teleop.ps1                   # drive with the keyboard
```

To check everything on the board and over ROS 2:

```powershell
python tools/smoke_test.py --port COM5   # drive, arc, e-stop and timing checks over the serial console
python tools/jitter_bench.py --port COM5 # wake-up jitter in 60 s windows (run while ROS traffic flows)
docker compose --profile tools run --rm -T -v ${PWD}/scripts:/scripts:ro cli bash /scripts/ros_e2e.sh
```

The serial console (`./scripts/monitor.ps1`) works without ROS at all:

```text
diffbot> drive 0.3 0.5 3      # 0.3 m/s, 0.5 rad/s for 3 s
diffbot> status               # pose, wheel loop, jitter, Wi-Fi, ROS link, heap
diffbot> step 15 600          # record a 1 kHz step response as CSV
diffbot> load 0.05 0          # disturbance torque on the left wheel (sim)
diffbot> estop on             # or press BOOT
diffbot> scan                 # Wi-Fi networks the robot hears, names quoted
```

From the ROS 2 side: `./scripts/ros.ps1 topic hz /odom` · `./scripts/ros.ps1 topic echo /diagnostics`

## Repository layout

```text
firmware/
  main/                    app entry, status LED, OTA rollback self-test
  components/
    control_core/          pure C, no ESP-IDF: PID, PLL estimator, kinematics, safety FSM, motor model
    base_controller/       1 kHz control task, timing monitors, inbox/snapshot IPC, step traces
    robot_hal/             drive backends: on-chip simulation or TB6612FNG + quadrature encoders
    net/                   Wi-Fi station, NVS provisioning, reconnect with backoff
    ros_bridge/            micro-ROS node, agent supervision, telemetry and diagnostics
    app_console/           serial console commands
  partitions.csv           A/B OTA + core dump layout
tests/host/                unit + closed-loop tests (ASan/UBSan), built by CI
tools/                     provisioning, smoke test, jitter bench, step capture, UDP relay (Python)
scripts/                   build / flash / monitor / agent / teleop / e2e (PowerShell + bash)
ros/                       URDF, launch file, RViz config
docs/                      figures, robot images, recorded data, make_figures.py
```

`control_core` doesn't depend on ESP-IDF at all, which is what lets the exact same controller code run in the
host tests and on the chip.

## Wiring for real hardware

A TB6612FNG dual H-bridge and two gear motors with encoders:

| Signal | GPIO | | Signal | GPIO |
|---|:--:|---|---|:--:|
| STBY | 4 | | Left encoder A / B | 32 / 33 |
| Left PWMA / AIN1 / AIN2 | 25 / 21 / 22 | | Right encoder A / B | 26 / 27 |
| Right PWMB / BIN1 / BIN2 | 13 / 23 / 19 | | E-stop (BOOT button) | 0 |

The pins stay clear of strapping pins, flash pins, UART0 and the PSRAM pins on WROVER modules.

---

<sub>The charts are generated from recorded data by [docs/make_figures.py](docs/make_figures.py), use a
colorblind-checked palette, and come in light and dark versions. The robot images are RViz captures of the live
system.</sub>
