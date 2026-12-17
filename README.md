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
  <a href="#at-a-glance">At a glance</a> ·
  <a href="#architecture">Architecture</a> ·
  <a href="#results">Results</a> ·
  <a href="#engineering-notes-from-bring-up">Engineering notes</a> ·
  <a href="#quick-start">Quick start</a> ·
  <a href="#repository-layout">Layout</a>
</p>

---

Firmware for the motor-control board of a differential-drive robot, written in **C on ESP-IDF 5.5 /
FreeRTOS**. It runs a **hard-real-time 1 kHz wheel-speed loop** on one core, computes odometry, enforces
motion safety, and appears on the **ROS 2 Jazzy** graph as a normal node through **micro-ROS** over Wi-Fi:
publish `/cmd_vel`, watch the robot move in RViz from `/odom` and `/tf`.

It is developed **hardware-in-the-loop style**. Everything except the motors is real: the chip, the timer
interrupt, RTOS scheduling across two cores, the Wi-Fi link and the ROS graph. The motors are a physics model
running on the ESP32 itself, with a deliberately mismatched left/right pair. Real motors are a menuconfig
switch away (`Robot HAL → Drive backend → TB6612FNG`); that driver is written and built in CI.

## At a glance

<table>
<tr>
<td width="33%" valign="top">

### ⏱️ Real-time
1 kHz control loop on a dedicated core, woken by a hardware timer. **0.23 µs RMS** timer jitter, **0 missed
periods**, 65 µs of an 800 µs budget, with deadline and overrun monitoring that fails safe.

</td>
<td width="33%" valign="top">

### 🎛️ Control
PI with **back-EMF, inertia and friction feed-forward**, anti-windup, a PLL speed estimator and
curvature-preserving kinematics. **0.0 % steady-state error**, 4 % overshoot, robust to ±20 % motor error.

</td>
<td width="33%" valign="top">

### 🛰️ ROS 2 integration
micro-ROS node with `/cmd_vel`, `/estop`, `/odom`, `/tf`, `/joint_states` and `/diagnostics`; agent
reconnection, clock sync, static message memory. Verified end to end against a ROS 2 node.

</td>
</tr>
<tr>
<td valign="top">

### 🛡️ Safety
Five-state safety machine: dead-man timeout with controlled braking, a **latched e-stop** (ROS topic, console
or BOOT button) and faults that need an explicit reset.

</td>
<td valign="top">

### 🚀 Production habits
A/B **OTA layout with rollback** unless the new image passes a self-test, core dumps to flash, task watchdog,
Wi-Fi credentials provisioned at runtime and never stored in the repo.

</td>
<td valign="top">

### 🧪 Tested
Host **unit and closed-loop tests** of the real controller against the plant model under ASan/UBSan, an
on-target smoke test, a ROS 2 end-to-end test, and CI that builds both firmware variants.

</td>
</tr>
</table>

## Architecture

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/architecture_dark.svg">
  <img alt="System architecture: core 1 runs the real-time control chain, core 0 runs Wi-Fi, micro-ROS and tools; on the PC a native UDP relay feeds the micro-ROS agent in Docker, which bridges to ROS 2" src="docs/img/architecture_light.svg" width="100%">
</picture>

**The one rule that shapes the design:** nothing that can block, allocate or log is allowed on core 1. The
control task never shares data structures with the network side; it exchanges a small command *inbox* and a
status *snapshot* under a spinlock, copied in critical sections of about 100 bytes. Wi-Fi, lwIP, FreeRTOS timers,
pthreads, the micro-ROS executor and the console are all pinned to core 0.

### One control tick (every 1000 µs)

| Step | What happens | Code |
|:--:|---|---|
| 1 | GPTimer interrupt (IRAM) notifies the control task; period and jitter are measured | [base_controller.c](firmware/components/base_controller/src/base_controller.c) |
| 2 | Read encoders, or step the on-chip DC-motor model in the simulation build | [robot_hal_hw.c](firmware/components/robot_hal/src/robot_hal_hw.c) · [dc_motor_model.c](firmware/components/control_core/src/dc_motor_model.c) |
| 3 | Type-2 PLL tracks wheel angle and speed instead of differentiating quantised counts | [velocity_estimator.c](firmware/components/control_core/src/velocity_estimator.c) |
| 4 | Midpoint (RK2) odometry integration in double precision | [diff_drive.c](firmware/components/control_core/src/diff_drive.c) |
| 5 | Apply new commands from the inbox; the safety state machine decides what is allowed | [safety_fsm.c](firmware/components/control_core/src/safety_fsm.c) |
| 6 | Slew-limit the reference, add feed-forward, run the PI loop, drive PWM | [wheel_controller.c](firmware/components/control_core/src/wheel_controller.c) · [pid.c](firmware/components/control_core/src/pid.c) |
| 7 | Check the execution-time budget, publish the snapshot, feed the watchdog | [base_controller.c](firmware/components/base_controller/src/base_controller.c) |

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

Commands are rejected in `ESTOP` and `FAULT`. Releasing the e-stop never resumes motion by itself: the robot
waits in `IDLE` for a fresh command.

## Results

### Control performance, recorded on the ESP32

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/step_response_dark.svg">
  <img alt="Wheel-speed step to 15 rad/s recorded on target: both wheels follow the acceleration-limited reference with about 4 percent overshoot and settle at 15 rad/s; motor voltage drops when the ramp ends" src="docs/img/step_response_light.svg" width="100%">
</picture>

| Metric (step to 15 rad/s, on target) | Left wheel | Right wheel (motor 6 % weaker) |
|---|:--:|:--:|
| Overshoot | 3.7 % | 4.3 % |
| Settling time (±2 %) | 297 ms | 317 ms |
| Steady-state error | 0.0 % | 0.0 % |
| 10–90 % rise | 193 ms (set by the 60 rad/s² acceleration limit) | 189 ms |

Raw data: [docs/data/step_response_onboard.csv](docs/data/step_response_onboard.csv) · regenerate with
`python tools/step_plot.py --port COM5`.

Host closed-loop tests ([tests/host](tests/host)) run the same controller against the plant model at 1 kHz with a
1320 tick/rev quantised encoder:

| Scenario | Result |
|---|---|
| Unlimited step 0 → 15 rad/s, nominal motor | 5.4 % overshoot · 61 ms rise · 219 ms settle · 0.00 % error |
| Motor 20 % weaker / stronger than the feed-forward model | 6.3 % / 5.0 % overshoot · 0.00 % error |
| 1 rad/s (≈ 3 cm/s, friction-dominated) | 0.00 % error |
| Load step of 25 % stall torque | 10 % dip, back within ±2 % in 177 ms |
| 60 rad/s² ramp tracking | max error 0.58 rad/s (1.68 rad/s before inertia feed-forward) |

### Real-time behaviour under network load

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/wake_jitter_dark.svg">
  <img alt="Worst wake-up deviation of the control task: 6 µs with Wi-Fi off, 46 µs with Wi-Fi idle, 691 µs with ROS traffic before the task-affinity fix, 145 µs after it; smoke-test limit 250 µs" src="docs/img/wake_jitter_light.svg" width="100%">
</picture>

| Condition | Control period | RMS jitter | Missed periods |
|---|:--:|:--:|:--:|
| Wi-Fi not associated | 994–1006 µs | 0.23 µs | 0 |
| Wi-Fi up, idle | 954–1046 µs | 1.05 µs | 0 |
| Live ROS 2 traffic (shipping configuration) | 903–1098 µs | 3.2 µs | 0 |
| Control-task execution time | 60–70 µs average · 265 µs worst | budget 800 µs | 0 overruns |

### End to end over ROS 2

| Check (`scripts/ros_e2e.sh`, from a ROS 2 node in Docker) | Result |
|---|---|
| Drive 0.3 m/s for exactly 2.0 s on `/cmd_vel` | 0.62–0.66 m forward · **1 mm** sideways · **0.05°** heading change (6 runs) |
| `/odom`, `/tf`, `/joint_states` rate | 14–19 Hz (configured 20 Hz) over Wi-Fi and Docker Desktop, depending on Wi-Fi loss |
| `/cmd_vel` delivery (best effort) | 89 of 90 messages once DDS discovery completes |
| Agent round trip | 10–80 ms typical, ~200 ms worst |
| Link stability | one session for the whole run, 0 publish errors, clock synced |
| Free heap with Wi-Fi + micro-ROS | ~130 KB · app image 957 KB of a 1.875 MB OTA slot |

### Network link on a real home network

The first board-only setup worked on the bench, then broke the moment the board was re-plugged elsewhere on a
mesh network. Three fixes, each measured before and after on the same board, router and PC
(details in [engineering notes 7–9](#engineering-notes-from-bring-up); data in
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
| Docker via the LAN address (robot's old path), 4 runs | 2–50 ms | 24–214 ms | 97–384 ms | 0–1.8 % |
| Docker via localhost (the relay's path), 3 runs | 1.6–34 ms | 13–206 ms | 36–396 ms | 0–1.1 % |

Docker is still slow sometimes (the 206 ms run had the PC at 100 % CPU), so the firmware fix carries the rest:
the session survives gaps instead of being rebuilt.

## Engineering notes from bring-up

Every one of these was found by **measuring on the board**, then fixed and pinned down with a test.

| | Symptom (measured) | Root cause | Fix | After |
|:--:|---|---|---|---|
| 1 | Rare 722–799 µs execution spikes | Reading flash on core 0 (the OTA rollback check) makes ESP-IDF disable the cache and **park the other core** for up to ~1 ms. IRAM can't help: the whole core stops. | Read OTA state once at boot; confirm the image only while stationary; refuse flash-writing console commands while moving | 148 µs worst case |
| 2 | Control wake-up up to **691 µs late** under ROS traffic | lwIP's `tcpip_thread`, the FreeRTOS timer task and pthreads default to *no affinity*, so the scheduler ran them on the idle control core, where their critical sections blocked the timer wake-up | Pin them to core 0 in [sdkconfig.defaults](firmware/sdkconfig.defaults) | ±145 µs, 0 missed |
| 3 | `/odom` at **6 Hz** instead of 20 | A reliable micro-ROS publish **blocks until the agent acks**: three Wi-Fi round trips per tick | Keep RELIABLE QoS for default subscribers, set a zero session timeout so publishing only queues; don't count "not yet acked" as an error | 17–19 Hz, 0 errors |
| 4 | Healthy sessions torn down several times a minute | Link check: 100 ms ping timeout, 3 misses. Measured round trips reach 215 ms | 250 ms timeout, 5 consecutive misses (relaxed further in 8); RTT and misses exported to `status` and `/diagnostics` | 1 session per run |
| 5 | Robot silently stopped reaching the agent | After a container swap, Docker Desktop reported `8888/udp` as published with **no host socket** listening | [up.ps1](scripts/up.ps1) checks the host socket and recreates the agent | self-healing |
| 6 | Robot couldn't find the Wi-Fi network it could hear | The router's name had an **invisible trailing space**; provisioning trimmed it | Keep spaces, show quoted names in `scan`, auto-correct names that differ only by spacing or case | connects first time |
| 7 | **21–45 % packet loss** (bursts to 100 %) to the board while the PC's own link was clean; ROS setup failed at the first publisher | On a **mesh network** (5 access points on one channel) the ESP32's default fast scan joins the *first* node that answers, here a farther one at -59 dBm | Scan all channels and join by signal strength ([net.c](firmware/components/net/src/net.c)) | -50 dBm, 6 % loss |
| 8 | Sessions lost every ~30 s; rebuilding one took up to 7 attempts | Setup is ~20 reliable round trips with a 1 s limit each. One lost burst failed a step and the firmware discarded the **whole** session. Docker Desktop's UDP forwarding on Windows also misses ~30 % of agent pings | 3 s per setup step and retry a failed step inside the same session; keep the session until the agent is silent for 10 s (the wheels still stop on the 300 ms command timeout) ([ros_bridge.c](firmware/components/ros_bridge/src/ros_bridge.c)) | 1 session held through 33 % ping loss; drive test PASS |
| 9 | Agent round trips up to ~250 ms on a LAN | Docker Desktop on Windows passes LAN UDP through a **user-space proxy**. A UDP echo container measured p99 154–214 ms, max 231–384 ms; the same echo as a native Windows socket: 0.22 ms median, 3 ms max. Kernel UDP forwarding is a Mac-only Docker Desktop setting | A native relay ([udp_relay.py](tools/udp_relay.py)) owns UDP 8888 and reaches the agent over Docker's steadier localhost path (`127.0.0.1:8889`); started by [up.ps1](scripts/up.ps1) | echo p99 154–165 → 25 ms; drive test PASS ×2 |

**Known limits.** Under Wi-Fi traffic, core 1's wake-up still varies by up to ±150 µs (±6 µs with the radio
idle), most likely flash-bus or kernel-lock contention from the Wi-Fi driver on core 0; tracing it is next. It has
no measurable effect on a 1 kHz velocity loop, and the smoke test fails above ±250 µs. About a quarter of agent pings
go unanswered within 250 ms on this home network (Wi-Fi, plus Docker's internal hop); the robot keeps its session
until the agent is silent for 10 s, and the wheels stop on the 300 ms command timeout regardless. The micro-ROS agent (Jazzy image) aborted
twice during bring-up on `fastcdr BadParamException … deserialize(bool)`. It hasn't been reproduced since; Docker
restarts it and the robot reconnects on its own.

## Quick start

Windows 11 + Docker Desktop + Python; everything except a small UDP relay runs in containers.

```powershell
./scripts/test.ps1                     # host unit + closed-loop tests
./scripts/build.ps1                    # firmware in the ESP-IDF container -> dist/bin
./scripts/flash.ps1 -Port COM5         # flash with esptool (pip install esptool)
python tools/provision.py --port COM5  # Wi-Fi (2.4 GHz) + agent address, stored on the robot
./scripts/up.ps1                       # micro-ROS agent + UDP relay + RViz
./scripts/teleop.ps1                   # drive with the keyboard
```

Verify on the board and over ROS 2:

```powershell
python tools/smoke_test.py --port COM5   # drive, arc, e-stop, timing checks over the serial console
docker compose --profile tools run --rm -T -v ${PWD}/scripts:/scripts:ro cli bash /scripts/ros_e2e.sh
```

Serial console (`./scripts/monitor.ps1`), no ROS needed:

```text
diffbot> drive 0.3 0.5 3      # 0.3 m/s, 0.5 rad/s for 3 s
diffbot> status               # pose, wheel loop, jitter, Wi-Fi, ROS link, heap
diffbot> step 15 600          # record a 1 kHz step response as CSV
diffbot> load 0.05 0          # disturbance torque on the left wheel (sim)
diffbot> estop on             # or press BOOT
diffbot> scan                 # Wi-Fi networks the robot hears, names quoted
```

ROS 2 CLI: `./scripts/ros.ps1 topic hz /odom` · `./scripts/ros.ps1 topic echo /diagnostics`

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
tools/                     provisioning, smoke test, step-response capture (Python)
scripts/                   build / flash / monitor / agent / teleop / e2e (PowerShell + bash)
ros/                       URDF, launch file, RViz config
docs/                      figures, recorded data, make_figures.py
```

`control_core` has no ESP-IDF dependency, which is what lets the same controller code run in the host tests and
on the chip.

## Wiring for real hardware

TB6612FNG dual H-bridge + two encoder gear motors:

| Signal | GPIO | | Signal | GPIO |
|---|:--:|---|---|:--:|
| STBY | 4 | | Left encoder A / B | 32 / 33 |
| Left PWMA / AIN1 / AIN2 | 25 / 21 / 22 | | Right encoder A / B | 26 / 27 |
| Right PWMB / BIN1 / BIN2 | 13 / 23 / 19 | | E-stop (BOOT button) | 0 |

Pins avoid strapping pins, flash pins, UART0 and the PSRAM pins of WROVER modules.

## Roadmap

- [ ] Trace the remaining Wi-Fi-induced wake-up jitter (ESP-IDF app trace / SystemView)
- [ ] Real motors: TB6612FNG + encoder gear motors (driver written, built in CI)
- [ ] HTTPS OTA client (partition layout and rollback self-test already in place)
- [ ] ROS 2 parameters for gains and limits (currently the console `gains` command)
- [ ] IMU (MPU-6050) fused into the odometry heading
- [ ] Gazebo plant instead of the on-target model, with encoder ticks streamed back to the ESP32

---

<sub>Figures are generated from recorded data by [docs/make_figures.py](docs/make_figures.py). Charts follow a
colorblind-validated palette and ship in light and dark variants.</sub>
