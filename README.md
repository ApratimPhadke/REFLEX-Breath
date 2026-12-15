<p align="center">
  <img src="docs/images/hero.svg" alt="REFLEX Breath: chest and abdomen breathing traces that go flat, and the moment QNX notifies the nurse" width="100%">
</p>

<p align="center">
  <img alt="QNX OS 8.0" src="https://img.shields.io/badge/QNX%20OS-8.0-90bbff?style=for-the-badge&labelColor=0b1018">
  <img alt="Raspberry Pi 4" src="https://img.shields.io/badge/Raspberry%20Pi-4-d7a4ff?style=for-the-badge&labelColor=0b1018">
  <img alt="Loop 100 Hz" src="https://img.shields.io/badge/loop-100%20Hz-65e5bf?style=for-the-badge&labelColor=0b1018">
  <img alt="Detection to LED 6 to 26 microseconds" src="https://img.shields.io/badge/detect%E2%86%92LED-6%E2%80%9326%20%C2%B5s-f2c77c?style=for-the-badge&labelColor=0b1018">
  <img alt="C11 and Python standard library" src="https://img.shields.io/badge/C11%20%2B%20Python-no%20dependencies-9dafc2?style=for-the-badge&labelColor=0b1018">
</p>

# REFLEX Breath

**A breathing monitor that keeps hard real-time guarantees, built on QNX OS 8.0.**

Two small motion sensors ride on the chest and the abdomen. A QNX process on a Raspberry Pi 4 reads both at 100 Hz, finds every breath, and watches the two in real time. When the breathing signal goes flat, **QNX itself** raises the notification. The bedside LED is written **microseconds** after detection, and the nurse station shows it at once with the measured QNX timing attached.

There's no calibration step. Monitoring starts **0.04 s** after the monitor connects, and the breathing pattern is learned from the first three breaths while it's already watching.

---

## Highlights

|  |  |
|---|---|
| ⚡ **Microsecond alarm path** | Detection to bedside LED in **6–26 µs**, measured on the Pi. A QNX pulse wakes a dedicated notifier thread on another core, so the 100 Hz loop never waits on GPIO. |
| 🧵 **Priority-inheriting IPC** | Each loop sends one `MsgSend` request to an estimator server, which takes on the caller's priority (P30) for the reply. **Median 10 µs, p99 13 µs.** A P20 CPU burst doesn't slow the request down: it still answers in 13 µs. |
| 🫁 **Two-sensor breathing analysis** | Fuses gyro and accelerometer per board, band-passes 0.05–1 Hz, learns each board's breathing direction, and counts breaths with hysteresis. It also shows rate, time since the last breath, chest–abdomen correlation and phase angle. |
| 🔔 **Nurse station** | A separate page lists live notifications with priority, age and QNX timing, an "I'm responding" button and a full history. It plays sound and sends desktop notifications. An ntfy-style webhook is optional. |
| 💡 **Bedside LED and one-press button** | Driven through QNX's `rpi_gpio` resource manager (`/dev/gpio/msg`), **without root**. One press acknowledges. |
| 📈 **Live dashboard** | Chest and abdomen waveforms, vitals, an event timeline and a **QNX real-time panel**: request latency on a log scale against the 3 ms budget, effective priority, deadline misses and alarm-to-LED time. |
| 🧪 **Tested end to end** | C unit tests, Python tests and an automated exercise on the Pi, which passed **7/7**. Every session records a full trace and writes a replay page you can scrub through offline. |
| 📦 **Nothing installed on the Pi** | One static AArch64 binary is copied to `/tmp` over SSH for each session and removed when the session ends. On the laptop, only the Python standard library is needed. |

---

## See it

<p align="center">
  <img src="docs/images/monitoring.png" alt="Dashboard while monitoring: breathing waveforms, 11.2 breaths per minute, both sensors Good, QNX real-time panel" width="92%">
  <br><sub><b>Monitoring.</b> Chest (blue) and abdomen (violet) breathing at 11.2/min, both sensors Good, estimator requests about 10 µs at P30 (inherited).</sub>
</p>

<p align="center">
  <img src="docs/images/flat.png" alt="Dashboard after the breathing signal went flat: minor notification banner, nurse notified" width="92%">
  <br><sub><b>Breathing signal flat.</b> After 10 s without breathing movement, QNX notifies the nurse station and the bedside LED starts its slow flash.</sub>
</p>

<p align="center">
  <img src="docs/images/nurse.png" alt="Nurse station showing a FLAT notification raised by QNX with a 19 microsecond detection to LED time and the alert history" width="80%">
  <br><sub><b>Nurse station.</b> The FLAT notification from QNX, detection to bedside LED in 19 µs; the earlier one was acknowledged with the bedside button.</sub>
</p>

<sub>All three images come from a session recorded on QNX OS 8.0 on the Raspberry Pi 4, with generated breathing as input.</sub>

---

## How it works

```mermaid
flowchart LR
  subgraph PI["Raspberry Pi 4 · QNX OS 8.0"]
    direction LR
    A["IMU A · chest<br/>MPU-6500 @ 0x68"] -- I²C --> L
    B["IMU B · abdomen<br/>MPU-6500 @ 0x69"] -- I²C --> L
    L["Monitor loop · P30<br/>100 Hz · reads both IMUs<br/>fusion · breath detection"] -- "MsgSend<br/>(priority inherited)" --> E["Estimator server<br/>P14 → runs at P30"]
    E -- MsgReply --> L
    L -- "MsgSendPulse · P29<br/>(never blocks)" --> N["Notifier thread<br/>pinned to another core"]
    N -- "/dev/gpio/msg" --> LED(("Bedside LED<br/>GPIO17"))
    BTN(("Button<br/>GPIO27")) -- "read every 50 ms" --> N
  end
  L == "telemetry + alerts<br/>over one SSH pipe" ==> C["console.py<br/>laptop relay"]
  C --> D["Monitor dashboard<br/>127.0.0.1:8765"]
  C --> NS["Nurse station<br/>/nurse"]
  C -. optional .-> W["Desktop notification<br/>ntfy-style webhook"]
```

```mermaid
sequenceDiagram
  autonumber
  participant S as IMUs (chest + abdomen)
  participant M as QNX monitor loop (P30)
  participant N as QNX notifier (other core)
  participant L as Bedside LED
  participant C as Console
  participant R as Nurse station
  S->>M: 100 Hz samples over I²C
  M->>M: fuse · band-pass · detect breaths
  Note over M: 10 s with no breath and no movement<br/>→ breathing signal FLAT
  M-)N: MsgSendPulse (alert slot)
  N->>L: GPIO write (6–26 µs after detection)
  N-)C: alert JSON with QNX timing
  C->>R: FLAT · low priority · detect→LED µs
  R-->>C: "I'm responding" (optional)
  S->>M: breathing movement returns
  M-)C: clear: notification closes by itself
```

### Real-time design on QNX

| Thread | Priority | Job |
|---|---|---|
| Monitor loop | **P30** (SCHED_FIFO, pinned) | Reads both IMUs over I²C (`devctl`), fuses them, runs the breathing checks, and sends one estimator request per loop. Runs every 10 ms. |
| Estimator server | P14 resting, **inherits P30** | Answers on a private channel with `MsgReceive` / `MsgReply`. Priority inheritance means a medium-priority job can never hold up a high-priority request. |
| Notifier | P10 resting, alert pulses at **P29** | Runs on its own core. It drives the LED and reads the button through the `rpi_gpio` resource manager, and wakes on a timer pulse or an alert pulse. |
| CPU burst (test) | P20 | An optional CPU hog that shows the inherited reply still arrives on time. |

Each loop is checked against **three budgets**: 3 ms for the estimator request, 15 ms for the frame, and 35 ms between loop starts. A 50 ms send/reply timeout guards the IPC call itself.

### Signal processing

1. **Per-board fusion.** A complementary filter combines gyro and accelerometer in each sensor's own mount frame. The gyro offset is learned continuously whenever the board is still.
2. **Breathing band.** A 0.05–1 Hz band-pass keeps breathing and removes posture drift and tremor.
3. **Learned breathing direction.** Principal-component analysis over the first three clean breaths finds each board's breathing axis and the chest/abdomen polarity. Monitoring is already running while it learns.
4. **Breath detection.** A hysteresis detector runs on a size envelope that rises fast and falls slowly, with a 0.3° floor, so sensor noise on a desk never counts as a breath.
5. **Flat signal.** No completed breath, no movement and valid readings for 10 s raise one low-priority notification. It clears as soon as breathing movement returns.
6. **Coordination.** Rolling chest–abdomen correlation, plus a phase angle computed in about 3 µs (32-point box average, lag search within ±half a breath, parabolic interpolation).

---

## Measured on the Raspberry Pi 4 (QNX OS 8.0)

| What | Result |
|---|---|
| Detection → bedside LED written | **6–26 µs** across 22 alerts |
| Estimator request (`MsgSend` → reply) | **median 10 µs · p99 13 µs** |
| Effective priority of the estimator | **P30**, inherited from the caller |
| Same request during a P20 CPU burst | **13 µs** |
| Worst breathing-check evaluation in one loop | **145 µs** of the 10 ms loop |
| Deadline misses | **2 in 25,129 loops**, both the deliberately injected 6 ms delay test (one per run) |
| Flat signal → notification | **10.0 s** after the last breath, as configured |
| Connect → monitoring | **0.04 s** |
| Automated check on QNX (`exercise-notify`) | **7/7 passed** |

---

## Hardware

- Raspberry Pi 4 running **QNX OS 8.0**, reachable over SSH
- 2 × MPU-6500 / MPU-6050 breakout boards (3.3 V)
- 1 LED with a 330 Ω resistor, 1 push button, jumper wires

Wire everything **with the Pi powered off**.

| Pi header pin | IMU A · chest (0x68) | IMU B · abdomen (0x69) | Bedside |
|---|---|---|---|
| 1 · 3.3 V | VCC | VCC | |
| 6 · GND | GND | GND | |
| 3 · GPIO2 / SDA1 | SDA | SDA | |
| 5 · GPIO3 / SCL1 | SCL | SCL | |
| AD0 | to GND | to 3.3 V | |
| 11 · GPIO17 | | | LED anode, through 330 Ω |
| 9 · GND | | | LED cathode |
| 13 · GPIO27 | | | Button leg 1 (internal pull-up) |
| 14 · GND | | | Button leg 2, on a 4-leg button the leg **diagonally opposite** leg 1 |

Tape **A on the sternum** and **B on the upper abdomen**, upright, chip facing out.

---

## Quick start

**On the laptop (Ubuntu):** Python 3.10 or later, `ssh`, and a browser. Rebuilding the Pi binary needs QNX SDP 8.0, but a prebuilt binary is included.

```bash
cd REFLEX-Breath
export PI=qnxpi              # your SSH alias or user@host for the Pi (default: qnxpi)
bash breath.sh               # build if needed, start QNX monitoring, open the dashboard and nurse station
```

The dashboard opens at **http://127.0.0.1:8765** and the nurse station at **http://127.0.0.1:8765/nurse**. Monitoring is live straight away.

**Try it**

1. Breathe normally. Both waveforms move, the rate appears, and the LED blinks every 2 s.
2. Hold your breath and keep still for 10 s. QNX notifies the nurse station, and the LED switches to a slow flash.
3. Breathe again. The notification clears by itself.
4. Or press the bedside button once to acknowledge it.

Stop with **Ctrl+C**. Each session keeps its own folder under `breath/runs/` with `trace.jsonl`, `alerts.jsonl`, `report.html` and a `replay.html` you can scrub through offline.

### Commands

| Command | What it does |
|---|---|
| `bash breath.sh` | Live monitoring on QNX with both sensors, plus the dashboard and nurse station |
| `bash breath.sh synthetic` | The same on QNX with generated breathing, with buttons to simulate apnea and recovery |
| `bash breath.sh demo` | Laptop-only preview with generated breathing (no Pi needed) |
| `bash breath.sh bedside` | LED and button wiring check on the Pi |
| `bash breath.sh exercise-notify` | Automated end-to-end check on QNX |
| `bash breath.sh test` | C and Python unit tests on the laptop |
| `bash breath.sh build` | Rebuild the QNX AArch64 binary with `qcc` |

**Options (environment variables):** `PI`, `PORT` (default 8765), `BED` (bed label, default "Bed 1"), `LED_GPIO` (17), `BUTTON_GPIO` (27), `NOTIFY_URL` (ntfy-style webhook), `CPU` (core for the loop), `I2C_DEVICE` (`/dev/i2c1`), `QNX_ENV` (path to `qnxsdp-env.sh`).

---

## Project layout

```
REFLEX-Breath/
├── breath.sh                 one script to build, deploy, run and test
├── breath/
│   ├── src/monitor.c         QNX monitor: I²C, fusion, breathing checks, IPC, notifier, GPIO
│   ├── console.py            laptop relay: SSH deployment, web server, nurse alerts, replay
│   ├── web/console.html      monitor dashboard (vanilla JS + Canvas)
│   ├── web/nurse.html        nurse station
│   ├── tests/                C assertions and Python tests
│   ├── capture.py            raw sensor capture and signal analysis tools
│   ├── signalcheck.py        signal-quality helpers used by capture.py
│   ├── Makefile              laptop build and tests; `make qnx` for the Pi
│   └── build/breath-pi       prebuilt QNX OS 8.0 AArch64 binary
└── docs/images/              README images
```

## Built with

**QNX OS 8.0** and **QNX SDP 8.0** (`qcc -Vgcc_ntoaarch64le`) · C11 · native QNX message passing, pulses and timers · the `rpi_gpio` resource manager · Python 3 standard library · plain HTML, CSS and Canvas.

<sub>REFLEX Breath is a bench prototype built for the QNX hackathon. It is not a medical device.</sub>
