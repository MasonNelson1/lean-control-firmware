# LEAN Control System Reference

**What this is:** a complete description of the LEAN wheelchair's control system as it stands on `main` (merged from `charles/dev-setup` on 2026-12-07; firmware as of commit `fe9a681`). It covers the lean sensing, the command pipeline from seat to wheels, every guard and compensation, the mode state machine, the settings system, telemetry, the VESC/CAN layer, the hardware, the ESP32 remote, the laptop tooling, the tests and the build.

**How it was written:** from the code, not the older docs. Where a comment, a doc or `WHERE-WE-ARE.md` disagrees with the code, this file describes the code and lists the disagreement. All paths are relative to `wheelchair-firmware/` unless they start with `../`. Line numbers are for `fe9a681` and will drift.

**What it is not:** a tuning log. Why each number is what it is lives in the code comments (they are long and dated on purpose), in `../experiments/README.md` (E1-E17) and in `WHERE-WE-ARE.md`. This file explains the mechanism and points to those sources.

---

## Contents

1. [Known issues: read these first](#1-known-issues-read-these-first)
2. [System overview](#2-system-overview)
3. [The main loop and its timing](#3-the-main-loop-and-its-timing)
4. [Lean sensing: seat plate to centre of pressure](#4-lean-sensing-seat-plate-to-centre-of-pressure)
5. [Calibration](#5-calibration)
6. [From centre of pressure to a lean command](#6-from-centre-of-pressure-to-a-lean-command)
7. [Rider-motion compensation (braking, launch, turn)](#7-rider-motion-compensation-braking-launch-turn)
8. [From lean command to wheel RPM: `setMotorPower()`](#8-from-lean-command-to-wheel-rpm-setmotorpower)
9. [Fault checks and the safety brake](#9-fault-checks-and-the-safety-brake)
10. [Worked numbers](#10-worked-numbers)
11. [Settings system](#settings-system)
12. [Mode state machine](#mode-state-machine)
13. [Telemetry](#telemetry)
14. [Bench test](#bench-test-srcbench_testh)
15. [VESC / CAN layer](#vesc--can-layer)
16. [Hardware and I/O](#hardware-and-io)
17. [ESP32 remote](#esp32-handheld-remote-and-the-remote-drive-mode)
18. [Laptop tooling](#laptop-tooling-wheelchair-firmwaretools)
19. [Tests](#tests)
20. [Build](#build)
21. [Source map](#source-map)

---

## 1. Known issues: read these first

These came out of reading the whole system end to end. The first five change how the chair behaves or what survives a power cycle; fix them before trusting a test result that depends on them. Each one is explained in full in its own section further down.

| # | Issue | Effect | Where | Fix |
|---|---|---|---|---|
| 1 | **A reach calibration is not saved to the main EEPROM bank.** `finishReachCalibration()` writes settings 92-95 with `Field::update()`, which does not mark the bank dirty. `Persistence::save()` then returns `true` without writing (`config/Persistence.cpp:95`), and the log still says `mainOk=1`. | With no active profile (true on the replacement Teensy unless a profile was uploaded), **every hold calibration is lost at power-off**. The first-boot seed has the same problem. A later Bluetooth settings change does mark the bank dirty and saves everything in RAM, which hides the bug when it happens. | `driveModes/LeanDriveMode.cpp:698-708`, `main.cpp:376-394`, `main.cpp:629-642` | Call `settings::persistence.refreshDirty()` at the top of `saveSettingsToActiveProfile()`. One line. Behaviour change, so flag it before flashing. |
| 2 | **Settings writes are accepted in LEAN, including Save, Revert, Defaults and ProfileMove.** | An explicit Save mid-ride stalls the loop for up to ~121 ms. Revert or Defaults mid-ride snaps every live-tuning field (112, 113, 120-134) back to its code default at once, and 1 s later that overwrites the live tuning store. | `main.cpp:1383` | Allow only `Set` (and `Read`) in LEAN; keep Save/Revert/Defaults/Profile* DISARM-only. |
| 3 | **The seeded empty-plate values look like the pre-2026-12-01 channel order.** The seed is F/B/L/R = 391/406/427/400; the code defaults (current wiring) are 427/391/406/400. | If channel F really sits near 427 empty, the 36-count gap exceeds `EmptyMaxShift = 30` and the automatic empty-seat zero is refused for good. Every corner baseline is then up to 36 counts off. | `main.cpp:635-638`, `driveModes/lean_layout.h:83-86`, `:240` | Check an empty-seat `DBG R` and `DBG CORNER ... auto=` on the chair. If `auto=0` persists, set 100-103 to the empty readings. |
| 4 | **Sticky fall-back of the regen limit.** Since 2026-12-15 each VESC is sent 7.5 A directly at its first read after every Teensy boot, in any mode (before that: 3 A first, then 7.5 A only in DISARM, with a 20 s button hold at power-on). Any VESC silence over 500 ms, or a failed read-back, drops the limit to 3 A until someone raises it by hand (3 → 5.5 → 7.5). | A rider after a fall-back rides with 3 A of regen per side: weak, chattering stops (E17). Nothing on the chair shows it. The power-on case is closed: the raise no longer waits for DISARM, so arming early no longer leaves the rider at 3 A (Mason rode 16.5 minutes of the 12/08 game at 3 A, E18). | `regen_limit.h`, `main.cpp` `updateRegen` | Done for power-on (controller starts at the baseline). Still open: flash the LEDs while the limit is below the baseline (on the to-build list in `WHERE-WE-ARE.md`). |
| 5 | **Holding DISARM for 0.5 s enters ASSIST from any mode, LEAN included.** ASSIST pushes in whatever direction the wheels are rolling, in pulses of up to 25 A, with no speed cap and no check that the rider is pushing. | A rider who holds the stop button gets about 0.5 s of free-wheel, then powered assist. Only a 1 Hz DISARM LED blink shows it. | `ModeStateMachine.cpp`, `driveModes/PushAssist.h` | Only allow the DISARM-hold into ASSIST from DISARM itself, with the wheels still. |
| 6 | The gyro yaw rate is described as "LOG ONLY" in `gyro_yaw.h:3-4` and `main.cpp:169-172`, but it feeds the turn lean compensation (setting 125) whenever a fresh reading exists. | Turning `VESC_IMU_SLIP_LOG` off changes how the chair turns, despite the comment saying nothing changes. | `main.cpp:1099-1113` | Fix the comments. |
| 7 | The safety brake cannot fire today. `SENSOR_FAULTS_LOG_ONLY = true` turns the rail, CoP-jump and seat-empty disarms into `would-disarm` log lines. | Intended for now ("no safety shut-offs yet"), but the brake and its LED path are untested on the chair. | `drive_constants.h:189`, `main.cpp:927-966`, `:1014-1035`, `:1150-1177` | When false positives reach zero, turn one check on at a time. |
| 8 | **Settings storage is full:** a saved profile uses 408 of 415 bytes. | No new persistent float fits. That is why 112, 113 and 120-134 live in the separate "live tuning store". | `config/Persistence.h` | Retire setting 36 (lean turn mixing, no effect on the corner layout) and 80-85 (transition PID, never used): 77 bytes back. |
| 9 | With a profile pending on the profile knob, the LEAN button does nothing until a profile is confirmed (2 s LEAN hold in DISARM). | A knob nudged by accident, or knob noise, looks like a dead LEAN button. | `ModeStateMachine.cpp:71`, `:91`; `main.cpp:877` | Clear the pending profile after a timeout, or let LEAN through and drop the pending profile. |
| 10 | Many comments and docs carry old values: −3 A regen in VESC flash (it is −8.5 A), `s_pid_min_erpm` 300 (150), `s_pid_kp` 0.006 (0.012), `l_current_min` −20 A (−24 A), STATUS_5 at 5 Hz (50 Hz), IMU at 50 Hz (20 Hz), track width "unmeasured 0.60 m" (measured 0.94 m), defaults for 70/97/124 in the long comments of `drive_constants.h`, and most of `docs/CONFIGURATION.md`. | Misleads whoever tunes next. | listed per section below | Sweep the comments in one commit. |

`WHERE-WE-ARE.md` is also behind the code in two places: it says settings writes in LEAN are refused (they have been accepted since 2026-12-05), and it lists 0.07 s / 0.1 / 0.5 as the defaults for settings 70 / 97 / 124 (the code says 0.15 / 0.2 / 0.75).

---

## 2. System overview

### 2.1 What the chair does

LEAN is a powered wheelchair for wheelchair basketball (ME487 capstone, Boise State). The rider drives hands-free by moving the upper body. Four force sensors under a rigid seat plate measure where the rider's weight sits. A Teensy 4.1 turns that into two wheel-speed commands, and two VESC 6 motor controllers drive the wheels through ~14.5:1 gearboxes. The rider, Parker, is paralysed from the waist down, so every lean is an upper-body lean and the rider cannot brace with the legs. That fact drives most of the compensation logic in §7.

The goal the tuning is chasing: "the chair should feel like an extension of the body, one to one with the lean". Very fast across the court, fine control at low speed under the hoop.

Design requirements the control system answers to (`../docs/HANDOFF.md`):

| Req. | Requirement |
|---|---|
| B | On any fault or e-stop: safe state within 0.10 s, wheel speed < 5% within 0.50 s |
| I | All propulsion and steering from torso lean alone |
| J | Calibrate for a rider in ≤ 5 min |
| K | Respond to a lean within 0.10 s of the threshold crossing |
| F/G/H | Acceleration ≥ 2.85 m/s², top speed ≥ 11 mph, turn rate ≥ 200°/s |

### 2.2 Block diagram

```
 Seat plate: 4 force sensors (one per corner)
   │  MCP6004 transimpedance front-end, RC filter
   ▼
 Teensy 4.1 ADC (12-bit, 4x hardware averaging)  ◄── buttons LEAN / REMOTE / DISARM / CAL (interrupts)
   │                                              ◄── SPEED knob (A0), profile knob (A1)
   │  median of 3 control ticks per channel
   ▼
 LeanDriveMode: empty-plate subtraction → centre of pressure (inches)
   │  − braking shift + launch shift (y), + turn shift (x)       ◄── wheel speeds, VESC gyros (§7)
   │  neutral zone + reach → speed, turn in [−1, 1]
   │  response curves, turn authority, reverse steer, braking turn fade
   ▼
 setMotorPower(): fractions × MAX_SPEED → wheel RPM targets
   │  leantargets::shape (carry, pivot allowance, pivot drift, spin boost, cap)
   │  forward smoother (RPMSetpointPID × 2)  +  turn smoother (TurnSmoother)
   │  clamp mean to measured ± 50 RPM, clamp to speed cap
   │  pivot lead limit → outside-wheel hold → stop-band guard → hold brake
   ▼
 CAN 500 kbit/s, extended IDs
   ├── VESC ID 2  (left)   SET_RPM (ERPM) or SET_CURRENT_BRAKE   ──► BLDC motor ─► gearbox ─► left wheel
   └── VESC ID 26 (right)  same; m_invert_direction = 1           ──► BLDC motor ─► gearbox ─► right wheel
        │ STATUS_1/4/5 at 50 Hz, GET_VALUES, GET_MCCONF, IMU replies
        ▼
 Feedback: wheel RPM, currents, battery voltage, faults, IMU

 Serial1 115200 ◄──► HC-06 Bluetooth "LEANReciever" (classic SPP, PIN 8976)
   ├── out: 20 Hz CSV + DBG lines (telemetry), COBS config replies
   └── in:  COBS config requests (settings, VESC writes) OR ESP32 remote drive packets (one client at a time)
 USB Serial: the same text telemetry, plus a CSV header
```

### 2.3 Hardware in one table

| Part | What | Notes |
|---|---|---|
| Main controller | Teensy 4.1 (600 MHz Cortex-M7) on the LEAN controller PCB | Replaced 2026-12-05 after its 5 V input shorted; the new one was seeded with the old one's saved settings (§11, first-boot seeding) |
| Seat sensing | 4 force sensors, corner layout, MCP6004 transimpedance amps (RF 47 kΩ ‖ 1 nF, VB ≈ 0.3 V), 1 kΩ + 10 nF RC into the ADC | An unloaded amplifier reads ≈ 372 counts |
| Motor controllers | 2 × VESC 6 (hardware `60_MK6`, firmware 6.06), CAN IDs 2 (left) and 26 (right) | Speed loop runs on the VESC (`s_pid_kp` 0.012, `s_pid_ki` 0.006, `s_pid_min_erpm` 150) |
| Motors | BLDC with Hall sensors, 4 pole pairs (`../docs/HANDOFF.md` lists 36 V 450 W; the pack is 16s ≈ 53 V) | No motor thermistor; the only temperature is the VESC MOSFET temperature |
| Gearing | 14.5454:1 | 1 wheel RPM = 58.18 ERPM |
| Wheels | 24 in, circumference 74.75 in = 1.899 m | Track width 0.94 m (measured 2026-12-05) |
| Battery | Bioenno BLF-4830A, LiFePO4 16s, ≈ 53 V | Its protection board trips on charge over-current, hence the regen limit (§15) |
| Bluetooth | HC-06, name "LEANReciever", PIN 8976 | Pair the classic (not BLE) entry to get a COM port |
| E-stop | Circuit breaker on battery + | Independent of all firmware |

### 2.4 Code layout

| Path | Role |
|---|---|
| `src/main.cpp` | `setup()`/`loop()`, the drive tick, `setMotorPower()`, the safety brake, settings save/tuning store/seed, telemetry schedule, regen and VESC-write glue |
| `src/driveModes/LeanDriveMode.*` | Sensor sampling, calibration, centre of pressure, the lean command |
| `src/driveModes/lean_layout.*` | Pure lean math: layouts, CoP, neutral zone, reach, response curves, empty-plate tracker |
| `src/lean_wheel_targets.h` | Wheel-target shaping in LEAN: carry, pivot allowance and drift, spin boost, cap; pivot lead limit; turn smoother |
| `src/rpm_setpoint_pid.h` | The forward command smoother (`RPMSetpointPID`) |
| `src/brake_lean_comp.h` | Acceleration estimate, braking/launch/turn lean compensation, braking turn fade |
| `src/turn_brake_hold.h` | Outside-wheel hold while slowing in a turn |
| `src/stop_band_guard.h` | Stop-band guard and hold-brake current |
| `src/gyro_yaw.h` | Yaw rate from the VESCs' IMUs |
| `src/ModeStateMachine.*`, `src/Mode.h`, `src/button_guard.h` | Modes, buttons, seat latch, profile confirmation |
| `src/driveModes/{Remote,Assist,Disarm}DriveMode.*`, `PushAssist.h` | The other drive modes |
| `src/drive_constants.h`, `src/common.h`, `src/drive_knobs.h` | Constants with their history, pins, knob decoding |
| `src/config/*` | Settings registry, EEPROM persistence and profiles, binary config protocol, the chair's setting declarations |
| `src/telemetry/*` | CSV frame, 20 Hz cadence, Bluetooth back-pressure |
| `src/vesc_*.h`, `src/regen_limit.h` | CAN framing, status decode, request/reply, health monitor, config writes, regen limit controller |
| `src/bench_test.h` | Wheels-off bench routine |
| `tools/` | Laptop tools: flash, tap, status, config, VESC config, reports |
| `debugViewer/` | Web dashboard (Web Serial / Python bridge) |
| `tests/native/` | Host-side C++ tests of the pure logic |

---

## 3. The main loop and its timing

### 3.1 `setup()` (`main.cpp:586-693`)

In order:

1. USB `Serial` and `Serial1` (HC-06) at 115200 baud. `Serial1` gets a 1024-byte TX buffer and a 256-byte RX buffer. The TX buffer is sized so the largest 20 Hz telemetry tick (≈ 500 bytes) fits. The RX buffer is sized so a ≈ 106-byte VESC patch request survives a slow loop.
2. PacketSerial on `Serial1`. Decoded packets go to the config protocol first, else to the remote (`onBluetoothPacket`, `main.cpp:330-336`).
3. LEDs. If the build stamp in the last 4 EEPROM bytes differs from this build's, the four mode LEDs chase three times and the stamp is stored (`newFirmwareSignal`, `main.cpp:563-584`). That is how riders see that an upload took.
4. `settings::persistence.load()`, then the **one-time first-boot seed** if EEPROM byte `StorageSize + 1` is not `0xA5` (§11).
5. `loadTuning()`: the live tuning store (RAM-only settings that should still survive restarts; §11).
6. Mode state machine starts in the "Startup drive mode" setting (default DISARM).
7. `applyRuntimeSettings()`: `LINEAR_TO_RPM`, VESC IDs, response-curve exponents, smoother tuning.
8. ADC: 12-bit, 4-sample hardware averaging. The knobs are read once. If the profile knob is on a valid position, that profile is activated.
9. Buttons: `INPUT_PULLUP`. A line already LOW at power-on counts as held, not pressed. CHANGE interrupts on all four lines.
10. CAN: `vescBegin()` (500 kbit/s), then 200 ms delay.

### 3.2 `loop()` (`main.cpp:1685-1795`)

`loop()` runs as fast as it can (tens of kHz when idle). Everything time-critical is rate-limited inside it.

| Step | What | Rate |
|---|---|---|
| Live tuning store save | 1 s after the last change, in DISARM or in LEAN with both wheels < 3 RPM | event |
| Profile auto-save | 2 s after the last persistent change, DISARM only | event |
| `DBG BOOT stamp=… new=… up=…` | Which firmware is running | 5 s |
| `updateKnobs()` | Speed and profile knobs | 20 ms |
| `updateModeInputs()` | Button qualification, CAL hold, mode state machine, profile activation | every loop |
| `packetSerial.update()` | Bluetooth RX: config requests and remote packets | every loop |
| CAN read | Up to 32 frames per loop: status decode, probe/monitor/patch/regen replies | every loop |
| `updateGyroYaw()` | New IMU replies into the yaw estimators | every loop |
| VESC jobs | Fault flush, bench lines, applier (retired), `updateRegen()`, Bluetooth VESC patcher, monitor/IMU polls | every loop |
| **`updateDrive()`** | **The control tick** (§3.3) | **every `controlPeriod` ms (setting 42, default 5 ms = 200 Hz)** |
| `updateModeLEDs()`, `updateProfileLED()` | LEDs | every loop |
| `replyToConfiguration()` | One pending config reply, if the TX buffer has room | every loop |
| `publishTelemetry()` | 20 Hz telemetry tick with a 20-slot schedule for the 1 Hz lines | 50 ms |

### 3.3 The control tick: `updateDrive()` (`main.cpp:995-1243`)

1. Return unless `controlPeriod` ms have passed since the last tick. `dt` for every smoother is the **nominal** period (`period / 1000`), not the measured gap. A loop stalled by an EEPROM save still advances the smoothers by one nominal step (known; `../README.md` item 6).
2. Take any calibration request from the state machine.
3. If the current mode needs the seat (LEAN, ASSIST), sample the four sensors (§4).
4. Rail check: a raw reading ≤ 340 or ≥ 4000 in LEAN. Today this only logs `would-disarm why=rail` (§9).
5. `applySeatedLatch()`: seat-empty handling (logs only today) and mode transition side effects.
6. Bench-test tick (DISARM only).
7. If a calibration was requested in LEAN with the rider seated: zero current to both VESCs, reset both smoothers, start the calibration (§5).
8. While a calibration is active: keep sampling, send zero current, skip everything below. On release after a reach calibration: request DISARM and save the reach.
9. **Compensation inputs**, every tick (§7): braking shift, brake level, launch shift, lateral (turn) shift, forward lean in inches for the pivot drift, lean filter alpha.
10. **Targets by mode:**
    - LEAN: set the turn reference scale (0.75), reverse-steer factor and rolling fraction from the measured wheel speeds, then `getTargetsFromSample()` (§6). Then the CoP-jump check (§9).
    - REMOTE: `remoteMode.getTargets()`.
    - DISARM: zero.
    - ASSIST: `assistMode.loop()` with the measured wheel RPMs → boost currents.
11. **Send:**
    - DISARM with a bench command: the bench command to both wheels.
    - LEAN or REMOTE: `setMotorPower(left, right, dt, knobCapsOnly = (mode == LEAN))` (§8).
    - DISARM with the safety brake latched: brake current 15 A per wheel while moving, 5 A once both wheels are under 3 RPM.
    - DISARM otherwise: zero current (wheels free).
    - ASSIST: the boost currents as `SET_CURRENT`.
12. If no RPM command went out this tick, reset the stop-band guards.

**Every control tick sends a command to both VESCs in every mode.** The VESCs are configured with a 250 ms timeout and a 5 A timeout brake current, so a Teensy that stops sending brings the wheels to a gentle brake on its own (§15).

---

## 4. Lean sensing: seat plate to centre of pressure

### 4.1 Sensor layout

Two layouts exist; the setting "Sensor layout" (90) picks one. **CORNER is the default and the only one in use since 2026-11-22.** PLUS is the original one-sensor-per-direction design, kept bit-identical (a golden test pins it to commit `8712aef`).

Corner positions, plate inches, origin at the old plus centre, x to the rider's right, y forward (`lean_layout.h:70-75`, measured 2026-11-22, channel map re-done 2026-12-01 after a rewire):

| Channel | ADC pin | Corner | x (in) | y (in) |
|---|---|---|---|---|
| F | A15 (pin 39) | front-left | −5.75 | +3.0 |
| B | A17 (pin 41) | back-left | −5.75 | −4.1875 |
| L | A14 (pin 38) | back-right | +5.3125 | −4.25 |
| R | A16 (pin 40) | front-right | +5.375 | +2.9375 |

The channel letters are historical ADC names. On the corner layout they do not mean directions.

Plate-on check (2026-11-22): 28.2 lb at four known spots, located within 0.4 in (typically 0.25 in).

### 4.2 Sampling (`LeanDriveMode::sampleSensors`, `LeanDriveMode.cpp:111-168`)

- Each control tick reads the four pins once (`analogRead`, 12-bit, 4× hardware averaging).
- **Median of the last 3 ticks per channel.** Added 2026-12-01: with the motors loaded, single ticks read garbage (0.3% of ticks idle, ~40% above 15 A), and each spike moved the CoP ~2.8 in for one tick. A single-tick outlier never survives a median of 3. Cost: one tick (5 ms) of lag. The suspected cause, motor noise on the analog lines, is still open hardware work.
- **Rail flag:** any channel ≤ `SensorRailLow = 340` or ≥ `SensorRailHigh = 4000` sets `railed`.
- **Seat load:** `seatLoad = Σ(raw − defaultFloor)` with "Default sensor floor" (51, default 400). **Seated** means `2 × seatLoad > userWeightEstimate`. Before any calibration `userWeightEstimate` is 370; after one it is the mean of the four calibrated floors. This test is the same on both layouts.
- Outside LEAN, the sensors are also sampled at 20 Hz for telemetry (`publishTelemetry`).

### 4.3 Forces and centre of pressure (corner layout)

```
force_i = max(0, raw_i − emptyPlate_i) × gain_i            (gain: settings 104-107, default 1.0)
total   = Σ force_i
CoP.x   = Σ(force_i × x_i) / total
CoP.y   = Σ(force_i × y_i) / total                         valid only if total ≥ MinCopTotal = 50
```

(`lean_layout.cpp:8-31`.) A reading below its empty-plate baseline counts as zero load, so baseline drift cannot push the CoP off the plate. A seated rider loads the plate by roughly 1,300-2,600 counts, so the 50-count validity floor only guards the division.

### 4.4 Empty-plate baseline and the automatic empty-seat zero

The baseline per channel is "Empty plate F/B/L/R" (100-103; code defaults 427/391/406/400, seeded 391/406/427/400, see Known issue 3). On top of that, `lean::EmptyPlateTracker` re-zeroes in RAM (`lean_layout.cpp:73-125`, `LeanDriveMode.cpp:537-564`):

- **Eligible** only in DISARM, corner layout, seat empty, no channel railed. Runs on the 20 Hz telemetry samples.
- A window of `EmptyZeroWindowMs = 3000` ms where every channel stays within `EmptySteadyCounts = 12` (max − min) adopts the window's mean.
- **Refused** if any channel's mean is more than `EmptyMaxShift = 30` counts from the configured value: that is something on the seat or the plate off, not drift.
- The adopted baseline applies only while the configured one is unchanged, so a dashboard edit wins.
- It never runs in LEAN, and entering LEAN forces a new neutral calibration, so a baseline never changes under a live neutral.
- A move of 3 counts or more is logged ("Empty plate re-zeroed: …"); `DBG CORNER … auto=1` shows it is in use.

### 4.5 Plus layout (legacy)

Floors are the rider's neutral readings from calibration. Each channel is `(raw − floor) × dynamicGain`. `speed = (F − B) / W`, `turn = (R − L) / W`, each clamped to ±1, where W is the weight estimate. A hold calibration sets the gains to `W / (peak − opposite at peak)` per channel. The plus layout uses "Lean deadband" (2) and "Lean turn mixing" (36); the corner layout uses neither.

---

## 5. Calibration

All calibration goes through the CAL button, and only in LEAN with the rider seated and the chair stopped.

### 5.1 Starting one

The CAL rule (`main.cpp:794-821`, `button_guard.h`, `drive_constants.h:312-325`): a calibration starts when the CAL line has been LOW **without a break for `CAL_HOLD_MS = 20` ms**, while LEAN is selected and current, and the chair is stopped:

- both wheels under `CAL_STILL_RPM = 2` by a STATUS_1 frame no older than `CAL_STATUS_FRESH_MS = 200` ms, and
- nothing commanding motion (target and sent RPM both under 2).

Neutral starts on the qualified 20 ms press. Hold for four seconds from initial contact to collect dynamic reach. A press that is too short, made while moving, or made with stale VESC status logs `DBG EVT cal-ignored why=short|moving|stale`. Mason reported the physical interference repaired on December 16. The previous one-second hold was removed.

When it starts (`main.cpp:1040-1053`): both VESCs get zero current, both smoothers are reset, and `beginCalibration()` runs.

### 5.2 Neutral (short hold)

`calibrate()` (`LeanDriveMode.cpp:307-348`):

1. Average "Calibration samples" (50, default 20) reads per channel, 2 ms apart (blocking, ≈ 40 ms).
2. Those become the floors; `userWeightEstimate` = their mean.
3. Corner layout: the same averages give the **neutral CoP**. The rider should sit upright and engaged.
4. Rejected (LEAN stays stopped, CAL LED returns to solid after the error pattern) if the plate load is too low for a CoP, or **any channel's raw average is below `DeadChannelRawMax = 382`**, which is what a dead or unplugged channel reads.

### 5.3 Relaxed posture (second press)

A second CAL press within `PassiveWindowMs = 10000` ms of the neutral press records the **relaxed (passive) posture** instead of a new neutral. The CAL LED blinks slowly while the window is open. It is rejected if it sits more than `MaxPassiveOffset = 1.5` in from neutral on either axis (a lean, not a slump). With a relaxed posture, the forward/back dead span runs from one posture to the other (§6.1).

### 5.4 Reach (long hold)

**Read the CAL light after release.** Two long flashes mean the requested calibration succeeded. Five seconds of flashing twice per second mean rejection or an unconfirmed save. All four lights flash together in DISARM with the brake released. In LEAN or while the DISARM brake is holding, only CAL flashes the result so mode and brake indications stay visible. On a short press the result is for neutral or relaxed posture. The slow relaxed-window blink resumes afterward. On a corner reach hold, wait for continuous fast blinking before leaning. After release both outcomes return to DISARM. Success requires both profile and main save calls to succeed. A failed save may leave new values in RAM, so verify the settings before retrying. A rejected reach keeps the old reach. The result display never delays drive operation.

Holding CAL past `CAL_REACH_HOLD_MS = 4000` ms from first touch starts the **dynamic reach calibration** (CAL LED fast-blinks). The rider leans as far as comfortable in all four directions, then releases.

- During collection: the furthest CoP travel beyond the neutral zone in each direction is tracked.
- On release (`finishReachCalibration`, `LeanDriveMode.cpp:471-514`): each direction must reach at least `MinReach = 1.2` in, or all four are rejected and the previous reach stays.
- Accepted reach = `ReachUseFraction (0.85) × peak`, capped at `MaxReach = 6.0` in. **Left and right both get the smaller side × 0.85**, so turning feels the same both ways (2026-11-22: right calibrated 2.7-2.9 in, left 2.3-2.4 in, and the rider never got past 0.71 turn to the right).
- The values are written into settings 92-95 and a save is requested (`reach-calibrated`). See Known issue 1: the save often does nothing.
- The calibration always ends in DISARM.
- A hold-calibrated reach is dropped when a reach setting changes, the seat has been empty for `ForgetReachEmptyMs = 3000` ms (a new rider), or the profile changes.

**The trap (from `WHERE-WE-ARE.md`):** every reach calibration rewrites 92-95. On 2026-12-02 it changed nine times between rides that were being compared for feel, and the firmware got blamed for what the reach did. Read the reach back before comparing rides: `full` minus `neutral` in `DBG CORNER`, or settings 92-95.

---

## 6. From centre of pressure to a lean command

`LeanDriveMode::getTargetsFromSample()` (`LeanDriveMode.cpp:187-305`) returns left and right as fractions in [−1, 1]. Nothing comes out unless the chair is calibrated for the live layout and no calibration is running.

### 6.1 Neutral zone and reach

(`lean_layout.h:260-300`, `lean_layout.cpp:33-71`)

- **Neutral zone:** x0 = neutral x. With only an active neutral, `yBack = yForward = neutral.y` and both deadzones are "Deadzone" (91, default 0.25 in). With a relaxed posture, the y span runs from the lower to the higher of the two postures and the y deadzone becomes "Relaxed posture margin" (96, default 0.15 in).
- **Reach:** "Full lean forward/back/left/right" (92-95), or a hold-calibrated reach. Code defaults 2.0/1.9/1.7/1.6 in; the seed (the ride Mason liked) is 1.88/1.59/1.90/1.90.
- **Per axis** (`axisLean`): zero inside the deadzone, then a straight ramp from the deadzone edge to ±1 at full reach, clamped beyond. There is no step at the deadzone edge.

```
dy    = cop.y − yForward  if cop.y > yForward
        cop.y − yBack     if cop.y < yBack
        0                 otherwise
speed = axisLean(dy,          reachForward, reachBack, yDeadzone)
turn  = axisLean(cop.x − x0,  reachRight,   reachLeft, xDeadzone)
```

The point fed in is not the raw CoP: the braking, launch and turn compensation shifts are applied first (§7). The CoP-jump check, `DBG COP` and calibration all use the measured CoP.

### 6.2 Response curves

(`lean_layout.cpp:150-178`, `LeanDriveMode.cpp:103-109`)

Each axis goes through a signed power law, `sign(v) × |v|^e`. The exponent comes from a "knee" setting (x, y) as `e = ln(y) / ln(x)`:

| Setting | Default knee | Exponent | Meaning |
|---|---|---|---|
| 30 Lean forward response | (0.5, 0.25) | 2.0 | Square law: half the lean gives a quarter of the speed |
| 31 Lean turning response | (0.35, 0.20) | 1.53 | Softer than square; a square law on the turn felt "awful" |

After shaping, if `speed < −0.9` the turn is forced to zero (hard reverse never steers). On the corner layout, the old latched reverse-turn flip is **disabled** (`CornerReverseFlipEnabled = false`, 2026-11-22: it kept surprising the rider). Reverse steering is now the rolling-speed-based factor in §6.4.

### 6.3 Lean filter

"Lean filter time" (122, default **0 = off**): a first-order low-pass on the shaped speed and turn, `alpha = dt / (tau + dt)`. It is cleared outside LEAN. It is off because 0.06 s made the 0.6 s rocking worse (0.34 → 0.80 in, 2026-12-02).

### 6.4 Turn authority, reverse steering and braking turn fade (corner layout)

The turn that goes into the wheel mix is:

```
mixedTurn = clamp(turn, ±1) × authority × TurnReferenceKnobFraction (0.75)
            × reverseSteer × brakeTurnScale
```

- **Turn authority** fades with how fast the chair is actually **rolling** (mean of the measured wheel speeds ÷ MAX_SPEED), not with the lean:
  - `TurnAuthorityStopped = 0.45` from standstill up to `TurnAuthorityFlatSpeed = 0.2` (≈ 1.0 m/s, crowd speed under the hoop);
  - a straight line down to `TurnAuthorityFast = 0.25` at `TurnAuthorityFadeSpeed = 0.5` (≈ 2.5 m/s);
  - 0.25 above that.
  This keeps a full side lean from spinning the chair at speed (2026-11-22: reversing at half speed with a full side lean put one wheel at full reverse and the chair into a spin it couldn't brake out of). It goes by rolling speed since 2026-12-02 because the rider leans well past a low knob cap, and the lean then said "fast" while the chair did 1.2 m/s.
- **`TurnReferenceKnobFraction = 0.75`:** turning is scaled to 75% of MAX_SPEED on every knob position (the court tuning was done on knob 3).
- **Reverse steering** (113, default **off**): when on, the turn is multiplied by a factor that goes from +1 at 0.10 m/s backward to −1 at 0.40 m/s backward, straight through 0 at 0.25 m/s. It goes by the measured rolling speed, which a body lurch cannot change instantly. That avoids the "death spiral" of the old lean-based flip. Never judged by a rider.
- **Braking turn fade** (98, default **0 = off**): the turn is multiplied by `1 − fade × level`, where `level` (0..1) says how hard the chair is braking (§7.2).

The wheel fractions are then `left = clamp(speed + mixedTurn, ±1)`, `right = clamp(speed − mixedTurn, ±1)`. **Positive turn = to the rider's right = left wheel faster.**

On the plus layout, `mixedTurn = turnGain × turn`, where `turnGain` is a piecewise-linear function of |speed| from "Lean turn mixing" (36). That setting has no effect on the corner layout.

---

## 7. Rider-motion compensation (braking, launch, turn)

### 7.1 The problem

The seat measures weight, and the rider's weight moves with the chair's own acceleration as well as with intent. The rider cannot brace with the legs. So:

- **Braking** throws the upper body forward, the CoP moves forward, and the lean math reads "go" and eases off the brake. Logged 2026-12-01: 0.1 s after a lean-back the speed target fell from 155 to 46 RPM, then climbed back to 118 RPM with the rider still trying to stop.
- **Launching** leaves the body behind: it reads as "slow down".
- **Turning** throws the body outward, which reads as "stop turning". In a circle at about 3 m/s, the turn command went from 1.0 to near 0 and back every 0.6 s (2026-12-05).

All three are fixed the same way: estimate the chair's acceleration, predict the CoP shift it causes, and move the point the lean math sees by that much in the opposite direction.

### 7.2 The acceleration estimate (`brakecomp::Compensator`, `brake_lean_comp.h:247-375`)

- Runs every control tick. Outside LEAN, or if either wheel's STATUS_1 is older than `StaleMs = 100` ms, it resets and returns zero.
- Each wheel is differentiated **only on a new STATUS_1 frame** (they come every 20 ms, the tick is 5 ms), using the frame timestamps. Each sample is clamped to ±`MaxSampleAccel = 10` m/s², then low-passed with `FilterTauS = 0.09` s weighted by the real gap.
- `speed` = mean wheel speed (m/s), `accel` = mean of the two filtered wheel accelerations.
- **Brake level** (0..1): a smoothstep from 0.5 to 2.0 m/s² of deceleration, times the speed fade below. It rises instantly and falls with a 0.4 s time constant, so steering comes back over about a second after a stop.
- Lateral acceleration: `0.5 (vL + vR) × (vR − vL) / 0.94 m`, low-passed at 0.09 s. Positive = accelerating toward the rider's left (body thrown right, CoP x up).

### 7.3 Braking lean compensation (setting 97, default 0.2 in per m/s²)

```
shift_y = min(gain × min(decel, 4.0) × fade(speed), 3.0 in)
fade    = 0 at ≤ 0.2 m/s, 1 at ≥ 0.5 m/s, linear between
```

Only while rolling forward and slowing. The shift comes **off** CoP y before the lean math (`LeanDriveMode.cpp:224-226`). `MaxBelievedDecel = 4.0` m/s² stops a locked or skidding wheel from leaning the command further back and holding the skid. No shift below 0.2 m/s or rolling backward, so it cannot push the chair into reverse by itself.

**Known risk:** too much gain feeds itself (slowing reads as a back lean, which slows more). 0.3 braked the chair to a stop by itself 47 times in one 3-minute ride on 2026-12-02. 0.2 was ridden all of 2026-12-05. `WHERE-WE-ARE.md` asks for a clamp so the compensation can remove a false "go" but never create a "reverse"; that is not built.

### 7.4 Launch lean compensation (setting 123, default 0.2 in per m/s²)

`shift_y = min(gain × min(accel, 4.0), 1.0 in)`, **added** to CoP y while the chair speeds up and is not rolling backward faster than 0.1 m/s (`main.cpp:1085-1091`). The 1.0 in cap is about half the forward reach.

### 7.5 Turn lean compensation (setting 125, default 0.235 in per m/s², max 0.3)

```
lateral = speed × yawRate         (yawRate from the VESC gyros if either is fresh, else from the wheels)
shift_x = clamp(−gain × clamp(lateral, ±5.0) × fade(speed), ±1.0 in)
```

(`brake_lean_comp.h:215-240`, `main.cpp:1092-1114`.) It is applied only while the rider's measured lean is on the inside of the turn or at neutral, and it fades to nothing by `LateralFullLeanIn = 0.5` in on the outside (`lateralShiftApplied`). So it can hold a turn the rider is holding, but sitting up or leaning out still ends the turn.

- The gyro source was added because a skidding inside wheel made the wheel-speed yaw read 2.0-2.2 rad/s while the chair turned at 1.4-1.5, so the shift surged exactly at the turn's peak.
- The gain is capped at 0.3, just under the measured 0.33 in per m/s² body throw: the shift is always smaller than the throw it answers, so the turn cannot hold itself.

### 7.6 Yaw from the VESC IMUs (`gyro_yaw.h`)

Each VESC 6 has a BMI160. The Teensy polls `COMM_GET_IMU_DATA` at 20 Hz per VESC in LEAN (5 Hz otherwise). One estimator per VESC learns "up" from the accelerometer and the gyro offset while the chair stands still (wheels < 2 RPM for 500 ms, |a| within 0.2 g of 1 g, gyro < 10°/s), and reports nothing until it has 1 s of standstill learned. Yaw = gyro (minus offset) projected on "up", rad/s, positive = turning left. Stale after 100 ms. The two estimators are averaged where fresh for the turn compensation, and logged separately in `DBG SLIP`.

---

## 8. From lean command to wheel RPM: `setMotorPower()`

`setMotorPower(left, right, dt, knobCapsOnly)` (`main.cpp:184-320`) runs for LEAN (`knobCapsOnly = true`) and REMOTE (`false`). The steps below are in execution order.

### 8.1 Speed cap

The SPEED knob (A0) picks 25/50/75/100% of `MAX_SPEED = 4.917 m/s` (11 mph): 1.23 / 2.46 / 3.69 / 4.92 m/s. `speedLimitMS` follows the knob: up at once, down no faster than `MAX_ACCEL` (`knobs::slewDown`), so the smoother never sees a step drop in its limit.

### 8.2 Targets

- **LEAN:** the fractions are of **MAX_SPEED**, and the knob only caps (since 2026-12-02). Every knob position drives exactly like position 4 until the cap is reached. Before this the knob rescaled the whole lean-to-speed response, by 4× between positions 1 and 4, and the chair felt different on every position. `fullRPM = MAX_SPEED × LINEAR_TO_RPM ≈ 155.4` wheel RPM.
- **REMOTE:** the fractions are of the knob's speed, as before.

### 8.3 Wheel-target shaping: `leantargets::shape()` (LEAN only)

(`lean_wheel_targets.h:43-230`.) The command is split into **forward** = mean of the two wheels and **half** = half their difference (the turn). Then, in order:

1. **Pivot weight** (0..1) = how much of a slow, far-over turn this is: smooth(|measured mean| from `fadeEnd` down to `hold`) × smooth(|asked half| / 52 from 0.6 to 1.0). `hold` = "Crawl pivot speed" (127, default 45 RPM); `fadeEnd = max(25, hold + 15) = 60` RPM by default. Zero when `hold` is 0.

2. **Carry rule** (turns on momentum). Leaning sideways, the rider's forward lean drops to almost nothing (median 0.05 of full in turns vs 0.37 rolling straight). So while the chair rolls the same way as the forward ask (or there is no forward ask), the forward part is held up to:
   - `min(|half|, LEAN_COAST_KEEP (0.8) × |measured|)`, and
   - with "Turn carry speed" (126, default 0.8) above 0, also `min(0.8, 0.95) × |measured| × min(|half| / 10 RPM, 1)`.

   The chair never speeds up for a turn and loses speed steadily through one, so a held side lean tightens into a spin instead of circling for ever. The second term exists because at speed the turn is tame (≈ 29 RPM half difference), and holding forward at only 29 RPM with the chair at 85-100 put the inside wheel at 0: a hard brake, a lurch, and a 0.6 s pitch oscillation (2026-12-05).

3. **Pivot drift** (131 gain, default 25 RPM/in; 132 set point, default 0.5 in). In a slow far-over turn, the forward part also gets a straight-line term with no dead zone: `drift = clamp(gain × (leanForwardIn − setPoint), −25, 0)` RPM. It is **backward only**, and blended in by the pivot weight. A flick straight to the side, with the weight near neutral (0.5 in behind the set point), backs the chair off slightly; leaning forward keeps it creeping in. The carried forward speed fades out over `LEAN_PIVOT_CARRY_BAND_IN = 0.4` in above the set point so nothing steps as the weight crosses it. This is for turning through 180° against a defender without being pushed into them.

4. **Pivot allowance:** `|half| ≤ |forward| + pivot`, where `pivot = 52 RPM × clamp((fadeEnd − rolling) / (fadeEnd − hold), 0, 1)` and `rolling = max(|forward|, |measured|)`. Standing still or crawling (up to 45 RPM by default), a side lean may spin the chair with the inside wheel reversing. By 60 RPM of rolling no pivot is left and the inside wheel can at most stop. This stops the 2026-12-02 problem where a forward-and-sideways lean asked the inside wheel to run backward and the chair "gives up on going forward and just starts turning".

5. **Spin boost:** in a pivot, `half *= 1 + pivotWeight × (spin/52 − 1)` with "Pivot spin speed" (128, default 62 RPM). Small and moderate leans are untouched.

6. **Cap:** if `|forward| + |half|` exceeds the knob's cap, both parts shrink by the same factor. The chair follows the same curve on every position, only slower.

There is no pivot "mode". A pivot is just small forward speed with a big turn rate, reached by degrees. The 13:55-14:40 version on 2026-12-05 switched into a pure spin and "snapped in".

### 8.4 Forward smoother: `RPMSetpointPID` (`rpm_setpoint_pid.h`)

Despite the name, this is **not** a feedback loop on measured speed. The VESC's own speed loop does that. It is a command shaper that moves its output toward the target like a first-order lag, with acceleration and jerk limits. In LEAN both wheel instances are fed the same forward target and their outputs are averaged, so they stay identical. In REMOTE each wheel has its own target.

Per call:

1. `tau` blends from "Low-speed time constant" (70, default **0.15 s**) to "High-speed time constant" (71, 0.1 s) by `smoothstep(|rpm| / maxRPM)`. In LEAN, `maxRPM` comes from MAX_SPEED, not the knob, so the blend is the same on every knob position.
2. `requestedAccel = error / tau + ki × integral − kd × filteredRate`, where `filteredRate` is the output's own rate of change low-passed by "Derivative filter" (74, 0.02 s). `ki` (72) is 0; `kd` (73) is 2.0 in code and **0.5 as seeded on the chair**.
3. Clamp to the acceleration limits: `MAX_ACCEL = 2.85 × 1.3 = 3.705 m/s²` ≈ 117 RPM/s, the same for speeding up and braking.
4. Jerk limit: the acceleration moves at most "Maximum jerk" (75) × dt per call. 500 RPM/s² in code, **2500 as seeded**.
5. Integrate, then clamp to ±maxRPM. Hitting the clamp zeroes the acceleration, integral and derivative history.
6. Any non-finite input or state resets to zero.

### 8.5 Turn smoother: `leantargets::TurnSmoother` (LEAN only)

The turn (half difference) has its own first-order follow with a rate limit, so a turn is not held back by the sprint acceleration limit. Before 2026-12-02 a swing from a 30 RPM turn one way to 30 the other took half a second, and the rider saw the chair turn "like a second later".

- `rate = clamp((target − value) / (tau + dt), ±maxRate)`, `value += rate × dt`.
- `tau` = "Turn response time" (120, default 0.04 s).
- `maxRate` = "Turn max rate" (121, default 120 RPM/s) blended toward "Pivot turn rate" (129, default 300 RPM/s) by the pivot weight. 120 is where S-turns "felt great" (2026-12-02); 200 and 400 were jerky. The pivot gets its own rate because the inside wheel sat between 0 and −7 RPM for 0.4 s waiting behind the 120 RPM/s limit (2026-12-05).
- It restarts from zero after a 100 ms gap in calls.

Then `left = forward + turn`, `right = forward − turn`.

### 8.6 Clamp to the measured speed and the cap

```
mean     = clamp((leftSmoothed + rightSmoothed)/2, measuredMean ± MAX_RPM_COMMAND_DIFF (50 RPM))
halfDiff = (leftSmoothed − rightSmoothed)/2
left     = clamp(mean + halfDiff, ±capRPM)
right    = clamp(mean − halfDiff, ±capRPM)
```

Only the forward part is clamped to within 50 RPM of the measured mean; the turn rides on top. Clamping each wheel to its own measured speed (the original rule) pinned both wheels at "measured − 50" while slowing and erased the turn (2026-11-22). The 50 RPM window limits how far the VESC speed loop is ever asked to jump, which avoids over-current faults.

### 8.7 Pivot lead limit: `balancePivot()` (LEAN only)

"Pivot lead limit" (130, default 10 RPM; 0 = off). In a pivot (the two targets of opposite sign), the forward wheel answers at once while the reversing one must brake, pass zero and spin up; the right one takes about twice as long as the left. Until it has, the chair's middle drives **forward** whatever was asked. Logged 2026-12-05: leaning back in a pivot asked the middle for −17 RPM and got −2. Against a defender that pushes the chair into them.

The rule: for the middle to move at the asked mean m, a wheel whose partner measures p should be at 2m − p. The wheel that is ahead (further from the asked middle, in the direction it is going) is held to at most `lead` past that mirror, and never past the asked middle itself. Since build `a69129e3` (`34ff218`, game of 2026-12-08) the rule has no edges:
- It comes in with pivot depth: nothing while the smaller of the two opposite targets is at zero, all of it from `LEAN_PIVOT_BALANCE_FADE_RPM`.
- The hold is shared by how far ahead each wheel is: all on one wheel only when it leads by `LEAN_PIVOT_AHEAD_BAND_RPM` or more, half each when the wheels are level.

Before that build, an on/off switch flipped 150 times a minute in slow turns. Pivot and middle come from the **targets** before the smoothers, so the forward wheel drops to the asked middle at once and the stop guard brakes it (§8.9). That made the chair shed speed about twice as fast going into a flick at 1.3 m/s.

### 8.8 Outside-wheel hold while slowing in a turn (`turn_brake_hold.h`)

When `|halfDiff| > 5 RPM`: slowing from speed, both wheels sit on the battery's regen limit, so asking the inside wheel for less cannot slow it more, and the chair went straight (2026-11-22). So the **outside** wheel's command is held at its measured speed (it is not braked), and the inside wheel's braking turns the chair.

It applies only while **both** wheels roll the same way above 15 RPM (real travel, not a pivot), and the held command can never rise above what that wheel was sent last tick. The latter is the fix for the 2026-12-01 runaway, where the hold fired in a spin and ratcheted the right wheel from 68 to 108 RPM forward while full reverse was commanded.

### 8.9 Stop-band guard and wheel hold brake (`stop_band_guard.h`)

**Why it exists:** in speed mode the VESC forces duty to 0 for any setpoint under `s_pid_min_erpm`, which shorts the motor. The short current scales with wheel speed (≈ 40 A per m/s here), and at speed it tripped `ABS_OVER_CURRENT` (2026-11-22, 17:08 right and 18:03 left), after which the VESC let the wheel go for ≈ 0.6 s.

**The guard**, per wheel, on the final RPM command:

- **Arms** when |measured| > `ENGAGE = 14` RPM with a fresh STATUS_1 (≤ 100 ms); **disarms** below `RELEASE = 11` RPM or on stale status.
- While armed, a command that is near zero (|cmd| < `FLOOR = 8` RPM) or of the opposite sign becomes ±8 RPM in the wheel's own direction. The VESC speed loop then brakes the wheel within its current and battery limits.
- Below 11 RPM a zero or reversed command passes through (the short is ≤ 14 A there).
- `FLOOR + 2 ≤ RELEASE` is a compile-time check: the floor must be low enough for the speed loop to pull the wheel under the release.
- On/off transitions are logged as `DBG EVT stop-guard L|R on|off meas= cmd= n=`, at most one per 100 ms.

**The hold brake** (2026-12-02): while the guard holds a wheel, the floor setpoint alone braked with only 2-5 A (the VESC speed loop's push shrinks with the gap), and held wheels slowed at 12-16 RPM/s. The rider felt a delay going from a turn to straight. So a held wheel instead gets `SET_CURRENT_BRAKE` of:

```
amps = min("Wheel hold brake gain" (124, default 0.75 A/RPM) × |measured − wanted|,  "Wheel hold brake" (112, default 24 A))
```

`wanted` is what the rider asked for before the guard. A brake current can slow a wheel but never short or reverse it. 24 A is the motor current limit stored on the VESCs. Everything else (telemetry, `lastSent`) still sees the floor command, so with 112 at 0 nothing changes.

### 8.10 Sending

Each wheel gets either `SET_CURRENT_BRAKE` (hold brake) or `SET_RPM` with `ERPM = lround(wheelRPM × 58.18)`. Wheel RPM is forward-positive on both sides: the right VESC is mounted mirrored and has `m_invert_direction = 1`. The CSV telemetry records the targets (before smoothing) and the final commands.

---

## 9. Fault checks and the safety brake

| Check | Condition | Today (`SENSOR_FAULTS_LOG_ONLY = true`) | If set false |
|---|---|---|---|
| Sensor at rail | Any raw ≤ 340 or ≥ 4000 in LEAN | `DBG EVT would-disarm why=rail raw=…`, ≤ 1/s | Latch safety brake, DISARM |
| CoP jump, dead channel | CoP moves > `MaxCopStep = 2.5` in between driving ticks and a channel reads ≤ 382 | `would-disarm why=cop-jump`, ≤ 1/s. That tick's command is zero | Latch safety brake, DISARM |
| CoP jump, all channels live | Same jump, all channels > 382 | `DBG EVT cop-jump-live raw=…`; that tick's command is zero, driving continues | Same |
| Seat empty while armed | `!isSeated()` outside DISARM | `would-disarm why=seat-empty mode=…`, ≤ 1/s; the chair stays in its mode | DISARM with the safety brake |
| Calibration rejection | Dead channel, too little load, weak reach | LEAN stays stopped / reach unchanged; CAL flashes three groups of three | Same |
| VESC fault | Any fault code from `GET_VALUES` | Logged (`DBG VFAULT`); never disarms | Same |

The `MaxCopStep` was 0.75 in until it misfired during normal riding (2026-11-22); real riding reached 1.75 in per 20 Hz sample. At 2.5 in it only catches gross glitches, not a single lightly loaded channel dying. That needs a better detector.

**Safety brake** (`main.cpp:30-58`, `:1223-1230`): an *automatic* disarm used to send zero current, so a moving chair coasted while the rider thought he was still in LEAN. Now an automatic disarm latches brake current, 15 A per wheel while moving and 5 A once both wheels are under 3 RPM. The DISARM LED blinks. The latch releases when the rider presses DISARM (wheels free) or selects another mode. With every automatic disarm currently log-only, it cannot fire (Known issue 7).

**Rules in force** (from the team's working agreement): no new safety check may shut the chair down until it has logged zero false positives, and every `would-disarm` gets reported. The hardware e-stop (breaker on battery +) is the real stop.

---

## 10. Worked numbers

All at the code defaults, with seeded values where the chair differs.

| Quantity | Value |
|---|---|
| Wheel circumference | 74.75 in = 1.8987 m |
| `LINEAR_TO_RPM` | 60 / 1.8987 = 31.60 wheel RPM per m/s |
| 1 wheel RPM | 0.0316 m/s = 58.18 ERPM |
| MAX_SPEED | 4.917 m/s = 11 mph = 155.4 wheel RPM |
| MAX_ACCEL | 3.705 m/s² = 117 wheel RPM/s |
| Knob caps (pos 1-4) | 1.23 / 2.46 / 3.69 / 4.92 m/s = 38.9 / 77.7 / 116.6 / 155.4 RPM |
| Full side lean at standstill | turn 1 × 0.45 × 0.75 = 0.3375 → half difference 52.4 RPM (= `LEAN_PIVOT_RPM`) |
| Full side lean at speed (≥ 2.5 m/s) | 1 × 0.25 × 0.75 = 0.1875 → 29.1 RPM |
| Spin rate, full pivot at 62 RPM/wheel | wheel speed 62 × 0.0316 = 1.96 m/s; yaw = 2 × 1.96 / 0.94 = 4.2 rad/s ≈ 240°/s |
| Half forward lean (square law) | 0.25 of full = 1.23 m/s |
| Stop guard floor / release / engage | 8 / 11 / 14 RPM = 0.25 / 0.35 / 0.44 m/s |
| Hold brake at a 20 RPM gap | 0.75 × 20 = 15 A |
| Braking shift at 2 m/s² decel, gain 0.2 | 0.4 in off CoP y (about 20% of the forward reach) |

---

## Settings system

Code is the reference here. Paths are relative to `wheelchair-firmware/` and line numbers are from commit `fe9a681`. Where `docs/CONFIGURATION.md` or a code comment disagrees with the code, the disagreement is listed in [Discrepancies and suspicious findings](#settings-modes-and-telemetry-discrepancies-and-suspicious-findings).

### Architecture in one paragraph

The settings framework is generic code in `src/config/`. `Registry.h/.cpp` holds the schema and typed values. `Persistence.h/.cpp` handles EEPROM storage and named profiles. `Protocol.h/.cpp` is the binary request/reply server. `src/config/DriveSettings.cpp` declares every chair setting (groups, IDs, defaults, bounds, help text) and wires up the single `Persistence` and `Protocol` instances (`DriveSettings.cpp:407-408`). `main.cpp` adds the chair-specific behaviour on top:

- applying changes to cached values (`applyRuntimeSettings`, `main.cpp:338-350`)
- auto-saving into the active profile (`main.cpp:376-394`, `1698-1702`)
- a separate EEPROM "live tuning store" for the RAM-only fields (`main.cpp:396-493`)
- the one-time first-boot seed (`main.cpp:624-645`)
- the Bluetooth transport (`main.cpp:330-336`, `1361-1400`)

Each subsystem reads the current RAM value with `settings::<field>.get()`.

### Field types and validation (`Registry.h`)

| Wire type (`Type`, `Registry.h:76-78`) | C++ class | Width | Validation on write |
|---|---|---|---|
| 1 F32, 2 F64, 3-10 I8..U64 | `ConfigField<T>` (`:216-267`) | `sizeof(T)` | exact width, finite (floats), `min <= v <= max` inclusive (`:238-253`) |
| 11 Boolean | `ConfigField<bool>` | 1 | byte must be 0 or 1 (`:242`) |
| 12 Enum | `EnumField<E,N>` (`:312-346`) | 1 | byte must be one of the declared choice values (`:330-339`) |
| 13 Profile | `ProfileField<N>` (`:364-417`) | 1 + 4N | editor tag must match. Each coordinate is within its own bounds. SignedPower: both coordinates strictly inside (0,1). PiecewiseLinear: x strictly increasing (`:389-409`) |
| (F32) | `RaiseLimitedField` (`:281-303`) | 4 | as F32, plus a single write may raise the value by at most `maxRaise` (+1e-4 slack). Lowering is unrestricted (`:287-291`). `set()` is the firmware's own bypass (`:297-299`) |

- A failed `update()` leaves the current value unchanged (`Registry.h:185`).
- `Registry::add` silently ignores a zero ID or a duplicate ID. The first registration wins (`Registry.cpp:5-12`).
- `Registry::defaults(group)` resets RAM values for a group and its descendants, or for every field when `group` is null. **This includes RAM-only fields** (`Registry.cpp:53-56`).
- `FieldInfo::persistent = false` marks a field "RAM only". It is skipped by `snapshot()` (EEPROM saves, profile writes, dirty tracking) and by `applyTlvs()` (`Persistence.cpp:26`, `52`). `restart` is only a UI hint (`Registry.h:158`).
- `MaxValueSize = 33` bytes (editor tag + 8 floats) (`Registry.h:81`).

### Groups

Declared at `DriveSettings.cpp:20-34`. "Adv." means the group is shown under Advanced Configuration on the dashboard.

| ID | Name | Parent | Adv. |
|---|---|---|---|
| 1 | Drive behavior | - | no |
| 2 | Lean control | - | no |
| 3 | Plus layout gains | 2 | no |
| 4 | *(retired: directional saturation factors)* | | |
| 5 | Response curves | 2 | no |
| 6 | Communication and timing | - | yes |
| 7 | Calibration | - | yes |
| 8 | Motor configuration | - | yes |
| 9 | Wheel RPM PID | - | yes |
| 10 | Normal operation | 9 | yes |
| 11 | Transitions (reserved) | 9 | yes |
| 12 | Corner layout reach | 2 | no |
| 13 | Corner layout sensors | - | yes |
| 14 | Bench test (wheels off) | - | yes |
| 15 | Battery regen test | - | yes |

That is 14 groups and 66 fields: 49 persistent and 17 RAM-only.

### Complete settings table

Columns:

- **Store** says where the value lives across a power cycle:
  - **EE** = the persistent EEPROM bank plus profiles.
  - **TS** = RAM-only (`persistent=false`) but kept in the separate live tuning store (`main.cpp:396-493`). It survives restarts and profile changes, and is never in a profile.
  - **RAM** = truly volatile. It goes back to its default at every boot.
- **Default** is the compiled default. A brand-new Teensy also gets the first-boot seed values (see [First-boot seeding](#first-boot-seeding-commit-fe9a681)).

Constants used in the table:

- `lean::*` is in `driveModes/lean_layout.h:83-126`.
- `common::*` is in `drive_constants.h`.
- `brakecomp::MaxGain = 3.0`, `MaxTurnFade = 0.9` and `MaxLateralGain = 0.3` are in `brake_lean_comp.h:58,100,213`.
- PID defaults come from `RPMSetpointPID::defaultTuning()` = {lowTau 0.03, highTau 0.1, ki 0, kd 2.0, filter 0.02, …, jerk 500} (`rpm_setpoint_pid.h:26-30`).

| ID | Name (group) | Type | Default | Min..Max | Units | Store | What it does / where it is consumed |
|---|---|---|---|---|---|---|---|
| 1 | Startup drive mode (1) | Enum {LEAN 0, REMOTE 1, DISARM 2, ASSIST 3} | **DISARM** | choices | - | EE | Mode at power-on. Read once in `setup()` → `modeState.begin()` (`main.cpp:648`). `restart=true` (`DriveSettings.cpp:73-75`). |
| 2 | Lean deadband (1) | f32 | 0.05 | 0.01..1.0 | - | EE | Normalized deadband before shaping. **Plus layout only** (`LeanDriveMode.cpp:253-254`). The corner layout passes 0 (`:240`). |
| 10 | Front gain (3) | f32 | 2 | 0.01..100 | × | EE | Plus-layout channel gain. Loaded into `dynamicGains` by `resetDynamicGains()` (`LeanDriveMode.cpp:585-591`). |
| 11 | Rear gain (3) | f32 | 3 | 0.01..100 | × | EE | Same, rear channel. |
| 12 | Left gain (3) | f32 | 1 | 0.01..100 | × | EE | Same, left channel. |
| 13 | Right gain (3) | f32 | 1 | 0.01..100 | × | EE | Same, right channel. |
| 30 | Lean foreward response (5) | Profile<2> SignedPower | 0.5, 0.25 | each 0.001..0.999 | knee in/out | EE | Speed curve exponent = ln(out)/ln(in) = **2.0** (square law). Computed in `updateResponseCurve()` (`LeanDriveMode.cpp:104-110`). |
| 31 | Lean turning response (5) | Profile<2> SignedPower | 0.35, 0.20 | each 0.001..0.999 | knee | EE | Turn curve exponent ≈ 1.53. Same consumer. |
| 32 | Assist response (5) | Profile<2> SignedPower | 0.44, 0.61 | each 0.001..0.999 | knee | EE | ASSIST boost exponent ≈ 0.60 (`PushAssist.h` calcBoost). |
| 33 | Assist max boost (1) | f32 | 25.0 | 5..30 | A | EE | Peak boost current per motor in ASSIST (`PushAssist.h` calcBoost). |
| 34 | Assist slowdown threshold (1) | f32 | 4.0 | 1..5 | RPM | EE | A wheel this far below its 100 ms-filtered speed is "slowing" and gets reduced boost (`PushAssist.h` updateSlowdown). |
| 35 | Assist slowdown boost fraction (1) | f32 | 0.3 | 0.1..0.5 | - | EE | Boost scale for a slowing wheel (`PushAssist.h` update). |
| 36 | Lean turn mixing (5) | Profile<6> PiecewiseLinear | (0,0.3388) (0.293,0.6447) (1,1.0458) | x0≡0, x2≡1, y2≡1.0458, knee x 0.001..0.999, y 0..1.0458 | - | EE | Turn gain vs \|shaped speed\| (`LeanDriveMode.cpp:268-273`). **On the corner layout the result is overwritten**, so this field has no effect there (`:279-289`). |
| 40 | Controller timeout (6) | u32 (`unsigned long`) | 100 | 30..500 | ms | EE | REMOTE: targets go to zero this long after the last valid drive packet (`RemoteDriveMode.cpp:55`). |
| 41 | *(retired 2026-12-01: Button debounce)* | | | | | | Old records are skipped on load (`DriveSettings.cpp:188-193`). |
| 42 | Control period (6) | u32 | 5 | 2..15 | ms | EE | Drive tick spacing and PID `dt` (`main.cpp:1001`, `1072`). |
| 50 | Calibration samples (7) | i32 | 20 | 5..500 | samples | EE | Readings averaged for a neutral/relaxed capture (`LeanDriveMode.cpp:311`, `519`). |
| 51 | Default sensor floor (7) | i32 | 400 | 0..1024 | ADC counts | EE | Seat-load reference on both layouts: `seatLoad = Σ(raw − floor)` (`LeanDriveMode.cpp:145-147`). Plus-layout floor before calibration. |
| 60 | Left VESC ID (8) | u8 | 2 | 0..253 | - | EE | CAN ID, cached in `motors` (`main.cpp:343`). Must differ from 61: a live Set that breaks this is rolled back (`DriveSettings.cpp:392`), and a stored conflict is repaired to defaults on load (`:394-403`). |
| 61 | Right VESC ID (8) | u8 | 26 | 0..253 | - | EE | As above. |
| 62 | Wheel circumference (8) | f32 | 1.89865 (74.75 in) | 1.80..2.00 | m | EE | `LINEAR_TO_RPM = 60/circ` (`main.cpp:342`). Also used for brake-comp acceleration (`:1081`) and the slip line (`:1561`). |
| 70 | Low-speed time constant (10) | f32 | **0.15** (`LEAN_FORWARD_LOW_TAU_DEFAULT_S`) | 0.005..0.5 | s | EE | Normal smoother. `normalPid.tuning()` → `setTuning()` (`main.cpp:347-349`). |
| 71 | High-speed time constant (10) | f32 | 0.1 | 0.03..1.5 | s | EE | Same consumer. |
| 72 | Integral gain (10) | f32 | 0 | 0..5 | 1/s² | EE | Same consumer. |
| 73 | Derivative gain (10) | f32 | 2.0 (seed: 0.5) | 0..3 | - | EE | Same consumer. |
| 74 | Derivative filter (10) | f32 | 0.02 | 0..3 | s | EE | Same consumer. |
| 75 | Maximum jerk (10) | f32 | 500 (seed: 2500) | 10..3000 | RPM/s² | EE | Same consumer. |
| 80-85 | Transition PID (11): same six fields | f32 | 0.03 / 0.1 / 0 / 2.0 / 0.02 / 500 | as 70-75 | | EE | **Not consumed anywhere**: "reserved" (`DriveSettings.h:90`). |
| 90 | Sensor layout (2) | Enum {PLUS 0, CORNER 1} | CORNER | choices | - | EE | Selects the lean math (`LeanDriveMode.cpp:15`). Takes effect at the next calibration; LEAN stays stopped until then (`calibrated()`, `:64-70`). |
| 91 | Deadzone (12) | f32 | 0.25 | 0..0.5 | in | EE | Corner deadzone per axis (`LeanDriveMode.cpp:55`). |
| 92 | Full lean forward (12) | f32 | 2.0 (seed 1.88) | 1.2..6.0 | in | EE | Corner reach. **Rewritten by a dynamic (hold) calibration** (`LeanDriveMode.cpp:499-508`). |
| 93 | Full lean back (12) | f32 | 1.9 (seed 1.59) | 1.2..6.0 | in | EE | As above. |
| 94 | Full lean left (12) | f32 | 1.7 (seed 1.90) | 1.2..6.0 | in | EE | As above. Left and right are both set to the smaller side × 0.85. |
| 95 | Full lean right (12) | f32 | 1.6 (seed 1.90) | 1.2..6.0 | in | EE | As above. |
| 96 | Relaxed posture margin (12) | f32 | 0.15 | 0..0.5 | in | EE | Margin around the upright-to-relaxed span once a relaxed posture is captured (`LeanDriveMode.cpp:55`). |
| 97 | Braking lean compensation (12) | f32 | **0.2** (`BRAKE_LEAN_COMP_DEFAULT`) | 0..3.0 | in per m/s² | EE | CoP y shift while decelerating forward (`main.cpp:1080-1082` → `LeanDriveMode.cpp:225-226`). |
| 98 | Braking turn fade (12) | f32 | 0 | 0..0.9 | - | EE | Fraction of the turn removed at full braking (`LeanDriveMode.cpp:300-302`). |
| 100 | Empty plate F (front-left) (13) | u16 | 427 (seed **391**) | 0..4095 | ADC counts | EE | Corner baseline per channel (`LeanDriveMode.cpp:19`). The automatic empty-seat zero overrides it in RAM. |
| 101 | Empty plate B (back-left) (13) | u16 | 391 (seed **406**) | 0..4095 | ADC counts | EE | As above. |
| 102 | Empty plate L (back-right) (13) | u16 | 406 (seed **427**) | 0..4095 | ADC counts | EE | As above. |
| 103 | Empty plate R (front-right) (13) | u16 | 400 (seed 400) | 0..4095 | ADC counts | EE | As above. |
| 104-107 | Gain F/B/L/R (13) | f32 | 1.0 | 0.1..10 | × | EE | Corner per-channel force gains (`LeanDriveMode.cpp:27`). |
| 110 | Bench test (14) | Enum {OFF 0, RUN 1} | OFF | choices | - | **RAM** | RUN starts the wheels-off routine (`main.cpp:974`). The firmware resets it to OFF when the run ends (`:990-991`). See [Bench test](#bench-test-srcbench_testh). |
| 111 | Regen limit per side (15) | f32 RaiseLimited | 7.5 (`REGEN_LIMIT_BASELINE_A`) | 3.0..10.0, at most +2.5 per Set | A | **RAM** | VESC `l_in_current_min`, sent live by `updateRegen()` (`main.cpp:1255-1317`). The firmware drops it to 3 A or to a soft value on a trip (`:1304-1310`). |
| 112 | Wheel hold brake (1) | f32 | 24.0 (`STOP_GUARD_BRAKE_MAX_A`) | 0..24 | A | TS | Brake-current cap for a wheel held by the stop-band guard. 0 means the floor-RPM setpoint (`main.cpp:305-316`). |
| 113 | Reverse steering flip (2) | bool | false | - | - | TS | Turn reversal while rolling backward (`main.cpp:1136`). |
| 120 | Turn response time (2) | f32 | 0.04 | 0.01..0.5 | s | TS | Turn smoother tau (`main.cpp:235-236`). |
| 121 | Turn max rate (2) | f32 | 120 | 50..1000 | RPM/s | TS | Turn command slew limit (`main.cpp:233`). |
| 122 | Lean filter time (2) | f32 | 0 (off) | 0..0.5 | s | TS | Low-pass on the lean speed/turn (`main.cpp:1118-1119` → `LeanDriveMode.cpp:258-264`). |
| 123 | Launch lean compensation (2) | f32 | 0.2 | 0..1.5 | in per m/s² | TS | CoP y shift while accelerating. Capped at 4 m/s² and 1.0 in (`main.cpp:1087-1091`). |
| 124 | Wheel hold brake gain (1) | f32 | **0.75** | 0.1..3.0 | A/RPM | TS | Brake A per RPM of distance from the ask for a held wheel (`main.cpp:308`). |
| 125 | Turn lean compensation (2) | f32 | 0.235 | 0..0.3 | in per m/s² | TS | Lateral CoP shift in turns, from the VESC gyros when either has a fresh reading, otherwise from wheel speeds (`main.cpp:1099-1113`). |
| 126 | Turn carry speed (2) | f32 | 0.8 | 0..0.95 | fraction | TS | `leantargets::shape` (`main.cpp:203`). |
| 127 | Crawl pivot speed (2) | f32 | 45 | 0..80 | RPM | TS | `leantargets::shape` (`main.cpp:204`). |
| 128 | Pivot spin speed (2) | f32 | 62 | 30..90 | RPM | TS | `leantargets::shape` (`main.cpp:204`). Help text says "52 = no extra" (`LEAN_PIVOT_RPM`). |
| 129 | Pivot turn rate (2) | f32 | 300 | 50..1000 | RPM/s | TS | Turn slew rate in a pivot, blended by pivot weight (`main.cpp:233-234`). |
| 130 | Pivot lead limit (2) | f32 | 10 | 0..80 | RPM | TS | `leantargets::balancePivot` (`main.cpp:262-264`). |
| 131 | Pivot drift gain (2) | f32 | 25 | 0..120 | RPM/in | TS | `leantargets::shape` (`main.cpp:205`). |
| 132 | Pivot drift set point (2) | f32 | 0.5 | −1.0..1.5 | in | TS | `leantargets::shape` (`main.cpp:206`). |
| 133 | Reverse brake (1) | f32 | 24 (`REVERSE_BRAKE_DEFAULT_A`) | 0..24 | A | TS | Since build `a69129e3`. Brake current for a rolling wheel asked to go the other way, when both wheels are asked the same way (backing up), not inside a pivot. Build `d655fff7` scales it with the ask, reaching the full value at 0.15 of full speed backward (`REVERSE_BRAKE_FULL_ASK`). 0 = the proportional hold brake as before. |
| 134 | Standstill breakaway (2) | f32 | 0.10 (`STANDSTILL_BREAKAWAY_DEFAULT`) | 0..0.4 | fraction | TS | Since build `a69129e3`. Stopped (both wheels under 3 RPM for 300 ms), the targets stay zero until the larger one asks for this fraction of full speed. 0 = off. |

Registration (discovery) order is declaration order in `DriveSettings.cpp`: 1, 2, 10-13, 90-98, 100-107, 30-36, 40, 42, 50, 51, 60-62, 110-113, 120-123, 125-132, 124, then 70-75 and 80-85 (the `PidProfile` objects are constructed last, `:389-390`). Discovery uses this zero-based index order. Persistence and Set/Read use the stable ID.

### What "applying" a change does

After any successful Set, Revert, Defaults or profile selection, `Protocol::changed()` bumps `revision()` (`Protocol.cpp:298-302`). `replyToConfiguration()` then does four things (`main.cpp:1385-1395`):

1. `applyRuntimeSettings()` recomputes `LINEAR_TO_RPM`, refreshes the cached VESC IDs and the lean response exponents, clears a hold-calibrated reach if a reach setting changed (`LeanDriveMode::settingsChanged`, `LeanDriveMode.cpp:90-97`), and calls `setTuning()` on both wheel smoothers. `setTuning` keeps their motion history (`main.cpp:338-350`).
2. All four mode LEDs blink at 150 ms for `SETTINGS_FLASH_MS = 1200` ms (`main.cpp:43`, `883-891`).
3. If the persistent snapshot changed, it arms `settingsChangedAt`: an auto-save into the active profile and the main bank 2 s later, once in DISARM (`main.cpp:1389-1391`, `1698-1702`).
4. It always arms `tuningChangedAt`: the live tuning store is written 1 s later, in DISARM, or in LEAN with both wheels under 3 RPM (`main.cpp:1392`, `1688-1697`).
5. It logs `DBG EVT <ms> settings rev=<n>`.

The result: **every persistent Bluetooth change is saved to EEPROM automatically**. The explicit Save command matters only when you want the write right away, or when you will power off within about 2 s of the change.

### EEPROM layout, versioning and budget

Teensy 4.1 emulated EEPROM is `E2END + 1 = 4284` bytes (0x000-0x10BB).

| Address | Size | Content | Source |
|---|---|---|---|
| 0-15 | 16 | Active-bank header: `[0]` commit marker `0xA5` · `[1..4]` magic `0x47464357` ("WCFG") · `[5]` format version **2** · `[6..9]` generation (always 0) · `[10..11]` payload length · `[12..15]` CRC-32 over header bytes 1-11 plus the payload | `Persistence.cpp:5-8`, `58-72`, `93-120` |
| 16-1023 | 1008 | Active payload: TLV records `[id u16][type u8][len u8][value]`, persistent fields only | `Persistence.cpp:23-33` |
| 1024-4152 | 7 × 447 | Profile slots 0-6. Each slot: `[0]` commit `0xA5`, `[1]` `'P'` (profile format v1), `[2..3]` length, `[4..27]` 24-byte UTF-8 name, `[28..31]` CRC-32 (header 1..27 + payload), then up to **415** payload bytes | `Persistence.h:44-49`, `Persistence.cpp:122-157` |
| 4153 | 1 | unused (= `StorageSize`) | |
| 4154 | 1 | Seed marker: `0xA5` = 12/05 first-boot seed done; `0xA6` = the second seed of build `d655fff7` (`3c19b6b`) done too | `main.cpp` setup |
| 4155-4279 | ≤ 125 | Live tuning store: `'T'`, `'N'+TUNING_GENERATION` (gen 4 → `'R'`), length (≤ `TUNING_MAX = 120` since `a0f9b24`; 116 before), records `[id u16][width u8][value]`, CRC-16/CCITT-FALSE | `main.cpp:415-461` |
| 4280-4283 | 4 | Build stamp (hash of `src/`). A mismatch triggers the 3× LED chase at boot | `main.cpp:563-584` |

Compile-time guards:

- `StorageSize ≤ E2END+1` (`DriveSettings.cpp:66`)
- the build stamp is past settings (`main.cpp:567`)
- the tuning store ends at or before `E2END-3` (`main.cpp:417`)

**How full it is.** Sizes are computed from the declarations and match the code comments:

| Budget | Used | Capacity | Notes |
|---|---|---|---|
| Persistent snapshot (49 fields) | **408 B** | 1008 B active payload (40%) | |
| Same snapshot in a profile slot | **408 B** | 415 B (98.3%) | **7 B free: the next persistent f32 (8 B as TLV) does not fit**. Guarded by the test "every setting fits one saved profile" (`tests/native/drive_settings_test.cpp:126`). The corner fields 90-107 alone take 125 B. |
| Dashboard profile upload (all 66 fields incl. RAM-only) | ≈ **538 B** (408 + 130) | `ProfileUploadCapacity = 560` (`Protocol.h:25`; `debugViewer/configuration.js:20` matches) | Two more RAM-only floats fit; the third does not. Test at `drive_settings_test.cpp:199`. |
| Live tuning store (17 fields: 112, 113, 120-134, build `d655fff7`) | **116 B** (16 f32 × 7 + bool 4) | 120 B | 4 B free: no further f32 field fits. Over capacity, `saveTuning` logs `tuning-save-failed why=too-large` (`main.cpp:449-453`). |
| Whole EEPROM | 4153 + 1 + 125 (reserved) + 4 = **4283 B** | 4284 B | 1 B unreserved. Nothing is left for a second bank or more profiles. |

**Versioning and migration.**

- The bank format version is a single byte (`Version = 2`, `Persistence.cpp:7`). A different version or magic makes the bank invalid, so the firmware starts from defaults. The CONFIGURATION.md notes that version 2 started from defaults when it left the old two-bank format.
- Inside a valid bank, field identity is the TLV ID plus type. `applyTlvs()` (`Persistence.cpp:45-56`) skips unknown IDs, RAM-only fields, type mismatches, and values that fail `update()` (width, range, enum, profile rules). Those fields keep their current value, and `load()` has set every field to its default first (`:77`).
- Renaming or moving a field keeps its value. Retired IDs (20-23, 41; group 4) must never be reused.
- After load, `repair` resets both VESC IDs if they collide (`DriveSettings.cpp:394-403`).

**Commit protocol.**

- **Bank save:** write commit byte = 0, then the header, then the payload, then commit = `0xA5`, then read back and verify CRC and length (`Persistence.cpp:93-120`).
- **Profile write:** the same pattern, verified by a full read-back compare (`:138-157`).
- An interrupted bank save leaves the bank invalid, so the next boot uses defaults. An interrupted profile write leaves that slot empty.
- `save()` is a no-op that returns `true` when the bank is valid and `dirty_` is false (`:95`). See the reach-calibration bug in Discrepancies.
- `refreshDirty()` compares a CRC-32 of the current snapshot with the signature taken at the last load or save (`:87-91`). It runs only from `Protocol::changed()`.

### Boot sequence for settings (`setup()`, `main.cpp:586-693`)

1. `persistence.load()`: defaults, then the valid active bank, then repair, then the dirty baseline (`:615`).
2. **Seeds:** the first-boot seed if byte 4154 is neither `0xA5` nor `0xA6`; on build `d655fff7`, the second seed if it is `0xA5` (`:624-645`, see below).
3. `loadTuning()` restores the live tuning store, if its generation byte and CRC match. Logs `DBG EVT tuning-loaded n=<count>` (`:646-647`).
4. `modeState.begin(defaultMode)` (`:648`), then `applyRuntimeSettings()` (`:651`).
5. The profile knob is read once (`:660-665`). If it classifies to position *k*, `activateProfile(k)` runs `Protocol::selectProfile(k)`. That resets **every** field to its default (RAM-only ones included), applies the profile's records, and checks the cross-field validator; on failure it rolls back to the old persistent snapshot (`Protocol.cpp:151-169`). Then `loadTuning()` runs again, and lean, assist and the PIDs are reset (`main.cpp:495-512`). An empty slot returns false and `activeProfile` stays −1. **The knob reaches only slots 0-3** (4 positions, `drive_knobs.h:16`). Slots 4-6 exist only for dashboard upload, move and storage.

What wins at boot: code defaults are applied first, then the main bank, then the seed (once), then the tuning store, then the knob's profile (if the slot has data), then the tuning store again.

### First-boot seeding (commit fe9a681)

Background: on 2026-12-05 the chair's Teensy died (5 V input shorted) and a new Teensy with an empty EEPROM went in. To make the new board drive like the old one without re-entering anything, `setup()` checks byte `StorageSize + 1 = 4154`. If it is not `0xA5`, it writes these values directly into RAM with `Field::update()` (`main.cpp:629-640`):

| Field | Seeded value | Code default |
|---|---|---|
| 92-95 reach F/B/L/R | 1.88 / 1.59 / 1.90 / 1.90 in | 2.0 / 1.9 / 1.7 / 1.6 |
| 100-103 empty plate F/B/L/R | 391 / 406 / 427 / 400 | 427 / 391 / 406 / 400 |
| 73 normal PID kd | 0.5 | 2.0 |
| 75 normal PID max jerk | 2500 | 500 |

Then it sets the marker (`EEPROM.update(4154, 0xA5)`), arms `settingsChangedAt` so the values are saved about 2 s into DISARM, and logs `DBG EVT <ms> settings-seeded`. The compiled defaults are deliberately unchanged, because tests and replay tools read them (`:622-623`).

Caveats (see Discrepancies):

- The seed runs on **any** Teensy whose byte 4154 is not `0xA5`, not only a blank one.
- The seeded empty-plate values are a permutation of the code defaults.
- The seed is lost if the knob selects a stored profile at boot: the profile replaces all fields.

**Second seed (build `d655fff7`, `3c19b6b`, 2026-12-08).**
- If byte 4154 is `0xA5`, it sets forward smoothing (70) to 0.08 s and back reach (93) to 1.35 in, writes `0xA6`, and logs `settings-seeded gen=2`.
- It has Known issue 1 too. On 12/08 it ran at 21:06 (SD `LEAN0021`), and every later boot read back reach 1.59 in (`DBG CORNER`).
- Builds older than `3c19b6b` check only for `0xA5`. Flashing one onto this chair re-runs the 12/05 seed.

### Live tuning store and "a flash can override stored tuning" (commit 4c5cf84)

The RAM-only "live" settings (112, 113, 120-134) were added after the profile slots filled up. Charles asked for them to survive power cycles (2026-12-05 15:00), so `main.cpp:396-493` gives them their own EEPROM block:

- `tuningField()` selects every non-persistent field except the bench trigger (110) and the regen limit (111) (`:426-429`).
- **Save:** `saveTuning()` writes `'T'`, `'N'+TUNING_GENERATION`, the length, the records and a CRC-16, using `EEPROM.update` so only changed bytes are written (`:445-461`). It runs 1 s after the last change, in DISARM, or in LEAN with both wheels under 3 RPM (`:1688-1697`).
- **Load:** `loadTuning()` checks the magic, generation, length (≤116) and CRC, then applies each record if the ID is a tuning field, the width matches, and `update()` accepts it (`:464-493`).
- **Generation override (4c5cf84):** while Bluetooth kept dropping, changes went in as new code defaults over USB. A stored block written under a different generation is ignored, so the new defaults stand. It is overwritten at the next change. Raise `TUNING_GENERATION` (now **4**, `main.cpp:424`) in the same commit as a changed tuning default. It has been bumped in 4c5cf84 (1), 37c835e, 5a44bc7 and fe9a681 (4).

Limits of the generation override:

- It resets **all 15** tuning fields to code defaults, not just the one whose default changed.
- It does **not** touch persistent (EE) settings. A new default for a persistent field (for example 97 → 0.2 or 70 → 0.15 in fe9a681) reaches only a chair with no saved bank, or one where someone runs Restore Defaults. A flash never overrides saved persistent tuning.

### Binary configuration protocol (PacketSerial / COBS, protocol v1)

**Transport.**

- HC-06 Bluetooth Classic on `Serial1` at 115200 baud. The firmware adds a 1024-byte TX buffer and a 256-byte RX buffer (`main.cpp:593-602`).
- `PacketSerial` (COBS, `0x00` delimiter) decodes incoming frames and calls `onBluetoothPacket()`. Frames whose first byte is `0xC1` go to the config `Protocol`. Anything else goes to `RemoteDriveMode` (`main.cpp:330-336`, `Protocol.cpp:15-24`).
- Text telemetry shares the same byte stream as newline-terminated lines. To tell replies apart, each reply is sent as an extra leading `0x00`, then the COBS frame and its trailing `0x00` (`main.cpp:1396-1398`).
- Config is not available over USB.

**Packets** (before COBS, little-endian):

- Request: `C1 | version=1 | seq | command | body… | crc16`
- Reply: `C2 | 1 | seq (echo) | command (echo) | status | flags | body… | crc16`

Details:

- CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over every byte before the CRC (`Protocol.cpp:5-13`).
- Flags bit 1 (`0x02`) = unsaved RAM changes (`dirty`) (`:42`).
- Request size is 6..**104** bytes (`MaxRequestSize`, enlarged for VESC patches). Replies are ≤ **400** bytes (`Protocol.h:13-14`).

**Queueing.**

- There is one request slot. A CRC-valid request is copied in only if the slot is free. A damaged request, or one that arrives while another is pending, is swallowed with **no reply** (`Protocol.cpp:15-24`). Clients must wait for each reply.
- The main loop calls `reply()` only when `Serial1` has room for a full encoded reply (404 bytes) (`main.cpp:1363-1366`).
- A wrong protocol version gets status `Version`. A non-Ok status carries no body (`Protocol.cpp:34-47`).

**Commands** (`Protocol.h:29`):

| # | Command | Body → reply body | Writes? |
|---|---|---|---|
| 1 | Hello | ∅ → group count u16, field count u16 | no |
| 2 | Group | index u16 → id u16, parent id u16 (0 = root), advanced u8, name | no |
| 3 | Describe | index u16 → id, group id, type u8, restart u8, name, description, units, type metadata, current value | no |
| 4 | Read | field ID u16 → value | no |
| 5 | Set | field ID u16 + typed value → accepted value | **yes** |
| 6 | Save | ∅ → ∅ (`Storage` if write or verify fails) | **yes** |
| 7 | Revert | ∅ → ∅ (= `persistence.load()`) | **yes** |
| 8 | Defaults | group ID u16 (0 = all) → ∅ | **yes** |
| 9 | Preview | group ID u16 → preview type, field IDs, constants (PID groups: type 1, 8 IDs, {MAX_SPEED, MAX_ACCEL}) | no |
| 10 | ProfileList | ∅ → count u8, per slot a present u8 (+ 24-byte name) | no |
| 11 | ProfileRead | slot u8, offset u16 → total u16, ≤384 bytes | no |
| 12 | ProfileBegin | slot u8, length u16 (1..560), 24-byte name (first byte ≠ 0) | **yes** |
| 13 | ProfileChunk | offset u16 (must equal bytes received so far), data | **yes** |
| 14 | ProfileCommit | ∅. Validates every record (no duplicates, known IDs, types match, `update()` passes, **every persistent field present**, cross-field validator), drops RAM-only records, restores RAM, then writes the slot. `TooLarge` if the kept records are over 415 B (`Protocol.cpp:220-265`) | **yes** |
| 15 | ProfileMove | slot a, slot b (must be adjacent) → swaps them (`:65-70`) | **yes** |
| 0x40-0x4F | Extension (`ExtensionBase`, `Protocol.h:34`) | 0x40 VESC Patch, 0x41 VESC Status, 0x42 VESC Read (`vesc_patch.h:29-31`, `main.cpp:1341-1359`). The handler gates itself: reads allowed in any mode; writes need DISARM, both VESCs fresh (≤200 ms), both wheels < 3 RPM, no safety brake, no bench run, and regen not above 7.5 A (`vesc_patch.h:385-405`) | ext. |

**Status codes** (`Protocol.h:30`): 0 Ok, 1 Version, 2 Malformed, 3 Unknown, 4 Invalid, 5 NotDisarmed, 6 Storage, 7 TooLarge.

**Ack and refuse rules.**

- *Mode gate.* `Protocol::execute` refuses Set, Save, Revert, Defaults and Profile{Begin,Chunk,Commit,Move} with `NotDisarmed` when its `disarmed` argument is false (`Protocol.cpp:55-62`). **But `main.cpp` passes `writable = (current == DISARM || current == LEAN)`** (`main.cpp:1383-1384`, Charles 2026-12-05 14:35). So all of these write commands, Save, Revert, Defaults and ProfileMove included, are accepted **in LEAN**, moving or not. They are refused in REMOTE and ASSIST.
- Profile uploads in LEAN still fail: `tick()` is given `current == DISARM`, and it clears the upload state every loop outside DISARM (`Protocol.h:60-63`, `main.cpp:1364`). An upload idle for 10 s is also discarded.
- *Field validation.* A Set must have exactly the field's width (`Malformed` otherwise). It then passes `update()`, or the reply is `Invalid`. Then the cross-field validator (`leftVesc != rightVesc`) runs, and a failure is rolled back and answered `Invalid` (`Protocol.cpp:268-281`). Defaults also rolls back on validator failure (`:283-296`).
- *ACK content.* A successful Set echoes the accepted value. Writes are never retried by `chair_config.py`, because a lost ACK does not mean the write was not applied (`tools/chair_config.py:450-478`).
- *Wait for DISARM.* Only the *automatic* saves wait (main bank and profile: DISARM; tuning store: DISARM, or LEAN and still). An explicit Save, a Revert or a ProfileMove executes immediately in LEAN.

### `tools/chair_config.py` usage

The tool needs `tools/chair_tap.py` running, because the tap owns the HC-06 COM port and serves a WebSocket bridge on `ws://127.0.0.1:8766`. It uses only the standard library and speaks the same COBS/CRC protocol (`chair_config.py:1-16`).

```
python -X utf8 tools\chair_config.py list [--json]          # every field: id, group path, value, default, limits, units, dirty flag
python -X utf8 tools\chair_config.py get <name|id> [...] [--json]
python -X utf8 tools\chair_config.py set <name|id> <value> [<name|id> <value> ...]
python -X utf8 tools\chair_config.py save                    # Save (6)
python -X utf8 tools\chair_config.py revert                  # Revert (7)
  global: --host 127.0.0.1 --port 8766 -v (echo telemetry lines to stderr)
```

How it behaves:

- **Name matching:** exact ID first, then exact name (case-insensitive), then substring. `"group / name"` narrows by group path. Ambiguous queries are refused with a candidate list (`:515-535`).
- **Values:** booleans accept `1/true/on/yes`. Enums accept a label or a number. Profiles take comma-separated coordinates. Floats are rounded to f32 and every bound is checked locally before anything is sent (`:213-269`). A multi-pair `set` validates every pair first, then sends one Set per pair. A refusal stops the run, and earlier pairs stay applied in RAM (`:593-619`).
- **Exit codes:** 0 ok, 2 bridge/link error, 3 NotDisarmed, 4 other refusal.
- **Retries:** reads retry 3× with a 2.5 s timeout. Writes are sent once. Save waits 8 s (`:450-478`).
- **Coverage:** no `defaults` subcommand and no profile commands. The dashboard (`debugViewer/`) does those. `MAX_REQUEST = 48`; VESC patches use `tools/vesc_set.py` with the larger limit.
- Bench test: `chair_config.py set "bench" RUN` (or `1`). Stop with `set "bench" OFF`.

## Mode state machine

### Modes and motor behaviour

`enum mode { LEAN, REMOTE, DISARM, ASSIST }` (`Mode.h`). `ModeStateMachine` tracks two modes (`ModeStateMachine.h:46-47`):

- **selected**: what the buttons asked for.
- **current**: what is actually running. It differs from selected only when a mode that needs the seat is selected and the seat is empty.

Motor dispatch happens in `updateDrive()` every control period (`main.cpp:1123-1243`):

| Mode | Targets | What the VESCs get |
|---|---|---|
| **LEAN** | `LeanDriveMode::getTargetsFromSample()`: lean → speed and turn in −1..1, as fractions of `MAX_SPEED` | RPM control through `setMotorPower(..., knobCapsOnly=true)`. The steps, in order: <br>- forward smoother (normal PID profile) and its own turn smoother (120/121, pivot rate 129) <br>- `leantargets::shape` (carry, pivot, drift) <br>- mean clamp to measured ± `MAX_RPM_COMMAND_DIFF = 50` RPM <br>- speed-knob cap, slewed down at `MAX_ACCEL` <br>- `balancePivot` (130) <br>- outside-wheel turn-brake hold <br>- stop-band guard (engage 14 / release 11 / floor 8 RPM) <br>- `SET_RPM`, or `SET_BRAKE_CURRENT` for a held wheel (112/124) (`main.cpp:184-320`). <br>Not calibrated, or calibrating: targets are 0. During calibration both get `SET_CURRENT 0` (free) (`:1040-1070`). |
| **REMOTE** | `RemoteDriveMode::getTargets()` | Same RPM path with `knobCapsOnly=false`: targets are fractions of the speed-knob speed. A timeout or soft stop gives targets of 0, so the chair decelerates through the smoother. |
| **DISARM** | 0, 0 | `SET_CURRENT 0` (free-wheel). If the **safety brake** is latched: `SET_BRAKE_CURRENT` 15 A, or 5 A once both wheels are < 3 RPM (`main.cpp:44-46`, `1223-1235`). A bench run overrides both (`:1199-1217`). |
| **ASSIST** | `AssistDriveMode` → `PushAssist` per wheel | `SET_CURRENT` = boost pulses (`main.cpp:1186-1191`, `1236-1240`). See [ASSIST and push assist](#assist-and-push-assist). |

The stop-band guard is reset on every tick that sends no RPM command (`idleStopGuards`, `main.cpp:156-163`, `1241-1242`).

### Buttons: qualification (debounce) and timing

Buttons are active-LOW with `INPUT_PULLUP`. Pins: LEAN 24, REMOTE 26, DISARM 25, CAL 4 (`common.h:16-19`). A `CHANGE` interrupt on each line only timestamps edges into `btnguard::Capture`, a 64-entry ring (`button_guard.h:80-168`, `main.cpp:354-358`). The main loop qualifies presses in `btnguard::Guard` (`button_guard.h:194-359`). Times come from `drive_constants.h:314-331`:

| Parameter | Value | Meaning |
|---|---|---|
| `BUTTON_QUALIFY_MS` | 20 ms | LEAN, REMOTE and CAL: the line must be LOW without a break for 20 ms to count as a press (`button_guard.h:52-55`, `226-227`) |
| `DISARM_QUALIFY_MS` | **5 ms** | DISARM, kept fast because it is the stop |
| `BUTTON_RELEASE_MS` | 20 ms | HIGH without a break for 20 ms counts as a release (`:229-235`) |
| `BUTTON_BOUNCE_MS` | 50 ms | Telemetry classification only: pulses within 50 ms around a press are "bounce"; anything else short is a "glitch" |
| `BUTTON_LOG_PER_S` | 20 | `DBG BTN` token bucket, burst 20 (`main.cpp:112`) |
| Assist hold | 500 ms | Held after a *qualified* DISARM press → ASSIST (`ModeStateMachine.cpp:102-107`) |
| Profile confirm | 2000 ms | LEAN held with a new knob position, in DISARM (`ModeStateMachine.cpp:79-83`) |
| `CAL_HOLD_MS` | 20 ms | CAL held to start a calibration (only in LEAN, chair stopped) |
| `CAL_STILL_RPM` / `CAL_STATUS_FRESH_MS` | 2 RPM / 200 ms | "Stopped" = both measured RPMs and both commanded RPMs below 2, with STATUS_1 ≤ 200 ms old (`button_guard.h:369-374`) |
| `CAL_REACH_HOLD_MS` | 4000 ms from first touch | Keep holding CAL to start the dynamic reach calibration |

A pulse longer than the qualification time that ended before the loop looked (a loop stall) still counts as a press (`button_guard.h:299-305`). A line that is LOW at power-on counts as already held and produces no press (`main.cpp:669-682`). For CAL it can never start a calibration (`CalHold::seedHeld`, `button_guard.h:393`).

### Transition rules (`ModeStateMachine::update`, `ModeStateMachine.cpp:26-109`)

Each loop the state machine gets qualified press and release edges, the raw LEAN level, seat state, knob state and whether calibration is active (`main.cpp:827-879`). Presses latch as "pending" and then act:

1. **During calibration** (`calibrationActive`) every press is discarded, DISARM included (`:29-36`). The motors are at zero current then.
2. **Seat gate.** When the seat is not occupied, every pending press **except DISARM** is discarded (`:46-54`). This applies to REMOTE too. "Seated" means `2·seatLoad > userWeightEstimate`, where `seatLoad = Σ(raw − defaultFloor)` and `userWeightEstimate` is 370 until calibration, then the mean of the calibrated floors (`LeanDriveMode.h:86`, `132`; `.cpp:145-147`, `317`).
3. **DISARM press** → selected = DISARM. If the previous selection was not ASSIST, `assistHoldPending` is armed (`:85-90`).
4. **LEAN press** → selected = LEAN, unless it is a "profile press" (below) or LEAN is already selected (`:91-95`). Entering LEAN always clears the calibration (`applySeat` returns `resetLean`, so `leanMode.reset()` runs; `main.cpp:956-957`, `LeanDriveMode.h:129`). **Every LEAN entry needs a new CAL hold before the chair drives.**
5. **REMOTE press** → selected = REMOTE and `remoteMode.reset()` (drops the old command, keeps a latched soft stop) (`:96-101`).
6. **ASSIST**: DISARM still held 500 ms after its qualified press, with no release in between → selected = ASSIST and `assistMode.reset()` (`:102-107`). Leaving ASSIST takes a DISARM press. That press does not re-arm the hold, so ASSIST needs a fresh press to re-enter.
7. **Profile selection** (`:42-44`, `71-83`; `main.cpp:541-558`, `873-878`).
   - The profile knob (A1, 4 bands, sampled every 20 ms) settling on a new position sets `pendingProfile`.
   - In DISARM (selected and current), a LEAN press while a profile is pending starts confirmation. LEAN must stay physically held (raw level) and the knob must stay settled on that position for **2 s**. Then `activateProfile(slot)` runs and `pendingProfile` clears.
   - A DISARM or REMOTE press, releasing LEAN, or the knob moving cancels the confirmation.
   - While a profile is pending, a LEAN press never selects LEAN, in any mode (see Discrepancies).
   - The profile LED (pin 31) shows solid while a selection is pending. Otherwise it blinks the active slot number: *n* pulses of 200 ms, then a 2 s gap (`main.cpp:514-539`).
8. **Forced disarms.** `requestDisarm()` clears every pending action (`:11-17`). It is called at the end of a dynamic calibration, and on sensor faults when `SENSOR_FAULTS_LOG_ONLY` is false.

### Seat latch (`applySeat`, `ModeStateMachine.cpp:111-119`; `applySeatedLatch`, `main.cpp:927-966`)

`current = (selected ∈ {LEAN, ASSIST} && !seated) ? DISARM : selected`. When the seat comes back, current returns to the selected mode. Re-entering LEAN this way also needs a new calibration.

A seat-caused disarm latches the safety brake ("seat-empty"). **But `SENSOR_FAULTS_LOG_ONLY = true`** (`drive_constants.h:189`): while armed, an empty seat only logs `DBG EVT would-disarm why=seat-empty mode=…` (at most 1/s) and is treated as seated (`main.cpp:935-944`). With that flag on, rail faults and CoP jumps with a dead channel also only log `would-disarm` (`main.cpp:1016-1026`, `1150-1177`). **So today the safety brake can never latch.**

Every entry to DISARM cancels a calibration, resets both PIDs and resets assist (`main.cpp:949-955`). The safety brake releases on a DISARM press made while in DISARM, or on any change to a non-DISARM mode (`main.cpp:851-852`, `960-961`).

### Calibration requests (CAL button)

`updateCalHold()` (`main.cpp:797-821`) applies `CalHold` (`button_guard.h:379-417`). A calibration can start only when **LEAN is selected and current**.

- **Start:** once CAL has been LOW without a break for 20 ms, the result is `Start` if the chair is stopped, `Moving` if not, or `Stale` if there is no fresh VESC status.
- **Short:** pulses below 20 ms normally get filtered before the CAL rule.
- Every result except Start logs `DBG EVT cal-ignored why=short|moving|stale`.
- Start sets `calibrationPending`, which `updateDrive()` consumes (`main.cpp:1009`, `1040-1053`). It zeroes both motors, resets the PIDs, logs `cal-press`, and calls `leanMode.beginCalibration(firstTouchMs)`.

What a calibration does (`LeanDriveMode.cpp:362-427`):

- **First press: neutral.** It averages `calibrationSamples` readings into floors, sets the weight estimate and sets the neutral CoP. On the corner layout, a neutral with too little load, or a channel below `DeadChannelRawMax = 382`, is rejected and LEAN stays stopped (`:308-349`).
- **Second press within 10 s** (`PassiveWindowMs`, corner only): records the relaxed posture. It is rejected if more than 1.5 in from neutral (`:517-536`). The CAL LED blinks slowly at 500 ms while this window is open.
- **Hold ≥ 4 s from first touch:** dynamic reach calibration. The CAL LED blinks at 100 ms. On release, the full reach becomes 0.85 × the peak travel; left and right both use the smaller side; values are clamped to 1.2..6.0 and **written into fields 92-95**. The chair goes to DISARM (`cal-end disarm`), then `saveSettingsToActiveProfile("reach-calibrated")` runs (`main.cpp:1054-1063`, `LeanDriveMode.cpp:472-515`). This is why the reach "drifts" between rides. A hold-calibrated reach is also dropped after 3 s of empty seat or a reach setting change.
- While a calibration is active (CAL still held), both motors get `SET_CURRENT 0` every tick (`main.cpp:1054-1070`).

### Mode LEDs (`main.cpp:881-925`)

- LEAN: LEAN LED solid. CAL LED shows calibration state: solid until calibrated, slow blink during the relaxed window, fast blink while collecting reach.
- REMOTE: REMOTE LED solid.
- DISARM: DISARM LED solid, or blinking at 200 ms while the safety brake holds. CAL LED blinks at 100 ms during a bench run.
- ASSIST: DISARM LED blinks at 500 ms.
- All four blink at 150 ms for 1.2 s after a settings change, a profile save or a VESC write.
- A 3× chase on boot means new firmware (build-stamp mismatch).

### REMOTE

`RemoteDriveMode.cpp`. Non-config Bluetooth packets, after COBS decoding:

- `0x01` + int16 L + int16 R (LE, exactly 5 bytes). Each value is divided by 32767 to give a fraction of the knob speed. `INT16_MIN` is rejected (`:15-30`).
- `0x02` soft stop (latched).
- `0x03` clear soft stop (`:33-49`).

There is **no CRC** on drive packets; COBS framing is the only integrity check. Packets are accepted in every mode but used only in REMOTE. Targets go to zero when `millis() − lastPacket ≥ controllerTimeout` (40, default 100 ms) (`:53-64`). The soft-stop latch survives `reset()` and mode changes.

### ASSIST and push assist

`AssistDriveMode` feeds each wheel's measured RPM and `maxRPM = knob speed × LINEAR_TO_RPM` to a `PushAssist` per wheel (`main.cpp:1186-1190`).

- **Output:** a current **pulse train**. Period 10 ms, duty 0.5: 5 ms of boost, then 5 ms of 0 (`PushAssist.h:92-95`).
- **Boost amplitude:** `(|rpm|/maxRPM)^e × assistMaxBoostAmps`, with e = ln(0.61)/ln(0.44) ≈ 0.60. The speed fraction is capped at 1, and the result at 25 A (`:19-33`). The sign follows a 60 ms-filtered RPM.
- **Slowdown:** a wheel more than `assistSlowdownRPM` (4) below its 100 ms baseline gets 30 % (field 35) of the boost (`:35-49`, `97-101`).
- There is no speed cap and no "is the rider pushing" detection beyond the slowdown rule. See Discrepancies.

### DISARM

`DisarmDriveMode::getTargets()` returns {0, 0}. `main.cpp` sends `SET_CURRENT 0` (free-wheel), or brake current when the safety brake is latched. DISARM is also the only mode where these may run:

- the bench test
- VESC writes
- regen raises
- automatic EEPROM saves of the main bank and profile

## Telemetry

### Transport and framing

All human-readable output goes through `telemetry::Telemetry::logf` / `publish` (`Telemetry.cpp`). Each line is written:

- **to USB `Serial` unconditionally** (`:21`)
- **to `Serial1` (HC-06, 115200 baud, about 11.5 kB/s raw) only if the whole line fits** in the free TX space (1024-byte added buffer) (`:21-38`). Otherwise it is dropped and counted in `DBG SYS drop=`. No partial line is ever written.

Some line types are gated on `hasRoom()` *before* `logf`. When there is no room they wait in their own queue, or they are skipped, and then **USB doesn't get them either**:

- `DBG SLIP`: skipped if no room.
- `DBG BTN`: skipped unless there is room for the line plus 512 B. Skips are counted per line as `bd=`.
- `DBG REGEN` and regen `DBG EVT`, `DBG BENCH`, `DBG VFAULT`: queued and never dropped (`main.cpp:1312-1316`, `1758-1762`; `vesc_monitor.h` `flushFaults`).

Other differences between the two outputs:

- The CSV header is written to USB only, once, on the first publish. Bluetooth CSV is headerless (`Telemetry.cpp:63-75`).
- Binary config replies go to Bluetooth only.
- `logf` builds lines in a 400-byte buffer. A longer line is silently discarded on both outputs (`:52-61`).

### Rates and the 20-slot schedule

`publishTelemetry()` runs every 50 ms, 20 Hz (`Telemetry::due`, `Telemetry.cpp:11-17`; `main.cpp:1578-1683`). Each tick:

1. **Slot line(s)**, `slot = tick % 20`. Each slot recurs at 1 Hz:
   - 0: `DYNAMIC_GAINS` + `DBG SENSORS`
   - 2: `DBG CORNER` (corner layout only)
   - 4: `DBG VESCPROBE` + `DBG SYS`. Every 5th time (every 5 s) it also queues one read-only VESC GET, cycling FW version, MCCONF and APPCONF, left then right: a 30 s cycle.
   - 6: `DBG VESC` L
   - 8: `DBG VESC` R
   - 10: `DBG VVAL` L
   - 12: `DBG VVAL` R
   - 14: `DBG IO`
   - 16: `DBG BATT`
   - odd slots: one `DBG VCONF` hex chunk (24 bytes) when a config dump is pending, so up to 10 lines/s
   - 18: nothing
2. Outside LEAN: sensors are sampled for display, and the empty-plate auto-zero runs in DISARM (`:1643-1649`).
3. 20 Hz lines: `DBG R` → `DBG COP` (corner layout) → `DBG BLC` (LEAN, rolling, corner) → `DBG M` → **CSV row** → `DBG SLIP` (LEAN, rolling, only if it fits).

Outside `publishTelemetry`:

- `DBG BOOT stamp=… new=… up=…` every 5 s from `loop()` (`main.cpp:1703-1713`).
- Event lines when they happen.

### CSV row (20 Hz)

Header (`TelemetryFrame.cpp:7-10`):

`time_ms,F,B,L,R,total,userWeight,speed,turn,leftTargetRPM,rightTargetRPM,leftSmoothedRPM,rightSmoothedRPM,stopped,leftActualRPM,rightActualRPM,leftBoostCurrent,rightBoostCurrent,mode`

| Column | Meaning |
|---|---|
| time_ms | `millis()` |
| F,B,L,R | Corner layout: gain-scaled force above the empty plate per channel (F front-left, B back-left, L back-right, R front-right). Plus layout: floored × gain. |
| total | F+B+L+R |
| userWeight | Calibrated weight estimate (370 before calibration) |
| speed, turn | Shaped lean command, −1..1. 0 outside LEAN. |
| left/rightTargetRPM | Wheel RPM targets before smoothing. **NaN unless LEAN or REMOTE.** |
| left/rightSmoothedRPM | The final RPM command, after the smoother, clamps, pivot balance, turn hold and stop guard. When the hold brake sends current instead, this still shows the floor RPM. NaN unless LEAN or REMOTE. |
| stopped | 1 in DISARM. In LEAN: not ready, or CoP invalid. Otherwise the REMOTE stopped flag, **also in ASSIST**. |
| left/rightActualRPM | Measured wheel RPM (ERPM / 58.18). NaN if no STATUS_1 within 500 ms (`:12-15`). |
| left/rightBoostCurrent | ASSIST pulse current (A). 0 otherwise. |
| mode | LEAN/REMOTE/DISARM/ASSIST (current mode) |

### Periodic DBG lines

| Line | Rate | Fields (source) |
|---|---|---|
| `DBG R ms F B L R` | 20 Hz | Raw ADC counts after the 3-tick median (`main.cpp:1653`) |
| `DBG COP ms x y dx dy total` | 20 Hz, corner | CoP in plate inches. Offset from neutral is NaN until calibrated. Total load (`LeanDriveMode.cpp:636-646`) |
| `DBG BLC ms accel shift y yUsed alat x brakeLevel` | 20 Hz, LEAN & rolling, corner | Braking/launch comp: accel m/s², inches taken off y, measured y, y as steered, lateral accel, CoP x, brake level 0..1 (`:648-666`) |
| `DBG M ms curL curR dutyL dutyR iinL iinR pidL pidR accL accR rateL rateR intL intR limit vinL vinR` | 20 Hz | STATUS_1/4 currents and duty. Smoother RPM before the clamp, its accel, rate and integral. Slewed speed cap (m/s). Peak battery V since the last line (`main.cpp:1444-1464`) |
| `DBG SLIP ms yawWheels yawGyroL yawGyroR ageL ageR accL accR curL curR` | 20 Hz, LEAN & rolling, if room | Wheel-derived and gyro yaw rate (rad/s), IMU sample ages, per-wheel accel, motor current (`gyro_yaw.h:89-103`) |
| `DYNAMIC_GAINS F= B= L= R=` | 1 Hz + on change | Active per-channel gains (corner: 104-107) (`LeanDriveMode.cpp:593-599`) |
| `DBG SENSORS raw=… floors=… W= seatLoad= seated= calibrated= calActive= railed= layout=` | 1 Hz | (`LeanDriveMode.cpp:601-608`) |
| `DBG CORNER neutral= passive= dead=l/r/b/f full=l/r/b/f reachCal= empty=F/B/L/R auto=` | 1 Hz, corner | (`:610-634`) |
| `DBG SYS up= loops= loopMax= ctrl=min/max cpuC= canRx= canTxFail= tec= rec= bt=bytes/lines drop=bytes/lines btFree= cfg=` | 1 Hz | Loop timing, control tick spacing, die temp, CAN errors, Bluetooth link accounting (`main.cpp:1466-1489`) |
| `DBG VESCPROBE asked= frames= replies=` | 1 Hz | (`:1607`) |
| `DBG VESC id= age= frames= erpm= current= duty= fetC= vin= motC= iin= ipk= iinpk= ah= wh= tach= pid= ages=1/2/3/4/5 side=` | 1 Hz per side | CAN status frames (`vesc_monitor.h:381-394`) |
| `DBG VVAL id= age= fault= fetC= motC= imot= iin= iD= iQ= duty= erpm= vin= ah= wh= tach= pid= mos= vD= vQ= st= faults= last= n=asked/replies/lost lat= side=` | 1 Hz per side | COMM_GET_VALUES, polled every 100 ms alternating sides, so 5 Hz per VESC (`vesc_monitor.h:286-310`) |
| `DBG IO spd=pos/raw/S\|F\|- prof=… btn=LRDC pend= act= sel= cur= seated= gl= glMaxUs= pr= bn= bd= bl=` | 1 Hz | Knobs, raw button levels, profile pending/active, modes, per-line glitch/press/bounce/dropped counts (`main.cpp:1491-1526`) |
| `DBG BATT ms lim= rbL= rbR= iinMinL= iinMinR= vinMaxL= vinMaxR= vmin2s= trips=` | 1 Hz | Regen limit in force and read-backs, per-second peaks (`regen_limit.h:477-488`) |
| `DBG BOOT stamp= new= up=` | every 5 s | Firmware hash (`main.cpp:1710`) |
| `DBG VCONF id= cmd= len= off= <hex>` | ≤10/s while a dump streams | MCCONF/APPCONF bytes for `tools/vesc_conf.py` (`main.cpp:1430-1442`) |

### Event lines

`DBG EVT <ms> <kind> …`:

- **Safety brake:** `brake-latch on|off why=`
- **Stop-band guard:** `stop-guard L|R on|off meas= cmd= n=` (≥100 ms apart per side)
- **Settings and storage:**
  - `settings rev=`
  - `settings-saved why= profile= profileOk= mainOk= bytes=`
  - `settings-seeded`
  - `tuning-loaded n=`
  - `tuning-saved bytes=`
  - `tuning-save-failed why=too-large`
  - `profile slot=`
- **Buttons and modes:**
  - `btn <line> down|up`
  - `select A->B cur= seated=`
  - `mode X sel= why=seat-empty|selected`
- **Calibration:**
  - `cal-hold-start held_ms= rpmL= rpmR=`
  - `cal-ignored why=short|moving|stale …`
  - `cal-press held=`
  - `cal-end disarm`
- **Sensor faults:**
  - `would-disarm why=seat-empty|rail|cop-jump …`
  - `rail-disarm raw=`
  - `cop-jump raw=`
  - `cop-jump-live raw=`
- **Regen:**
  - `regen-raise from= to=`
  - `regen-trip vin= iin= limit= why= vmin2s= faultL= faultR=`
  - `regen-soft …`
  - `regen-recover …`
  - `regen-reset why=…`

Other event-type lines:

- `DBG BTN ms src= us= q= k=p|b|g mode= imL= imR= iinL= iinR= rpmL= rpmR= vin=`: one per finished LOW pulse, ≤20/s, with VESC context (`main.cpp:724-762`).
- `DBG REGEN send|set|read|refused|giving-up …` (`regen_limit.h`).
- `DBG VFAULT id= code= name= ms= imot= iin= erpm= duty= vin= fetC= n= side=`: queued, never dropped.
- `DBG VWRITE …` and `DBG VAPPLY …`: VESC writes. `VAPPLY` is retired, `VESC_APPLY_ENABLED = false`.
- `DBG VESCFW id= fw= hw=`.
- `DBG BENCH …`.

Plain-text lines:

- `Knobs: speed n/4 (x m/s, raw) …, profile n/4 …` (on change)
- `Mode: X`
- `Setup successful, ready to drive.`
- `** Calibrated …`, `** Neutral …`, `** Relaxed posture …`, `Reach calibration complete …`, and the rejection messages
- `Empty plate re-zeroed: …`
- `Soft stopping …` / `Clearing soft stop`
- `Profile n unavailable; keeping current settings.`

### Link budget notes

`setup()` documents the design budget (`main.cpp:588-592`): the biggest 20 Hz tick is about 500 B and the 50 ms drain is about 576 B. The `DBG SLIP` comment says the median Bluetooth load rolling in LEAN on 12/02 was 10.5 kB/s of 11.5 kB/s. Bluetooth drops are the norm under load, and `DBG SYS drop=` counts them. **USB is the lossless source** for everything except the pre-gated lines listed above.

## Bench test (`src/bench_test.h`)

A wheels-off drivetrain check. It drives **both wheels with the same command** so the sides can be compared, and logs `DBG BENCH` lines that `tools/bench_report.py` reads. Start it with `chair_config.py set "bench" RUN` (field 110, RAM-only). `main.cpp` runs it every control tick through `updateBench()`, before the calibration early-return (`main.cpp:970-993`, `1039`).

**Start gates** (`refusal`, `:189-202`). The chair must be in DISARM, the seat empty, the safety brake off, and no VESC write running. Both VESCs must have sent STATUS_1 within 200 ms, report no fault code, and turn under 3 RPM. A refusal logs `refused why=…` and clears the field.

**Steps** (`:76-98`, about 65 s):

| Step | Kind | Setpoint | Time |
|---|---|---|---|
| creep3 / creep5 / creep8 | Hold | 3 / 5 / 8 RPM | 3 s each |
| fwd15 / 30 / 60 / 90 | Hold | +15..+90 RPM | 5 s each |
| stopF | Stop | 8 A brake until both wheels are still | ≤ 6 s |
| rev15 / 30 / 60 / 90 | Hold | −15..−90 RPM | 5 s each |
| stopR | Stop | 8 A | ≤ 6 s |
| up1 / down1, stop1, up2 / down2, stop2 | StepChange 0→60→0, Stop | | 3 s steps, stops ≤ 6 s |
| spin90 | SpinUp to 90 RPM: both wheels ≥ 90 %, then hold 1 s | | timeout 6 s |
| brake | 15 A brake from 90 RPM until both < 3 RPM, timed per side | | timeout 6 s |

**Measurements** (`:363-406`, `473-508`). For each hold, per side: mean and standard deviation of motor current and RPM over the last 2 s, and `ok` if the mean is within max(10 %, 1.5 RPM) of the setpoint. Step changes add t90, overshoot % and settling time (±5 % band). The brake step logs time to stop per side.

**Abort** (`:260-293`, `295-311`). Any of these aborts the run:

- mode leaves DISARM
- someone sits down
- the safety brake latches
- a VESC write starts
- a VESC goes silent
- a fault code appears, or the fault-episode count rises
- the field is set back to OFF (`cancelled`)
- a step times out

An abort brakes both wheels at 15 A until they are still, for at most 4 s, then releases. If the mode changed, it just stops and lets the new mode own the motors. **Buttons do not abort** (since 2026-12-01, because of CAL-line noise). Pulses are logged as `DBG BENCH <ms> btn src= us= q= step=`. A qualified press that changes the mode still ends the run as `why=mode`.

**Output.** Up to 12 queued lines of ≤320 B, with 4 reserved for step and abort lines. They are never dropped by a busy link (`main.cpp:1758-1762`). The CAL LED blinks fast (100 ms) during the run. The VESC patcher refuses to start while a run is active.

## Settings, modes and telemetry: discrepancies and suspicious findings

### Bugs and safety-relevant behaviour (code vs. code intent)

1. **A reach calibration is not saved to the main bank** unless something else had already marked the settings dirty. `finishReachCalibration()` writes fields 92-95 with `Field::update()` (`LeanDriveMode.cpp:499-508`), which never calls `refreshDirty()`. `Persistence::save()` then returns `true` without writing when the bank is valid and `dirty_` is false (`Persistence.cpp:95`). The log still shows `mainOk=1`.
   - **Confirmed with a host simulation** (zig-compiled `Persistence` + `Registry`): set reach 2.0 → save → `update(1.5)` → save() = true → reload → reach 2.00.
   - The reach survives only through `writeProfile`, which needs an active profile (`activeProfile >= 0`). On the new Teensy, profile slots are empty unless someone uploaded one, so `activeProfile` stays −1 and **every hold calibration is lost at power-off**.
   - The same applies to the first-boot seed on a Teensy that already has a valid bank.
   - Fix: call `settings::persistence.refreshDirty()` at the top of `saveSettingsToActiveProfile()` (`main.cpp:376`).
2. **The "DISARM-only writes" rule no longer holds.** `main.cpp:1383` passes `writable = DISARM || LEAN`, so **Save, Revert, Defaults and ProfileMove all run in LEAN, moving or not**. The comment at `:1380-1382` says EEPROM saves still wait for DISARM, but only the *automatic* saves do. An explicit Save or a ProfileMove writes EEPROM mid-ride, and that stalls the loop (the code comment says up to 121 ms). A Revert or Defaults mid-ride resets every RAM-only live tuning field (112, 113, 120-132) to its code default at once, then overwrites the tuning store with those defaults 1 s later at standstill.
   - Stale as a result: `Protocol.h:69-71`, CONFIGURATION.md "Applying settings", and the `chair_config.py` docstring and help text ("DISARM only").
3. **Revert or Defaults also wipe the stored live tuning**, even in DISARM. `persistence.load()` and `registry.defaults()` reset the RAM-only fields. Nothing calls `loadTuning()` afterwards (only `activateProfile` does, `main.cpp:500`), and `tuningChangedAt` is armed, so the defaults get saved over the store. In effect "Revert" means "revert persistent settings and factory-reset the live tuning".
4. **The regen limit can jump 3 → 7.5 A without the 2.5 A step rule.** `selectProfile`, Revert and Defaults reset field 111 to 7.5 A through `Field::reset()`, which bypasses `RaiseLimitedField`. `regen::Controller` accepts any requested raise once DISARM and fresh (`regen_limit.h:299-334`). After a suspected battery trip the code says the limit "stays at 3 A until the next power-on or someone raises it" (`drive_constants.h:212-214`), but a profile-knob confirm or a Revert raises it in one step. `drive_constants.h:196` does mention the profile and Revert reset, so this may be intended, but it contradicts the trip-hold comment.
5. **Holding DISARM ≥ 0.5 s enters ASSIST from any mode, LEAN included.** In ASSIST the motors push in the direction the wheel is already rolling: 50 %-duty pulses of up to 25 A, scaled by (speed/knob speed)^0.6. There is no speed cap (the fraction saturates at 1 but the boost stays at the maximum) and no check that the rider is pushing. A rider who holds the stop button gets about 0.5 s of free-wheel, then powered assist. The only visible signal is the DISARM LED blinking at 1 Hz. This is long-standing design (from the original team) but worth a hard look. `PushAssist::minRpm` and `amps` are unused.
6. **The seeded empty-plate values are a channel permutation of the code defaults.**
   - Seed: F/B/L/R = 391/406/427/400 (`main.cpp:635-638`).
   - Defaults: 427/391/406/400 (`lean_layout.h:83-86`). These are the 11-22 per-corner readings mapped to the **2026-12-01** channel order.
   - The seed matches the **pre-12-01** order (old L = front-left = 427). It probably copies a bank that was saved before the rewire and never updated, because auto-zero is RAM-only.
   - `EmptyMaxShift = 30` (`lean_layout.h:240`) refuses an auto-zero when **any** channel is more than 30 counts from the configured value. If the real F reads about 427 against a seeded 391 (a 36-count gap), the empty-seat zero is refused permanently and the corner baselines stay up to 36 counts wrong.
   - To check: read an empty-seat `DBG R` and `DBG CORNER auto=` on the chair.
7. **The seed fires on any Teensy whose byte 4154 ≠ 0xA5**, not only a blank one. Flashing this firmware onto a board with good saved settings overwrites its reach, empty plate, kd and jerk once. Point 1 means the main bank may not even keep the result.
8. **With a profile pending, LEAN cannot be selected.** `profilePress = leanPressed && pendingProfile != NoProfile` blocks LEAN selection in every mode (`ModeStateMachine.cpp:71`, `91`), and `pendingProfile` clears only on a successful activation (`main.cpp:877`). Nudging the profile knob, or a knob that settles on a new band from noise, makes the LEAN button do nothing until a 2 s LEAN-hold confirm in DISARM. That confirm also loads the profile (or logs "unavailable" if the slot is empty).
9. **REMOTE needs an occupied seat to be selected** (the seat gate discards every non-DISARM press, `ModeStateMachine.cpp:46-54`), although REMOTE does not need the seat to stay engaged (`requiresSeat` covers only LEAN and ASSIST). Driving an empty chair remotely is therefore impossible.
10. **The safety brake is unreachable today.** `SENSOR_FAULTS_LOG_ONLY = true` forces "seated" outside DISARM and turns rail and CoP-jump disarms into logs, so `latchSafetyBrake` can never fire. This matches memory "No safety shutoffs yet", but the DISARM LED and brake code paths go untested on the chair.
11. **Lean turn mixing (36) has no effect on the CORNER layout** (the default): its result is overwritten by the turn-authority formula (`LeanDriveMode.cpp:273` vs `289`). It still costs 29 of the 415 profile bytes. The Transition PID (80-85) is also unused and costs 48 B. Retiring these two frees 77 B of profile space, which is the fix for "the next persistent float does not fit".

### Stale help text and comments

- **Fields 112 and 120-132 say "Never saved"** (and the field 113 text too). They are persisted in the tuning store since e5f5e80/4c5cf84. The same is true of the header comments in `DriveSettings.h:58-71`. Field 130 lacks the phrase, which is inconsistent.
- **Field 110 help** says "any button … aborts" and "~60 s". Buttons no longer abort (`bench_test.h:20-24`), and the run is about 65 s.
- `drive_constants.h:98-106` describes defaults 0.1 / 0.07 for fields 97 and 70; they are 0.2 / 0.15. `:157-165` describes the hold-brake gain default as 0.5; it is 0.75. Only the inline trailing comments were updated.
- `main.cpp:1548-1549` says the track width is "the same unmeasured 0.60 m estimate"; `TrackWidthEstimateM = 0.94`. `main.cpp:1784` says "IMU polls … 50 Hz per VESC in LEAN"; `IMU_FAST_MS = 50` gives **20 Hz**.
- `Persistence.h:28` says "one active EEPROM bank" but `load()` says "newest valid bank". There is one bank, and the generation field is always 0.
- `chair_config.py` docstring examples (`"turn reach"`, `"braking current"`, `"max rpm"`) match no current field. It also says "Run `save` to keep it after power-off", but saving is automatic 2 s into DISARM.

### `docs/CONFIGURATION.md` vs code

| Doc says | Code says |
|---|---|
| "Persistence owns the EEPROM banks" | One bank (format v2) plus 7 profile slots, plus a seed byte and a tuning store in `main.cpp` that the doc doesn't mention |
| Set/Save/Revert/Defaults return NotDisarmed in every other mode | Accepted in **LEAN** as well (`main.cpp:1383`) |
| "Save explicitly commits the current values" | Persistent changes auto-save into the main bank and the active profile 2 s after the last change, in DISARM (`main.cpp:1698-1702`) |
| "The default startup selection is REMOTE" | **DISARM** (`DriveSettings.cpp:75`) |
| Upload limit 480 B, "it is at 421" | `ProfileUploadCapacity = 560`, about 538 used (`Protocol.h:25`) |
| Profile Begin total size 1-480 | 1-560 |
| "watchdog can only be shortened from its 100 ms default" | Range 30..**500** ms |
| "control period stays within 4-10 ms" | **2..15** ms |
| "configurable jerk cannot exceed the original 400 RPM/s²" | Max **3000** (default 500; the seed sets 2500) |
| "hard speed restriction remains 45 % of the 11 mph design speed" | `MAX_SPEED = 4.91744 m/s` = **100 %** of 11 mph (`drive_constants.h:10`) |
| "hard acceleration cap remains 2.85 m/s²" | `MAX_ACCEL = 2.85 × 1.3 = 3.705 m/s²` (`drive_constants.h:9`) |
| Profile Chunk "up to 40 payload bytes" | The firmware accepts up to 96 (104-byte request limit); 40 is a dashboard choice |
| Selecting a profile resets every field to default, then applies the profile | True, but `main.cpp` then restores the live tuning store (`:500`), so RAM-only tuning survives a profile change. The doc doesn't say this. |
| Host tests via a g++ command line | The project now uses `python -X utf8 tools\run_tests.py` (zig/clang on Windows) |

---

## VESC / CAN layer

This section covers everything between the Teensy's drive logic and the two VESC motor controllers: the CAN bus, the command frames sent each control tick, the status frames decoded, the request/reply ("buffer") protocol used for GETs and config writes, the read-only health monitor, the live battery-regen limit controller, the Bluetooth-driven VESC config writer, the retired boot-time applier, the settings actually stored in the VESCs' flash, and the laptop tools.

Sources read: `src/vesc_can.h`, `src/vesc_decode.h`, `src/vesc_probe.h`, `src/vesc_monitor.h`, `src/vesc_apply.h`, `src/vesc_apply_data.h`, `src/vesc_patch.h`, `src/regen_limit.h`, the VESC-related parts of `src/main.cpp`, `src/drive_constants.h`, `src/config/DriveSettings.cpp`, `src/config/Registry.h`, `tests/native/regen_limit_test.cpp`, `tools/vesc_set.py`, `tools/vesc_conf.py`, `docs/vesc-config-2026-11-22.txt`, `docs/flash-2026-11-25-brake-guard.md`, every file in `logs/vesc-snapshots/`, `WHERE-WE-ARE.md` and `building-with-charles.md`. All paths are relative to `wheelchair-firmware/`. Where code and docs disagree, the code is described and the disagreement is listed in [Code/doc discrepancies](#codedoc-discrepancies-and-things-worth-a-second-look).

VESC firmware on both controllers: 6.06, hardware `60_MK6` (`docs/vesc-config-2026-11-22.txt:1`). All protocol layouts in the code are taken from vedderb/bldc `release_6_06`.

---

### CAN bus setup

#### Physical and driver configuration

| Item | Value | Where |
|---|---|---|
| Teensy peripheral | `CAN1`, TX pin 22, RX pin 23 | `src/vesc_can.h:13` |
| Driver | `FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16>` (256-frame RX queue, 16-frame TX queue) | `src/vesc_can.h:13` |
| Bit rate | 500 000 bit/s (`VESC_CAN_BAUD`) | `src/vesc_can.h:15` |
| Mailboxes | `setMaxMB(16)`, `enableFIFO()`, `setFIFOFilter(ACCEPT_ALL)` | `src/vesc_can.h:24-31` |
| Init call | `vescBegin(can1)` at the end of `setup()`, followed by `delay(200)` | `src/main.cpp:689-690` |
| VESC side | `can_baud_rate = 2` (500 k in the 6.06 enum) on both VESCs, `can_mode = 0` | newest snapshot dump, decoded; `docs/vesc-config-2026-11-22.txt:214,218` |

#### Frame format

All traffic uses **extended 29-bit identifiers** (`m.flags.extended = 1`, `src/vesc_can.h:45,60`). The VESC convention is used throughout:

```
id = controller_id | (packet_type << 8)
```

(`src/vesc_can.h:9,44,59`). Multi-byte payload values are big-endian and signed (`src/vesc_can.h:10,47-50`).

Receive filtering is done in software. Every received frame is offered to three handlers in `loop()` (`src/main.cpp:1723-1754`):

1. `vescHandleFrame(frame, motors.leftId, measuredMotors[0])`
2. `vescHandleFrame(frame, motors.rightId, measuredMotors[1])` – both drop non-extended frames and frames whose low byte is not that controller's id (`src/vesc_can.h:93-98`), then let `vescDecodeStatus` pick out STATUS_1..5.
3. `vescprobe::handleFrame(frame, probeReply)` – accepts only frames addressed to the Teensy's own CAN id 77 (`src/vesc_probe.h:82-85`).

At most 32 frames are drained per `loop()` pass (`src/main.cpp:1724`); every frame read increments `sysStats.canRx` (reported in `DBG SYS`).

#### Controller IDs and sides

| Side | CAN id | Setting | VESC `controller_id` (appconf) | `m_invert_direction` (mcconf) |
|---|---|---|---|---|
| Left | **2** | `leftVesc`, config id 60, default 2, range 0–253 | 2 | 0 |
| Right | **26** | `rightVesc`, config id 61, default 26, range 0–253 | 26 | **1** |
| Teensy (reply address) | **77** | `vescprobe::PROBE_CAN_ID` | – | – |

- IDs: `src/config/DriveSettings.cpp:202-206` ("Left = 2, right = 26: the real IDs on the chair (confirmed by Mason 2026-11-21). Don't swap."). `validDriveSettings()` requires the two to differ, otherwise both are reset (`src/config/DriveSettings.cpp:392,400-401`).
- They are cached in `motors = {leftVesc, rightVesc}` by `applyRuntimeSettings()` (`src/main.cpp:343`).
- Teensy id 77: "Must not match a VESC (2, 26) or 255 (broadcast)" (`src/vesc_probe.h:16-17`).
- Index convention everywhere in `main.cpp`: `[0]` = left, `[1]` = right (`measuredMotors`, `regen::Inputs::ids`, `vescmon` sides, `'L'/'R'` in log lines).
- `m_invert_direction`: decoded from the full mcconf dumps stored in `logs/vesc-snapshots/2026-12-02-201057.json` (left 0, right 1), matching `docs/vesc-config-2026-11-22.txt:173,496`.

#### CAN packet types used

**Sent by the Teensy**

| Type | Name | Payload | Helper | Used for |
|---|---|---|---|---|
| 0 | `CAN_PACKET_SET_DUTY` | int32 duty × 100 000 | `vescSetDuty` (`src/vesc_can.h:18,67-70`) | **Not called anywhere** in `src/` |
| 1 | `CAN_PACKET_SET_CURRENT` | int32 A × 1000 (signed) | `vescSetCurrent` (`src/vesc_can.h:20,86-89`) | Zero current in DISARM / calibration / bench idle; ASSIST current targets |
| 2 | `CAN_PACKET_SET_CURRENT_BRAKE` | int32 \|A\| × 1000 | `vescSetBrakeCurrent` (`src/vesc_can.h:21,81-84`) | Safety brake, wheel hold brake, bench brake step |
| 3 | `CAN_PACKET_SET_RPM` | int32 ERPM, unscaled | `vescSetWheelRPM` (`src/vesc_can.h:19,74-79`) | LEAN and REMOTE (speed control); bench RPM step |
| 5 | `CAN_PACKET_FILL_RX_BUFFER` | offset u8 + ≤7 data bytes | `LongSender::pump` (`src/vesc_apply.h:128-142`) | Config SET (long buffers) |
| 6 | `CAN_PACKET_FILL_RX_BUFFER_LONG` | offset u16 + ≤6 data bytes | `LongSender::pump` (`src/vesc_apply.h:143-158`) | Config SET, bytes at offset ≥ 256 |
| 7 | `CAN_PACKET_PROCESS_RX_BUFFER` | sender id, 0, len u16, CRC16 | `LongSender::pump` (`src/vesc_apply.h:166-181`) | Config SET, end of buffer |
| 8 | `CAN_PACKET_PROCESS_SHORT_BUFFER` | sender id (77), 0 (= process and reply), COMM command, ≤5 argument bytes | `vescprobe::ask` / `askWith` (`src/vesc_probe.h:49-78`) | Every GET (values, config, firmware version, IMU) |
| 23 | `CAN_PACKET_CONF_CURRENT_LIMITS_IN` | int32 min × 1000, int32 max × 1000 | `regen::encodeLimitsIn` + `vescSendBytes` (`src/regen_limit.h:45,64-76`; `src/main.cpp:1298-1300`) | Live (non-stored) battery current limits |

Packet 24 (`CONF_STORE_CURRENT_LIMITS_IN`, which writes flash) is deliberately **not** used (`src/regen_limit.h:9,44`).

TX accounting: `vescSend` and `vescSendBytes` increment `vescTxFailures()` when `bus.write()` refuses a frame (TX queue full); the count appears as `canTxFail` in `DBG SYS` (`src/vesc_can.h:33-38,51-52,63-64`; `src/main.cpp:1482`). `vescprobe::ask`/`askWith` ignore the return value of `bus.write()` (`src/vesc_probe.h:58,77`), so a refused GET is not counted; it is recovered by the reply timeouts. `LongSender` counts its own refusals (`writeFails`) and retries the same frame on the next loop.

**COMM commands carried inside the buffer protocol**

| COMM id | Name | Where defined |
|---|---|---|
| 0 | `COMM_FW_VERSION` | `src/vesc_probe.h:23` |
| 4 | `COMM_GET_VALUES` | `src/vesc_decode.h:155` |
| 13 | `COMM_SET_MCCONF` | `src/vesc_apply.h:39` |
| 14 | `COMM_GET_MCCONF` | `src/vesc_probe.h:24`, `src/regen_limit.h:46` |
| 16 | `COMM_SET_APPCONF` | `src/vesc_apply.h:40` |
| 17 | `COMM_GET_APPCONF` | `src/vesc_probe.h:25` |
| 65 | `COMM_GET_IMU_DATA` | `src/vesc_decode.h:230` |

**Received by the Teensy**

| Type | Name | Decoded fields (scale) | Where |
|---|---|---|---|
| 9 | `STATUS_1` | int32 ERPM; int16 motor current ÷10 (A); int16 duty ÷1000 | `src/vesc_decode.h:14,92-101` |
| 14 | `STATUS_2` | int32 Ah used ÷1e4; int32 Ah charged ÷1e4 | `src/vesc_decode.h:15,102-107` |
| 15 | `STATUS_3` | int32 Wh used ÷1e4; int32 Wh charged ÷1e4 | `src/vesc_decode.h:16,108-113` |
| 16 | `STATUS_4` | int16 MOSFET temp ÷10 (°C); int16 motor temp ÷10; int16 input (battery) current ÷10 (A); int16 PID position ÷50 | `src/vesc_decode.h:17,114-122` |
| 27 | `STATUS_5` | int32 tachometer (6 steps per electrical revolution); int16 input voltage ÷10 (V); int16 reserved | `src/vesc_decode.h:18,123-130` |
| 5/6/7/8 addressed to id 77 | buffer reply frames | reassembled into `vescprobe::Reply` (up to 1024 bytes), CRC16 checked on `PROCESS_RX_BUFFER`; `PROCESS_SHORT_BUFFER` replies are taken as CRC-ok | `src/vesc_probe.h:80-119` |

Minimum lengths: STATUS_1..4 need 8 bytes, STATUS_5 needs 6; a short frame is ignored without touching the state (`src/vesc_decode.h:93,103,109,115,124`).

#### What the status decoder keeps (`VescStatus`)

`src/vesc_decode.h:21-51`. Per VESC:

- `erpm`, `current`, `duty` (STATUS_1); `ampHours`, `ampHoursCharged`, `wattHours`, `wattHoursCharged` (STATUS_2/3, counters since the VESC booted); `mosfetTempC`, `motorTempC` (reads ≈ −270 or garbage with no motor thermistor), `inputCurrent`, `pidPos` (STATUS_4); `tachometer`, `inputVoltage` (STATUS_5).
- `inputVoltageMax`: highest STATUS_5 voltage since the caller last reset it; `publishMotorLine()` resets it at 20 Hz (`src/vesc_decode.h:40,128-129`; `src/main.cpp:1462-1463`).
- `currentPeak`, `inputCurrentPeak`: the signed value with the largest magnitude since `vescClearPeaks()`, so a 1 Hz line still shows a 20 ms spike (`src/vesc_decode.h:41-43,77-81,139-143`). `logStatus()` (DBG VESC) clears them.
- Counters: `frames` (any status type), `rpmFrames` and `lastRpmMs` (STATUS_1 only), `lastMs` (any type), and per type `typeFrames[5]`/`typeMs[5]` (index 0..4 = STATUS_1..5) (`src/vesc_decode.h:44-50,132-135`).

#### Status rates configured on the VESCs

From the newest snapshot (`logs/vesc-snapshots/2026-12-02-201057.json`), both sides:

| appconf field | Value | Meaning |
|---|---|---|
| `can_status_rate_1` | 50 | group 1 at 50 Hz |
| `can_status_msgs_r1` | **31** (bits 0–4) | STATUS_1, 2, 3, 4, **5** in group 1 → all at 50 Hz |
| `can_status_rate_2` | 5 | group 2 at 5 Hz |
| `can_status_msgs_r2` | 16 (bit 4) | STATUS_5 again, at 5 Hz |

`can_status_msgs_r1` changed 15 → 31 on 2026-12-01 (snapshot `2026-12-01-193307.json` was taken "before set can_status_msgs_r1=31"; the next one, `2026-12-01-220044.json`, reads 31). So STATUS_5 (bus voltage) now arrives at 50 Hz from group 1, plus a duplicate at 5 Hz from group 2. Several code comments still describe STATUS_5 as 5 Hz (see discrepancies).

#### Freshness / timeout rules

Each consumer has its own staleness threshold. All are based on `millis()` stamps in `VescStatus` or `vescmon::Side`.

| Consumer | Test | Threshold | Where |
|---|---|---|---|
| `vescFresh(v, ms)` helper | any status frame, `frames > 0 && now − lastMs ≤ ms` | caller's | `src/vesc_can.h:100-104` |
| Stop-band guard arms only with fresh speed | STATUS_1 (`rpmFrames`, `lastRpmMs`) | 100 ms (`STOP_GUARD_FRESH_MS`) | `src/main.cpp:142-143,295-297` |
| CAL "chair stopped" check | STATUS_1, both sides | 200 ms (`CAL_STATUS_FRESH_MS`) | `src/drive_constants.h:331`; `src/main.cpp:712-715` |
| VESC write gate (`vescpatch::Gate.fresh`) | STATUS_1 | 200 ms (`vescpatch::FreshMs`) | `src/vesc_patch.h:43-44`; `src/main.cpp:1331-1332` |
| Bench test | STATUS_1 | 200 ms (`bench::VescSilentMs`) | `src/bench_test.h:44`; `src/main.cpp:982` |
| Braking lean comp / gyro-yaw "still" | STATUS_1 | 100 ms (`brakecomp::StaleMs`) | `src/brake_lean_comp.h:47`; `src/main.cpp:1535` |
| Regen controller "VESC talking" | any status frame | 500 ms (`REGEN_FRESH_MS`) | `src/main.cpp:1254,1268` |
| Regen bus voltage sample | newer of STATUS_5 and GET_VALUES | 500 ms (`REGEN_SAMPLE_MS`) | `src/main.cpp:1253,1269-1274` |
| Regen battery current sample | STATUS_4 | 100 ms (hard-coded) | `src/main.cpp:1275-1276` |
| Retired applier start | any status frame, both | 500 ms | `src/main.cpp:1768` |
| VESC-side command timeout | no command frame from the Teensy | `timeout_msec` = 250 ms → brakes with `timeout_brake_current` = 5 A | newest snapshot; approved 2026-11-22 (`src/vesc_apply_data.h:8`) |

The VESC-side timeout is what stops the chair if the Teensy hangs: every control tick in every mode sends a command frame to both VESCs (see next section), so the 250 ms timer is refreshed every 5 ms in normal operation.

---

### Motor commands each control tick

#### Tick rate

`updateDrive()` runs once per `settings::controlPeriod` (config id 42, default **5 ms**, range 2–15 ms) (`src/main.cpp:995-1007`; `src/config/DriveSettings.cpp:194-195`). Two command frames (one per VESC) are sent per tick, i.e. 400 command frames/s at the default.

#### Which command, by mode

`src/main.cpp:1198-1243`:

| Condition | Left / right command | Notes |
|---|---|---|
| DISARM with a bench-test step active | `SET_RPM` (bench value, rounded to whole RPM), or `SET_CURRENT_BRAKE` (bench value), or `SET_CURRENT 0` | Same command to both sides (`src/main.cpp:1199-1217`) |
| LEAN or REMOTE | `setMotorPower()` → per wheel either `SET_RPM` or, if the stop-band guard holds that wheel and the hold brake is on, `SET_CURRENT_BRAKE` | `src/main.cpp:1218-1222`, `306-316` |
| DISARM with the safety brake latched | `SET_CURRENT_BRAKE` 15 A (`SAFETY_BRAKE_MOVING_A`) while either wheel ≥ 3 RPM, else 5 A (`SAFETY_BRAKE_HOLD_A`) | `src/main.cpp:44-46,1223-1230` |
| DISARM | `SET_CURRENT 0` (free wheels) | `src/main.cpp:1231-1235` |
| Any other mode (ASSIST) | `SET_CURRENT targets.left / targets.right` (amps from `assistMode`) | `src/main.cpp:1236-1240` |
| Calibration requested or running | `SET_CURRENT 0` to both, then return | `src/main.cpp:1040-1070` |

#### Units and the ERPM conversion

```cpp
constexpr float VESC_ERPM_PER_WHEEL_RPM = 14.5454f * 4.0f;   // = 58.1816
```
(`src/vesc_can.h:22`)

- 14.5454 is the motor-to-wheel reduction (gear and belt); 4 is the motor's pole-pair count (the comment says "8 pole motor ... you need to do half that", `src/vesc_can.h:76-77`). VESC ERPM = mechanical motor RPM × pole pairs, so 1 wheel RPM = 14.5454 motor RPM = 58.18 ERPM.
- `vescSetWheelRPM(bus, id, rpm)` takes **wheel RPM as a float** and sends `lroundf(rpm × 58.1816)` ERPM (`src/vesc_can.h:72-79`). Since 2026-12-02 the argument is a float; before that it was `int32_t`, which quantised every command to whole wheel RPM (0.03 m/s) and turned anything under 1 RPM into 0 (`src/vesc_can.h:72-73`). Resolution now: 1 ERPM = 0.0172 wheel RPM.
- Every measured wheel speed in `main.cpp` is `erpm / VESC_ERPM_PER_WHEEL_RPM` (e.g. `src/main.cpp:161,200,216-217,696,1078,1135,1333-1334,1671`).
- Wheel RPM ↔ m/s: `LINEAR_TO_RPM = 60 / wheelCircumference` (`src/drive_constants.h:8`; refreshed in `src/main.cpp:342`). Default circumference 74.75 in = 1.8987 m (`src/drive_constants.h:6`; setting id 62, range 1.80–2.00 m), so 1 wheel RPM = 0.0316 m/s and 1 m/s = 31.6 wheel RPM = 1838 ERPM. `MAX_SPEED` 4.91744 m/s = 155.4 wheel RPM ≈ 9040 ERPM.
- Current commands: amps × 1000 as int32 (`src/vesc_can.h:83,88`). The brake command sends `fabsf(amps)`: a brake current has no sign (it always opposes motion and never reverses a wheel; `src/vesc_can.h:21`).

The VESC flash's own "setup info" fields (`si_motor_poles` 4, `si_gear_ratio` 3.5, `si_wheel_diameter` 0.61 m) do not match these numbers. They are VESC Tool display fields; the firmware never reads them and always commands in ERPM (see discrepancies).

#### Sign convention

- The **same sign means forward on both wheels**. No sign flip is applied in firmware: `vescSetWheelRPM(can1, motors.leftId, ...)` and `(..., motors.rightId, ...)` receive the wheel RPMs as computed (`src/main.cpp:315-316`).
- The mirror-image mounting is handled in the right VESC: `m_invert_direction = 1` on id 26, 0 on id 2 (newest snapshot dump). The firmware therefore also treats a positive measured ERPM on either side as forward: the chair's rolling speed is the plain mean `0.5 × (erpmL + erpmR)` (`src/main.cpp:199-200,1134-1135`).
- Turning: `halfDiff = 0.5 × (left − right)`; `halfDiff > 0` (left faster) is a right turn with the left wheel on the outside (`src/main.cpp:253,284`).

#### The RPM path in `setMotorPower()` (summary, as far as it touches the VESC)

`src/main.cpp:184-320`. Upstream shaping (lean targets, smoothers, pivot logic) belongs to other sections; the parts that exist because of VESC behaviour are:

1. **Command–measurement clamp.** The forward (mean) part of the command is clamped to the measured mean wheel speed ± `MAX_RPM_COMMAND_DIFF` = 50 RPM, then the commanded turn is added back (`src/main.cpp:245-256`; `src/drive_constants.h:11`, "helps to prevent overcurrent faults").
2. **Turn-brake hold** (`turn_brake_hold.h`): while braking in a turn the outside wheel's command is held at its measured speed so the inside wheel's braking turns the chair; reason: "slowing from speed, both wheels sit on the battery's regen limit, so commanding the inside wheel even lower can't make it slow more" (`src/main.cpp:268-290`; `TURN_BRAKE_MIN_DIFF_RPM` 5, `NO_PLUG_RPM` 15).
3. **Stop-band guard** (`stop_band_guard.h`), the last step before CAN. In speed mode the VESC forces duty to 0 (shorts the motor) for any setpoint under `s_pid_min_erpm`, and at speed that short exceeded the `ABS_OVER_CURRENT` trip (court 2026-11-22, 17:08 R and 18:03 L). While a wheel rolls faster than release, a near-zero or reversed command is replaced with ± `STOP_GUARD_FLOOR_RPM` = 8 RPM (465 ERPM) in the wheel's own direction. Arms above `STOP_GUARD_ENGAGE_RPM` 14, releases below `STOP_GUARD_RELEASE_RPM` 11. Requires STATUS_1 ≤ 100 ms old (`src/drive_constants.h:13-31,169-172`; `src/main.cpp:291-299`). Logged as `DBG EVT <ms> stop-guard <L|R> on|off meas= cmd= n=` (`src/main.cpp:145-153`).
4. **Wheel hold brake**: if the guard holds a wheel and the "Wheel hold brake" setting (id 112) is > 0, that wheel gets `SET_CURRENT_BRAKE` of `min(gain × |measured − wanted|, setting)` instead of the floor RPM (`src/main.cpp:300-316`; `stopguard::holdBrakeAmps`, `src/stop_band_guard.h:79-85`). Gain is setting id 124 ("Wheel hold brake gain"), default `STOP_GUARD_BRAKE_A_PER_RPM_DEFAULT` = 0.75 A/RPM; cap default `STOP_GUARD_BRAKE_MAX_A` = 24 A, chosen to equal the VESC's stored `l_current_min` −24 A (`src/drive_constants.h:49-53,166-168`).

#### Safety brake

An automatic disarm (sensor rail, CoP jump with a dead channel, empty seat) latches `safetyBrake`; in DISARM both VESCs then get brake current until the rider presses DISARM or picks another mode (`src/main.cpp:30-58,1223-1230`). The comment on `SAFETY_BRAKE_MOVING_A` says "VESC braking current limit is 20 A"; the stored limit is now −24 A (see discrepancies). VESC faults do **not** latch the safety brake.

---

### Request/reply protocol (GETs and config buffers)

#### Asking (short buffer)

`vescprobe::ask(bus, vescId, comm)` sends one `PROCESS_SHORT_BUFFER` frame to `vescId`: `[77, 0, comm]` (77 = reply to the Teensy, 0 = process and send the answer back) (`src/vesc_probe.h:48-59`). `askWith` appends up to 5 argument bytes; `COMM_GET_IMU_DATA` uses it to send a 2-byte field mask (`src/vesc_probe.h:61-78`).

#### Receiving (long or short buffer)

`vescprobe::handleFrame` (`src/vesc_probe.h:80-119`) assembles any frame whose id low byte is 77:

- `FILL_RX_BUFFER` (5): `buf[0]` = offset (0–255), then data.
- `FILL_RX_BUFFER_LONG` (6): `buf[0..1]` = 16-bit offset, then data.
- `PROCESS_RX_BUFFER` (7): `buf[0]` = sender's id, `buf[2..3]` = length, `buf[4..5]` = CRC16; reply is complete. `crcOk = len ≤ 1024 && crc16(data, len) == crc`.
- `PROCESS_SHORT_BUFFER` (8): a whole reply in one frame; `crcOk = true`.

CRC: CRC-16/XMODEM (poly 0x1021, init 0) (`src/vesc_probe.h:36-46`).

Fill frames carry no sender id. If two VESCs answered at once their bytes would interleave and both CRCs would fail. Hence the **one-GET-at-a-time rule**, owned by `vescmon::Monitor` (`src/vesc_monitor.h:19-23`): every GET in the system either goes through the monitor's queue or is sent only while the monitor reports `!busy()`.

#### Reply routing in `loop()`

`src/main.cpp:1731-1753`. For each complete reply:

1. If the retired `Applier` is active, it gets the reply (nothing else does).
2. Else, if the Bluetooth `Patcher` is active and the reply is its own (`Patcher::onReply` returns true), it is consumed; config replies are also streamed as `DBG VCONF` so the laptop's view is fresh after a write.
3. Else `vescMonitor.onReply()` consumes `GET_VALUES` and `GET_IMU_DATA` replies.
4. Anything else (firmware version, periodic config probe, regen read-back): if the CRC is good it is passed to `regenControl.onMcconf(side, ...)` (which ignores non-mcconf replies), and then `logProbeReply()` logs it (`DBG VESCFW`) or queues it for hex streaming (`DBG VCONF`).

#### Sending long buffers (`LongSender`)

`src/vesc_apply.h:88-183`. Mirrors VESC's `comm_can_send_buffer`:

- `FILL_RX_BUFFER` frames of 7 data bytes while the offset is ≤ 252, then `FILL_RX_BUFFER_LONG` frames of 6 bytes.
- **One frame per call, at least 2 ms apart** (`micros()` spacing). Reason: VESC 6.06 drops the whole buffer if a fill frame arrives out of order, and frames queued into different FlexCAN mailboxes can leave in mailbox order rather than queue order (`src/vesc_apply.h:118-122`).
- A refused `bus.write` is retried next loop (counted in `writeFails`).
- After the last fill, waits **30 ms** and sends `PROCESS_RX_BUFFER` `[77, 0, len_hi, len_lo, crc_hi, crc_lo]` (`src/vesc_apply.h:165-181`).
- For a 484-byte mcconf SET (command byte + 483): 37 short + 38 long fill frames = 75 frames ≈ 150 ms, then 30 ms, then the process frame. A 279-byte appconf SET is 41 fill frames.

---

### Health monitor (`vesc_monitor.h`)

Read-only: it never commands a motor (`src/vesc_monitor.h:7-8`). One instance, `vescMonitor` (`src/main.cpp:93`), updated every loop with `allowed = !vescJobActive()` (nothing is asked while a VESC write/read job runs) (`src/main.cpp:1787`).

#### Request scheduler

`Monitor::update()` (`src/vesc_monitor.h:135-193`). One request outstanding at a time; when the slot is free, the first of these wins:

1. **Urgent** GET (`queueUrgent`): the regen controller's `GET_MCCONF` read-back. Single slot; a second `queueUrgent` before the first is sent overwrites it (the regen controller then times out and re-asks).
2. **Probe** GET (`queueProbe`): the periodic firmware-version / mcconf / appconf read. Single slot.
3. **`GET_VALUES` poll**: every `POLL_PERIOD_MS` = 100 ms, alternating left/right, so each VESC is polled every 200 ms (5 Hz). The first poll goes to the left VESC (`next_ = 1`, toggled before use). Reason for 100 ms: a VESC holds a fault code for `m_fault_stop_time_ms` = 500 ms (both VESCs) and then clears it; polling each VESC every 200 ms sees a fault at least twice even if one poll is skipped; 5 Hz total (400 ms per VESC) could miss one after a skip (`src/vesc_monitor.h:28-32`).
4. **IMU poll** (`COMM_GET_IMU_DATA`, mask = accel + gyro = `0x01F8`): only if enabled; per VESC every `IMU_FAST_MS` = **50 ms (20 Hz)** in LEAN, `IMU_IDLE_MS` = 200 ms (5 Hz) otherwise, `IMU_SLOW_MS` = 2000 ms for a VESC that missed `IMU_MISS_LIMIT` = 3 polls in a row or returned all zeros (IMU switched off). The VESC not asked last goes first; a slightly late poll keeps its rhythm (`slotMs += interval`), one more than two intervals behind restarts (`src/vesc_monitor.h:62-74,167-192`). Enabled by `VESC_IMU_SLIP_LOG = true` and fast in LEAN (`src/main.cpp:172,1785-1786`). The comment block at `src/vesc_monitor.h:37-61` explains why: the bus and queue figures there were computed for 20 ms; 50 ms was chosen because the first flash went onto a freshly tuned chair; raise it "once a ride has shown canTxFail and loopMax (DBG SYS) unchanged".

Reply timeouts: `REPLY_WAIT_MS` = 150 ms for values/probe/config (a 484-byte config reply is ≈ 20 ms on the bus, a values reply ≈ 3 ms); `IMU_REPLY_WAIT_MS` = 30 ms (`src/vesc_monitor.h:33-35,71-74`). `busy(now)` is true while a reply may still be arriving (`src/vesc_monitor.h:129-133`); a timeout charges the loss to the outstanding side (`chargeLost`). Any finished reply (even a CRC failure) frees the slot; a late IMU reply that arrives while another GET is outstanding keeps the slot marked busy (`src/vesc_monitor.h:198-216`).

#### `GET_VALUES` decode

`vescDecodeValues` (`src/vesc_decode.h:145-216`), 6.06 layout with mask 0xFFFFFFFF. Minimum 54 bytes (through the fault code), full 74 bytes:

`temp_fet` f16/10, `temp_motor` f16/10, avg motor current f32/100, avg input current f32/100, avg Id f32/100, avg Iq f32/100, duty f16/1000, ERPM f32/1, `v_in` f16/10, Ah f32/1e4, Ah charged f32/1e4, Wh f32/1e4, Wh charged f32/1e4, tachometer i32, tachometer abs i32, **fault u8**; then (full reply only) PID pos f32/1e6, controller id u8, MOSFET 1–3 temps 3 × f16/10, avg Vd f32/1e3, avg Vq f32/1e3, status u8 (bit 0 timeout, bit 1 kill switch). The averages reset on every read, so each value is the mean since the previous poll of that VESC.

#### Fault handling

`Monitor::onReply` (`src/vesc_monitor.h:238-266`): when a VESC's fault code differs from its previous reply, the monitor (a) counts a new episode and records `lastFault`/`lastFaultMs` if the new code is non-zero, and (b) queues a `DBG VFAULT` line, including the change back to `NONE`. Fault names come from `vescFaultName()` (`src/vesc_decode.h:300-314`, `mc_fault_code` 0–29: `NONE, OVER_VOLTAGE, UNDER_VOLTAGE, DRV, ABS_OVER_CURRENT, OVER_TEMP_FET, OVER_TEMP_MOTOR, GATE_DRIVER_OVER_VOLTAGE, GATE_DRIVER_UNDER_VOLTAGE, MCU_UNDER_VOLTAGE, BOOTING_FROM_WATCHDOG_RESET, ENCODER_SPI, ..., LV_OUTPUT_FAULT`; anything else `UNKNOWN`).

Fault lines are queued (4 × 160 bytes, oldest dropped when full) and flushed every loop as soon as Bluetooth has room, so a fault line is never dropped for lack of TX space (`src/vesc_monitor.h:269-282,340-354`; `src/main.cpp:1756`).

What acts on a fault code (all of it is outside the monitor, which only reports):

- **Regen controller**: `OVER_VOLTAGE` (code 1) from either VESC is a battery-trip signal → `regen-trip why=fault` and fall-back to 3 A (`src/regen_limit.h:47,278,159-160`). The fault code is passed in only when its GET_VALUES reply is ≤ 500 ms old (`src/main.cpp:1277-1278`).
- **Bench test**: refuses to start or aborts on a fault code or a new fault episode (`src/main.cpp:984-985`; `building-with-charles.md:103-104`).
- **No disarm, no safety brake, no "would-disarm"** line comes from a VESC fault. The firmware's `would-disarm` events (`DBG EVT <ms> would-disarm why=rail|cop-jump`) are sensor checks in `updateDrive()` (`src/main.cpp:1016-1025,1157-1165`), not VESC checks; `SENSOR_FAULTS_LOG_ONLY = true` keeps them log-only (`src/drive_constants.h:184-189`).

#### Periodic probe

Every 5 s (telemetry slot 4 at 1 Hz, every fifth time) one read-only GET is queued, cycling `probeSlot = (probeTick/5) % 6` through left {FW, MCCONF, APPCONF}, right {FW, MCCONF, APPCONF}; a full cycle is 30 s, so each VESC's mcconf is read once every 30 s. Skipped while a VESC job runs (`src/main.cpp:1594-1610`). The replies:

- FW version → `DBG VESCFW id= fw=<major>.<minor> hw=<name> len= crc=` (`src/main.cpp:1411-1417`).
- MCCONF/APPCONF → copied into `confDump` (only if no dump is mid-stream) and streamed 24 bytes per line on odd telemetry ticks as `DBG VCONF id= cmd= len= off= <hex>` (`src/main.cpp:1404-1442,1637-1639`). Decoded on the laptop by `tools/vesc_conf.py` and the dashboard.
- MCCONF is also fed to `regenControl.onMcconf()` (periodic read-back check, below).
- Counters in `DBG VESCPROBE asked= frames= replies=` (1 Hz, `src/main.cpp:1607-1608`).

#### Log lines from this layer

| Line | Rate | Content | Where |
|---|---|---|---|
| `DBG VESC id= age= frames= erpm= current= duty= fetC= vin= motC= iin= ipk= iinpk= ah=/ wh=/ tach= pid= ages=s1/s2/s3/s4/s5 side=` | 1 Hz per side (slots 6 = L, 8 = R) | CAN status frames; `age` −1 = never; per-type ages −1 = never received; clears the peaks | `src/vesc_monitor.h:375-392`; `src/main.cpp:1612-1617` |
| `DBG VVAL id= age= fault= fetC= motC= imot= iin= iD= iQ= duty= erpm= vin= ah=/ wh=/ tach=/ pid= mos=a/b/c vD= vQ= st= faults= last= n=asked/replies/lost lat= side=` | 1 Hz per side (slots 10 = L, 12 = R) | Latest GET_VALUES; `lat` = slowest reply since last line; `age=-1` form when none yet | `src/vesc_monitor.h:287-310`; `src/main.cpp:1618-1621` |
| `DBG VFAULT id= code= name= ms= imot= iin= erpm= duty= vin= fetC= n= side=` | on every fault-code change | | `src/vesc_monitor.h:340-354` |
| `DBG VESCPROBE asked= frames= replies=` | 1 Hz | probe counters | `src/main.cpp:1607` |
| `DBG VESCFW ...` | per FW reply or unrouted reply | | `src/main.cpp:1411-1427` |
| `DBG VCONF id= cmd= len= off= <hex>` | odd 20 Hz ticks while a dump is pending | raw config bytes | `src/main.cpp:1430-1442` |
| `DBG M <ms> curL curR dutyL dutyR iinL iinR pidL pidR accL accR rateL rateR intL intR limit vinL vinR` | 20 Hz | STATUS_1/4 currents and duty; `vin` = highest STATUS_5 since the previous line | `src/main.cpp:1444-1464` |
| `DBG SYS ... canRx= canTxFail= tec= rec= ...` | 1 Hz (slot 4) | CAN frames read, refused command frames, FlexCAN TX/RX error counters from `FLEXCAN1_ECR` | `src/main.cpp:1466-1489` |
| `DBG BATT`, `DBG REGEN`, `DBG EVT regen-*` | see regen section | | `src/regen_limit.h` |
| `DBG VWRITE`, `DBG VAPPLY` | see config-write section | | `src/vesc_apply.h` |
| `DBG SLIP` | 20 Hz in LEAN while rolling, only if TX room | VESC gyro yaw vs wheel yaw | `src/main.cpp:1548-1571,1681-1682` |

Telemetry slots: `publishTelemetry()` runs at 20 Hz; `slot = tick % 20` gives each once-a-second line its own tick, because a single ≈ 700-byte burst lost its tail on the HC-06 (DBG VESC arrived intact only 82–88 % of the time on 2026-11-22) (`src/main.cpp:1573-1641`).

---

### Battery regen limit controller (`regen_limit.h`)

#### Purpose and mechanism

Each VESC limits the current it pushes back into the battery during braking by mcconf `l_in_current_min` (negative). The battery is a Bioenno BLF-4830A, LiFePO4 16s (~53 V), whose protection board trips on charge overcurrent (`src/regen_limit.h:3-6`; `src/drive_constants.h:174-177`). The controller sets this limit **live, without storing it**, via CAN packet 23 `CONF_CURRENT_LIMITS_IN`. In VESC 6.06 `comm_can.c`, packet 23 decodes two `float32` (scale 1e3) values, assigns `l_in_current_min` and `l_in_current_max`, and calls `mc_interface_set_configuration()`; packet 24 would also write flash (`src/regen_limit.h:9-14`). Because the frame sets both limits, `l_in_current_max` is first read from the VESC (`GET_MCCONF`) and sent back unchanged. `mcpwm_foc_set_configuration` stops the motor only when `foc_f_zv` or `foc_hfi_samples` change, so applying it mid-ride does not drop the motor (`src/regen_limit.h:15-18`).

Payload: `int32(round(min × 1000))`, `int32(round(max × 1000))`, big-endian (`src/regen_limit.h:64-76`). Example for 7.5 A with max 30 A: `FF FF E2 B4 00 00 75 30` (−7500 and 30000).

`GET_MCCONF` parse: reply byte 0 = 14, bytes 1–4 = `MCCONF_SIGNATURE` 788332866 (`confgenerator_6_06.h`), `l_in_current_max` at byte 17, `l_in_current_min` at byte 21 (both `float32_auto`, decoded like `buffer_get_float32_auto`) (`src/regen_limit.h:48-53,78-104`).

Pure logic, no Arduino: `main.cpp` builds `regen::Inputs` every loop, sends what `Output` asks for, and passes every `GET_MCCONF` reply to `onMcconf()` (`src/regen_limit.h:30-32`). Unit tests: `tests/native/regen_limit_test.cpp`.

#### Constants

| Constant | Value | Meaning / reason | Where |
|---|---|---|---|
| `REGEN_LIMIT_DEFAULT_A` (`regen::DefaultA`) | 3.0 A | Fall-back value after a suspected trip, silent VESC, read-back mismatch; controller's initial `target_` | `src/drive_constants.h:191`; `src/regen_limit.h:55` |
| `REGEN_LIMIT_BASELINE_A` | 7.5 A per side (15 A into the pack) | Setting's power-on value, and where recovery after a soft fall-back stops. It was 8.5 A from 2026-12-01: "the limit the team settled on, together with the −24 A motor limit" (court, E15); with regen at 3 A the −24 A motor limit made motor current surge to −28..−33 A in a hard stop. On 2026-12-08 the team moved it to 7.5 A; every ride up to 2026-12-05 was at 8.5 A | `src/drive_constants.h:195-233` |
| `REGEN_LIMIT_MAX_A` | 10.0 A per side (20 A into the pack) | Top of the planned test, not a battery rating | `src/drive_constants.h:180-181,192` |
| `REGEN_LIMIT_MAX_RAISE_A` | 2.5 A per write | Raise step limit on the setting (3 → 5.5 → 8 ...); lowering unlimited | `src/drive_constants.h:182-183,193` |
| `MatchA` | 0.01 A | VESC stores int32 mA / 1e3, exact to 1 mA | `src/regen_limit.h:56` |
| `VerifyDelayMs` | 250 ms | Read back only after any GET asked before the send has answered (monitor waits 150 ms) | `src/regen_limit.h:57` |
| `ReadTimeoutMs` | 500 ms | GET_MCCONF reply ≈ 20 ms plus one VALUES poll ahead of it | `src/regen_limit.h:58` |
| `ReadTries` | 3 | then back off | `src/regen_limit.h:59` |
| `ReadBackoffMs` | 5000 ms | after 3 unanswered GETs; the periodic probe still reads every 30 s | `src/regen_limit.h:60` |
| `RaiseWaitMs` | 3000 ms | a raise waiting for read-backs gives up | `src/regen_limit.h:61` |
| `MaxVerifyFailures` | 3 | consecutive verify failures before it stops re-sending to that VESC | `src/regen_limit.h:62` |
| `REGEN_TRIP_RISE_V` | 1.5 V | rise above reference that counts as a trip | `src/drive_constants.h:239-242,270` |
| `REGEN_TRIP_WINDOW_MS` | 2000 ms | reference window | `src/drive_constants.h:243,271` |
| `REGEN_TRIP_MAX_VIN` | 56.5 V | absolute bus limit; 0.5 V under the VESCs' 57 V fault | `src/drive_constants.h:255-256,272` |
| `REGEN_TRIP_REGEN_A` | −2.0 A (summed) | "meaningful regen" | `src/drive_constants.h:257-265,273` |
| `REGEN_TRIP_REST_MAX_A` | +1.0 A (summed) | at or below this a sample counts as rest/regen for the reference | `src/drive_constants.h:243-248,274` |
| `REGEN_TRIP_RECENT_MS` | 300 ms | hold-off after a draw; regen "recent" window; STATUS_4 (50 Hz) and voltage samples don't line up | `src/drive_constants.h:245,266-267,275` |
| `REGEN_TRIP_VIN_VALID` | 40 V | ignore 0/garbage voltages | `src/drive_constants.h:268,276` |
| `REGEN_TRIP_REARM_MS` | 2000 ms | one trip per episode | `src/drive_constants.h:269,277` |
| `REGEN_SOFT_FLOOR_A` | 5.5 A per side | soft fall-back never goes under this; 3 A chattered on 2026-12-01, 5 A did not | `src/drive_constants.h:283-285,292` |
| `REGEN_RISE_TARGET_V` | 1.2 V | rise the lowered limit is sized for, 0.3 V under the trip | `src/drive_constants.h:286-287,293` |
| `REGEN_EST_MIN_A` | 6.0 A summed | a regen stretch must reach this to count as a resistance measurement | `src/drive_constants.h:288-289,294` |
| `REGEN_RECOVER_MS` | 10 000 ms | least time between a soft fall-back / recovery step and the next step up | `src/drive_constants.h:290-291,295` |

VESC-side context (newest snapshot, both sides): `l_max_vin` 57 V, `l_battery_regen_cut_start` 55 V, `l_battery_regen_cut_end` 57 V (the VESC tapers regen to zero between 55 and 57 V and faults `OVER_VOLTAGE` at 57 V), `l_in_current_max` 30 A, stored `l_in_current_min` **−8.5 A**. Since 2026-12-08 that is 1 A above the 7.5 A baseline: a VESC powers up at 8.5 A and the Teensy lowers it (boot sequence below).

#### The setting

`settings::regenLimit`, config id 111, a `RaiseLimitedField` in group 15 "Battery regen test" (`src/config/DriveSettings.cpp:222-234`):

- **RAM only** (`persistent = false`): never saved, never in a profile; starts at **7.5 A at every power-on**, after Revert and after a profile change.
- Range 3.0–10.0 A. A dashboard/CLI write that raises it by more than 2.5 A (+1e-4) is refused (`src/config/Registry.h:281-291`). The firmware's own `set()` bypasses the raise limit (`src/config/Registry.h:295-299`).
- Since 2026-12-05 settings writes are accepted in LEAN as well as DISARM (`src/main.cpp:1376-1384`). A regen raise written in LEAN goes through up to the 7.5 A baseline; above it, `updateRegen()` holds it back until DISARM (below, since 2026-12-15).
- From the laptop: `python -X utf8 tools\chair_config.py set "regen" <A>` (`src/regen_limit.h:7`).

#### Inputs from `main.cpp` (`updateRegen`, every loop)

`src/main.cpp:1245-1317`. Called each loop before `vescMonitor.update()` so a read-back it asks for goes out the same loop (`src/main.cpp:1773`).

- `disarmed` = mode is DISARM.
- `applyDone` = `(!VESC_APPLY_ENABLED || vescApplier.finished()) && !vescPatcher.active()`. With the applier retired this is true except while a Bluetooth VESC write/read runs ("it stores the whole live mcconf") (`src/main.cpp:1260-1261`).
- `ids` = left/right CAN ids.
- `fresh[i]` = any status frame within 500 ms.
- `vin[i]` = newer of STATUS_5 voltage and the GET_VALUES voltage, each only if ≤ 500 ms old; else 0.
- `iin[i]` = STATUS_4 input current if ≤ 100 ms old; else 0. Negative = regen.
- `fault[i]` = GET_VALUES fault code if ≤ 500 ms old.
- `requestedA`: **raise masking**. If the setting is above the controller's target and a raise is not allowed yet (`regenControl.raiseAllowed(in, setting)`: `applyDone && fresh[0] && fresh[1] && ready() && (disarmed || setting <= 7.5)`; the native tests call the same function), `requestedA` is set to the current target, so the controller sees no change and never refuses (and resets) a raise for being early. When the raise is allowed, `DBG EVT <ms> regen-raise from=<target> to=<setting>` is logged and the setting is passed through (`src/main.cpp:1280-1292`).

Outputs handled by `main.cpp` (`src/main.cpp:1293-1316`):

- `send[i].due` → one `CONF_CURRENT_LIMITS_IN` frame to that VESC with `(minA = −target, maxA = maxA as read)`.
- `read = i` → `vescMonitor.queueUrgent(id, COMM_GET_MCCONF)`.
- `resetField` → `settings::regenLimit.set(resetToA)` (RAM only; the dashboard sees it on its next read).
- Queued log lines (8 × 160 bytes, oldest dropped) are written whenever Bluetooth has room.

#### Controller state

The controller is not a single enum state machine; it is a set of flags. Controller-wide (`src/regen_limit.h:657-670`):

- `target_` (A, magnitude): the limit in force, initial 3.0.
- `raisePending_` / `raiseSinceMs_`: a raise waiting for read-backs.
- `resetPending_` / `resetToA_`: tell `main.cpp` to rewrite the setting.
- `adaptive_` / `adaptMs_`: a soft fall-back is in effect and recovery may step back up.
- Trip detector, trip count, per-second extremes for `DBG BATT`, resistance-estimate episode state (`epActive_`, `epPeakA_`, `epRiseV_`, `epLastMs_`, `rEst_`, `rKnown_`).

Per side (`Side`, `src/regen_limit.h:542-558`):

| Field | Meaning |
|---|---|
| `maxKnown`, `maxA` | `l_in_current_max` as read from the VESC; no frame is ever sent before this is known |
| `sentKnown`, `sentA` | what the VESC is believed to hold (magnitude); false at boot and after a silence until a read |
| `readKnown`, `readA` | last read-back, for `DBG BATT` |
| `verify`, `verifyAtMs` | a read-back of the last send is due at `verifyAtMs` |
| `readAsked`, `readAskedMs`, `readTries`, `nextReadMs` | outstanding GET, retry count, back-off |
| `failures` | consecutive verify failures |
| `wasFresh` | edge detection for "VESC went silent" |

`readyToRaise()` / `ready()`: both sides have `maxKnown && sentKnown && !verify` (`src/regen_limit.h:560-566`).

#### `update()` order of operations

`src/regen_limit.h:247-417`, every loop:

1. **Silence check.** For a side that was fresh and is not now: if it was sent or the target is above 3.01 A, `fallback("vesc-silent")`; in all cases clear `sentKnown`, `verify`, `readAsked`, `failures`. Reason: a VESC that stops talking may be rebooting and comes back at its stored value; it is re-read and the read adopted as truth (`src/regen_limit.h:254-269`). With 500 ms freshness, "long enough not to fire on a busy bus, short next to a VESC reboot (> 1 s)" (`src/main.cpp:1251-1252`).
2. **Trip detection** on `vin = max(vinL, vinR)`, `iin = iinL + iinR`, `ovFault = either fault == 1`; also update the `DBG BATT` per-side extremes and the resistance estimate. On a trip: count it, log `DBG EVT <ms> regen-trip vin= iin= limit= why=fault|over|rise vmin2s= faultL= faultR=`, then either `softFallback()` (a `rise` trip with target > 5.51 A and a measured episode) or `fallback()`, and set `force` so the new limit is sent to both VESCs this loop (`src/regen_limit.h:271-297`).
3. **Setting change** (skipped while a reset is pending). If `|requestedA − target| > 0.01`: clear `adaptive_` (a hand-set value stays put). A **lowering** always goes through at once, in any mode. A **raise** is refused with a reason if `!applyDone` → `vesc-apply-pending`, `!disarmed` with a request above the 7.5 A baseline → `not-disarmed` (up to the baseline a raise goes in any mode, since 2026-12-15), a side not fresh → `vesc-silent`, or (not ready for 3000 ms) → `no-readback`; a refusal logs `DBG REGEN refused set= why=` and calls `fallback()` (3 A). Otherwise, once `readyToRaise()`, `target_ = requestedA` (`src/regen_limit.h:299-335`). With `main.cpp`'s raise masking the refusal path is not normally reached.
4. **Recovery** after a soft fall-back (`adaptive_`): only with no reset pending, in DISARM, `applyDone`, both fresh, `readyToRaise()`, and ≥ 10 s since the last step. `want = min(7.5, allowedA())`; if `want ≥ target + 0.5`, step to `min(want, target + 2.5)`, log `DBG EVT <ms> regen-recover from= to= r=<ohm>`, rewrite the setting; reaching ≥ 7.49 A ends adaptive mode. A limit hand-raised above the baseline that soft-falls back therefore recovers to 7.5 A, not to where it was (`src/regen_limit.h:336-356`).
5. Emit `resetField` if pending (`src/regen_limit.h:357-362`).
6. **Sends.** Per side: send if `maxKnown && (force || (fresh && sentKnown && |sentA − target| > 0.01 && failures < 3))`. A side whose holding is unknown is read first, never sent blind; on a trip the frame goes to both regardless (the VESC ignores a frame equal to what it holds). Each send logs `DBG REGEN send set=<A> id= max=`, sets `sentA = target`, and schedules a verify read at `now + 250 ms` (`src/regen_limit.h:364-382`).
7. **Read-backs**, at most one asked per loop. A side wants a read if its verify is due, or its holding is unknown, or a raise is pending and its max is unknown; and only if fresh and not in back-off. If a GET is outstanding for more than 500 ms it is re-asked; after 3 unanswered tries the side backs off 5 s; if that was a verify, log `DBG REGEN set= id= readback=nan ok=0 why=no-reply`, mark the holding unknown, and `fallback("no-readback")` if the target is above 3.01 A (`src/regen_limit.h:384-415`).

#### `onMcconf()` (every `GET_MCCONF` reply, regen's own or the periodic probe's)

`src/regen_limit.h:419-474`:

- Not a parseable mcconf, or side unknown → ignored. Otherwise `maxKnown = true`, record `readA` (= −min).
- **Verify pending**: only a reply to a GET asked after `verifyAtMs` counts (an earlier reply may predate the VESC processing the frame). `ok = |read − sentA| ≤ 0.01 && |max − maxA| ≤ 0.01`. Logs `DBG REGEN set= id= readback= ok=0|1 max=`. On failure: `failures++`, `sentA = read` (what it really holds), log `DBG REGEN giving-up id= readback= failures=` at 3, and `fallback("verify-failed")` if the target is above 3.01 A.
- **First read** since boot or a silence (`!sentKnown`): adopt it, log `DBG REGEN read id= readback= max=`.
- **Periodic read disagrees** with `sentA`: log `DBG EVT <ms> regen-reset why=readback id= readback= expected=`, adopt the read, and `fallback()` if the target is above 3.01 A ("most likely the VESC rebooted").

#### Fall-backs

- **`fallback(why)`** (`src/regen_limit.h:568-579`): `target_ = 3.0`, cancel any pending raise, request the setting be rewritten to 3.0, end adaptive mode. If `why` is given, logs `DBG EVT <ms> regen-reset why=<why> id=<vesc or 0> limit=<old target>`. Called by: `vesc-silent`, `no-readback`, `verify-failed`, periodic read mismatch (no why), a trip of kind `fault` or `over`, a `rise` trip at or below the soft floor, and a refused raise. It **stays at 3 A** until a person raises it (2.5 A per write: 3 → 5.5 → 7.5; in any mode up to 7.5 A) or the Teensy power-cycles.
- **`softFallback()`** (`src/regen_limit.h:621-641`, Charles, court 2026-12-05, E17): on a `rise` trip above 5.5 A with a measured episode. Takes this stop's resistance `rEst = epRiseV / epPeakA` (the worst seen), then `to = floor10(max(5.5, min(allowedA(), target − 1)))` (rounded down to 0.1 A), logs `DBG EVT <ms> regen-soft from= to= r= rise= ipk=`, rewrites the setting to `to`, and enters adaptive mode. Reason: a cold pack showed 0.09–0.12 Ω (vs 0.065 Ω on 12/02), so 12.7 A and 17.0 A of regen lifted the bus 1.6 V and tripped the rise rule while the pack was still taking charge; at the old 3 A fall-back every later hard stop chattered (41 wheel-speed jumps in 15 min, none at 8.5 A) (`src/drive_constants.h:278-282`; `src/regen_limit.h:621-627`).
- **`allowedA()`** (`src/regen_limit.h:611-619`): with a resistance estimate, `clamp(1.2 V / rEst / 2, 5.5, 10)` per side; without one, 7.5.

#### Resistance estimate

`trackResistance()` (`src/regen_limit.h:581-609`): while summed `iin < −2 A`, the bus is valid (≥ 40 V) and a reference exists, an episode tracks the peak charge current (summed) and the peak rise `vin − reference`. Peaks rather than pairs, because voltage arrives at 5 Hz and current at 50 Hz (comment written before STATUS_5 went to 50 Hz). The episode ends 300 ms after the last regen sample; if it reached ≥ 6 A and a rise > 0.2 V, `r = rise / peak` is folded in as `rEst = 0.5 × (rEst + r)` (first one taken as is). Logged figures: 0.065 Ω warm pack (12/02), 0.09–0.12 Ω cold pack (2026-12-05).

#### Trip detector (`TripDetector`)

`src/regen_limit.h:125-215`:

- **Reference** (`floor()`, shown as `vmin2s` in `DBG BATT`): the lowest valid bus voltage over the last 2 s among samples taken at rest or in regen (summed current ≤ +1 A) and more than 300 ms after the last draw above +1 A. Stored in 20 buckets of 100 ms. With no such sample in the window (long discharge) the last reference is held; discharge can only make a rise look smaller. Reason: 2026-12-01 19:46:42 at 3 A, a hard manoeuvre sagged the bus to 49.1 V, it recovered to 51.8 V at −0.8 A, and an all-samples minimum called that a 2.7 V "rise" (`src/drive_constants.h:243-254`).
- **Trip kinds**, in priority order: `fault` (either VESC reports `OVER_VOLTAGE`), `over` (valid bus > 56.5 V), `rise` (valid bus, regen ≤ −2 A summed within the last 300 ms, reference known, `vin − reference > 1.5 V`).
- **Latching**: one trip reported per episode; re-armed only after 2000 ms with no condition true.

#### Boot sequence, as the code runs today

The VESCs' flash now holds `l_in_current_min` = −8.5 A (snapshots from `2026-12-02-193443.json` on). The baseline is 7.5 A since 2026-12-08, so each VESC powers up 1 A above it. The controller starts with `target_ = 3.0` and every side unknown; the setting starts at 7.5 A.

1. As soon as each VESC is fresh, the controller asks `GET_MCCONF` (holding unknown) and adopts the reply: `DBG REGEN read id=2 readback=8.5 max=30.0`.
2. Until **both** sides are known and no verify is outstanding, `main.cpp` masks the 7.5 A setting down to the target (3.0). The side already read now "holds something other than the target", so the controller sends it **3.0 A** in the same loop (`DBG REGEN send set=3.0 id=2`), and likewise for the second side once read.
3. After the 250 ms verifies (`readback=3.0 ok=1`), `ready()` becomes true; in **any mode** (DISARM, LEAN, REMOTE, ASSIST; since 2026-12-15), `DBG EVT regen-raise from=3.0 to=7.5`, both VESCs are sent 7.5 A and verified.

**Superseded 2026-12-15:** `main.cpp` now builds the controller at the 7.5 A baseline, so each VESC gets one 7.5 A frame at its first read (test "main start, armed, VESCs holding -8.5 A: one frame each, straight to 7.5 A, never 3 A"). What follows is the old 3 A start, which the test rigs still use by default. The native test "VESCs holding -8.5 A in flash: read, lowered to 3 A in the same loop, then 7.5 A on both; never 8.5 A again" (`tests/native/regen_limit_test.cpp`) runs `regen::Controller` with `main.cpp`'s masking logic against two simulated VESCs that answer after 20 ms and hold −8.5 A. It produces exactly this: reads answered at t = 30/40 ms and `send set=3.0` to each in that same loop, verifies ok at 300/310 ms, the raise released and `send set=7.5` to both at 310 ms, verified at 580/590 ms; 2 frames per VESC, and from its first frame on no VESC holds more than 7.5 A. So for roughly 0.3 s after the VESCs appear they hold 3 A in RAM, then 7.5 A, whatever mode the chair is in: the "power-on armed" tests run the same sequence in LEAN. Before its first read a VESC runs at the 8.5 A it stored, and a VESC that never answers `GET_MCCONF` is never sent a frame and stays there; the other one then stays at 3 A, since no raise goes out with a side unknown. Until 2026-12-15 the raise waited for DISARM and a 20 s power-on hold ignored LEAN/REMOTE presses until it was done (`press-ignored why=regen-not-raised`); both are gone. Still held back: a raise while a Bluetooth VESC write runs (it would store the live limit), and a raise above 7.5 A outside DISARM (the trip test is done standing).

#### What is logged

| Line | When | Where |
|---|---|---|
| `DBG BATT <ms> lim= rbL= rbR= iinMinL= iinMinR= vinMaxL= vinMaxR= vmin2s= trips=` | 1 Hz (telemetry slot 16). `rb` = last read-back magnitude (−1 none); `iinMin` = most negative battery current (peak regen) and `vinMax` = highest voltage per side since the previous line (cleared each line) | `src/regen_limit.h:476-490`; `src/main.cpp:1625-1636` |
| `DBG REGEN send set= id= max=` | each frame sent | `src/regen_limit.h:375` |
| `DBG REGEN read id= readback= max=` | first read after boot/silence | `src/regen_limit.h:462` |
| `DBG REGEN set= id= readback= ok= max=` | each verify | `src/regen_limit.h:440` |
| `DBG REGEN set= id= readback=nan ok=0 why=no-reply` | verify unanswered 3× | `src/regen_limit.h:408` |
| `DBG REGEN giving-up id= readback= failures=` | 3rd consecutive verify failure | `src/regen_limit.h:451` |
| `DBG REGEN refused set= why=vesc-apply-pending\|not-disarmed\|vesc-silent\|no-readback` | refused raise | `src/regen_limit.h:326` |
| `DBG EVT <ms> regen-trip vin= iin= limit= why=fault\|over\|rise vmin2s= faultL= faultR=` | trip | `src/regen_limit.h:290-291` |
| `DBG EVT <ms> regen-reset why=<vesc-silent\|no-readback\|verify-failed> id= limit=` | fall-back with a reason | `src/regen_limit.h:572-573` |
| `DBG EVT <ms> regen-reset why=readback id= readback= expected=` | periodic read disagrees | `src/regen_limit.h:468-469` |
| `DBG EVT <ms> regen-soft from= to= r= rise= ipk=` | soft fall-back | `src/regen_limit.h:633-634` |
| `DBG EVT <ms> regen-recover from= to= r=` | recovery step | `src/regen_limit.h:347-348` |
| `DBG EVT <ms> regen-raise from= to=` | a masked raise is released (logged by `main.cpp`) | `src/main.cpp:1290-1292` |

#### Interaction with Bluetooth VESC writes

A Bluetooth VESC write reads the whole live mcconf and stores it to flash, including whatever regen limit is live in RAM. So:

- `vescPatchGate()` sets `regenRaised = !regenControl.atOrBelow(7.5)`, and `vescpatch::gate()` refuses a write with `RegenRaised` (16) when any VESC may hold more than 7.5 A or a side's holding is unknown (`src/main.cpp:1328-1330`; `src/regen_limit.h:509-523`; `src/vesc_patch.h:398-399`). Storing 7.5 A is intended (`src/drive_constants.h:226-230`). A write goes to one VESC and stores that VESC's live limit: −7.5 A at the baseline (replacing the −8.5 A in flash on that side only), or the lower value in force after a fall-back. A VESC read at its stored 8.5 A counts as raised until the frame that lowers it has been sent, which is the same loop; the gate does not wait for that frame's read-back, and a failed read-back closes it again.
- `applyDone` is false while the `Patcher` runs, so no regen raise happens during a write (`src/main.cpp:1260-1261`).
- `atDefault()` (`src/regen_limit.h:494-506`) is not used in `src/`; only the tests call it.

---

### VESC configuration writes

Two mechanisms share the same CAN path (GET config → compare → SET whole config with `LongSender` → re-GET → verify). Both write with `COMM_SET_MCCONF`/`COMM_SET_APPCONF`, which **store to the VESC's flash**. The regen controller's packet 23 is the only non-storing write.

#### Boot-time applier (`vescapply::Applier`) – retired

`src/vesc_apply.h:8-34,185-403`; data in `src/vesc_apply_data.h`.

- `VESC_APPLY_ENABLED = false` since 2026-12-01 (`src/vesc_apply.h:38`). Reason: both VESCs reported "already applied" on every boot since 2026-11-22; with fields now changed over Bluetooth, the live config differs from both AFTER and BEFORE, so each job would log a misleading abort at every power-on (it never reverts anything; it writes only when the VESC holds BEFORE byte for byte) (`src/vesc_apply.h:19-28`). `maybeStart()` returns immediately, so it never runs; `main.cpp` still calls it every loop (`src/main.cpp:1768-1772`).
- When enabled, it ran four jobs (left-motor, left-app, right-motor, right-app), once per boot, only in DISARM, starting 30 s after both VESCs were first fresh with no monitor reply in flight, no bench test and no Patcher job (`src/vesc_apply.h:193-207`; `src/main.cpp:1765-1770`). Per job: GET; if equal to target → `ok already applied`; else if equal to BEFORE byte for byte → SET target; else abort with the first differing byte; then re-GET and verify. Motor jobs build the target from the **live** config with patches applied (because the VESC re-measures `foc_offsets_current/voltage` at boot; those bytes, offsets 279–302, are ignored in comparisons via `VESC_MC_VOLATILE`) (`src/vesc_apply.h:56-73,285-344`; `src/vesc_apply_data.h:19-22`). Leaving DISARM paused and restarted the current job from a fresh read (court 2026-11-22: arming mid-run left one VESC written and one not) (`src/vesc_apply.h:209-230`). Timeouts 3000 ms (`REPLY_TIMEOUT_MS`, flash write), 3 tries (`MAX_TRIES`). Every step logged as `DBG VAPPLY job= step= result= why= fills= wfail= proc=`, and after completion every result was repeated every 10 s as `DBG VAPPLY summary i/n ...` (`src/vesc_apply.h:371-390`).
- The record of what was approved on 2026-11-22 (`src/vesc_apply_data.h:3-9,23-27`): mcconf `s_pid_min_erpm` 900 → 300, right `l_current_max/min` 34.81 → 32.68 (match left), `si_battery_cells` 15 → 16, `si_battery_type` Li-ion → LiFePO4; appconf `timeout_msec` 1000 → 250, `timeout_brake_current` 0 → 5 A, `can_status_msgs_r2` 0 → 16 (STATUS_5 at 5 Hz); and the final motor patch `l_current_min` −32.68 → −20 A (court 2026-11-22: brake surge at low speed tripped `ABS_OVER_CURRENT`).

#### Bluetooth writer (`vescapply::Patcher` + `vescpatch`)

**Protocol.** Config-protocol commands routed by `src/config/Protocol.h` (ids ≥ 0x40) to `vescPatchCommand()` (`src/main.cpp:1338-1359`; `src/vesc_patch.h:28-31`):

| Cmd | Name | Request body | Reply body |
|---|---|---|---|
| 0x40 | `CmdPatch` | `side(0 L,1 R) kind(0 mc,1 app) n`, then n × `[off u16 LE, len u8, expect[len], value[len]]` | `result u8, token u8` |
| 0x41 | `CmdStatus` | empty | `token result side kind n`, then n × `[off u16 LE, len, observed[len]]` |
| 0x42 | `CmdRead` | `side kind n`, then n × `[off u16 LE, len u8]` | `result u8, token u8` |

Offsets count from the first config byte (the signature), not the command byte. Limits: `MaxEntries` 8, `MaxEntryBytes` 4; config sizes 483 (mcconf) and 278 (appconf) bytes on 6.06; entries may not overlap; trailing bytes are rejected (`src/vesc_patch.h:33-38,109-151`). `observed` = the live bytes (read or stale) or the read-back (after a write) (`src/vesc_apply.h:602-618`).

**Allowlist** (`src/vesc_patch.h:221-252`; identical table with reasons in `tools/vesc_set.py` `ALLOW`, cross-checked by `tools/tests/test_vesc_set.py`):

| Field | Config | Offset | Type | Bounds |
|---|---|---|---|---|
| `s_pid_kp` | mc | 325 | float32_auto | 0 – 0.05 |
| `s_pid_ki` | mc | 329 | float32_auto | 0 – 0.05 |
| `s_pid_kd` | mc | 333 | float32_auto | 0 – 0.005 |
| `s_pid_kd_filter` | mc | 337 | float16 (/10000) | 0.01 – 1.0 |
| `s_pid_min_erpm` | mc | 339 | float32_auto | 100 – 1500 |
| `s_pid_allow_braking` | mc | 343 | u8 | pinned to 1 |
| `s_pid_ramp_erpms_s` | mc | 344 | float32_auto | 1000 – 50 000 |
| `l_current_max` | mc | 8 | float32_auto | 5 – 40 |
| `l_current_min` | mc | 12 | float32_auto | −30 – −10 |
| `l_in_current_max` | mc | 16 | float32_auto | 5 – 30 |
| `l_in_current_min` | mc | 20 | float32_auto | −10 – −1 |
| `foc_hall_interp_erpm` | mc | 227 | float32_auto | 100 – 2000 |
| `timeout_msec` | app | 5 | u32 | 100 – 1000 |
| `timeout_brake_current` | app | 9 | float32_auto | 2 – 15 |
| `can_status_rate_1` | app | 13 | u16 | 25 – 100 |
| `can_status_rate_2` | app | 15 | u16 | 1 – 50 |
| `can_status_msgs_r1` | app | 17 | u8 | 1 – 31 (must keep bit 0) |
| `can_status_msgs_r2` | app | 18 | u8 | 0 – 31 |

Never motor parameters (R, L, flux linkage, hall table, sensor mode, detection).

**Cross-field rules** on the patched config, using the VESC's own `l_abs_current_max` (mcconf offset 28, read only) (`src/vesc_patch.h:312-342`):
- `l_current_max × 1.5 ≤ l_abs_current_max` (×1.0001 tolerance).
- `|l_current_min| × 2 ≤ l_abs_current_max` ("the 2x rule: braking surges overshoot the setting; court 2026-11-22 tripped ABS_OVER_CURRENT at −32.68 A").
- `can_status_msgs_r1` keeps bit 0 (STATUS_1 = wheel speed).
With today's `l_abs_current_max` (left 49.03 A, right 52.22 A) the left side caps `l_current_min` at −24.5 A and `l_current_max` at 32.69 A.

**Gate at request time** (`vescpatch::gate`, `src/vesc_patch.h:373-405`; inputs from `vescPatchGate()`, `src/main.cpp:1319-1336`), first failing check wins:

1. Another VESC job or the bench test running → `Busy` (4).
2. Target VESC's STATUS_1 older than 200 ms → `StatusStale` (5). A **read** stops here: allowed in any mode at any speed.
3. Other VESC's STATUS_1 older than 200 ms → `StatusStale`.
4. Not DISARM → `NotDisarmed` (2).
5. Regen controller may hold > 7.5 A or a side unknown → `RegenRaised` (16).
6. Safety brake latched → `SafetyBrake` (13).
7. Either wheel ≥ 3.0 RPM (`StillRpm`) → `Moving` (3). The VESC stops the motor while it writes flash (`src/vesc_patch.h:40-42`).

Then `checkRequest` (every entry exactly one allowlisted field → else `NotAllowed` 6) and `checkValues` (each new value in bounds → else `OutOfBounds` 7) (`src/vesc_apply.h:427-440`; `src/vesc_patch.h:285-310`). A refused request logs `DBG VWRITE <ms> L|R mc|app refused why=<name>`.

**Job steps** (`Patcher::update`/`onReply`, `src/vesc_apply.h:405-600`):

1. **Get** (only when the monitor is not busy) → `WaitGet`. Timeout 600 ms (`GET_TIMEOUT_MS`), 3 tries (`GET_TRIES`) → `NoReply` "no config reply; nothing written".
2. On the reply: wrong length → `BadLength` (12). Read-only job → `Ok` with the observed bytes. Else **compare-and-swap**: every entry's `expect` must equal the live bytes, else `Stale` (8), logging `DBG VWRITE <ms> tok= stale at=<off>`. Then cross-field rules on the patched config (`checkTarget`) → `OutOfBounds`. If the patched config equals the live one → `Ok` "already holds these values; nothing written". Else log `cas-ok` → `Send`.
3. **Send**: re-checked every loop with `writeOk = DISARM && !safetyBrake && both fresh (200 ms) && both wheels < 3 RPM` (`src/main.cpp:1774-1780`). If not OK → `Aborted` (11) "nothing written". Otherwise build `[SET cmd] + target` and start the `LongSender`, log `send bytes=`.
4. **WaitSet**: the VESC's SET acknowledgement → log `acked fills= wfail=` → `Verify`. No ack within 3000 ms (`SET_TIMEOUT_MS`, flash write) → log `set-unacked ...; re-reading` → `Verify`. A SET is never re-sent; the re-GET decides whether it landed.
5. **Verify**: re-GET (600 ms, 3 tries → `NoReply` "no read-back; check with vesc_set.py show --live"). Read-back equal to target (ignoring the boot-measured bytes) → `Ok` "written and verified" (or "(acknowledgement lost)"); not acked and still equal to the old config → `NoReply` "nothing written"; anything else → `VerifyFailed` (10), log `verify-diff at=<off>`.

Once the SET is on the bus the job runs to the end regardless of mode (the re-GET is a read) (`src/vesc_apply.h:413-416`). A verified write sets `written_`; `main.cpp` blinks all four mode LEDs for 1200 ms (`src/vesc_apply.h:622-628`; `src/main.cpp:1782-1783`). Every step is a `DBG VWRITE <ms> tok=<n> ...` line, queued (8 × 240 bytes, oldest dropped) and flushed when Bluetooth has room (`src/vesc_apply.h:630-639,679-691`). Start lines list the change as `off:old>new` in hex (`describe`, `src/vesc_apply.h:650-670`). While a Patcher job runs, the monitor sends nothing (`allowed = !vescJobActive()`), and the periodic probe is skipped.

Result codes (`src/vesc_patch.h:46-65`): 0 ok, 1 running, 2 not-disarmed, 3 moving, 4 busy, 5 status-stale, 6 not-allowed, 7 out-of-bounds, 8 stale, 9 no-reply, 10 VERIFY-FAILED, 11 aborted, 12 bad-length, 13 safety-brake, 14 idle, 15 malformed, 16 regen-raised.

---

### Settings stored in the VESCs' flash

#### Source

The newest snapshot is `logs/vesc-snapshots/2026-12-02-201057.json`, written by `tools/vesc_set.py` **before** the write "set s_pid_ki=0.006" (snapshots are taken before each write, never after; `tools/vesc_set.py:450-475`). Its allowlisted fields were read live over CAN; its `dumps` hold the latest complete `DBG VCONF` mcconf/appconf dumps of both sides (decoded here with `tools/vesc_conf.py`'s decoder). `WHERE-WE-ARE.md:20` records the state after that write: `s_pid_kp` 0.012, `s_pid_ki` **0.006**, `s_pid_min_erpm` 150, `l_current_min` −24 A on both sides. No snapshot or dump in the repo shows `s_pid_ki` = 0.006.

#### Allowlisted fields (identical on both sides)

| Field | 2026-11-22 (`docs/vesc-config-2026-11-22.txt`) | Newest snapshot (2026-12-02 20:10) | After that write (per `WHERE-WE-ARE.md`) |
|---|---|---|---|
| `s_pid_kp` | 0.004 | 0.012 | 0.012 |
| `s_pid_ki` | 0.004 | 0.012 | **0.006** |
| `s_pid_kd` | 0.0001 | 0.0001 | |
| `s_pid_kd_filter` | 0.2 | 0.2 | |
| `s_pid_min_erpm` | 900 (300 after the 11/22 apply) | **150** (≈ 2.58 wheel RPM) | 150 |
| `s_pid_allow_braking` | 1 | 1 | |
| `s_pid_ramp_erpms_s` | 25 000 | 25 000 | |
| `l_current_max` | 32.68 (right 34.81 before apply) | 32.68 | |
| `l_current_min` | −32.68 (−20 after apply) | **−24** | −24 |
| `l_in_current_max` | 30 | 30 | |
| `l_in_current_min` | −3 | **−8.5** | |
| `foc_hall_interp_erpm` | 500 | 500 | |
| `timeout_msec` | 1000 (250 after apply) | 250 | |
| `timeout_brake_current` | 0 (5 after apply) | 5 | |
| `can_status_rate_1` / `_2` | 50 / 5 | 50 / 5 | |
| `can_status_msgs_r1` / `_r2` | 15 / 0 (r2 16 after apply) | **31** / 16 | |

History of changes recorded by the snapshot filenames (`why` = the write that followed): 2026-12-01 19:33 `can_status_msgs_r1=31`; 22:00 and 22:03 `l_current_min=-22`; 22:05 `l_current_min=-24`; 22:17 `l_current_min=-20 s_pid_kp=0.006`; 22:34 `l_current_min=-24`; 2026-12-02 19:34 `s_pid_min_erpm=150`; 19:56 `s_pid_kp=0.012 s_pid_ki=0.012`; 20:10 `s_pid_ki=0.006`. `l_in_current_min` reads −7 A in the 22:00 snapshot (a live, non-stored regen value at the time) and −8.5 A from the 2026-12-02 19:34 snapshot on: by then −8.5 A had been stored by a Bluetooth write while the regen controller held 8.5 A (the behaviour described in `src/drive_constants.h:226-230`).

#### Other mcconf/appconf values (from the newest dumps)

| Field | Left (id 2) | Right (id 26) |
|---|---|---|
| `motor_type` / `foc_sensor_mode` | 2 (FOC) / 2 | 2 / 2 |
| `m_invert_direction` | 0 | **1** |
| `l_abs_current_max` | 49.03 A | 52.22 A |
| `l_max_vin` / `l_min_vin` | 57 / 8 V | 57 / 8 V |
| `l_battery_regen_cut_start` / `_end` | 55 / 57 V | 55 / 57 V |
| `l_battery_cut_start` / `_end` | 48 / 44 V | 48 / 44 V |
| `l_max_erpm_fbrake` / `_cc` | 300 / 1500 | 300 / 1500 |
| `l_min_erpm` / `l_max_erpm` | −100 000 / 100 000 | same |
| `l_temp_fet_start` / `_end` | 85 / 100 °C | same |
| `m_fault_stop_time_ms` | 500 | 500 |
| `foc_motor_r` / `foc_motor_l` / flux linkage | 0.0749 Ω / 240.5 µH / 0.017694 Wb | 0.0770 Ω / 239.1 µH / 0.017782 Wb |
| `foc_current_kp` / `_ki` | 0.2405 / 74.89 | 0.2391 / 77.01 |
| `foc_f_zv` | 30 000 Hz | 30 000 Hz |
| `si_motor_poles` / `si_gear_ratio` / `si_wheel_diameter` | 4 / 3.5 / 0.61 m | same |
| `si_battery_cells` / `si_battery_type` | 16 / 1 (LiFePO4) | same |
| appconf `controller_id` | 2 | 26 |
| appconf `app_to_use` / `shutdown_mode` | 3 / 7 | 3 / 7 |
| appconf `imu_conf.type` / `sample_rate_hz` | 1 / 200 | 1 / 200 |

#### How the speed loop settings matter to the firmware

- `s_pid_min_erpm`: below it the VESC's speed mode forces duty 0 (motor short). The stop-band guard floor of 8 RPM = 465 ERPM is 3.1 × the stored 150 ERPM (the code comment computes 1.55 × against 300) (`src/drive_constants.h:13-31`).
- `s_pid_kp`: the hold-brake comment estimates the speed loop's push at "about 0.57 A per RPM at s_pid_kp 0.006" (`src/drive_constants.h:32-36`); the stored value is now 0.012.
- `l_current_min` −24 A: the wheel-hold-brake cap and the regen baseline were chosen against it (`src/drive_constants.h:49-53,200-205`).
- `timeout_msec` 250 / `timeout_brake_current` 5 A: the VESC brakes at 5 A if command frames stop for 250 ms.

---

### Laptop tools for VESC config

All are Windows Python, run as `python -X utf8 tools\<tool>.py`, and need `tools/chair_tap.py` running (Bluetooth bridge on `ws://127.0.0.1:8766`) for anything live.

#### `tools/vesc_set.py` – read and write VESC settings over Bluetooth

(`tools/vesc_set.py:1-24`)

```
vesc_set.py show [field ...] [--live] [--log FILE]
vesc_set.py set [--left|--right|--both] field=value ... [--yes]
vesc_set.py snapshot
vesc_set.py revert logs\vesc-snapshots\<time>.json [--left|--right|--both] [--yes]
```

- `show` decodes the latest `DBG VCONF` dump from the tap log; `--live` issues `CmdRead` jobs instead.
- `set`: checks bounds locally before contacting the chair; reads the target fields **live** (8 per request) plus `l_abs_current_max`; drops values already held; applies the same cross-field rules as the firmware; prints `old -> new` per side. Without `--yes` it is a dry run. With `--yes`: takes a snapshot of every allowlisted field on both sides (plus the latest dumps) to `logs/vesc-snapshots/<YYYY-MM-DD-HHMMSS>.json`, then sends one `CmdPatch` per side and config with the live bytes as `expect` (compare-and-swap), polls `CmdStatus` every 0.25 s for up to 15 s, and prints the read-back (`tools/vesc_set.py:415-509`). A refusal or failure stops later writes and prints the revert command.
- Lost replies: the start request is resent only when the status token shows the chair never received it (`tools/vesc_set.py:292-325`).
- `revert` writes back every allowlisted field that differs from a snapshot, using the exact stored bytes (`tools/vesc_set.py:551-565`).
- Exit codes: 0 done, 2 link trouble, 3 refused, 4 failed (`building-with-charles.md:92`).
- Its `ALLOW` table carries the reason for every bound (`tools/vesc_set.py:79-124`); `RULE_FIELDS` reads `l_abs_current_max` for the rules.

#### `tools/vesc_conf.py` – decode config dumps

(`tools/vesc_conf.py:1-88`) Reassembles `DBG VCONF id= cmd= len= off= <hex>` lines from a tap log (default `logs/live/current.csv`), discards lines garbled over Bluetooth, checks the signature (mcconf 788332866, appconf 2099347128) and decodes every field using the field order parsed from `tools/vesc/confgenerator_6_06.c` (copied from vedderb/bldc release_6_06). `--all` prints every field; otherwise a watch list (`WATCH`) or the fields named. Usage: `python -X utf8 tools\vesc_conf.py [log.csv] [--all] [field ...]`. `docs/vesc-config-2026-11-22.txt` is its `--all` output from 2026-11-22 15:34.

#### `tools/vesc_layout_js.py`

Generates `debugViewer/vesc-conf-layout.js` (the dashboard's decoder for `DBG VCONF` dumps) from the same `confgenerator_6_06.c`; `--check` exits 1 if out of date (`tools/vesc_layout_js.py:1-8`).

#### `tools/chair_config.py`

Sets the Teensy's own settings, including the RAM-only regen limit: `python -X utf8 tools\chair_config.py set "regen" <A>` (`src/regen_limit.h:7`). This is the only route to a live, non-stored battery regen change; `vesc_set.py l_in_current_min=...` stores to flash.

#### Status and analysis tools that read this layer's lines

- `tools/chair_status.py`: VESC L/R status (age, bus V, motor/battery current now and peak, duty, wheel RPM, FET °C, fault), key settings from the latest `DBG VCONF` dump with L/R differences flagged, and the regen block (limit, read-backs, peak regen, trips from `DBG BATT`/`DBG REGEN`); flags `regen-trip`, `regen-reset`, VESC silent/back events (`tools/chair_status.py:12-29,106-148`).
- `tools/chair_sql.py`: tables `vfault` (`DBG VFAULT`), `batt` (`DBG BATT`), `motor` (`DBG M`), `evt` (including `regen-trip`, `regen-reset`, `stop-guard`) (`tools/chair_sql.py:50-74,126-135`).

---

### Code/doc discrepancies and things worth a second look

1. **The VESCs no longer store −3 A of regen.** Flash holds `l_in_current_min` −8.5 A (snapshots from 2026-12-02 19:34). Still written as −3 A: `src/regen_limit.h:5-6,15,24`, `254` ("comes back at its stored -3 A"), `467` ("back to -3 A"); `src/drive_constants.h:178-179` ("DEFAULT 3 A = what both VESCs hold in flash"); `building-with-charles.md:117` ("a Teensy or VESC power cycle is back at 3 A / −3 A"); the test rig's default VESC (`tests/native/regen_limit_test.cpp:207,214,288`).
2. **Boot dip to 3 A (fixed 2026-12-15: `main.cpp` now builds the controller at the 7.5 A baseline, one 7.5 A frame per VESC; the "main start" tests assert it. The text below describes the old start).** Because the controller's initial target is 3 A and `main.cpp` masks the 7.5 A setting until both VESCs are read, each VESC is sent 3 A and then 7.5 A after every Teensy boot (traced above; the native test "VESCs holding -8.5 A in flash: ..." asserts the two frames per VESC). Until 2026-12-08 the dip was 8.5 → 3 → 8.5 A; with the baseline under the stored value it is 8.5 → 3 → 7.5 A.
3. **Every fall-back is sticky at 3 A.** With the baseline at 7.5 A, any VESC silence > 500 ms, unanswered read-back or read mismatch drops the limit to 3 A until someone raises it by hand in two steps (3 → 5.5 → 7.5). The regen comments describe 3 A as matching the VESCs' boot value, which is no longer true.
4. **The write gate lets a fall-back value be stored.** `regenRaised` refuses only limits above 7.5 A. After a fall-back (3 A) or soft fall-back (5.5–6.5 A from the baseline), a `vesc_set.py` write of any field stores that lower `l_in_current_min` to flash.
5. **`s_pid_min_erpm` is 150, not 300.** `src/drive_constants.h:21-24` (FLOOR 8 RPM "1.55x s_pid_min_erpm = 300 (5.2 RPM)", "Both VESCs read back 300"); `tools/vesc_set.py` `ALLOW` comment `[300 ≈ 5.2 wheel RPM; was 900]`; `docs/flash-2026-11-25-brake-guard.md:4,13,20` (historical, correct for its date).
6. **`l_current_min` is −24 A, not −20 A.** `src/main.cpp:44` ("VESC braking current limit is 20 A"); `src/vesc_apply_data.h:23-24` and `docs/flash-2026-11-25-brake-guard.md:13` are historical records.
7. **`s_pid_kp` is 0.012, not 0.006.** `src/drive_constants.h:201-202` ("s_pid_kp 0.006 that were stored on the VESCs") and `src/drive_constants.h:35` ("0.57 A per RPM at s_pid_kp 0.006").
8. **No snapshot reflects the current flash.** `vesc_set.py` snapshots only before a write; the last write (`s_pid_ki` 0.012 → 0.006, 2026-12-02 20:10) is known only from `WHERE-WE-ARE.md:20`.
9. **STATUS_5 is 50 Hz, not 5 Hz.** `can_status_msgs_r1` is 31. Still described as 5 Hz: `src/main.cpp:1248` ("STATUS_5 (5 Hz)"), `src/vesc_monitor.h:49`, `src/regen_limit.h:583-584` ("the voltage arrives at 5 Hz"), `src/drive_constants.h:251` ("5 Hz, see RECENT"), `building-with-charles.md:62` ("msgs_r1 = 15"). `src/vesc_decode.h:36-37` is correct.
10. **IMU poll is 20 Hz per VESC in LEAN, not 50 Hz.** `IMU_FAST_MS` = 50 (`src/vesc_monitor.h:62`). Still "50 Hz": `src/main.cpp:1784`, `building-with-charles.md:47` ("asked 50 times a second in LEAN").
11. **Regen raises no longer wait for `DBG VAPPLY done`.** `building-with-charles.md:117` says raises are refused until the one-shot write finishes (≈ 30–40 s after boot); the applier is retired and `applyDone` is true from boot (`src/main.cpp:1261`). The same doc line omits the soft fall-back and recovery.
12. **Bench RPM step still rounds to whole RPM.** `src/main.cpp:1205-1206` passes `static_cast<int32_t>(lroundf(value))` into `vescSetWheelRPM`, which became float on 2026-12-02 to stop exactly this quantisation.
13. **VESC setup-info fields disagree with the firmware's conversion.** VESC flash: `si_motor_poles` 4, `si_gear_ratio` 3.5, `si_wheel_diameter` 0.61 m. Firmware: 4 pole pairs (8 poles) × 14.5454. The `si_*` fields only affect VESC Tool's displayed speed; commands are ERPM. `src/vesc_can.h:76` says "14 is the gear and belt reduction" while the constant is 14.5454.
14. **Settings writes in LEAN.** `WHERE-WE-ARE.md` ("Settings only change in DISARM. A write sent in LEAN is refused") predates `src/main.cpp:1376-1383` (2026-12-05), which accepts writes in LEAN. For regen this means a raise sent in LEAN shows on the dashboard but is held until DISARM.
15. **Minor.** `vescprobe::ask`/`askWith` ignore `bus.write()` failures (not in `canTxFail`). The monitor's urgent and probe slots hold one request each; a second request before the first goes out overwrites it (the regen controller's 500 ms retry recovers). `vescSetDuty` is unused. `src/main.cpp:1548-1549` calls the track width an "unmeasured 0.60 m estimate"; `brakecomp::TrackWidthEstimateM` is 0.94 m (`src/brake_lean_comp.h:111`). `src/vesc_patch.h:314` cites "32.68 vs 49.03" for both VESCs; the right VESC's `l_abs_current_max` is 52.22 A.

---

## Hardware and I/O

Paths are relative to the repo root (`LEAN-Codebase/`) unless they start with `src/`, `tools/` or `tests/`, which are relative to `wheelchair-firmware/`. The code wins over the docs. Where the two disagree, this section says so.

### The boards

The KiCad project is Mason's "LEAN_Controller", Rev M dated 2026-10-19, with later Rev N/O cleanup notes dated 2026-10-25 (`pcb/README.md:1`, `pcb/docs/README.md:83-92`). It is one project that holds two physical boards (`pcb/docs/README.md:5`):

| Board | Size | What is on it |
|---|---|---|
| Main controller (under the seat) | 100 x 95 mm | Teensy 4.1 (U7) on a carrier, MCP6004 quad op-amp (U1) that conditions the four force sensors, MCP2562 CAN transceiver (U9), both rotary-knob resistor ladders (R49-R58), button pull-ups and filters (R59-R64), LED series resistors (R101-R105), the J22 HC-06 header, and the VESC CAN and COMM headers |
| Control panel | 178.07 x 44.72 mm | Two C&K A10403RNCQ 4-position rotaries (SW101 SPEED, SW102 ACCEL), five red indicator LEDs (D101-D105), and rear headers J11-J21 for the enclosure buttons and the latching power switch |

The boards are joined by five straight pin-to-pin JST-PH harnesses: J4-J11 (speed rotary), J3-J12 ("accel" rotary), J5-J13 (CAL), J10-J14 (10-wire panel I/O) and J23-J17 (power switch) (`pcb/docs/CONTROL_PANEL_WIRING.md:5-11`).

The main board carries no battery or motor current. It powers only the logic and the sensors. Its 5 V comes from the primary VESC through J2 pin 1 (`pcb/csv/connector-pinout.csv`, J2). The PCB notes give two warnings:
- The carrier has no VIN/VUSB isolation. Check this before USB and external 5 V are connected at the same time (`pcb/docs/README.md:63`).
- DISARM is a software input, not an emergency power disconnect (`pcb/docs/README.md:46`).

CAN termination: R36 (120 ohm) is fitted only if this board is a bus endpoint, and R37 is DNP (`pcb/docs/README.md:63`, `pcb/csv/BOM.csv`).

### Teensy 4.1 pin map (firmware view)

The firmware defines the pins in `wheelchair-firmware/src/common.h:12-27`. The PCB README pin table agrees (`pcb/README.md:12-19`). `pcb/csv/teensy-pin-map.csv` uses a column called `old_number`, which is the footprint pad and **not** the Teensy pin (`pcb/README.md:8`).

| Teensy pin | Firmware name | Direction | Net / connector | Hardware detail |
|---|---|---|---|---|
| 0 / 1 | `Serial1` RX / TX | UART | J22 pins 4/5 → HC-06 TXD/RXD | 3.3 V UART, module powered from 5 V (`pcb/docs/BLUETOOTH_WIRING.md:7-14`) |
| 2 | (unused) | none | J22.1 BT EN through R65, which is **DNP** | Not touched by firmware |
| 32 | (unused) | none | J22.6 BT STATE through R66, which is **DNP** | Not touched by firmware |
| 4 | `PIN_CAL_BUTTON` | in, `INPUT_PULLUP` | J5.2 ← panel J13 ← J18 | No external pull-up. Firmware pull-up is required (`pcb/docs/CONTROL_PANEL_WIRING.md:36`) |
| 24 | `PIN_LEAN_BUTTON` | in, `INPUT_PULLUP` | J10.3 ← J14.3 ← J19 | 10 k external pull-up, 1 k series, 100 nF (R59/R60) |
| 25 | `PIN_DISARM_BUTTON` | in, `INPUT_PULLUP` | J10.4 ← J20 | Same filter (R61/R62) |
| 26 | `PIN_REMOTE_BUTTON` | in, `INPUT_PULLUP` | J10.5 ← J21 | Same filter (R63/R64) |
| 27 | `PIN_CAL_LED` | out | J10.6 through R101 1 k | Active high. About 1-2 mA |
| 28 | `PIN_LEAN_LED` | out | J10.7 through R102 | |
| 29 | `PIN_DISARM_LED` | out | J10.8 through R103 | |
| 30 | `PIN_REMOTE_LED` | out | J10.9 through R104 | |
| 31 | `PIN_CONNECTED_LED` | out | J10.10 through R105 | PCB calls it "Remote-connected LED". **Firmware uses it as the profile indicator** (see below) |
| A0 (GPIO 14) | `PIN_SPEED` | analog in | J4.1 (SPEED_ADC) | 4.7 k pull-up R49, 100 nF C2 |
| A1 (GPIO 15) | `PIN_ACCEL` | analog in | J3.1 (ACCEL_ADC) | 4.7 k pull-up R54, 100 nF C1. **Firmware uses this knob as the profile selector, not acceleration** |
| A15 (pin 39) | `PIN_F` | analog in | J8 / FSR3 | Conditioned by U1 MCP6004 |
| A17 (pin 41) | `PIN_B` | analog in | J6 / FSR1 | |
| A14 (pin 38) | `PIN_L` | analog in | J9 / FSR4 | |
| A16 (pin 40) | `PIN_R` | analog in | J7 / FSR2 | |
| 22 / 23 | CAN1 TX / RX | CAN | U9 MCP2562 → J2 (primary: 5V, CANH, CANL, GND) and J1 (secondary: NC, CANH, CANL, NC) | `VescBus = FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16>` (`src/vesc_can.h:13`) |

Firmware also uses these peripherals:
- **USB `Serial`** at 115200 (`src/main.cpp:596`). Every telemetry line goes to USB as well as Bluetooth. `Telemetry::write` always writes `Serial` first (`src/telemetry/Telemetry.cpp:20`). The CSV header goes only to USB (`Telemetry.cpp` `publish`). Nothing reads USB input. `Serial.read` and `Serial.available` are never called in `src/`.
- **`Serial1`** at 115200 to the HC-06 (`src/main.cpp:597`):
  - TX buffer enlarged by 1024 bytes (`main.cpp:593-598`).
  - RX buffer enlarged by 256 bytes, so that a framed VESC-patch request of about 106 bytes survives a slow loop (`main.cpp:599-602`).
  - PacketSerial (COBS) runs on `Serial1`. Its handler is `onBluetoothPacket` (`main.cpp:604-605`, `330-336`).
- **Not used:** `Serial2`, I2C (`Wire`) and SPI. The Teensy has no IMU of its own. The only IMUs are inside the VESCs (see "Gyro / IMU").
- **EEPROM** holds the settings bank, 7 profile slots, a seed-done marker byte, the "live tuning store", and the 4-byte build stamp in the last 4 bytes (`main.cpp:396-424`, `563-584`, `615-645`).
- **FlexCAN error counters** (`FLEXCAN1_ECR`) and the die temperature (`tempmonGetTemp()`) are read for `DBG SYS` (`main.cpp:1472-1489`).

### Force sensors (seat plate)

The four FSRs sit under the seat plate. Their signals pass through U1 MCP6004 to A14-A17.

- **ADC setup:** 12-bit resolution, hardware averaging of 4 (`analogReadResolution(12); analogReadAveraging(4);`, `src/main.cpp:656-657`).
- **Per control tick:** `LeanDriveMode::sampleSensors()` reads all four channels once, then takes a **median of the last 3 samples** per channel (`src/driveModes/LeanDriveMode.cpp:110-143`). This was added 2026-12-01 because single-tick spikes under motor load moved the CoP by about 2.8 in. The cost is one tick (5 ms) of lag.
- **Calibration** averages several reads per channel, 2 ms apart (`averageRaw`, `LeanDriveMode.cpp:35-49`).
- **Rail fault:** a raw reading at or below `SensorRailLow = 340` or at or above `SensorRailHigh = 4000` counts as a shorted, open or unplugged channel (`src/driveModes/LeanDriveMode.h:64-69`). An unloaded amplifier reads about 372 counts. With `SENSOR_FAULTS_LOG_ONLY = true` (`src/drive_constants.h:189`), a rail or CoP-jump fault only logs `DBG EVT would-disarm`. It does not disarm.
- **Outside LEAN** the sensors are still sampled at 20 Hz for display (`main.cpp:1642-1644`).
- **Telemetry:** raw counts go out at 20 Hz as `DBG R <ms> F B L R` (`main.cpp:1651-1653`). The 1 Hz `DBG SENSORS` line (`LeanDriveMode.cpp:603`) carries raw, floors, seat load, `seated`, `railed` and `layout`.

**Channel to physical corner.** The default layout is the corner layout. Channel names are historical, so F, B, L and R do not mean directions (`src/driveModes/lean_layout.h:8-11`). The current mapping is from `CornerPositions` (`lean_layout.h:64-75`), re-mapped 2026-12-01 after a rewire and a press test. Plate coordinates are in inches, origin at the old plus centre, +x toward the rider's right, +y forward.

| Channel | Pin | Connector | Corner | Plate position (in) |
|---|---|---|---|---|
| F | A15 | J8 / FSR3 | front-left | (-5.75, 3.0) |
| B | A17 | J6 / FSR1 | back-left | (-5.75, -4.1875) |
| L | A14 | J9 / FSR4 | back-right | (5.3125, -4.25) |
| R | A16 | J7 / FSR2 | front-right | (5.375, 2.9375) |

> Discrepancy: `pcb/README.md:21` says "Firmware sensor roles: J6/A17 back, J7/A16 right, J8/A15 front, J9/A14 left". That was the old **plus** layout (used until 2026-11-22). The corner layout is the default, and its channel-to-corner map changed again on 2026-12-01.

### Rotary knobs (`src/drive_knobs.h`)

**Hardware.** Each knob is a C&K A10403RNCQ: single pole, 4 positions, non-shorting (break-before-make). The common goes to one analog pin with a 4.7 kΩ pull-up to 3.3 V. Each detent grounds the common through its own resistor: 1 k, 2.2 k, 4.7 k or 10 k (1%) (`src/drive_knobs.h:7-11`; `pcb/docs/ROTARY_WIRING.md:36-46`).

**Expected readings.** The divider ratio is R/(4700+R). At 12 bits that gives **718 / 1306 / 2048 / 2786** counts (`drive_knobs.h:10`). An open common (unplugged cable, or between detents) reads about 4095 and is **invalid, not 100%**.

> Discrepancy: `pcb/docs/ROTARY_WIRING.md` and `pcb/csv/rotary-voltage-check.csv` give **10-bit** counts (179/326/512/696, accept windows 133-225 / 277-378 / 461-562 / 645-746). The firmware runs the ADC at 12 bits and has its own band edges.

**Decoding** (`drive_knobs.h:22-46`):
- `MinValidRaw = 300`. Anything below is a short to GND, so invalid.
- `BandMax = {1011, 1676, 2416, 3440}`. Each edge is the midpoint between neighbouring nominal readings. The last edge is the midpoint between 2786 and 4095. Anything above 3440 is open, so invalid.
- `classify(raw)` returns 0..3, or `Invalid = -1`.

**Debounce** (`RotarySwitch`, `drive_knobs.h:57-134`):
- Sampled every `SampleMs = 20` ms (`main.cpp:541-558`).
- A new position is accepted after `StableReads = 3` identical valid reads (about 40 ms). This matches the 40 ms that `ROTARY_WIRING.md` suggests.
- An invalid reading shorter than `FaultHoldMs = 200` ms keeps the last good position. This rides through the open gap between non-shorting detents.
- Invalid for 200 ms or longer means **faulted**. The position falls back to **0 (slowest)** until 3 matching valid reads arrive.
- At power-on, `seed()` accepts a valid reading immediately. An invalid power-on reading leaves position 0 (`main.cpp:658-666`).

> Deviation from the PCB doc: `ROTARY_WIRING.md` recommends that both inputs start *invalid*. The firmware starts them at position 0 (slowest) and not faulted.

#### SPEED knob (A0) behaviour

- `userMaxSpeedMS = SpeedFraction[pos] * MAX_SPEED`, with `SpeedFraction = {0.25, 0.50, 0.75, 1.00}` (`drive_knobs.h:31,34`; `main.cpp:363`).
- `MAX_SPEED = 4.91744 m/s` (`src/drive_constants.h:10`), so the four positions give **1.229 / 2.459 / 3.688 / 4.917 m/s**.
- **LEAN** (`knobCapsOnly = true`, `main.cpp:175-181`, `193-210`): the lean targets are fractions of `MAX_SPEED`, and the knob **only caps** top speed. Every position drives exactly like position 4 until the cap is reached (Charles/Mason, 2026-12-02). The smoother's speed blend also uses `MAX_SPEED` in LEAN (`main.cpp:218-220`).
- **REMOTE** (`knobCapsOnly = false`): the targets are fractions of the knob's speed (`main.cpp:211-215`), so full joystick equals the selected top speed.
- **Turning the knob:**
  - Up takes effect at once.
  - Down lowers the cap no faster than `MAX_ACCEL = 2.85*1.3 = 3.705 m/s²` (`knobs::slewDown`, `drive_knobs.h:138-144`; `main.cpp:190`).
- **ASSIST** uses `userMaxSpeedMS * LINEAR_TO_RPM` as its speed limit (`main.cpp:1187-1189`).

> **Known hardware fault: SPEED knob position 2 reads as an open circuit.** The raw value is about 4093 (`experiments/README.md:504`; `wheelchair-firmware/WHERE-WE-ARE.md:131`). Because of the decoder above, after 200 ms the knob is *faulted* and falls back to position 0, which `DBG IO` shows as `spd=1/4093/F`. Riders see position 2 behave like position 1. The likely culprit is the 2.2 k leg: R51, J4.3/J11.3, or SW101 terminal 2. It is on the "Known hardware, for later" list.

#### "ACCEL" knob (A1): profile selector in firmware

The PCB, `ROTARY_WIRING.md` and `connector-pinout.csv` J3 call this the acceleration knob (25/50/75/100%). **The firmware uses it as a 4-position rider-profile selector** (`profileKnob`, `main.cpp:63-67`, `541-558`).

- `knobs::AccelFraction` and `accelLimitMS2()` still exist (`drive_knobs.h:32,35`) but no code in `src/` uses them. Only `tests/native/drive_knobs_test.cpp:51-58` calls them.
- **At power-on:** a valid position activates that profile slot directly (`activateProfile`, `main.cpp:661-665`).
- **While running:**
  1. A settled new position becomes `pendingProfile` (`main.cpp:551-555`).
  2. It is applied only if the rider is **seated, in DISARM (selected and current), and holds LEAN for 2 s** (`src/ModeStateMachine.cpp:42-83`, the 2000 ms check at `:79`).
  3. Any DISARM or REMOTE press cancels it.
  4. Activation reloads that slot's settings, re-applies the live-tuning store, and resets lean, assist and the PIDs (`main.cpp:495-512`).
- The dashboard README agrees: "Slots 1–4 correspond to the wheelchair's profile knob" (`debugViewer/README.md:78-83`).

### Buttons (CAL, LEAN, DISARM, REMOTE)

**Electrical.** All four are active-low with `INPUT_PULLUP` (`main.cpp:667-671`). The three mode lines also have 10 k external pull-ups and 1 k/100 nF filters on the board. CAL has neither.

**Capture.** CHANGE interrupts on all four lines only timestamp edges (`onButtonChange`, `main.cpp:352-358`, `683-686`). Qualification happens in `loop()` through `btnguard` (`src/button_guard.h`; `main.cpp:764-879`). The line order everywhere is lean, remote, disarm, cal (`main.cpp:106-107`).

**Qualification times** (`src/drive_constants.h:301-338`):

| Item | Constant | Value |
|---|---|---|
| LEAN, REMOTE, CAL press | `BUTTON_QUALIFY_MS` | 20 ms of unbroken LOW |
| DISARM press | `DISARM_QUALIFY_MS` | 5 ms |
| Release | `BUTTON_RELEASE_MS` | 20 ms of unbroken HIGH |
| Bounce window (telemetry classification only) | `BUTTON_BOUNCE_MS` | 50 ms |
| `DBG BTN` lines | `BUTTON_LOG_PER_S` | at most 20/s |
| Calibration start | `CAL_HOLD_MS` | CAL pressed for 20 ms, in LEAN, both wheels under `CAL_STILL_RPM = 2` with STATUS_1 fresher than `CAL_STATUS_FRESH_MS = 200` |
| Dynamic reach calibration (ends in DISARM on release) | `CAL_REACH_HOLD_MS` | CAL held 4000 ms |

A line that is already LOW at power-on counts as held, not pressed (`main.cpp:667-681`).

**Telemetry.**
- `DBG EVT btn <line> down|up` for each qualified press and release.
- `DBG BTN` for each finished LOW pulse, classified press/bounce/glitch and logged with mode, currents, RPM and battery voltage (`main.cpp:724-762`).
- 1 Hz `DBG IO` counters (`main.cpp:1491-1526`).

### LEDs

`updateModeLEDs()` is at `main.cpp:881-925`. `updateProfileLED()` is at `main.cpp:514-539`.

| Situation | LEAN (28) | DISARM (29) | REMOTE (30) | CAL (27) |
|---|---|---|---|---|
| A setting changed over Bluetooth, or a VESC write landed | All four blink at 150 ms for `SETTINGS_FLASH_MS = 1200` | ← | ← | ← |
| LEAN | on | off | off | `leanMode.calibrationLEDOn()` |
| REMOTE | off | off | on | off |
| DISARM | off | steady = wheels free; **blinking at 200 ms = safety brake latched** | off | fast 100 ms blink = bench test running |
| ASSIST | off | blinks at 500 ms (`ModeStateMachine.h:49`) | off | off |
| Boot with a new build stamp | Chase: LEAN → DISARM → REMOTE → CAL, 70 ms each, 3 rounds (`newFirmwareSignal`, `main.cpp:559-584`) | | | |

**"CONNECTED" LED (31) is the profile indicator.**
- Solid on while a profile change is pending.
- Otherwise it blinks N times (N = active profile 1..4), with 200 ms pulses and a 2 s gap (`main.cpp:514-539`).
- Nothing in firmware tracks the remote's or the HC-06's connection state. The BT STATE pin is DNP.

### CAN bus to the two VESC 6s

**Bus settings** (`src/vesc_can.h:6-31`):
- 29-bit extended IDs at **500 kbps**. ID = `controller_id | (packet_type << 8)`, big-endian payloads.
- FIFO with an accept-all filter, 16 mailboxes. RX queue 256 frames, TX queue 16.
- A refused TX increments `vescTxFailures()`, which `DBG SYS` reports as `canTxFail` (`vesc_can.h:33-53`).

**VESC IDs** (`src/config/DriveSettings.cpp:202-206`): left = **2**, right = **26**, settings 60/61. The comment says "the real IDs on the chair (confirmed by Mason 2026-11-21). Don't swap."

**Commands sent:**

| Packet type | Name | Payload |
|---|---|---|
| 1 | `SET_CURRENT` | amps × 1000 |
| 2 | `SET_CURRENT_BRAKE` | \|amps\| × 1000 |
| 3 | `SET_RPM` (ERPM) | wheel RPM × `VESC_ERPM_PER_WHEEL_RPM` |

`VESC_ERPM_PER_WHEEL_RPM = 14.5454 × 4 = 58.18` (`vesc_can.h:18-22`, `67-89`). This is the 14.55:1 reduction times 4 pole pairs.

**Status in.** The `STATUS_1..5` frames are decoded by `vescHandleFrame` (`vesc_can.h:91-98`; types in `src/vesc_decode.h:14-18`).
- STATUS_1-4 arrive at 50 Hz.
- STATUS_5 arrives at 5 Hz with `can_status_msgs_r2 = 16` (`vesc_decode.h:24-37`).
- `loop()` drains up to 32 frames per pass (`main.cpp:1723-1754`).

**GET requests** go one at a time through `vescmon::Monitor`, with replies sent to `PROBE_CAN_ID = 77` (`src/vesc_probe.h:17`; `src/vesc_monitor.h:16-35`):
- `COMM_GET_VALUES` at `POLL_PERIOD_MS = 100`, alternating sides, so each VESC is asked every 200 ms.
- A firmware/MCCONF/APPCONF probe every 5 s, cycling (`main.cpp:1594-1611`).
- IMU polls (next section).

**Control tick.** The wheel command and PID tick runs every `controlPeriod` = **5 ms** by default (setting 42, range 2-15 ms, `DriveSettings.cpp:194-195`; `main.cpp:995-1009`). Telemetry is published at 20 Hz (`Telemetry::due`, 50 ms, `src/telemetry/Telemetry.cpp:11-17`).

### Gyro / IMU (`src/gyro_yaw.h`): wheel-slip log and turn lean compensation input

**Purpose.** Added 2026-12-05 for a wheel-slip log: the rider felt the wheels slip in fast turns, but every speed in the telemetry comes from the motors, and a gyro measures the chair's real turn rate. The header still says "LOG ONLY: nothing here reaches a motor command" (`gyro_yaw.h:3-4`). **That is no longer true.** Since the 12:39 ride on 2026-12-05, `updateDrive()` feeds the averaged gyro yaw rate into the turn lean compensation (setting 125, default 0.235 in per m/s²) whenever either estimator has a fresh reading, and falls back to the wheel-speed estimate otherwise (`main.cpp:1099-1113`, `brakecomp::Compensator::lateralShiftFromYaw`). So the gyro moves the CoP's x that the lean command uses, and it does reach the motors. With setting 125 at 0, or `VESC_IMU_SLIP_LOG = false`, it is log-only again.

**Which IMU.** The BMI160 inside each **VESC 6** is read over CAN with `COMM_GET_IMU_DATA = 65` and mask `VESC_IMU_ACC | VESC_IMU_GYRO` (`src/vesc_decode.h:219-240`). The units are accel in g (±16 g) and gyro in deg/s (±2000), with the VESC's `rot_*` set to 0. The Teensy has no IMU.

**Poll rate** (`src/vesc_monitor.h:37-74`):

| Condition | Constant | Interval |
|---|---|---|
| In LEAN | `IMU_FAST_MS` | **50 ms (20 Hz per VESC)** |
| Otherwise | `IMU_IDLE_MS` | 200 ms (5 Hz) |
| VESC silent for `IMU_MISS_LIMIT = 3` polls, or returning all zeros (IMU off) | `IMU_SLOW_MS` | 2000 ms |
| Reply timeout | `IMU_REPLY_WAIT_MS` | 30 ms |

The switch is set by `VESC_IMU_SLIP_LOG = true` (`main.cpp:172`) and `enableImu`/`setImuFast` (`main.cpp:1784-1787`).

**How yaw rate is computed** (`gyroyaw::Estimator`, `gyro_yaw.h:108-195`). There is one estimator per VESC, and the two are never averaged.
1. **Standstill detection.** Both wheels must be under `StillWheelRpm = 2.0` with fresh status (`wheelsStill`), held for `SettleMs = 500` ms. The accel magnitude must be within `GravityToleranceG = 0.2` g of 1 g, and the gyro magnitude at most `StillGyroDps = 10` deg/s.
2. **Learning at standstill.** The accelerometer gives the vertical in the IMU's own axes, so mounting orientation does not matter. The gyro reading gives its offset. Both are low-passed with `StillTauS = 1.0` s, weighted by the real gap between samples.
3. **Ready.** The estimator reports nothing until `ReadyMs = 1000` ms of accepted standstill has been learned. Samples more than `StretchGapMs = 500` ms apart do not count as one stretch.
4. **Yaw.** `yaw = ((gyro − offset) · up) / |up| × π/180` in rad/s (`gyro_yaw.h:158-164`). Positive means the chair is turning toward the rider's left. The result is `nan` if the sample is older than `StaleMs = 100` ms.
5. **Wheel-implied yaw** for comparison: `yawFromWheels = (vR − vL) / track` (`gyro_yaw.h:78-81`), with `brakecomp::TrackWidthEstimateM = 0.94` m (tape-measured on 2026-12-05, `src/brake_lean_comp.h:102-111`).

**Output.** `DBG SLIP <ms> yawWheels yawGyroL yawGyroR ageL ageR accL accR curL curR` goes out at 20 Hz, only in LEAN while rolling (`gyro_yaw.h:89-105`; `main.cpp:1548-1571`, `1678-1682`). It is sent last in each tick and only if it fits the TX buffer, so it is never the reason another line gets dropped.

**Caveats:**
- The sign of each VESC must be confirmed on the chair by spinning left on the spot (`gyro_yaw.h:20-30`).
- On a slope, or while the chair leans in a turn, a little pitch or roll rate leaks in.

> Stale comments:
> - `main.cpp:1549` says the track width is "the same unmeasured 0.60 m estimate". The constant is now the measured **0.94 m**.
> - `main.cpp:1784` ("50 Hz per VESC in LEAN") and `vesc_monitor.h:38-40` ("every 20 ms, 50 Hz") are stale. `IMU_FAST_MS = 50` gives **20 Hz**. `vesc_monitor.h:57-61` admits this.

### Power switch and VESC COMM

The panel latching switch (J16) pulls `VESC_PWR_SW` to GND. The path is J16 → J17 → J23, then to J24.8 (primary COMM) and J25.8 (secondary). J24.3 provides the primary's ground. **Do not fit a ground lead to the secondary VESC** (`pcb/docs/POWER_SWITCH.md:24-43`). Whether the latching switch works with the VESC's shutdown mode has not been verified (`POWER_SWITCH.md:55-61`). The Teensy plays no part in this circuit.

## ESP32 handheld remote and the REMOTE drive mode

### Remote hardware and firmware (`controller-firmware/src/main.cpp`)

**Build.** PlatformIO env `esp32dev` on `espressif32@8.0.0`, Arduino framework. Libraries: ezButton, AceTMI, AceSegment, and PacketSerial (unpinned git URL) (`controller-firmware/platformio.ini`).

**Pins** (`main.cpp:15-28`):

| Function | GPIO | Notes |
|---|---|---|
| Sensitivity pot | 35 | 10-sample rolling average (`POT_SAMPLES`) |
| Joystick X | 39 | |
| Joystick Y | 36 | |
| Connect/disconnect button | 34 | ezButton, 5 ms debounce |
| E-stop button | 32 | ezButton, 10 ms debounce |
| RGB status LED | R 19, G 18, B 5 | `analogWrite` |
| TM1637 4-digit display | DIO 23, CLK 22 | Shows sensitivity 0-100 |

**Bluetooth.** The remote is a Classic SPP **master** (`SerialBT.begin("ESP32test", true, true)`, `:132`). It discovers the device named **`"LEANReciever"`**, which is the chair's HC-06 (`:70`). It connects to that device's first SPP channel with `ESP_SPP_SEC_NONE` (`:66`, `375-445`). Later reconnects reuse the cached address and channel (`:455-475`).

**Connection state machine** (`:168-251`):

| State | LED | How to leave it |
|---|---|---|
| DISCONNECTED | red | Hold the connect button more than 25 ms (`BUTTON_PRESS_DELAY`), at least 500 ms after the last state change |
| CONNECTING | flashing red, 250 ms | Discovery runs for `CONNECTION_TIMEOUT = 5000` ms |
| CONNECTED | green (orange when the soft stop is latched) | Press the button again to disconnect |

On entering CONNECTED the remote calibrates the joystick centre by averaging 32 samples (`calibrateJoystick`, `:297-311`, called from `changeState`).

**Drive packets** go out every `UPDATE_INTERVAL = 10` ms, i.e. **100 Hz** (`:27`, `284-295`). `sendDrive()` (`:314-359`) builds each one:
1. `x = (adcX − centreX)/2048` and `y = (adcY − centreY)/2048`.
2. Deadband of ±0.06 (`DEADBAND_THRESH`).
3. Both are multiplied by `sensitivity = pot/4095`.
4. `left = clamp(y − x, ±sens)` and `right = clamp(x + y, ±sens)`.
5. Each is packed as `int16 = value × 32767`.

**E-stop** (`:258-282`). Each e-stop press toggles a latch.
- Latching sends `SOFT_STOP`. While latched the remote re-sends `SOFT_STOP` every 10 ms and shows orange.
- Unlatching sends `SOFT_STOP_CLEAR`.

### Wire protocol (remote → HC-06 → Teensy `Serial1`)

Packets are COBS-framed by PacketSerial with a zero delimiter. Multi-byte fields are little-endian (native memcpy on both ESP32 and Teensy).

| Byte 0 | Name | Total size | Body |
|---|---|---|---|
| `0x01` | `PACKET_DRIVE` | 5 | `int16 left`, `int16 right`, each −32767..32767 → −1..1 |
| `0x02` | `PACKET_SOFT_STOP` | 1 | none |
| `0x03` | `PACKET_SOFT_STOP_CLEAR` | 1 | none |

The same Bluetooth stream also carries configuration packets. These start with `0xC1` (request) or `0xC2` (response) (`src/config/Protocol.h:7-9`). `onBluetoothPacket` first offers every decoded packet to `settings::protocol.queue()`. That call takes anything that starts with `0xC1`, including damaged requests, so a configuration packet can never reach the drive handler. Everything else goes to `remoteMode.onPacketReceived` (`main.cpp:330-336`; `src/config/Protocol.cpp:15-24`). Teensy replies are prefixed with a lone `0x00`, so readers can tell PacketSerial frames from CSV text (`main.cpp:1396-1398`).

### How the Teensy consumes it (`src/driveModes/RemoteDriveMode.*`)

- **`onPacketReceived`** (`RemoteDriveMode.cpp:6-51`):
  - DRIVE must be exactly 5 bytes. Packets where either value is `INT16_MIN` are rejected.
  - A valid DRIVE packet refreshes `lastPacketMillis`. It updates the requested powers (`int/32767.0`) only while the soft stop is not latched.
  - SOFT_STOP latches the stop, zeroes the request and refreshes the timestamp.
  - SOFT_STOP_CLEAR unlatches and refreshes the timestamp.
  - Both stop packets log a text line.
- **Watchdog** (`getTargets`, `RemoteDriveMode.cpp:53-64`). If `millis() − lastPacketMillis ≥ controllerTimeout`, the request goes to 0. `controllerTimeout` is setting 40: default **100 ms**, range 30-500 ms (`src/config/DriveSettings.cpp:186-187`). Telemetry `stopped = timedOut || softStopLatched` goes into the CSV `stopped` column.
- **`reset()`** runs when the state machine asks for `resetRemote` (`main.cpp:869-870`). It discards the command and the timestamp but **keeps a latched soft stop** (`RemoteDriveMode.cpp:66-73`).
- **In `updateDrive`**, REMOTE targets go through the same `setMotorPower()` as LEAN, with `knobCapsOnly = false` (`main.cpp:1180-1181`, `1218-1222`):
  1. The −1..1 command is scaled by the speed knob's limit.
  2. The PID setpoint smoother is applied.
  3. The forward part is clamped to ±`MAX_RPM_COMMAND_DIFF` = 50 RPM around the measured mean.
  4. The turn-brake outside-wheel hold, the stop-band guard and the wheel-hold brake are applied.
  5. The result goes out as `SET_RPM`.
  
  The LEAN-only pivot shaping and the turn smoother are skipped.
- **Startup mode** defaults to **DISARM** (setting 1, `DriveSettings.cpp:73-75`).

> Discrepancy: `wheelchair-firmware/docs/CONFIGURATION.md:107` says "The default startup selection is REMOTE". The code default is DISARM.

### `reciever-test-firmware/reciever/reciever.ino`

This is a bench stand-in for the Teensy receiver on an AVR-class Arduino. It is not chair firmware.
- **HC-06 link:** `SoftwareSerial hc06(2,3)` at 115200, with the HC-06 STATE line on pin 4.
- **Packets:** it decodes the same three packet types, checks range ±1 and `isfinite`, and *prints* `LPower/RPower` instead of driving motors.
- **Watchdog:** it latches a soft stop after `DRIVE_TIMEOUT_MS = 250` ms with no DRIVE packet. While STATE is low (BT disconnected) it clears the latch and prints "bluetooth disconnected" every loop.

The Teensy's real timeout (100 ms by default) is shorter than this bench sketch's 250 ms.

### Practical consequences and suspicious points (remote)

- **One link at a time.** The HC-06 takes one SPP connection. The ESP32 remote, the laptop tap (`chair_tap.py`) and the dashboard's Web Serial cannot all be connected at once (`debugViewer/README.md:49`; `chair_tap.py` docstring). During tap-logged sessions REMOTE gets no packets, so the chair commands nothing in REMOTE.
- **GPIO34 has no internal pull-up** on the ESP32 (GPIOs 34-39 are input-only). The connect button needs an external pull-up or it floats. Wiring was not checked.
- **USB serial spam.** `loop()` reads the pot twice per pass (`:170` and `:175`), printing the first value with `/4096`. `sendDrive` prints "Sending drive packet" at 100 Hz. Both only flood USB serial.
- **Latch mismatch after a remote reboot.** The soft-stop latch lives on both ends. If the ESP32 reboots while the Teensy is latched, the ESP32 shows green and sends DRIVE packets, but the Teensy ignores them until the e-stop is pressed twice (latch, then clear).
- **No PIN in code.** No `setPin`/PIN is set (`ESP_SPP_SEC_NONE`), although the HC-06 has PIN 8976. Pairing behaviour was not verified in code.
- **Possibly mirrored steering.** The mix `left = y − x`, `right = x + y` means +x makes the right wheel faster, which turns the chair left. Whether +x is stick-left or stick-right depends on how the joystick is mounted. Not verified.
- **Missing include dir.** `controller-firmware/platformio.ini` passes `-I../shared/include`, but no `shared/` directory exists in the repo.

## Laptop tooling (`wheelchair-firmware/tools/`)

Run every tool with Windows Python and `-X utf8`: `python -X utf8 tools\<tool>.py` (`wheelchair-firmware/CLAUDE.md`). Most tools read the tap log `logs/live/current.csv`, which `chair_tap.py` writes.

### Upload and build

| Tool | Purpose | Usage |
|---|---|---|
| `flash.py` | One-click build → upload over USB → confirm (also wired up as a T3 Code project script). Requires a Teensy on USB (VID `16C0`). Runs `pio run`, then `pio run -t upload` up to 3 times, because the first try after plug-in often fails with "error writing to Teensy". Reads the chair's own `DBG BOOT stamp=` line over USB serial for up to 12 s and compares it with `src/build_stamp.h`. Exit codes: 0 FLASH OK, 1 failed, 2 no Teensy, 3 UNCONFIRMED (then watch the LED chase). | `python -X utf8 wheelchair-firmware\tools\flash.py` (chair battery off, USB in) |
| `upload_on_plug.ps1` | Windows watcher. Waits for a `VID_16C0` PnP device, builds, and uploads only if the SHA-256 of `firmware.hex` differs from `.pio\last-uploaded.sha256`. Up to 3 attempts with a 180 s limit each. Prints the build stamp. `-Watch` keeps going for every plug-in. `-TimeoutMinutes` defaults to 120. | `tools\upload_on_plug.ps1 [-Watch]` |
| `upload_on_plug.sh` | The same thing for WSL, using `powershell.exe` | `tools/upload_on_plug.sh [--watch]` |
| `build_stamp.py` | PlatformIO **pre** script (`extra_scripts = pre:tools/build_stamp.py`). SHA-1 over every `.h/.c/.cpp` under `src/` in sorted order, using `/` paths so Windows and Linux agree. The first 8 hex digits become `#define BUILD_STAMP 0x........UL` in `src/build_stamp.h`, which is git-ignored and rewritten only when it changes. | automatic on `pio run` |
| `../wsl_upload.py` | PlatformIO **post** script. Under WSL it swaps in the Windows `tool-teensy` 1.162.0 (SHA-256 checked) so that `pio run -t upload` can reach USB. Does nothing elsewhere. | automatic |

### Live capture and status

| Tool | Purpose | Usage |
|---|---|---|
| `chair_tap.py` | Read-only tap on the HC-06. Auto-picks the paired HC-06's outgoing COM port, or uses `--port COMx`, or a raw RFCOMM socket with `--bt` (default MAC `98:DA:60:0A:41:3C`, "LEANReciever"). Baud 115200. Reconnects by itself. Writes laptop-timestamped lines to `logs/live/<date>-<time>.csv` and mirrors them to `current.csv`. Runs a WebSocket bridge on `ws://127.0.0.1:8766` so the dashboard ("Bluetooth via Claude's tap") and `chair_config.py`/`vesc_set.py` can share the single HC-06 link. `--no-bridge` turns it off. The tap itself never writes to the chair; bridge clients do. | `python -X utf8 tools\chair_tap.py [--port COM7 \| --bt \| --list]` |
| `get_data.py` | Post-ride "Get data" button. Starts the tap in its own window if nothing is writing `current.csv`, then prints minute by minute what share of the 20 rows/s arrived and how many rows were "slow far-over turns". Ends with `DATA OK`, `DATA PATCHY` or `NO DATA`. | `python -X utf8 wheelchair-firmware\tools\get_data.py [minutes]` |
| `chair_status.py` | One-screen chair state from the tap log: ALERTS, then Link, Firmware, Mode, VESC L/R, VESC cfg, Regen, Buttons, Sensors, Drive, Activity. Binary-searches the log by time, so long logs cost no more. Shares its event code with `chair_watch.py`. `--json` gives structured output. | `... chair_status.py [--last 120 \| --since 19:28 --until 19:29 \| --file X.csv]` |
| `chair_watch.py` | Follows the tap log and prints one short line (under 160 chars) per meaningful event: VESC fault, regen trip, link up/down, boot with NEW stamp, mode changes, VESC write, bench start/end. Button glitches are aggregated at most once per 10 s per line. Data health is checked at most once a minute: clipped lines over 2%, stale status, drops, CAN TX failures, bus voltage outside 48-57 V, hot FETs, a slow loop. `--replay` works on old logs. | `... chair_watch.py [--quiet-bench \| --replay --file X.csv]` |
| `chair_lines.py` | Shared core for status/watch: time-seeking `tail()`, `split()` to repair run-together or clipped Bluetooth lines, and the streaming `Tracker` state machine that emits events | library |
| `follow_log.py` | Regex filter that follows `current.csv` and reopens it when the tap restarts it, because `tail -F` is unreliable on Windows | `... follow_log.py "DBG BTN\|VFAULT\|regen-trip"` |
| `chair_summary.py` | Compact text summary of the last N seconds or the whole session: link, mode, layout, per-signal min/mean/max, CoP, target vs actual, VESC health, Teensy loop/drops, de-duplicated messages | `... chair_summary.py [60 \| all]` |
| `chair_sql.py` | Loads a tap log into in-memory SQLite: `t` (20 Hz CSV rows), `msg` (text lines), `sens` (DBG SENSORS) and more. Answers ad-hoc SQL; `--trend N` gives N-second buckets; `--schema` lists the tables. | `... chair_sql.py [--file X.csv] "SELECT ..."` |

### Configuration and VESC settings

| Tool | Purpose | Usage |
|---|---|---|
| `chair_config.py` | Reads and sets firmware settings live through the tap bridge, using the same COBS/CRC-16 protocol as `config-protocol.js`/`Protocol.cpp`. `set` is RAM only, one field per request. `save` writes EEPROM. `revert` drops unsaved RAM changes. Set/Save/Revert are refused outside DISARM. Stdlib only. | `... chair_config.py list \| get "turn reach" \| set "braking current" -20 \| save \| revert` |
| `vesc_set.py` | Changes **VESC** settings over Bluetooth through the Teensy (`src/vesc_patch.h`), without USB or VESC Tool. `show` reads the latest `DBG VCONF` dump (`--live` asks the VESCs). `set`/`revert` read current values live, print old → new, snapshot every allowlisted field to `logs/vesc-snapshots/`, and write only with `--yes`. The firmware refuses unless the chair is in DISARM with the safety brake off, both wheels are under 3 RPM, both VESCs are reporting, and no other job is running. | `... vesc_set.py set --both field=value --yes` |
| `vesc_conf.py` | Reassembles `DBG VCONF id= cmd=<14\|17> len= off= <hex>` chunks and decodes the full mcconf/appconf using `tools/vesc/confgenerator_6_06.c` | `... vesc_conf.py [log.csv] [--all] [field ...]` |
| `vesc_layout_js.py` | Generates `debugViewer/vesc-conf-layout.js` from the same C file. `--check` exits 1 if the file is out of date. | `... vesc_layout_js.py [--check]` |

### Ride reports

| Tool | Purpose | Usage |
|---|---|---|
| `brake_report.py` | One row per stop. A stop is either "cmd" (the target falls below wheel speed from at least 0.3 m/s) or "whl" (a coast or brake). It ends at standstill (both wheels under 3 RPM), a re-lean, a telemetry hole, or 10 s. Columns: v0, top, t5% (spec B: ≤ 0.5 s), still, dist, decel, swerve, Imot/Ibat, the voltage jump, stop-guard engagements, faults, mode changes, and a battery-protection TRIP verdict (≥ 56 V or +3 V over rest, OV fault, or the firmware regen-trip event). `--html` adds per-stop charts to `../experiments/`. `--asym` prints only the drag asymmetry. | `... brake_report.py [--since 17:05 \| --last 5 \| --file X.csv.gz] [--html]` |
| `lowspeed_report.py` | Low-speed feel, in wheel RPM. STARTS: time for the command to leave the VESC dead band (min ERPM 300 = 5.2 RPM), time to first movement, overshoot, jerk. Gentle STOPS under 25 RPM: time to still, roll-back, stop-guard. SEGMENTS of creep or spin: tracking error, lag, ripple, dead-band time, spin drift. | `... lowspeed_report.py [--since \| --last \| --file] [--html]` |
| `drag_asym.py` | Left/right motor-current asymmetry at steady equal speed (both ≥ 5 RPM, within 10%, acceleration < 10 RPM/s, runs ≥ 0.5 s), split into bench and riding contexts | `... drag_asym.py [--since 18:50 \| --file X]` |
| `drive_log.py` | Shared loader for brake/lowspeed. Puts 20 Hz CSV rows and `DBG M` on one clock per boot, collects every bus-voltage source, faults, `DBG EVT`, and the regen limit in force. Uses the firmware's own drivetrain constants. | library |
| `bench_report.py` | Left-vs-right report of a wheels-off bench run (`src/bench_test.h`), built from `DBG BENCH ... sum` lines. Flags ASYM (current differs by more than 25% of the mean), RIPPLE (RPM SD over 10% of setpoint) and MISSED. Start a run with `chair_config.py set "bench" 1`: wheels off the ground, seat empty, DISARM. | `... bench_report.py [--list \| --run 2 \| --no-html]` |

### Web dashboard (`wheelchair-firmware/debugViewer`)

This is a browser dashboard for live telemetry plots, the seat plate and CoP view, VESC status and config decoding, and the full settings and profile editor. It runs in two ways (`debugViewer/ARCHITECTURE.md:9-24`).

**1. Static PWA (Bluetooth-first)**
- Hosted on GitHub Pages at `https://MasonNelson1.github.io/lean-control-firmware/` and installable in desktop Chrome.
- Uses **Web Serial over Bluetooth Classic** directly to the paired HC-06. No Python is needed.
- A service worker precaches the release, so the app reopens offline.
- Updates wait until every window is closed. There is deliberately no `skipWaiting` and no auto-reload, so a session or unsaved drafts are never replaced mid-ride (`ARCHITECTURE.md:89-99`).
- Built by `build-pages.cjs`, which enforces an asset allowlist and refuses unknown files. Deployed by `.github/workflows/debug-viewer-pages.yml`.

**2. Local Python server (`app.py`, FastAPI)**
- Adds the USB/replay source over `/ws`, using a pseudo-terminal running `pio device monitor` (Linux/WSL), and `--replay <log>` playback.
- Serves exact per-asset routes.
- Keeps the legacy `/profiles/export|import` endpoints.
- `/bluetooth/disconnect` runs `bluetoothctl disconnect 98:DA:60:0A:41:3C` (`README.md:131-137`).
- `python app.py --port /dev/ttyACM0` serves on port 8000.
- No service worker is registered in this mode.

**Main modules** (`ARCHITECTURE.md:26-33`):

| Module | Owns |
|---|---|
| `index.html` | Plots and the server WebSocket |
| `bluetooth.js` | The single serial reader and writer. Demultiplexes CSV and config frames and resyncs at zero boundaries. Also the "Bluetooth via Claude's tap" transport to `ws://127.0.0.1:8766` (`bluetooth.js:201-206`) |
| `config-protocol.js` | Codec, request/reply matching, retries |
| `configuration.js` | Discovered schema, drafts, validation, forms |
| `plate-view.js` | Corner-layout tiles and CoP diagram |
| `pid-preview.js` | Step response simulated from the firmware smoother |
| `vesc-panel.js` + generated `vesc-conf-layout.js` | `DBG VESC/VVAL/VFAULT/VCONF` decoding |
| `profile-files.js` | `.lean` ZIP codec using vendored fflate 0.8.3 |

**Configuration rules:**
- Read-only requests retry at most twice (3 × 2.5 s). Mutations are never auto-retried (`ARCHITECTURE.md:44-52`).
- Apply and Save require DISARM. Mutation controls stay disabled until fresh DISARM telemetry arrives (`ARCHITECTURE.md:35-39`).
- Profiles: 7 slots. Slots 1-4 map to the profile knob (`README.md:72-83`).

> Doc nits:
> - `README.md:44` says the mode badge shows "LEAN or REMOTE". The firmware also reports DISARM and ASSIST.
> - `README.md:49` still says to disconnect "the handheld controller ... it uses the same Bluetooth connection". That is correct and is the one-link constraint described above.

## Tests

### Runners

**`tools/run_tests.py`** is the main runner on Windows, and the fast one anywhere.

- **Commands:**
  - `python -X utf8 tools\run_tests.py [native|tools|viewer] [--changed [--since REF]] [-j N] [--cxx ...]`.
- **Compiler:**
  - On Windows: zig's bundled clang (`uv tool install ziglang`).
  - On Linux: g++, else clang++, else zig. `LEAN_CXX` or `--cxx` overrides.
- **Flags:** `-std=c++17 -Wall -Wextra -Werror`.
  - zig adds `-fno-sanitize=undefined -ffp-contract=off`.
  - clang adds `-ffp-contract=off` (`run_tests.py:133-136`).
- **Caching:** each test's cache key hashes:
  - the compiler,
  - the flags,
  - the sources,
  - the transitive `#include` closure.
  
  Outputs live in `.pio/native-tests-win` (Windows) or `.pio/native-tests` (elsewhere).
- **`--changed`** runs only the tests whose inputs appear in `git diff`. Editing the runner itself reruns everything.
- **Windows math:** on Windows the runner links `tests/native/host_libm/glibc_logf_powf.cpp`, which is musl/Arm `logf`/`powf`. Without it `plus_golden`'s bit-exact hashes would not match the glibc-produced goldens (`run_tests.py:140`).
- **Tools tests** get `$CXX` so that `test_bench_report.py` can compile `tools/tests/bench_emit.cpp` against `src/`.
- **Viewer Python:**
  - Taken from `VIEWER_PYTHON` if set.
  - Otherwise `debugViewer/.venv-win`, which is created with uv if it is missing.
  - On Linux, `~/.venvs/lean-viewer` or `.venv`.

**`run-tests.sh`** is the bash equivalent for Linux/WSL. It uses g++ with no caching and has the same native list ("Keep the two lists in sync", `run-tests.sh:13-14`). Both lists currently hold the same 22 native tests.

### Native firmware tests (`tests/native/*.cpp`)

These are host-compiled, use no hardware, and compile the real `src/` code against stubs:

| Stub directory | Provides |
|---|---|
| `lean_stubs/Arduino.h` | Simulated `analogRead` |
| `config_stubs/EEPROM.h` | EEPROM |
| `telemetry_stubs/` | Serial |
| `vesc_stubs/` | `Arduino.h` with `millis`/`Serial1`, and a frame-recording `FlexCAN_T4.h` |

| Test | Covers |
|---|---|
| `bench_test_test.cpp` | Bench routine (`bench_test.h`): start gates, every abort, the full sequence on simulated motors, never outside DISARM or with someone seated |
| `brake_lean_comp_test.cpp` | Braking lean compensation: accel estimate, CoP shift, its setting, applied through the real `LeanDriveMode` on the corner layout |
| `button_guard_test.cpp` | Button guard: pulse capture, qualification, glitch/press/bounce classifier, CAL hold-and-stopped rule, `DBG BTN` rate limit, and the effect of spikes and real presses on the mode state machine in every mode |
| `config_exhaustive_test.cpp` | Registry, storage, profiles, booleans/enums/writer, protocol, all exhaustively |
| `config_test.cpp` | Config validation, persistence and migration, cross-field validation, protocol handling |
| `corner_calibration_test.cpp` | Corner-layout calibration and sensor safety: relaxed-posture press, reach limits, dead-channel detection, rail thresholds, averaging, empty-seat auto-zero |
| `corner_layout_test.cpp` | Corner-layout lean math: CoP, neutral/reach mapping, `LeanDriveMode` on the corner layout, switching layouts |
| `drive_knobs_test.cpp` | Knob classify bands, debounce, fault fallback to slowest, seed, `slewDown`, speed/accel fractions within design limits |
| `drive_settings_test.cpp` | The real `DriveSettings` declarations: round trips, unique IDs, discoverability, profile fit, layout enum, reach vs deadzone, bench trigger stays RAM-only |
| `dynamic_calibration_test.cpp` | Dynamic (hold) reach calibration and gain updates on the real `LeanDriveMode` |
| `gyro_yaw_test.cpp` | `gyro_yaw.h`: learning vertical and offset at standstill, projection, sign for arbitrary mountings, `DBG SLIP` format |
| `lean_normalization_test.cpp` | Plus-layout normalization math with simulated ADC readings |
| `mode_state_machine_test.cpp` | `ModeStateMachine`: LEAN/REMOTE/DISARM/ASSIST transitions, seat gating, the profile-confirm hold |
| `plus_golden_test.cpp` | Bit-exact hash proving the plus-layout math is unchanged since the `lean_layout.h` refactor |
| `regen_limit_test.cpp` | Regen-limit CAN payload vs VESC 6.06 decoder, MCCONF parsing, trip detection, the controller against simulated VESCs |
| `rpm_setpoint_pid_test.cpp` | `RPMSetpointPID` smoother behaviour and limits |
| `stop_band_guard_test.cpp` | Stop-band guard engage/release around the VESC's min-ERPM stop band |
| `telemetry_test.cpp` | CSV telemetry row formatting (`TelemetryFrame`, `Telemetry`) |
| `turn_brake_hold_test.cpp` | Outside-wheel hold while turning and slowing (`turn_brake_hold.h`) |
| `vesc_decode_test.cpp` | `vesc_decode.h` status, values and IMU decoding against frames built the way VESC 6.06 builds them |
| `vesc_monitor_test.cpp` | Status handling, long-reply reassembly (FILL_RX_BUFFER/LONG/PROCESS), one-at-a-time GET poll, fault lines, `DBG VESC/VVAL` formats |
| `vesc_patch_test.cpp` | VESC-settings-over-Bluetooth: parser, allowlist and bounds, float encodings, compare-and-swap, chair-state gate, Patcher end to end |

Helper headers: `old_forward_curve.h`, `plus_golden_expected.h`, `vesc_real_conf.h` (real config bytes).

### Laptop tools tests (`tools/tests/`)

Run with `python -m unittest discover -s tools/tests`.

- **`test_bench_report.py`:** `bench_report.py` against logs written by the real firmware routine, via `bench_emit.cpp`.
- **`test_chair_config.py`:** WebSocket framing, COBS/CRC, requests and replies of `chair_config.py`.
- **`test_chair_status_watch.py`:** `chair_lines`, `chair_status` and `chair_watch` on synthetic logs in the firmware's formats.
- **`test_chair_tools.py`:** `chair_sql` and `chair_summary` parsing.
- **`test_drive_reports.py`:** `brake_report`, `lowspeed_report` and `drag_asym` on small synthetic tap logs.
- **`test_vesc_set.py`:** the `vesc_set.py` allowlist matches the firmware, plus the encodings.
- **Fixtures:** `data/2026-12-01-bench-1928.csv.gz` and `data/2026-12-01-buttons-1903.csv.gz`.

### Dashboard tests (`debugViewer/tests/`)

Node `node --test tests/*.test.cjs` (`npm test`):

| Test | Covers |
|---|---|
| `bluetooth` | Telemetry and gain-status parsing, damaged-row rejection |
| `build-pages` | Allowlisted, repeatable, content-versioned artifact |
| `config-protocol` | CRC-16/CCITT-FALSE + COBS, discovered types, 64-bit exactness, preview metadata |
| `config-retry` | Retry and slot-release rules |
| `config-wire-exhaustive` | Scalar and COBS edge cases |
| `configuration-controls` | Editor validation and rounding |
| `pid-preview` | Matches the native firmware smoother |
| `plate-view` | Corner positions match `lean::CornerPositions`; `DBG SENSORS`/`DBG CORNER` parsing |
| `profile-files` | `.lean` codec round trip, malformed/oversized/CRC/encrypted rejection |
| `vesc-panel` | Generated layout matches the C source; `float32_auto`; real dumps decode like `vesc_conf.py` |

Python unittest:
- `test_app_connections.py` uses a Linux pty, so it cannot run on Windows.
- `test_app_profiles.py`.
- `test_app_telemetry.py`.

Playwright browser tests (`npm run test:browser`, `tests/browser/pwa.spec.cjs`) cover:
- subpath hosting with no third-party requests,
- installability,
- offline reopen,
- update waiting,
- mocked-serial Bluetooth configuration and profiles,
- local replay mode,
- gain status.

## Build

### PlatformIO (`wheelchair-firmware/platformio.ini`)

- `default_envs = teensy41`.
- `platform = teensy@6.0.0`, pinned: "same toolchain -> same hex on every laptop".
- `board = teensy41`, `framework = arduino`, `upload_protocol = teensy-cli`.
- `extra_scripts = pre:tools/build_stamp.py, post:wsl_upload.py`.
- `monitor_speed = 115200`, `monitor_echo = yes`, `monitor_eol = LF`, `monitor_filters = log2file`.
- `lib_deps`:
  - `arduinogetstarted/ezButton@1.0.6`.
  - PacketSerial pinned to git commit `92c4bae0bd9340cb0b265789885bf8873402ed8f`.
  - FlexCAN_T4 and EEPROM come with the Teensy framework.

Commands:
- Build: `pio run`.
- Upload: `pio run -t upload`, or `tools/flash.py` / `upload_on_plug.ps1`.
- Monitor: `pio device monitor`.

> Stale bits in `platformio.ini`:
> - `ezButton` is still a dependency, but nothing in `src/` includes it. `button_guard.h` replaced it on 2026-12-01.
> - The monitor comment mentions "SIM_MODE commands like 800,400,500,500", but `SIM_MODE` no longer exists in `src/` and the firmware never reads USB serial input.
> - The header comment says tests run with `./run-tests.sh`. On Windows the runner is `tools/run_tests.py`.

### Build stamp

`tools/build_stamp.py` hashes `src/` into `BUILD_STAMP` (currently `0xc37f0a0c` in the working tree's generated header). The firmware uses it in two places:
1. At boot it compares the stamp with the copy in the last 4 EEPROM bytes (`E2END-3`). If they differ, it chases the four mode LEDs 3 times and stores the new stamp (`main.cpp:559-584`).
2. Every 5 s it emits `DBG BOOT stamp=%08lx new=%d up=%lu` (`main.cpp:1703-1713`).

`flash.py` and `upload_on_plug.*` print the stamp they built, so the upload can be confirmed against the chair's own report. A `static_assert` guarantees the stamp bytes do not overlap the settings storage or the tuning store (`main.cpp:417`, `567`).

### Upload and flash facts worth knowing

- A Teensy flash does not erase saved settings (EEPROM) or the VESCs' configuration (`WHERE-WE-ARE.md:128`).
- **Tuning store.** RAM-only "live tuning" settings are kept in an EEPROM block tagged `'T','N'+TUNING_GENERATION` (generation **4**), and they survive uploads (`main.cpp:396-461`). A new code default reaches a chair only if:
  - the block is empty, or
  - `TUNING_GENERATION` is bumped in the same commit (`main.cpp:419-424`).
- **Seeding a new Teensy.** A Teensy whose seed marker (0xA5 at `StorageSize+1`) is not set is seeded once with the old chair's saved values (`main.cpp:616-645`):
  - reach F/B/L/R = 1.88 / 1.59 / 1.90 / 1.90 in,
  - empty-plate counts 391 / 406 / 427 / 400,
  - NORMAL PID `kd` = 0.5 and `maxJerk` = 2500.

### ESP32 remote build

`controller-firmware/platformio.ini`:
- env `esp32dev`, `espressif32@8.0.0`.
- `upload_speed = 921600`, `monitor_speed = 115200`.
- Libraries are **not** version-pinned, unlike the Teensy env. That includes PacketSerial from git HEAD.

`reciever-test-firmware` is a plain Arduino IDE sketch with no PlatformIO project.

## Hardware, remote and tooling: discrepancies and suspicious items

1. **The "ACCEL" knob is a profile selector.** The PCB, `ROTARY_WIRING.md`, `connector-pinout.csv` and the stale `docs/RPM_SETPOINT_PID.md:324` (which still cites `userMaxAccelMS2` and `simple_drive.cpp`) all describe A1 as an acceleration knob. The firmware uses it to pick rider profiles 1-4. `AccelFraction` is dead code that only the tests use.
2. **The "CONNECTED" LED (GPIO31) shows the active profile.** No firmware tracks remote or Bluetooth connection.
3. **SPEED position 2 reads open (about 4093).** It faults to position 1 after 200 ms. This is hardware, likely the 2.2 k leg (R51, J4.3/J11.3, SW101 terminal 2).
4. **FSR roles in `pcb/README.md:21` are the old plus layout.** The current corner map is F=front-left, B=back-left, L=back-right, R=front-right (`lean_layout.h:70-75`).
5. **Knob counts are in different units.** The PCB docs use 10-bit counts; the firmware is 12-bit. The firmware also starts the knobs at "slowest" rather than "invalid" as the PCB doc recommends.
6. **Stale comments:**
   - Track width "0.60 m unmeasured" at `main.cpp:1549`. The value is 0.94 m, measured.
   - IMU poll "50 Hz" at `main.cpp:1784` and `vesc_monitor.h:38-40`. It is actually 20 Hz.
   - `CONFIGURATION.md:107` gives the default startup mode as REMOTE. It is DISARM.
   - `DriveSettings.cpp:185` says the control loop runs at "100 Hz or faster", but the allowed `controlPeriod` max of 15 ms is about 67 Hz.
7. **Remote: only one SPP link.** The ESP32 remote and the laptop tap or dashboard are mutually exclusive on the HC-06, so REMOTE cannot be used while the tap is logging.
8. **Remote firmware issues:**
   - GPIO34 button needs an external pull-up.
   - No HC-06 PIN or security is set.
   - The pot is read twice per loop.
   - 100 Hz USB debug prints.
   - A soft-stop latch mismatch is possible after an ESP32 reboot.
   - `-I../shared/include` points at a directory that does not exist.
   - Libraries are unpinned.
9. **The receiver test sketch runs SoftwareSerial at 115200**, which is unreliable on AVR, and its watchdog is 250 ms against the Teensy's 100 ms default.
10. **`platformio.ini` leftovers:** the unused `ezButton` dependency and the `SIM_MODE` monitor comment.

---

## Source map

Where to look for each part of the control system. Paths relative to `wheelchair-firmware/`.

| Topic | Code | Tests | Background |
|---|---|---|---|
| Loop, drive tick, `setMotorPower` | `src/main.cpp` | (hardware only) | `WHERE-WE-ARE.md` |
| Sensor sampling, calibration, lean command | `src/driveModes/LeanDriveMode.*` | `tests/native/lean_normalization_test.cpp`, `dynamic_calibration_test.cpp`, `corner_calibration_test.cpp` | `../experiments/README.md` E2-E14 |
| Corner/plus math, neutral zone, reach | `src/driveModes/lean_layout.*` | `corner_layout_test.cpp`, `plus_golden_test.cpp` | `../experiments/plus-vs-rectangle.html` |
| Wheel-target shaping, pivot, turn smoother | `src/lean_wheel_targets.h` | `stop_band_guard_test.cpp` | E16, E17 |
| Forward smoother | `src/rpm_setpoint_pid.h` | `rpm_setpoint_pid_test.cpp` | `docs/RPM_SETPOINT_PID.md` (partly stale) |
| Braking/launch/turn compensation | `src/brake_lean_comp.h` | `brake_lean_comp_test.cpp` | E15-E17 |
| Outside-wheel hold | `src/turn_brake_hold.h` | `turn_brake_hold_test.cpp` | |
| Stop-band guard, hold brake | `src/stop_band_guard.h`, `src/drive_constants.h` | `stop_band_guard_test.cpp` | `../docs/braking-story/` |
| Gyro yaw | `src/gyro_yaw.h` | `gyro_yaw_test.cpp` | |
| Modes and buttons | `src/ModeStateMachine.*`, `src/button_guard.h` | `mode_state_machine_test.cpp`, `button_guard_test.cpp` | |
| Knobs | `src/drive_knobs.h` | `drive_knobs_test.cpp` | `../pcb/docs/ROTARY_WIRING.md` |
| Settings | `src/config/*` | `config_test.cpp`, `config_exhaustive_test.cpp`, `drive_settings_test.cpp` | `docs/CONFIGURATION.md` (stale in places) |
| Telemetry | `src/telemetry/*` | `telemetry_test.cpp` | `building-with-charles.md` |
| VESC/CAN | `src/vesc_*.h` | `vesc_decode_test.cpp`, `vesc_monitor_test.cpp`, `vesc_patch_test.cpp` | `docs/vesc-settings.html`, `logs/vesc-snapshots/` |
| Regen limit | `src/regen_limit.h` | `regen_limit_test.cpp` | `../docs/regen-braking-explainer.html` |
| Bench test | `src/bench_test.h` | `bench_test_test.cpp` | |
| Remote | `src/driveModes/RemoteDriveMode.*`, `../controller-firmware/src/main.cpp` | | |
| Hardware | `src/common.h` | | `../pcb/README.md`, `../pcb/csv/teensy-pin-map.csv` |

Session history: `../notes/` (meeting decisions), `../notes/claude-sessions/` (how decisions were reached), `logs/sessions/` (telemetry captures), `../experiments/README.md` (every chair test).
