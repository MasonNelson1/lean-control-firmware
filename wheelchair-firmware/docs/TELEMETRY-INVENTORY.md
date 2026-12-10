# Telemetry inventory: every signal, and where it is logged

2026-12-09, branch `charles/all-data`. Charles: "if the IMU is reporting data that we're not
receiving, or has the ability to give us data, or anything, the VESCs, the Teensy, whatever, I
want all of it."

"Before" = the build on the chair (31c9808, stamp cac3fdf7). "Now" = with `src/alldata.h`
PROFILE = Full (the default). Log = the ride log (SD card, or the Bluetooth RAM log pulled by
`tools/bt_pull.py`); `tools/sd_decode.py` writes each record kind to its own CSV
(`NAME.csv` samples, `NAME.ctrl.csv`, `NAME.internals.csv`, `NAME.imu.csv`, `NAME.values.csv`,
`NAME.vstatus.csv`, `NAME.teensy.csv`). Live = the Bluetooth text stream (unchanged).

Record names: SAMPLE (50 Hz, existing), CTRL (every control tick, 200 Hz), INTERNALS (50 Hz),
IMU (per reply), VALUES (per reply), VSTATUS (10 Hz per VESC), TEENSY (10 Hz), TEXT (lines).
Parked in DISARM the new records drop to a trickle and pause during a Bluetooth dump (see the
RAM section).

## VESC: CAN status frames (pushed by the VESC, no request)

| Signal | Frame | On the bus | Before | Now |
|---|---|---|---|---|
| ERPM (wheel RPM) | STATUS_1 | 50 Hz | SAMPLE 50 Hz; live row, DBG VESC 1 Hz | + VSTATUS raw 10 Hz |
| Motor current (filtered) | STATUS_1 | 50 Hz | SAMPLE 50 Hz; DBG M 20 Hz live | + VSTATUS |
| Duty | STATUS_1 | 50 Hz | SAMPLE 50 Hz | + VSTATUS |
| Ah used / Ah charged | STATUS_2 | 50 Hz | DBG VESC 1 Hz live only (not in log) | VSTATUS 10 Hz |
| Wh used / Wh charged | STATUS_3 | 50 Hz | DBG VESC 1 Hz live only | VSTATUS 10 Hz |
| MOSFET temp | STATUS_4 | 50 Hz | DBG VESC 1 Hz live only | VSTATUS 10 Hz |
| Motor temp (no thermistor: about -270) | STATUS_4 | 50 Hz | DBG VESC live only | VSTATUS 10 Hz |
| Input (battery) current | STATUS_4 | 50 Hz | SAMPLE 50 Hz | + VSTATUS |
| PID position | STATUS_4 | 50 Hz | DBG VESC live only | VSTATUS 10 Hz |
| Tachometer | STATUS_5 | 5 Hz (r2 = 16) | DBG VESC live only | VSTATUS (as fresh as the frame) |
| Input voltage | STATUS_5 | 5 Hz | SAMPLE 50 Hz (latest) | + VSTATUS |
| ADC1, ADC2, ADC3, PPM | STATUS_6 (58) | **not sent**: needs `can_status_msgs_r1` bit 5 on the VESCs | not decoded | decoded, VSTATUS the moment a VESC sends it (age6 = 255 until then) |
| Age of each frame type | Teensy | | DBG VESC ages, live | VSTATUS age1..age6 |

## VESC: COMM_GET_VALUES (asked by the Teensy)

The fault poll asks each VESC every 200 ms (unchanged: the regen limit and the bench read its
fault code and voltage). The log adds COMM_GET_VALUES_SELECTIVE with every field, 200 ms apart
per VESC, interleaved; its replies go only to the log. Together: 10 Hz of every field per VESC.
Every reply is logged byte for byte (VALUES), so nothing is lost to scaling.

| Field | Before | Now |
|---|---|---|
| temp FET, temp motor | DBG VVAL 1 Hz live only | VALUES 10 Hz |
| avg motor current, avg input current (mean since the previous read) | DBG VVAL live | VALUES 10 Hz |
| avg Id, avg Iq | DBG VVAL live | VALUES 10 Hz |
| duty, ERPM, input voltage | DBG VVAL live | VALUES 10 Hz |
| Ah, Ah charged, Wh, Wh charged | DBG VVAL live | VALUES 10 Hz |
| tachometer, tachometer abs | DBG VVAL live | VALUES 10 Hz |
| fault code | DBG VFAULT on change (log) + DBG VVAL live | + VALUES 10 Hz |
| PID position, controller id | DBG VVAL live | VALUES 10 Hz |
| MOSFET 1, 2, 3 temps | DBG VVAL live | VALUES 10 Hz |
| avg Vd, avg Vq | DBG VVAL live | VALUES 10 Hz |
| status byte (timeout, kill switch) | DBG VVAL live | VALUES 10 Hz |
| reply latency, asked/replied/lost | DBG VVAL live | VALUES latency_ms per reply |

## VESC: COMM_GET_IMU_DATA (asked by the Teensy)

Before: mask = accel + gyro only, 20 Hz per VESC in LEAN, 5 Hz otherwise, used only for the
yaw estimate (gyro_yaw.h); raw values never logged. Now: all 16 fields, 40 Hz per VESC in LEAN,
20 Hz in the other modes, 5 Hz parked, every reply logged (IMU). The yaw estimates (and through
them turn lean compensation, Options C and D) are still fed at exactly the old 20 / 5 Hz: only
every 2nd (LEAN) / 4th (other modes) reply feeds them (`fed` column).

| Field | Before | Now |
|---|---|---|
| roll, pitch, yaw (VESC attitude filter, rad) | not asked | IMU, x10000 |
| accel x, y, z (g) | asked, not logged | IMU, x2048 (one BMI160 step at +-16 g) |
| gyro x, y, z (deg/s) | asked, not logged | IMU, x16 (one BMI160 step at +-2000 deg/s) |
| mag x, y, z | not asked | IMU (a VESC 6 has no magnetometer: 0) |
| quaternion q0..q3 | not asked | IMU, x30000 |
| yaw rate about the vertical, per VESC (derived) | SAMPLE yawL/yawR 50 Hz | unchanged |
| request-to-reply latency | no | IMU latency_ms |

## VESC: everything else 6.06 offers

| Signal | Status |
|---|---|
| Firmware version, hardware name (COMM_FW_VERSION) | DBG VESCFW every 30 s; now also kept in the log (rich text) |
| Motor / app configuration (COMM_GET_MCCONF / APPCONF) | DBG VCONF hex, live only. **Not logged**: kilobytes, static between writes; `tools/vesc_conf.py` reads it live |
| COMM_GET_VALUES_SETUP (odometer, uptime, battery %, summed over CAN) | **Not polled**: every field is a sum or derivation of GET_VALUES except VESC uptime and odometer. Could be added as one more SELECTIVE-style poll if wanted |
| COMM_GET_STATS (6.x trip averages and maxima) | **Not polled**: derivable from the VALUES stream |
| CAN_PACKET_NOTIFY_BOOT (57, a VESC rebooted) | **Not decoded**: payload not confirmed for 6.06; a reboot already shows as STATUS ages jumping and Ah/tach resetting to 0 in VSTATUS |
| BMS frames | no BMS on the bus |
| STATUS_6 ADC/PPM | decoded and logged, but the VESCs do not send it (set `can_status_msgs_r1` to 63) |

## Teensy: seat sensors and lean command

| Signal | Before | Now |
|---|---|---|
| raw ADC F, B, L, R | SAMPLE 50 Hz; DBG R 20 Hz live | + CTRL every control tick (200 Hz in LEAN) |
| force above the empty plate F/B/L/R | telemetry row live; not logged | not logged (raw + DBG CORNER baseline + DYNAMIC_GAINS give it) |
| CoP x, y and offset from neutral | SAMPLE 50 Hz | unchanged |
| CoP total force | DBG COP live | INTERNALS copTotal 50 Hz |
| floors, W, seat load, calibrated, calActive, railed, layout | DBG SENSORS 1 Hz live only | + log (rich text) |
| neutral, passive posture, dead zones, reach boxes, empty-plate baseline | DBG CORNER 1 Hz live only | + log (rich text) |
| per-channel dynamic gains | DYNAMIC_GAINS 1 Hz live only | + log (rich text) |
| seated | SAMPLE flag | + CTRL, TEENSY |
| user weight estimate | telemetry row live | TEENSY |
| lean command speed, turn (final) | SAMPLE 50 Hz | + CTRL 200 Hz |
| lean filter state (filtered speed / turn) | no | INTERNALS |
| side-lean forward smoother (sideForward) | no | INTERNALS |
| side-forward suppression cut (inches off y) and its latch (held, residual) | no | INTERNALS sideFwdCut, sideHeld, sideResidual |
| braking / launch / turn compensation shifts | DBG BLC 20 Hz live (brake only, rolling only) | INTERNALS brakeShift, launchShift, lateralShift |
| forward lean used by the command and the pivot drift | no | INTERNALS forwardLean |
| reverse-turn flip latch | no | CTRL flag |
| reverse steering factor, rolling fraction | no | INTERNALS |
| braking level (turn fade) | SAMPLE | unchanged |
| intent estimator (Option D): state, throw x/y, corrected x/y, held | DBG INT 20 Hz (log, D on only) | + INTERNALS |

## Teensy: drive path

| Signal | Before | Now |
|---|---|---|
| shaped wheel targets L/R | SAMPLE 50 Hz | + CTRL 200 Hz |
| final RPM command L/R | SAMPLE 50 Hz | + CTRL 200 Hz |
| the CAN command each VESC was actually sent (type: RPM / current / brake / duty, and value) | no (a brake-current hold looked like an RPM command) | CTRL cmdTypeL/R, cmdL/R, cmdRawL/R, count per tick |
| RPM smoother output, acceleration, filtered rate, integral | DBG M 20 Hz live only | CTRL (output) 200 Hz, INTERNALS 50 Hz |
| speed cap after slew, speed knob cap | DBG M live (cap) | INTERNALS |
| stop-band guard engaged L/R | SAMPLE flags; DBG EVT | + CTRL, + armed (rolling) L/R |
| pivot weight | SAMPLE | unchanged |
| hold brake / reverse brake current | no | CTRL (cmdType brake + amps) |
| safety brake | SAMPLE flag | + CTRL, TEENSY |
| braking estimator: speed, accel, lateral, lateral filtered, per-wheel accel | DBG BLC / DBG SLIP live, rolling in LEAN only | INTERNALS, always |
| turn smoother output | no | **not logged**: no getter (leantargets::TurnSmoother is private); = sent minus the smoother mean, before the clamps |
| standstill hold state | no | **not logged**: a function-local static in main.cpp (drive code, not touched) |
| Option B torque loop internals, Option C yaw layer internals | DBG EVT on changes | **not logged** beyond those (both options off in this build; their state is private) |
| control tick spacing | DBG SYS min/max 1 Hz | + TEENSY 10 Hz |

## Teensy: the board

| Signal | Before | Now |
|---|---|---|
| loop count, longest loop (us) | DBG SYS 1 Hz (log) | + TEENSY 10 Hz |
| CPU die temperature | DBG SYS 1 Hz | + TEENSY 10 Hz. The only temperature sensor on the Teensy |
| CAN frames read, command frames refused, CAN error counters | DBG SYS 1 Hz | + TEENSY 10 Hz |
| Bluetooth bytes, dropped lines | DBG SYS 1 Hz | + TEENSY 10 Hz |
| knob positions, raw ADC, settled / faulted | DBG IO 1 Hz live only; "Knobs:" on change (log) | TEENSY 10 Hz + DBG IO (rich text) |
| buttons held | DBG IO live | TEENSY 10 Hz |
| button-line glitch / bounce / press counters | DBG IO live | + log (rich text). DBG BTN per pulse stays live only |
| mode, selected mode | SAMPLE mode; DBG EVT | + TEENSY selected |
| pending / active profile | DBG IO live | TEENSY |
| battery voltage | SAMPLE vin per VESC | + TEENSY |
| regen limit in force | DBG BATT 1 Hz (log) | + TEENSY |
| SD / RAM log health | DBG SD 1 Hz (log) | unchanged |
| bench test, VESC write in progress, Bluetooth dump running | partly DBG EVT | TEENSY / INTERNALS flags |
| Teensy battery | none: the Teensy has no battery ADC; the pack voltage comes from the VESCs | |

## What it costs

### Log rates (bytes per second into the ride log, sector padding not counted)

| | Off (before) | Lite | Full, LEAN | Full, REMOTE | Full, DISARM pushed | Full, parked |
|---|---|---|---|---|---|---|
| SAMPLE 64 B x 50 | 3200 | 3200 | 3200 | 3200 | 3200 | 3200 |
| text (events, SYS, BATT, SD...) | ~700 | ~700 | ~700 | ~700 | ~700 | ~700 |
| rich text (SENSORS, CORNER, IO, GAINS) | | | ~800 | ~800 | ~800 | |
| CTRL 42 B | | | 8400 (200 Hz) | 8400 | 840 (20 Hz) | |
| INTERNALS 72 B | | 720 (10 Hz) | 3600 (50 Hz) | 3600 | 3600 | 360 (5 Hz) |
| IMU 42 B | | 1680 (2 x 20) | 3360 (2 x 40) | 1680 | 1680 | 420 (2 x 5) |
| VALUES 82/86 B | | 820 | 1680 | 1680 | 1680 | 820 |
| VSTATUS 61 B | | 244 | 1220 | 1220 | 1220 | 122 |
| TEENSY 49 B | | 98 | 490 | 490 | 490 | 49 |
| **total** | **3.9 kB/s** | **7.5 kB/s** | **23.5 kB/s** | **21.8 kB/s** | **14.2 kB/s** | **5.7 kB/s** |

### Bluetooth RAM ride log (no card, no PSRAM)

1024 sectors x 496 payload bytes = 508 kB before; at Full the record ring keeps 64 kB instead
of 32 kB of slack for the card thread (`sd_store.cpp RecordsWithoutCard`), so 960 sectors, 476 kB.

| Profile | Riding in LEAN | Before |
|---|---|---|
| Off | 130 s | 130 s (unchanged) |
| Lite | 68 s | |
| **Full (default)** | **20 s** (34 s pushed by hand in DISARM) | |

Full is below the 60 s mark. The switch is `alldata::PROFILE` in `src/alldata.h`
(`Lite`: all 16 IMU fields at the old poll rates, INTERNALS at 10 Hz, VSTATUS and TEENSY at
2 Hz, the fault poll's VALUES; no CTRL, no SELECTIVE poll, no rich text: 68 s). The real fix for a no-card chair is the PSRAM chip (below): Full then
holds 5.7 minutes.

Pulling: the dump sends about 16 sectors (8 kB of log) a second. Parked, Full writes 5.7 kB/s
(11.5 sectors/s), and while a dump runs the new records stop altogether (3.9 kB/s, 7.9 sectors/s),
so the dump always outruns the overwriting. A full RAM log takes about a minute to pull, as before.

### CAN bus (500 kbit/s), Full, riding in LEAN

| | Before | Now |
|---|---|---|
| frames on the bus | ~1180/s | ~2040/s |
| bus load | ~31% | ~55% |
| frames the Teensy receives | ~730/s | ~1540/s |
| 256-frame receive queue holds | 350 ms | 166 ms (worst loop ever logged: 121 ms, a DISARM settings save; DISARM rates give 233 ms) |
| a wheel command waits for | one frame on the wire | the same: command frames (types 1-3) win arbitration over every reply (5-8) and status (9+) frame |
| a STATUS_1 can queue behind | a 5-frame IMU reply, ~1 ms | an 11-frame IMU reply, ~3 ms (it is trusted for 100 ms) |

### Loop time

Not measured on the chair (no flash for this work). Per loop pass the log adds a few dozen
compares; per record one encode (a few hundred ns) and one interrupts-off copy into the ring
(under 1 us for 86 bytes). At Full about 420 records/s: on the order of 1 ms of CPU per second,
0.1%; the worst single pass (a control tick that also gets INTERNALS, two IMU, two VALUES, two
VSTATUS and a TEENSY record) about 10-15 us against today's loopMax of ~850 us. The card thread
seals 47 instead of 8 sectors a second (CRC ~10 us each). Proof on the first ride: DBG SYS
`loopMax`, `canTxFail`, `tec`, `rec` and the TEENSY record's `loopMaxUs`, against a ride on the
previous build.

### Live Bluetooth stream

Unchanged. It already writes a median 10.5 kB/s into an 11.5 kB/s UART and loses lines; every
new signal goes to the log only. (Pitch rate and accel were considered for the end of DBG SLIP
and left out: the VESCs' mounting is unknown, so which gyro axis is pitch is not known, and the
link has no room.)

## Facts for later (nothing changed)

### Raising the HC-06 baud

- The HC-06 takes AT commands on its UART only while **no Bluetooth connection is up** (unpaired
  or disconnected). Classic HC-06 firmware (linvor / "HC-06" 1.x-3.x): `AT+BAUD<n>` with **no**
  CR/LF, answer `OK<baud>`. n: 4 = 9600, 5 = 19200, 6 = 38400, 7 = 57600, 8 = 115200 (ours),
  9 = 230400, A = 460800, B = 921600, C = 1382400. Some clones want `AT+UART=...\r\n` or
  `AT+BAUD=...\r\n`; send `AT` first and see which answers. The setting survives power-off.
- The Teensy must then talk at the new rate: `Serial1.begin(115200)` in `main.cpp setup()`
  becomes `Serial1.begin(230400)` (Teensy 4.1 UARTs do any rate to several Mbit/s exactly).
  Changing one without the other loses the link; getting back means sending AT at the new rate.
  The one-off AT command can come from the Teensy itself (a few lines in setup, at the old baud,
  before Serial1 is used) or from a USB-UART adapter on the module's pins.
- The laptop side needs nothing: the SPP COM port's baud setting is ignored over Bluetooth.
- What it buys: 230400 doubles the UART (23 kB/s): the TX buffer stops being the bottleneck
  (today's losses are mostly the chair's own buffer), and the Bluetooth dump of the ride log
  doubles to about 32 sectors/s. Above 230400 the HC-06's own radio (Bluetooth 2.0 SPP,
  realistically 20-40 kB/s through a CSR BC417) becomes the limit and some clones get unreliable;
  230400 is the sensible step. Only TX/RX are wired (no RTS/CTS), so the radio's limit shows as
  lost bytes, not back-pressure.

### Adding the 8 MB PSRAM

- The Teensy 4.1 has a SOIC-8 (208 mil) footprint on the bottom for an APS6404L-3SQR (or
  ESP-PSRAM64H / IPS6404L) 8 MB QSPI PSRAM; PJRC sells the chip. Eight pins, hand-solderable.
  A second footprint takes another PSRAM or a flash chip.
- **No firmware change needed.** The Teensy core detects it at power-on (`external_psram_size`),
  and `sd_store.cpp begin()` already takes all of it but 64 kB with `extmem_malloc` for the
  Bluetooth ride log when no card works (`DBG SD ... pmb=8`, `bt=psram`).
- Capacity: (8 MB - 64 kB) / 512 = 16256 sectors, 8.06 MB of records: Full 5.7 minutes, Lite
  18 minutes, Off 34 minutes.
- The catch is pulling it: 16 sectors/s at 115200 baud is 17 minutes for a full 8 MB (8.5 at
  230400). `bt_pull.py` can ask for the newest part only; a working SD card has no such limit
  (`tools/sd_pull.py` over USB).
