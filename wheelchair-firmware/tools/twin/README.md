# Chair twin

The real firmware control code, in closed loop on the laptop, with a chair and a
rider fitted to the SD logs of 2026-12-08. Use it to compare control laws and
settings in seconds, before a flash. Built 2026-12-08/09 (Claude, for Charles).

```
python -X utf8 tools\twin.py score --build fixes6                 # score a build (name, commit, or this checkout)
python -X utf8 tools\twin.py score --src ..\cand\src --vs fixes3  # a candidate src/ tree next to fixes 3
python -X utf8 tools\twin.py score --set reachBack=1.35           # a setting (short name, registry id or display name)
python -X utf8 tools\twin.py relive                               # same events: twin vs what the chair did
python -X utf8 tools\twin.py validate                             # ridden builds, then fixes 4-6
python -X utf8 tools\twin.py trace spin180 --build fixes6 --out s.csv   # one run, every 5 ms tick
python -X utf8 tools\twin.py replay-check                         # open-loop harness vs logged commands
```

A score takes under 1 s once built (a new firmware tree builds in about 5 s).

## What runs

| Part | What it is | Where |
|---|---|---|
| Firmware | `src/main.cpp` **unchanged**, `#include`d with hardware stand-ins. `updateDrive`, `setMotorPower`, `standstillHold`, the stop-band guard, the reverse brake and the lean code they call. A firmware change is a twin change. | `twin_fw.cpp`, `stubs/` |
| Glue (not copied control) | Mode changes (the resets `applySeatedLatch` does), the IMU feed (`updateGyroYaw`), a short CAL press, the speed knob. `tools/tests/test_twin.py` hashes the three main.cpp pieces these mirror and fails when they change. | `twin_fw.cpp` |
| VESCs | Their own speed PID (VESC 6.06 `foc_run_pid_control_speed`, 1 kHz, kp 0.012 ki 0.006), min ERPM 150 = **2.58** wheel RPM (the 12/08 README's 5.2 is wrong) with the phases shorted below it, brake current that fades as the shorted-phase current falls (about 1.4 A per wheel RPM), hall-sensor angle and PLL speed estimate below 500 ERPM, limits 32.68 / 24 A, battery 30 A and 7.5 A regen. | `plant.h` |
| Chair | Two wheels, track 0.94 m, acceleration and yaw per amp, wheel drag, stiction, pivot scrub, current lag: fitted. | `plant.h`, `fit_plant.py`, `params/plant.json` |
| Rider | Upper body as a damped mass per axis, thrown by the chair's acceleration, turn and yaw acceleration, plus an intent. Intents are Mason's recorded leans with the fitted throw taken out. | `sim.h`, `fit_rider.py`, `params/rider.json`, `params/intents.json` |

## How well it reproduces the chair

`params/validation.txt` (from `relive` and `validate`). Same events, same leans,
ridden builds (LEAN0018/19 on a69129e3, LEAN0022/24 on d655fff7):

| Manoeuvre | Events | Chair | Twin | Median paired error |
|---|---|---|---|---|
| Fwd to back: stop | 3 | 0.69 s | 0.71 s | 0.03 s |
| Fwd to back: near zero (+-3 RPM) | 3 | 0.81 s | 0.86 s | 0.09 s |
| Fwd to back: zero to 0.5 m/s back | 3 | 0.50 s | 1.34 s | 0.84 s (twin too slow) |
| Fwd to back: top reverse | 3 | 0.64 m/s | 0.71 m/s | 0.11 m/s |
| Standstill to 0.5 m/s back | 10 | 1.30 s | 1.43 s | 0.14 s |
| 180 on the spot: 90 deg | 3 | 0.83 s | 1.52 s | 0.17 s |
| 180 on the spot: peak | 3 | 179 deg/s | 149 deg/s | 14 deg/s (twin low) |
| 180 from a roll: peak | 10 | 139 deg/s | 171 deg/s | 33 deg/s (twin high) |
| 180 from a roll: forward travel | 10 | 1.81 m | 1.43 m | 0.44 m |
| Hard stop | 6 | 1.18 s | 1.22 s | 0.12 s |
| Slow turn: jolts / min (README definition) | 10 | 30 | 0 | twin has none |
| ... with single-frame speed glitches removed | 10 | 0 | 0 | |
| Left into right: gap | 1 | 0.23 s | never | one event only |

Plant alone (`params/plant_fit_report.txt`), held-out ride LEAN0022 and alternate
windows of Brian's: wheel speed RMS error in RPM (1 RPM = 0.032 m/s): reversal 3.9,
stop 5.7, pivot 6.0, other low-speed 3.7, cruise 10. Under 15 RPM: 3.0 to 5.3.

## Where it is weak

- **Spins are about 15% slow, rolling 180s about 20% fast.** One yaw gain per rider
  cannot serve both; caster scrub that depends on speed is not modelled. Rank spin
  changes, do not trust the absolute deg/s.
- **Back up after a roll, zero to 0.5 m/s: the twin is slow** on 2 of 3 events. Few
  events; suspect the rider (in the real ride Mason leans harder once moving, the
  scripted intent does not react) before the plant.
- **No jolts.** The twin's wheel speeds are clean above 8.6 RPM; on the chair the
  logged jolts in these turns are almost all single-frame speed glitches (the hall
  speed estimate), not wheel motion: with a 5-frame median they vanish. The twin
  can neither confirm nor rule out the README's seat-feedback hypothesis.
- **Cruise / hard acceleration** (10 RPM RMS): the left motor gave much less current
  than its saturated speed loop asked for in some windows (left idler pulley was
  found broken; the README also reports the left drawing 84% more current). One
  window held a VESC release (regen trip, LEAN0024 282.7 s).
- **Rider:** the body model explains 23% of the fast seat movement. The intent is
  open loop: the twin's Mason does not react to the chair. A change that makes the
  chair faster is scored with the lean he used on the slower chair; he would lean
  less. Read predictions as "what the same lean would do".
- **Brian:** only his chair gains are his own (from LEAN0008: his ride switches
  rider profiles, so commands come from the logged sent RPM, guard-free windows).
  His body, leans and settings are Mason's.
- Hand demos were not usable for the rider: the seat load swings 230-2470 counts.

## What it cannot model

Belt or gearbox slip and the broken idler, caster swivel on reversal (lumped into
stiction), tyre slip in pivots (the IMU logs say the inside wheel skids), floor
changes, VESC faults (ABS_OVER_CURRENT, regen trips), battery sag, the regen
controller's 3 A at power-on (the twin is always at 7.5 A), Bluetooth and SD
timing, button presses, a rider who adapts, hip thrust (Parker).

## Plugging in a control law

Change the firmware (a branch or a copy of `src/`), then
`python -X utf8 tools\twin.py score --src path\to\src --vs fixes3`. Anything
reached from `updateDrive()` is used as is. New settings work with
`--set <registry id>=value` or their display name. If the change adds a
hardware call `stubs/` lacks, add a do-nothing stand-in there.

## Refitting

`python -X utf8 tools\twin\fit_plant.py` (about 10 min), then
`python -X utf8 tools\twin\fit_rider.py` (about 1.5 min; `--intents-only` to recut
the leans). The SD logs are not in git: `LEAN_SD_DIR`, this checkout's `logs/sd`,
or the main clone's. Scoring needs only `params/`.
