# LEAN Wheelchair — Control Firmware

Teensy 4.1 firmware for a lean-driven wheelchair (Boise State capstone). Read
the code; the docs can be stale.

- **How the whole control system works** (seat to wheels, every guard, settings, VESC/CAN, tools, known issues): `docs/CONTROL-SYSTEM.md`.
- **Picking up the tuning work? Read `WHERE-WE-ARE.md` first:** what is on the chair, what is on the branch, the plan, and the traps.
- Build `pio run` · Upload `pio run -t upload` · Tests `python -X utf8 tools\run_tests.py [native|tools|viewer] [--changed]` (native Windows, cached and parallel; needs `uv tool install ziglang`; Linux: `./run-tests.sh`; see `building-with-charles.md`)
- Laptop tools: Windows Python, `python -X utf8 tools\<tool>.py`
- **Ask before uploading code that commands a motor.**
- Weird sensor data: investigate the hardware first (plate, bolts, preload, wiring). Prefer an easy hardware fix over a software workaround.
- Chair experiments are catalogued in `../experiments/README.md` (setup, protocol, data, results).
- PCB (KiCad, plain text): `../pcb/`, see its README.
- Meeting history and decisions: `../notes/` (`2026-11-21-summary.md` for the short version, `2026-11-21-meeting-detailed.md` for every decision and number). Session telemetry: `logs/sessions/`. Every Claude Code session (how decisions were reached): `../notes/claude-sessions/`.
- Live chair setup (Bluetooth telemetry, tools, upload rules, experiments): `building-with-charles.md`.
- **New rider in the chair:** `docs/TUNING-ROUTINE.md`, run from the dashboard's Rider tuning page; `node debugViewer/tuning-replay.cjs <log>` scores a tap log the same way.
