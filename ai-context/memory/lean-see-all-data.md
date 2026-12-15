---
name: lean-see-all-data
description: "Charles wants Claude to see ALL chair data over the stream (VESC settings, faults, sensors), and expects the dev-setup firmware on the chair"
metadata:
  node_type: memory
  type: feedback
  originSessionId: bd780485-9401-4ce1-88d8-c5c7f12b3f58
  modified: 2026-12-10T02:51:46.000Z
---

Charles (2026-12-01): "I want you to be able to see ALL the data", including the VESC settings over the Bluetooth stream. The `charles/dev-setup` firmware provides this (DBG VCONF config dumps, STATUS 1–5, DBG VESC/VFAULT/SENSORS/EVT/BOOT). `main` doesn't, and teammates sometimes flash `main`.

Charles again, 2026-12-09, annoyed it hadn't been done: "When I say I want all the data that we possibly could have, I mean that ... if the IMU is reporting data that we're not receiving, or has the ability to give us data, or anything, the VESCs, the Teensy, whatever, I want all of it." Meaning: log every signal the hardware can produce (full VESC IMU, all VESC values, every Teensy intermediate), at least into the complete log path (SD / Bluetooth ride log), without being asked per signal. Branch `charles/all-data` started that day.

**Why:** with partial telemetry, Claude can't diagnose chair behaviour or confirm which build is running.

**How to apply:** at the start of a chair session, check the tap for `DBG SENSORS ... layout=` and `DBG BOOT stamp=` lines. If they're missing, the chair is on older firmware (from before 2026-12-07, when dev-setup was merged into `main`), so say so and offer to flash current `main`. When adding features, add telemetry with them. Related: [[lean-upload-rules]], [[lean-windows-setup]].
