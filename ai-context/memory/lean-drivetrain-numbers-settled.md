---
name: lean-drivetrain-numbers-settled
description: "Wheel size (24\", 0.61 m) and the 14.55:1 ratio in the LEAN firmware are confirmed by Charles; don't propose re-measuring them"
metadata:
  node_type: memory
  type: feedback
  originSessionId: bd780485-9401-4ce1-88d8-c5c7f12b3f58
  modified: 2026-12-02T02:20:07.507Z
---

On 2026-12-01 Charles said the firmware's wheel size is accurate and "we are right on the gear ratio, let's not worry about it". The ratio is a GPLE60-1S-8 8:1 gearbox times a 80T/44T belt, giving 14.545. 4 pole pairs. Datasheets are in docs/datasheets/.

**Why:** proposed checks of things he already trusts cost him time at the chair.

**How to apply:** don't suggest tach-count or tyre-circumference checks. Treat these as known when working out speeds, distances and torques. Related: [[lean-data-needed-reminders]].
