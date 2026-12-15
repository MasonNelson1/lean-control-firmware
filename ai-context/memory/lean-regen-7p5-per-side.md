---
name: lean-regen-7p5-per-side
description: LEAN regen limit must always be 7.5 A per side (setting 111); the team changed it from 8.5 A around 2026-12-08
metadata:
  node_type: memory
  type: feedback
  originSessionId: 88590af1-15a9-45e5-a13a-2d2f085900a2
  modified: 2026-12-09T04:41:19.239Z
---

Charles, 2026-12-08: "make sure that you always keep the regen current at 7.5 amps. Because that changed recently." He then confirmed it is 7.5 A **per side** (setting 111, "Regen limit per side", each VESC's `l_in_current_min`).

**Why:** the team moved off the 8.5 A per side baseline (E15, 2026-12-01). Charles did not say why; my guess is the cold-pack trips on 2026-12-05 (17 A total lifted the bus 1.6 V).

**How to apply:**
- `main` boots to 7.5 A since 2026-12-11 (the regen-7p5 stack was merged with all-data). Before that main built 8.5 A, and a Flash-button build from main once put 8.5 A back (12/08). An old stamp on the chair can still mean 8.5.
- Charles, 2026-12-15: the 3 A power-on start is NOT wanted. "It should always be at 7.5 unless a deliberate designed thing makes it fall back." Designed fall-backs (suspected battery trip, silent VESC, read-back mismatch, soft fall-back/recovery) stay. A fix (7.5 A from power-on in any mode) was being built 12/15 for the Parker handoff; check whether it reached main before assuming either behaviour. On builds without it, read `lim=` over the whole ride.
- Check `lim=` in `DBG BATT` whenever reporting chair state; anything other than 7.5 (or a logged fall-back) is worth saying out loud.
- Never propose raising it above 7.5 as a tuning step.

Related: [[lean-one-change-per-test]], [[lean-upload-rules]].
