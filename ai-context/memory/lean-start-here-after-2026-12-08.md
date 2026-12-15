---
name: lean-start-here-after-2026-12-08
description: "Where LEAN stood after the 2026-12-09 court session: chair on 0b50ed10 (never ridden), chair broken again, all work on unmerged branches; read before the next chair day"
metadata:
  node_type: memory
  type: project
  originSessionId: 9f0b75d0-467f-4bc0-8bd3-4363683e09de
  modified: 2026-12-10T04:03:51.259Z
---

State as of 2026-12-09 ~21:10, branch facts updated 2026-12-11. Verify before relying on it.

**On the chair:** `f0f38cf7` (flashed 12/10 15:42) = `0b50ed10` + laptop STOP. Since 12/11 that is `main` (all-data, bt-ride-log, knob-lead20, options-integrated all merged; their worktrees deleted). `0b50ed10`'s ride behaviour was never ridden as of 12/09. The chair broke again right after ("we broke the wheelchair again"); ask Charles what broke before planning a ride. First thing next ride: 180-into-sprint x3 each way, check overshoot (ride 8 median ~60 deg; the build adds a Reverse brake on the inner wheel + yaw tether `SPIN_EXIT_YAW_DECAY_RPM_S` 400, 0 = off; higher = less overshoot, slower sprint).

**Mason's foundation (felt good 12/09):** lead 20, crawl pivot 15, spin 70, reverse braking comp (setting 97 mirrored), side lean suppresses forward at standstill (latched, 0.9 in residual), speed dial 3 = full accel. Reach 1.48/1.20/2.25, comp 0.2/0.2/0.235. Back-ups "best it's ever felt", circles round, 180s centred both ways, 180-and-hold controllable. Open: spin-exit overshoot; small lurch when he throws himself back.

**Logging:** `src/alldata.h` PROFILE = Lite (no SD card detected, no PSRAM: RAM ride log ~68 s). Pit Wall "Pull ride (BT)" pulls marked windows (10 s before / 5 s after each mark/note/send), DISARM only. Never pulled successfully yet on the new code. Full profile once a card or PSRAM is in. Inventory: `docs/TELEMETRY-INVENTORY.md` on charles/all-data.

**Out of bounds / known:** D+C threw Mason (D's yaw term is positive feedback; set setting 137 to 0 before trying D again). DRV fault on VESC 26 at ~5 V is just USB power, ignore.

**Hardware list (team tunes as-is for Dan, see [[lean-tune-as-delivered]]):** left tire leaks, back caster swivels and lands randomly (fixed anti-tip roller), SD card not detected, add 8 MB PSRAM.

**Main checkout:** clean; everything committed. `tools/flash_target.json` points at the main checkout, expect `f0f38cf7`. Ride log: `logs\sd\RIDE-LOG.md`. Session thread: this one (2026-12-09 evening).


Related: [[lean-pitwall]], [[lean-iterate-fast-by-flash]], [[lean-adapt-to-rider-asymmetry]], [[lean-see-all-data]].
