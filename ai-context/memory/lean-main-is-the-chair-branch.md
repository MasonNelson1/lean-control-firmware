---
name: lean-main-is-the-chair-branch
description: Since 2026-12-11 main is what the chair runs and the only working branch; Charles wants few branches, keep only ones with outstanding work
metadata:
  type: project
---

Charles, 2026-12-11: "the flash that the chair is on right now should be main, and we do not need all these crazy branches, lets simplify" and "if there are any branches with outstanding work then keep them of course".

Done that day: main fast-forwarded to `charles/all-data` (chair stamp `f0f38cf7`), 53 merged local branches, 23 remote branches, and every extra worktree deleted. One checkout left: `Projects\LEAN-Codebase` on main. Pit Wall, flash button and autotune default to it.

Parked branches with work not on main (local + GitHub): `charles/auto-lean-comp` (AUTO-LEAN-COMP.md study doc), `charles/invert-turn` (Brian's inverted steering, [[lean-brian-and-inverted-steering]]), `charles/tuning-plan` (PLAN.md revisions), `charles/tuning-routine` (guided tuning page), `charles/vesc-imu` (flip stop), `t3/hard-braking-lean-gate`, `t3/regen-baseline-vesc-imu-telemetry`. Remote only: `charles/council-corner` (Nov), teammates' `misc-updates`, `push-assist` (X-man34; leave alone). Stash `stash@{0}` = the dead 12/05 SD-logging draft.

**Why:** dozens of stacked branches and worktrees made it unclear what was on the chair.
**How to apply:** build the chair from main. A side branch is fine for an experiment, but merge or delete it once it is ridden or dropped, and remove its worktree. Do not leave a flashed build uncommitted. Commit and push main freely ([[commit-freely-dev-setup]]).
