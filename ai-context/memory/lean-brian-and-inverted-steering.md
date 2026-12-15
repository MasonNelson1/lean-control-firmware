---
name: lean-brian-and-inverted-steering
description: "Brian (pro wheelchair athlete, much larger than Mason) tested the LEAN chair 2026-12-08; inverted steering felt more natural to him but is parked"
metadata:
  node_type: memory
  type: project
  originSessionId: 88590af1-15a9-45e5-a13a-2d2f085900a2
  modified: 2026-12-09T03:37:04.154Z
---

On 2026-12-08 Brian rode the LEAN chair. Charles: he is much larger than Mason, a professional player, "one of the best in the world at pickleball and very good at basketball", and gave a lot of feedback.

- **His tuning that night** (rough, "pretty close"): braking compensation 0.3, launch 0.35, turn 0.3 (the setting's cap; a fit from his riding suggested about 1.5). He was on Mason's reach because his reach calibration was refused four times.
- **Inverted steering** (lean left turns right; trial branch `charles/invert-turn`, constant `LEAN_INVERT_TURN`): Brian said it "feels much more natural". The team saw an inverted-pendulum problem with it: leaning forward with a slight lean to one side turns the chair the other way, which throws the rider further to that side, which turns it more.
- **Decision (Charles, 2026-12-08):** go back to normal steering and keep building that way, because time is short. Inverted steering is to become an option later, not the default. Don't propose making it the default; do keep the branch.

**How to apply:** treat Brian as the second reference rider next to Mason (a big, strong, able-bodied athlete; the end user Parker cannot brace, see [[lean-end-user-parker]]). If inverted steering comes up again, the open problem to solve first is that self-reinforcing turn. Related: [[lean-regen-7p5-per-side]].
