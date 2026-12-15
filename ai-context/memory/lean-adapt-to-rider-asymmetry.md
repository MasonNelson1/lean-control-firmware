---
name: lean-adapt-to-rider-asymmetry
description: "LEAN: when a rider's lean is left/right asymmetric, fix it in the chair (per rider, per side), never by coaching the rider"
metadata:
  node_type: memory
  type: feedback
  originSessionId: 9f0b75d0-467f-4bc0-8bd3-4363683e09de
  modified: 2026-12-10T02:09:30.371Z
---

Charles, 2026-12-09, after Mason's right 180s swung wide because his body adds ~2.7 in of forward lean when he turns right (left: ~0.2 in; a static lean test showed the seat itself is symmetric): "if you're paralyzed, you're not going to be symmetric anyway, so it probably should not be coaching because some paralyzed people are going to have more ability to lean a certain way on one side versus the other side."

**Why:** the end users ([[lean-end-user-parker]]) have unequal trunk control; the chair must fit them.

**How to apply:** offer coaching only as the "road not taken". Prefer chair-side fixes, and aim for per-rider, per-side parameters (a natural fit for the auto-tune rider profiles, [[lean-auto-tune-routine]]). The 12/09 fix (side lean suppresses forward below crawl speed, `charles/knob-lead20` 50f5c05) is symmetric and generic, a stopgap.
