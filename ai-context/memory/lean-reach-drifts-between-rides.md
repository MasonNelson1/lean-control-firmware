---
name: lean-reach-drifts-between-rides
description: Every reach calibration rewrites the lean reach (settings 92-95); read it back before comparing two rides for feel
metadata:
  node_type: memory
  type: project
  originSessionId: 8dc8fa6e-dcab-4bf9-9e15-ba2d3296d278
  modified: 2026-12-03T16:13:07.636Z
---

On the LEAN chair, each reach calibration by the rider overwrites the saved lean reach (inches of lean for full command, settings 92–95). On 2026-12-02 (E16) it changed nine times in one session: side 1.57–2.55 in, forward 1.27–2.79 in. Feel verdicts were blamed on firmware when the reach had moved, and a "revert to baseline" restored the wrong value.

**Why:** found only the next day while cataloguing; it invalidated two conclusions from the night. The baseline build Mason liked (636027ff, 21:42) ran at side 1.90 / forward 1.88 / back 1.59.

**How to apply:** before any ride that will be compared with another, read the reach from `DBG CORNER` (full minus neutral) or settings 92–95 and state it; ask riders not to reach-calibrate mid-tuning, or re-send the agreed values. Related: [[lean-one-change-per-test]].
