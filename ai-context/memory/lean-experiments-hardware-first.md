---
name: lean-experiments-hardware-first
description: LEAN chair testing is a catalogued experiment; weird data triggers a hardware investigation before software fixes
metadata:
  type: feedback
---

Treat chair test sessions as scientific experiments. Save and catalog every one in `experiments/README.md` (setup incl. plate config and bolt state, protocol with wall times, data file, results, interpretation), with the raw CSVs in `experiments/data/`, so anyone can replicate it (Charles, 2026-11-21). Use the defined lean-type names (passive-neutral, active-neutral, forward, back-min, back-full, left/right, reseat).

When data looks weird, start a hardware investigation first (plate binding on bolts, preload, sensor position, wiring). Prefer an easy hardware fix over a software workaround, because hardware fixes give consistent results (Mason, 2026-11-21).

**How to apply:** write each finding into the catalog during the session, not afterwards. Related: [[lean-end-user-parker]], [[lean-bluetooth-module]].
