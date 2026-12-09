# Option B fits (2026-12-08 SD logs)

Scripts behind the numbers in `docs/tuning-options/OPTION-B-torque.md`. Standard
library only. Set `LEAN_SD` to the folder with the decoded `LEANxxxx.csv` files if
this checkout has no `logs/sd`.

| Script | What it measures |
|---|---|
| `ages.py` | STATUS_1 cadence and the `age*` columns |
| `fit.py` | straight-line acceleration against torque-signed current: k MEAN, drag |
| `fitturn.py` | pivot acceleration against half-difference current: k DIFF, scrub |
| `noise.py` | measured-RPM noise and one-frame dropouts, low and high speed |
| `stuck.py` | breakaway current when a stopped chair moves off, and on reversals (caster flip) |
| `rev.py` | the reversal chain: ask -> sent -> wheel, per event |
| `lag.py` | best-fit lag ask -> sent and sent -> wheel, MEAN and DIFF |
| `asym.py` | left/right current at the same steady speed, and which wheel crosses zero first |
