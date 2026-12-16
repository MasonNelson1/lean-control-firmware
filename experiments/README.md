# LEAN experiments

A record of every chair experiment, kept so anyone can reproduce it. Each
experiment lists its setup, protocol, the data file and its time windows, the
results and their interpretation. Raw data is in `data/` (laptop time in the
first column, then the firmware's telemetry CSV, firmware text lines and
`TAP` link events).

## How data is captured
- Telemetry comes over Bluetooth (HC-06 "LEANReciever", PIN 8976). Read it with
  `python -X utf8 wheelchair-firmware\tools\chair_tap.py` (Windows Python; it
  finds the Bluetooth COM port or connects over RFCOMM, and reconnects by itself
  after an e-stop). That writes `wheelchair-firmware/logs/live/*.csv` at 20 Hz.
- Query with `python -X utf8 wheelchair-firmware\tools\chair_sql.py --file <csv> "SQL"`.
- Raw counts: zero force on any sensor reads **≈372** (amplifier offset).
  Until the `DBG SENSORS` firmware is uploaded, raw counts are back-calculated
  from telemetry: raw = 400 + value / gain (uncalibrated floor 400, gains
  F=7 B=3 L=0.01 R=0.01). Left and right can't be read that way.

## Plate coordinates
(0,0) is the centre of the sensor plus (not the exact plate centre). Holes run
outward along each arm: the first is ≈2.5" from centre, then 1" apart. Front and
back have holes 1–6, left and right 1–5. A configuration is written as `F5 B2 L5 R5`.

## Lean types (call these out loud; Charles's names, 2026-11-21)
| Name | What the rider does |
|---|---|
| `passive-neutral` | Sits relaxed (slouched), all weight down, settled against the backrest |
| `active-neutral` | Sits upright, holding posture, the way you'd sit to drive |
| `forward` | Leans the upper body forward and holds |
| `back-min` | A small back lean, well short of the backrest |
| `back-touch` | Leans back until the backrest just touches and starts to push back |
| `back-pivot` | Leans back into the backrest and pivots on it (hips tend to lift) |
| `left` / `right` | Leans the upper body sideways and holds |
| `reseat` | Stands up and sits back down |

Older names in E2/E3 notes: slouch = passive-neutral, tall = active-neutral, back-push / back-full = back-pivot. In E2, "back-min" meant back-touch.

Riders keep their hips passive (upper body only): the end user (the rider) is
paralyzed from the waist down.

## Index
| ID | Date | What | Data |
|---|---|---|---|
| E1 | 2026-11-21 | Empty-seat baseline: plate preload, drift, plate off vs on | `data/2026-11-21-202251-tap.csv` |
| E2 | 2026-11-21 | Mason, bolts as before: forward / back-push / back-touch / slouch / tall | `data/2026-11-21-E2-mason-bolts-as-before.csv` |
| E3 | 2026-11-21 | Mason, bolts loosened: same moves as E2 | `data/2026-11-21-E3-mason-bolts-loose.csv` |
| S1 | 2026-11-21 | Mason, sensitivity sweep at F5 B2 L5 R5 | `data/2026-11-21-S1-sweep.csv`, chart `S1-sweep-sensitivity.html` |
| E5 | 2026-11-21 | Mason, back sensor moved to B5, sweep | `data/2026-11-21-E5-B5-sweep.csv`, chart `E5-vs-S1.html` |
| E6 | 2026-11-21 | Mason, back sensor at B6, sweeps with reps (back ×3) | `data/2026-11-21-E6-B6-sweep.csv`, chart `E6-B2-B5-B6.html` |
| E4 | 2026-11-21 | Mason, all four sensors raw (new firmware), no plate bolts, wheels on | `data/2026-11-21-E4-mason-four-sensors.csv`, chart `E4-four-sensors.html` |
| E13 | 2026-12-01 | Sensor channel identification after a rewire | `data/2026-12-01-E13-*.csv` |
| E14 | 2026-12-01 | Left/right swinging after the rewire: electrical noise, not code or the plate | `wheelchair-firmware/logs/sessions/2026-12-01-182337.csv.gz` |
| E15 | 2026-12-01 | Braking on the court: regen and motor limits, speed-loop kp, the rider's forward lurch, braking lean compensation | `wheelchair-firmware/logs/sessions/2026-12-01-*.csv.gz` |
| E16 | 2026-12-02 | Low-speed feel on the court: brakes at low speed, turning, the rider–chair rocking, inertia cancelling; eight builds | `wheelchair-firmware/logs/sessions/2026-12-02-185044.csv.gz` |
| E17 | 2026-12-05 | All-day court tuning: cold-pack regen trips, turn lean compensation, pivots and the defender; 17 builds; the Teensy dies and is replaced | `wheelchair-firmware/logs/live/2026-12-05-*.csv` |
| E18 | 2026-12-08 | A real game, three riders, inverted steering; first SD logs; the motion wanted, shown by hand; fixes for backing up and pivots; left idler pulley broken | `wheelchair-firmware/logs/sd/LEAN00*.csv`, `wheelchair-firmware/logs/live/2026-12-08-*.csv` |

Charts: `E2-E3-compare.html` (E2 vs E3 by lean type, same axes) and `E2-E3-leans.html` (time series).

---

## E1: Empty-seat baseline (2026-11-21, 20:22–21:20)
**Setup:** config `F5 B2 L5 R5`, top-plate bolts tightened by eye (Mason's usual way), cushion on, chair in DISARM, firmware at commit 7e90334 (Caleb), gains F7 B3 L0.01 R0.01, uncalibrated.

**Protocol:** seat left empty with the plate on (20:22–20:44); top plate removed (≈20:45–20:47, handling spikes); plate off (20:47–20:49+); plate reinstalled during the e-stop (21:20–21:22), with the bolts set "as before" by eye.

**Results (raw counts):**
| Condition | Front | Back |
|---|---|---|
| Plate on, empty (20:39–20:44) | 373 | 429 |
| Plate off (20:47–20:49) | 371.5 | 372 |
| Plate reinstalled, empty (21:22–21:24) | 378 | 431 |
- Zero force ≈ 372 on both sensors.
- The plate preload sits almost entirely on the back sensor (≈+57 to +59); the front gets ≈+1 to +6.
- Noise at zero load is about ±5 counts.
- Empty-seat drift with the plate on: back ≈437 → 426 → 430 over 18 min.

## E2: Mason, bolts as before (2026-11-21, 21:24:25–21:28:15)
**Setup:** as E1 after the reinstall. Rider: Mason (smaller rider), hips passive, strapped in.

**Protocol (calls from the meeting, wall times):**
- Sat down 21:24:25. `passive-neutral` 21:24:50–21:25:08.
- `forward` ×3, ~5 s each, 21:25:08–21:25:33.
- `back-full` ×3, 21:25:33–21:25:55.
- `back-min` ×2–3, 21:25:59–21:26:20 and 21:26:44–21:27:15.
- `active-neutral` held 21:27:22–21:27:53.
- `passive-neutral` from 21:27:56.

**Results (raw counts, 3 s averages):**
| Phase | Front | Back |
|---|---|---|
| passive-neutral (start) | 378–382 | 655–680 |
| forward | 460–600 | 590–670 (drops 60–90) |
| back-full | 372 | 775–855 |
| back-min | 372 | 940–1004 |
| between back reps | 372 | 845–960 |
| active-neutral | 372–375 | 790–920 |
| passive-neutral (end) | 380–400 | 680–735 |

**Interpretation (to verify):**
1. At `passive-neutral` with a rider, the front sensor carries ~zero load. It only senses forward lean, so the back-lean signal is the back sensor alone. This fits Charles's seesaw model: the plate pivots on the line through the side sensors, and the rider's centre of mass sits behind it.
2. During a back lean the front stays at its floor (it can't go lower), so it gives no back-lean information. During a forward lean the back drops 60–90 counts.
3. `back-min` loads the back sensor more than `back-full`. Mason: once he fights the backrest, his butt lifts.
4. ~~After the back leans, the back sensor stayed ≈200 counts high (plate catching or creep).~~ **Corrected after E3:** that was mostly posture, not sticking. Between the back reps and in `active-neutral`, Mason sat upright, and `active-neutral` loads the back sensor ≈100–150 counts more than `passive-neutral` in both runs. After returning to `passive-neutral`, the back came back to within ≈+20–50 of its start.


## E3: Mason, bolts loosened (2026-11-21, 21:35–21:39:30)
**Setup:** as E2, but all top-plate bolts were loosened as far as possible while still keeping some thread engagement (≈21:33–21:35, chair powered). The backrest was off at first; it was reinstalled before the run (21:37:22). Charles heard the plate rub on the threads but thought it wasn't catching; Mason said it felt smooth. A pad is slightly pinched under the plate edge (Charles: probably not significant).

**Protocol (wall time = 19:38:10 + recording offset):**
- Empty seat, loose bolts: 21:35:05–21:36:41.
- Sat down: 21:36:45.
- `passive-neutral`: 21:37:33–21:37:43.
- `active-neutral`: 21:37:44–21:37:54.
- `back-pivot` (one long hold): 21:37:59–21:38:11.
- `back-touch`: 21:38:12–21:38:33.
- `forward` (one hold): 21:38:35–21:38:48.
- `passive-neutral`: 21:38:49–21:39:00.
- `active-neutral`: 21:39:01–21:39:30.

**Results (raw counts, 4 s averages), compared with E2:**
| Phase | Front E3 | Back E3 | Back E2 (bolts as before) |
|---|---|---|---|
| empty seat | 372–375 | 400 → 423 (slowly rising) | 431 |
| slouch (start) | 373–376 | 680–726 | 655–680 |
| tall | 372 | 802–859 | 790–920 |
| back-push | 372 | 770–853 | 775–855 |
| back-touch | 372 | 918–968 | 940–1004 |
| forward | 533 | 669–674 | 590–670 (front 460–600) |
| slouch (end) | 372–373 | 714–732 | 680–735 |
| tall (end) | 372–374 | 772–812 | n/a |

**Interpretation:**
1. **Loosening the bolts changed little.** The empty-seat back preload dropped ≈25 counts (431 → ~405, then settled upward). The lean responses were the same within the variation between reps. Charles's hypothesis that the bolts block the plate from tilting back isn't supported at these bolt settings: the plate wasn't binding much.
2. **Replicated:** the front sensor is ~zero at `passive-neutral`, `active-neutral` and all back leans, so it only senses `forward`. `back-touch` loads the back sensor more than `back-pivot` (≈950 vs ≈810).
3. **New, and important for consistency:** `active-neutral` vs `passive-neutral` alone moves the back sensor ≈100–150 counts. That's half to two-thirds of a full back lean (`back-touch` ≈ +250 over `passive-neutral`). Calibrating in one neutral posture and riding in the other shifts the lean reading by about half a back lean. "Neutral" has to be defined and coached, or the math has to be insensitive to it.
4. Moving from back leans to `forward` and then `passive-neutral` brings the back reading back to its start (+20–50). Mason's calibrate-while-leaning-forward trick effectively resets the posture to a low-back neutral.

---

## Plan: sensor position study (updated 2026-11-21 22:05, led by Claude)
**Physics (Charles's seesaw model):** the plate tips about the line through the two side sensors. The rider's centre of mass sits behind that line, so the front sensor lifts to zero at neutral. No existing hole moves that line; only new side holes behind (0,0) do.

**Changed conditions from here on:** wheels ON (chair off the casters), top-plate bolts REMOVED (the team found they make no difference, per E2 vs E3).

| Step | Config | What changes | Question |
|---|---|---|---|
| 0 | n/a | Upload `charles/dev-setup` firmware while the chair is e-stopped (DBG lines) | See all four sensors raw |
| E4 | `F5 B2 L5 R5`, no bolts | Baseline incl. left/right | Full four-sensor picture of the current setup |
| E5 | `F5 B5 L5 R5` | Back sensor moved out | Does a longer back lever widen back-lean vs active-neutral? |
| E6 | best of E4/E5 + front shim | Washers under the front stopper so the front reads ≈ +100 empty | Does a pre-loaded front sensor drop on back leans (a second back signal)? |
| E7 | best + `L1 R1` | Side sensors moved inward | Do the sides carry more of the weight split; does the left/right swing change? |
| later | side holes ≈2–3" behind (0,0) | Drill | The real seesaw test |

**Every step:** 30 s empty seat (preload check) → rider protocol (Mason, hips passive):
`passive-neutral` 10 s → `active-neutral` 10 s → `forward` 5 s ×2 → `back-min` 5 s ×2 → `back-touch` 5 s ×2 → `back-pivot` 5 s ×1 → `left` 5 s ×2 → `right` 5 s ×2 → `passive-neutral` 10 s → `reseat` ×2.

**Scored on:** back-lean swing over `active-neutral`; front swing on `forward`; the passive/active-neutral gap as a fraction of the back swing (smaller is better); left/right swing and symmetry; reseat repeatability.

## E4: Mason, all four sensors (2026-11-21, 22:16–22:20)
**Setup:** firmware `charles/dev-setup` (DBG lines; raw counts for all four sensors at 1 Hz in `DBG SENSORS`). Config `F5 B2 L5 R5`. Top-plate bolts removed, wheels on, backrest on, chair powered, DISARM, uncalibrated. Both VESCs now report status (ID 2 had shown 0 frames earlier only because the chair was unpowered).

**Protocol (Mason narrated; wall = 19:38:10 + recording offset):**
- Empty seat: 22:16:00–22:16:30.
- `passive-neutral`: 22:17:52–22:18:05.
- `active-neutral`: 22:18:06–22:18:11.
- `back-touch`: 22:18:12–22:18:23.
- `back-pivot`: 22:18:24–22:18:29.
- `forward`: 22:18:31–22:18:38.
- `right` (10 s): 22:18:39–22:18:50.
- `left` (10 s): 22:18:57–22:19:08.
- `active-neutral`: 22:19:09–22:19:20.
- half-right: 22:19:21–22:19:26.
- Extra unnarrated forward holds: 22:19:51–22:20:14.

**Results (above zero force, raw − 372):**
| Lean | Front | Back | Left | Right | Total | CoP x (R−L)/Σ | CoP y (F−B)/Σ |
|---|---|---|---|---|---|---|---|
| empty | 2 | 50 | 8 | 6 | 66 | | |
| passive-neutral | 13 | 282 | 237 | 412 | 944 | 0.19 | −0.28 |
| active-neutral | 15 | 302 | 306 | 504 | 1127 | 0.18 | −0.25 |
| forward | 237 | 157 | 477 | 668 | 1539 | 0.12 | 0.05 |
| back-touch | 0 | 440 | 224 | 342 | 1006 | 0.12 | −0.44 |
| back-pivot | 0 | 383 | 206 | 313 | 902 | 0.12 | −0.42 |
| left | 37 | 317 | 745 | 264 | 1363 | −0.35 | −0.21 |
| right | 13 | 380 | 145 | 1003 | 1541 | 0.56 | −0.24 |
| half-right | 23 | 357 | 224 | 783 | 1387 | 0.40 | −0.24 |

**Interpretation:**
1. The plate rests on the two side sensors plus the back; the front is ~0 at neutral (the seesaw model is confirmed with real side data).
2. On `forward`, left and right rise ≈+240 each, as much as the front (+224). The side sensors are a forward signal (Charles's idea).
3. Left/right leans swing the side sensors by +500 to +600, 4–5× the front/back swings. That's why side gains of 0.01 still turned well.
4. **Centre of pressure fixes the posture problem in this data:**
   - `passive-neutral` vs `active-neutral` differ by only 0.03 in CoP y, against a back-lean swing of 0.16 and a forward swing of 0.33. In raw back counts the gap had been about half a back lean.
   - `back-pivot` lands with `back-touch` (−0.42 vs −0.44) instead of reading weaker.
   - Total load varies a lot between leans (902 to 1541), which is exactly what dividing by the live total cancels.
   - Strong support for issue #13 (centre-of-pressure lean math).
5. Asymmetry: right carries ≈175 more than left at neutral, and the right lean peaks higher (+590 vs +510 over neutral). Rider posture or sensor/amp gain differences; worth one swap test (swap the L and R sensor cables).
6. Forward is still the weakest axis: CoP y swing +0.33 forward vs −0.16 back from passive-neutral, but the forward reading needs a big lean.

## Plan: sensitivity sweeps (Charles, 2026-11-21)
**Goal:** know how sensitive the sensors are at *every* lean position, not just the held end points. Ideally the rider can make micro-movements anywhere in the range and the chair responds.

**Data:** `DBG R` lines give raw counts for all four sensors at 20 Hz (firmware after commit "Telemetry: 20 Hz raw sensor line"). Query the `raw` table in `chair_sql.py`.

**Protocol (one sweep per direction, rider counts out loud):** start in `active-neutral`, lean **slowly and evenly** to full over a 5-count, hold 2, return evenly over a 5-count, then hold neutral 3 s. Do it for forward, back (to `back-touch`), left and right, twice each. ≈2 min total.

**Analysis:**
- Treat sweep progress as linear in time (an even count).
- Plot centre of pressure (and each raw sensor) against progress 0→100 %.
- The slope is the sensitivity. Flat stretches are dead zones; steep stretches are where the chair will feel twitchy.
- Show all four directions on one chart, with a sensitivity strip under each.

**Better ground truth, later:** strap a phone to the rider's chest running a sensor-logging app (e.g. phyphox) to record torso angle, then plot signal vs actual lean angle instead of time.

## S1: sensitivity sweep, Mason (2026-11-21, 22:40:10–22:41:21)
**Setup:** as E4, with the firmware's 20 Hz `DBG R` raw line. Data: `data/2026-11-21-S1-sweep.csv`; chart `S1-sweep-sensitivity.html`; analysis `tools/sweep_analysis.py`.

**Protocol:** active-neutral, then one slow 5-count lean per direction to full and back. The protocol called for two; Mason did one. Full forward = chest almost to knees. Back = back-touch.
- Transcript times run about 6 s ahead of the data, so segment boundaries were taken from the signal (wall time).
- Forward: 22:40:23.4–22:40:28.4, hold to 22:40:37.
- Back: 22:40:41.4–22:40:49.4.
- Right: 22:40:59.4–22:41:03.5.
- Left: 22:41:11.4–22:41:15.4.
- Neutral hold for the noise estimate: 22:41:21.4–22:41:26.4.

**Results:** centre of pressure (raw − 372, divided by the live total). Change from neutral at full lean, and how many steps the chair could tell apart:
| Direction | Range | Steps (range / 2σ noise) | Shape |
|---|---|---|---|
| forward | +0.19 in y | ≈10 | steady, slightly front-loaded |
| back | −0.11 in y | ≈6 | rises, flat from 20–60 %, then climbs |
| right | +0.22 in x | ≈22 | steady |
| left | −0.22 in x | ≈22 | steady |

Noise at rest: σx 0.005, σy 0.010.

**Interpretation:**
1. **No dead zone at the start** in any direction with centre-of-pressure math. The "nothing, then everything" feel is from the current firmware math (deadband, exponent curve, unequal gains), not the sensors. More support for #13.
2. **Back is the weak axis:** smallest range, a mid-lean plateau, and only ~6 steps of resolution. It's the first thing a sensor-position change (B5, or the side line moved back) should improve.
3. After the back lean, CoP y didn't return to neutral (−0.42 vs −0.33) until the next lean. Posture or hysteresis; watch for it in later sweeps.
4. Mason leans a lot (his preference). Charles thinks ideal is about half that. With ~22 steps on left/right, a half lean still leaves ~11 steps; back would have only ~3.

## E5: back sensor at B5, sweep (2026-11-21, 22:55:20–22:56:38)
**Setup:** as S1 but config `F5 B5 L5 R5` (B5 is where the back sensor sat two days ago). Backrest strap height not standardized (it was moved on 11/20). Empty seat measured after the sweep: raw F/B/L/R = 375/417/377/377 (back preload +45 vs about +50–55 at B2).

**Protocol (wall time from the signal):**
- passive-neutral: 22:55:22–22:55:31.
- active-neutral: 22:55:33–22:55:40 (also the noise window).
- forward: 22:55:40.9–22:55:45.4.
- right: 22:55:54.4–22:55:59.0.
- left: 22:56:04.6–22:56:09.2.
- back-touch ×2: 22:56:13.4–22:56:18.2 and 22:56:22.4–22:56:26.9.
- Mason stood up at 22:56:38.

**Results vs S1 (B2):**
| Direction | S1 range | E5 range | S1 steps | E5 steps |
|---|---|---|---|---|
| forward | 0.19 | 0.28 | 9.7 | 18.0 |
| back | 0.11 | 0.16 (both leans) | 5.7 | 10.2 / 10.1 |
| left | 0.22 | 0.33 | 22.1 | 27.8 |
| right | 0.22 | 0.29 | 22.2 | 24.5 |

**Correction (after Mason and Charles questioned why the unmoved sensors also "improved"):** use left/right as a control. They weren't moved, yet they grew 31–50%, about as much as back (+40%). Back range relative to the sides is unchanged: back/left = 0.50 (S1) vs 0.48 (E5), back/right = 0.50 vs 0.55. **So most of the range gain is Mason leaning further or faster at B5, not the sensor position.** What still favours B5 is the shape: the mid-lean plateau is gone in both B5 back leans. Error bands: sensor noise is tiny (σ 0.006–0.010); the uncertainty is lean-to-lean variation. The two B5 back leans agree at the end (0.158 vs 0.156) but differ by up to 0.05 mid-lean. From B6 on: 3 reps per direction, and report back range normalized to the side ranges.

**Original interpretation (superseded):** B5 beats B2. Back range is up ~40%, and the mid-lean plateau is gone in both back leans (repeatable). Caveat: one sweep per config, and Mason leaned somewhat faster and maybe deeper at B5, which inflates every range a little. The change in the back curve's shape is the most trustworthy part. **Next:** try B6 (Charles); if it improves again, keep going outward.

## E6: back sensor at B6, repeated sweeps (2026-11-21, 23:02–23:07:30)
**Setup:** config `F5 B6 L5 R5` (B6 never tried before). The plate slid slightly forward during setup. Empty seat 23:02:15–23:04:10: raw 373/428/376/377 (back preload +56).
**Protocol:** passive-neutral, active-neutral (23:05:51–23:05:57, the baseline), forward ×2, right ×2, left ×2 (one too fast and redone), back-touch ×3.
**Method:** sweeps found automatically by `tools/auto_sweeps.py` (CoP leaves neutral by > 0.06, 0.25 s smoothing); range = excursion at full lean. Return-overshoot and stand-up artefacts discarded. E5 was re-measured the same way; S1 sides by hand.

| Config | Back (each lean) | Forward | Left | Right |
|---|---|---|---|---|
| B2 (S1) | 0.11–0.18 (depends on the baseline) | 0.19, 0.20 | 0.22 | 0.22 |
| B5 (E5) | 0.137, 0.150, 0.158 | 0.288 | 0.345 | 0.325 |
| B6 (E6) | 0.151, 0.183, 0.158 | 0.252, 0.244 | 0.316, 0.351 | 0.313, 0.299 |

Noise at rest σx 0.005, σy 0.011.

**Interpretation:** no back-sensor position clearly wins. The back-lean dots overlap across B2/B5/B6, and the lean-to-lean spread (≈0.03) is as big as the differences between positions. Back stays at ≈ half the side range wherever the sensor sits, so the limit looks physical (the backrest takes the load during a back lean), not a hole-position problem. Per Charles's rule ("if B6 isn't clearly better, keep B5"): **keep B5**. Higher-value next steps: the centre-of-pressure math (#13), drilling side holes behind centre (seesaw), or sensing load on the backrest itself.

### Notes after E6 (Charles & Mason, 23:08–23:12)
- **Charles/Mason's view on back:** the limit is mostly how far you *can* lean back. The backrest stops the lean at about half (or less) of a forward lean. That fits the data as well as "the backrest takes the load"; without a torso-angle measurement the two can't be separated. Either way it's physical; the team accepts it ("we're not gonna lean as much back anyway").
- **Seating position between runs** shifts the side baseline. Neutral CoP x was 0.077 (S1), 0.127 (E5), 0.067 (E6). That's why neutral must be re-zeroed each time the rider sits (calibration), and why the sides need reps.
- **Idea: square formation** (sensors at the corners instead of a plus). Every lean then loads two sensors and the seesaw pivot lines change. Worth a test later.
- Chart `E4-sensor-deltas.html`: change per sensor from active-neutral for each lean. Sides carry ~2/3 of the forward signal and as much of the back signal as the back sensor does.
- **Next (Charles):** front-sensor position. Keep B6 (no different from B5) and move only the front (F5 → F2), so one variable changes. Prediction from the seesaw model: the front still reads ≈0 at neutral as long as the rider's centre of mass is behind the side line.

## Math comparison on real sweeps (E6 data; `math-comparison.html`, `tools/compare_math.py`)
Four versions of the lean math run on the same E6 sweeps (Mason, F5 B6 L5 R5), calibrated at active-neutral:
- **A** current firmware with tonight's gains (F7 B3 L0.01 R0.01)
- **B** current firmware with default gains (F2 B3 L1 R1)
- **C** centre of pressure (raw − 372 over the live total), each direction scaled by its calibrated range
- **D** all-sensor sums (fore-aft = ΔF + ΔL + ΔR − ΔB, turn = ΔR − ΔL), each direction scaled by its calibrated range (close to the council branch's "per-pair load gain over per-direction range")

| Direction | Steps A | B | C | D | Max command A | B | C | D |
|---|---|---|---|---|---|---|---|---|
| forward | 6.3 | 9.4 | 9.6 | 10.1 | 1 (saturates at 36 % of the lean) | 1 (at 83 %) | 1 (90 %) | 1 (90 %) |
| back | 4.9 | 5.3 | 6.1 | 5.8 | 0.75 | 0.56 | 0.99 | 0.99 |
| left | 0 | 28.8 | 27.0 | 28.6 | 0.007 (dead) | 0.64 | 0.97 | 0.96 |
| right | 0 | 27.7 | 25.1 | 28.2 | 0.006 (dead) | 0.63 | 0.98 | 0.98 |

**Findings:**
1. With tonight's gains, lean turning is effectively OFF, forward is on/off (full command at a third of the lean), and back can't reach full reverse.
2. **Resolution is about the same for every sensible version** (≈10 forward, ≈6 back, ≈27 left/right). Combining sensors didn't add resolution, because the "noise" is the rider's own sway, which is correlated across sensors. **The limit is how still a person can sit.**
3. The math decides how that resolution is *used*. C and D give every direction a smooth 0 → full response across the whole lean. C also cancels posture and weight (E4). The council branch's approach is close to D, and this data doesn't argue against it.

## Where the rider's weight actually sits, in inches (from E6, F5 B6 L5 R5)
With four point supports, the centre of pressure in plate coordinates is exact by moment balance: x = Σ(force·x)/Σforce, y = Σ(force·y)/Σforce. This assumes counts ∝ force and equal sensor gains (not yet checked; see the known-weight test). Sensor positions: F (0, +6.5"), B (0, −7.5"), L (−6.5", 0), R (+6.5", 0).
- Active-neutral: **x +0.44", y −2.19"** (passive: +0.68", −2.29"). Mason's weight sits ≈2.2" behind (0,0) and slightly right.
- Envelope across every lean in E6 (2–98 %): **x −1.6"…+2.4", y −3.5"…−0.5"**.
- **The centre of pressure never crosses y = 0**, the line through the side sensors. That's why the front sensor reads ~zero: the seesaw model is confirmed in physical units.

**Square layout sizing (proposal):**
- Centre the square on the rider's neutral, ≈(+0.3", −2.0"), not on (0,0).
- Keep the whole lean envelope (≈4.4" wide × 3.2" deep) in the inner half of the square, so every corner stays loaded. That means corners ≈5" from the centre in x and y: x = ±5", y ≈ +3" (front pair) and ≈ −7" (back pair).
- Check that it fits the plate and seat before drilling, and repeat with a heavier rider (Charles).

## E7: Charles (bigger rider), feet on footrest vs feet hanging (2026-11-21, 23:38:50–23:48:40)
**Setup:** F5 B6 L5 R5, no plate bolts. Backrest strap raised and the backrest loosened partway through (≈23:41–23:42), because Charles is bigger and the backrest fought him early. Data: `data/2026-11-21-E7-charles-sweeps.csv`; centre of pressure in inches via `tools/cop_inches.py`. The rider is about Mason's size or a little smaller (Charles); Charles is noticeably heavier (seat total ≈1500–2400 counts vs Mason's ≈1000–1500).

**Protocol:**
- Feet on footrest (knees up), 23:38:58–23:44:30: passive, active, forward ×2, right ×2, left ×3, back several (some redone after the strap and backrest changes; one with legs tense, then "legs deactivated").
- Feet hanging off the footrest, 23:44:32–23:48:40: passive, active, forward ×2, right, left ×2, back several.

**Results (centre of pressure, inches from (0,0); 3 s averages):**
| | Feet on footrest | Feet hanging |
|---|---|---|
| neutral y | −1.4 (passive) … −2.0 (active) | −0.1 … −0.4 |
| forward peak y | −0.4 … −0.65 (still behind the side line) | +0.8 … +1.1 (crosses it; front loaded) |
| back lean y | −2.3 … −2.5 (only ≈0.4" behind neutral) | −0.5 … −0.7 (≈0.3" behind neutral); one pivot at −2.4 |
| right peak x | +1.9 | +1.8 |
| left peak x | −0.6 | −0.5 |

**Interpretation:**
1. **Foot position moves the rider's neutral about 1.5" forward** (legs' weight lands on the thighs and front of the seat). With feet hanging, the centre of pressure reaches the side line and forward leans load the front sensor. **Footrest height is a big lever on the seesaw problem**, and the rider's legs will be passive dead weight, so set the footrest deliberately and record its height.
2. Charles's back lean moves the centre of pressure only ≈0.3–0.5", against ≈1.3–1.5" forward. Back is the weakest axis for a bigger rider too. He noted his legs tense up when leaning back; with legs relaxed (closer to the rider) he pivots on the backrest.
3. **Both riders lean further right than left** (Charles +1.9" vs −0.6"; Mason was right-heavy too). Two different riders sharing a bias points to a sensor/amplifier gain difference or seat geometry, not posture. The known-weight test will tell which.
4. Square sizing across both riders and both foot positions: centre-of-pressure envelope x −1.6"…+2.4", y −3.5"…+1.1". Centre ≈(+0.4", −1.2"); corners ≈5" out → x ≈ −4.6"/+5.4", y ≈ +3.8" (front pair) / −6.2" (back pair). Re-check after the gain test.

## E8: known-weight sensor check (2026-11-21, 23:51:55–23:55:44)
**Setup:** plate and seat off. A 7.2 lb water jug (Charles's scale) sitting on the ring end of a 7/16" wrench, the ring centred on each sensor in turn. Data: `data/2026-11-21-E8-known-weight.csv`.
**Results (settled reading over each sensor's own zero):**
| Sensor | Window | Zero | Loaded | Δ counts | Relative gain | Correction |
|---|---|---|---|---|---|---|
| front | 23:52:07–13 | 372 | 443 | 71 | 0.89 | ×1.12 |
| back | 23:52:20–25 | 372 | 448 | 76 | 0.96 | ×1.05 |
| left (redo) | 23:55:24–44 | 375 | 468 | 93 | 1.17 | ×0.85 |
| right | 23:53:06–14 | 372 | 450 | 78 | 0.98 | ×1.02 |

The first left attempt (23:52:29–51) was unstable because the jug wasn't sitting steadily. Readings take ~5–8 s to settle after placement (creep). One trial each, so ±≈10 %.

**Interpretation (superseded by E8b):** the sensors aren't wildly different, but **left reads ≈20 % higher** than the others for the same weight. That would make riders look *left*-biased, yet both riders measured *right*-biased. So **the right bias is real, not a sensor artefact** (posture, maybe handedness as Mason suggested, or the seat sits off-centre), and the gain-corrected bias is slightly larger. Use these correction factors in the centre-of-pressure math and when placing the square. The gain-corrected square centre shifts ≈0.1–0.2" further right.

## E8b: known-weight redo with steadier contact (2026-11-21, 23:58:46–23:59:46)
**Setup:** Charles reworked the rig for more consistent contact area (jug plus a water bottle, ≈9 lb on his scale). Order: front, left, right, back. Data: `data/2026-11-21-E8b-known-weight-redo.csv`.
| Sensor | Window | Zero | Loaded | Δ counts (E8b, ≈9 lb) | Δ counts (E8, 7.2 lb) |
|---|---|---|---|---|---|
| front | 58:48–58:56 | 371.6 | ≈570 | ≈198 | 71 |
| left | 59:00–59:09 | 374.7 | ≈527 | ≈152 | 93 |
| right | 59:16–59:24 | 372.1 | ≈522 | ≈150 | 78 |
| back | 59:38–59:46 | 372.4 | ≈479 | ≈107 | 76 |

**Interpretation:**
- The two runs disagree a lot. Front/back went from equal (E8) to ≈2:1 (E8b), and every reading roughly doubled for 25 % more weight.
- **The force sensors' reading depends strongly on contact area and shape, not just weight** (Charles flagged this). So a hand-placed jug test can't pin sensor gains better than ≈±30 %.
- **Left vs right agree** in the careful run (152 vs 150), and left was never low. **The riders' right bias is real.**
- **Front vs back gains are unknown** (equal in one run, 2:1 in the other). That matters for fore-aft centre of pressure and the square's front/back placement.
- **Better test (tomorrow):** with the plate and its rubber stoppers on, the real contact, put a known weight at marked spots directly over each sensor and at (0,0). That measures the system as it's actually used, and gives each sensor's gain plus a centre-of-pressure accuracy check in one go.

## E12: plate-on known weight, rectangle layout (2026-11-22)
Data: `data/2026-11-22-E12-plate-on-28lb.csv` (the bare-sensor weight repeat is E11, `data/2026-11-22-E11-weight-repeat.csv`; it isn't written up here yet).

**Setup:** rectangle (corner) layout, plate and seat on. A 28.2 lb weight set at four marked spots in plate inches (origin at the old plus centre, x right, y forward). Gains all 1.0. Wall times are not in this write-up; the results below are as reported by the team.

| True spot | Measured CoP | Error |
|---|---|---|
| (0, −2.19) | (−0.15, −1.95) | 0.28" |
| (−2.375, 0) | (−2.43, +0.19) | 0.20" |
| (0, +2.25) | (+0.40, +2.37) | 0.42" |
| (+2.125, 0) | (+2.38, +0.31) | 0.40" |

**Interpretation:** the centre-of-pressure math locates a known load within 0.4" (typically 0.25") with unit gains, through the real plate and stoppers. E10's "back-right reads half" was a bare-sensor contact artefact, so the firmware keeps gains at 1.0. Rider calibration (neutral, relaxed posture, reach) is relative, so a fixed offset of this size cancels; what remains is small next to a 1.3–2" lean.

## Corner-layout firmware replay of E9 (`tools/replay_cop.py`)
Runs the E9 sweep through the firmware's corner math (constants read from `lean_layout.h` and `DriveSettings.cpp`), calibrated on the active-neutral hold. Speed and turn are after the response curves.

| Hold | Neutral only: speed / turn | With relaxed posture (`--passive passive-neutral`): speed / turn |
|---|---|---|
| passive-neutral | **+0.140** / 0 (slump creeps) | **0** / 0 |
| active-neutral | 0 / 0 | 0 / 0 |
| forward | +0.987 / +0.073 | +0.495 / +0.073 (reach measured from relaxed; 2.0" default is long, a hold calibration gives 1.32" and full speed) |
| right | −0.062 / +0.982 | −0.092 / +0.982 |
| left | 0 / −0.968 | −0.004 / −0.968 |
| back-touch | −0.977 / +0.011 | −0.979 / +0.011 |

`--jumps`: the largest healthy CoP change between 20 Hz samples was 0.54" (11.7 in/s); getting out of the seat reached 1.17" per 50 ms. A channel dropping to 372 counts jumps the CoP by back-left ≥1.96", back-right ≥1.07", front-right ≥0.53" (1.06" for 95% of postures), front-left ≥0.22" (1.13" median). The firmware stops and disarms on a step over 0.75" between control ticks.

## E13: sensor channel identification after a rewire (2026-12-01, 18:39:50–18:43:05)
**Setup:** rectangle (corner) layout, plate and seat on, nobody seated. The team had rewired the seat sensors since 11/22. Firmware: `charles/dev-setup` (`d609066`, stamp `0aeb80db`), empty-seat auto-zero on. Chair on USB power only (VESCs off).
**Protocol:** Charles pressed firmly over one corner at a time, about 2 s each, in the order front-left, front-right, back-left, back-right. `tools/sensor_id_watch.py` reported the dominant channel of each press. Then we re-mapped in firmware, flashed (stamp `21b3c171`), and repeated the presses in the same order.
**Data:** `data/2026-12-01-E13-press-before-remap.csv`, `data/2026-12-01-E13b-press-after-remap.csv`.

| Corner pressed | Channel that lit (counts above empty) | Spill-over | Firmware before | Firmware after |
|---|---|---|---|---|
| front-left | F 602 / 241 | R 287 / 50 (front-right) | back-left ✗ | front-left ✓ |
| front-right | R 1120 / 903 | F 82 / 139 (front-left) | front-right ✓ | front-right ✓ |
| back-left | B 511 / 644 | L 38 / 26 (back-right) | back-right ✗ | back-left ✓ |
| back-right | L 685 / 930 | R 43 / 77, B 11 / 4 | front-left ✗ | back-right ✓ |

(Before / after values.)

**Interpretation:** all four sensors and amplifiers work, one per corner, but the rewire moved three channels. The new map is **F = front-left, B = back-left, L = back-right, R = front-right**. The spill-over on every press lands on an adjacent corner under the new map, which is what a stiff plate does, and on the diagonal under the old one, which isn't physical. That cross-checks the map independently of the press order. The fix is in `src/driveModes/lean_layout.h` (`CornerPositions`, the empty-plate defaults and `CornerNames`), plus the dashboard's `plate-view.js` and the tools' labels. Corner coordinates are unchanged. **Any rider calibration made before this is invalid:** redo neutral and relaxed before riding in LEAN.

## E14: left/right swinging after the rewire and back raise: code or hardware? (2026-12-01, 20:18–20:33)
**Setup:** after Mason's rewire (sensors re-mapped, E13) and raising the back of the chair ~1.5" (front unchanged). Rider Mason, speed knob 1. Data: `wheelchair-firmware/logs/live/2026-12-01-182337.csv`.
**Symptom:** Mason couldn't hold still; the chair swung left/right, with stretches of control and stretches of none.
**Findings:**
- On `charles/dev-setup` (log-only checks), single control ticks read garbage, e.g. 697/550/603/831 → 496/607/1073/644 → back. That was 0.3 % of ticks at idle, 13 % at 1–5 A, 26 % at 5–15 A and 40 % above 15 A of motor current. Each spike moved the CoP ~2.8" for one tick. A median of 3 per channel (`aa6d0f1`) took them to zero in a 70 s ride, but the swinging went on.
- **Baseline:** the 11/22 court build (`13edc43`, ridden for hours on 11/22) with only the E13 remap (`charles/baseline-1122`, stamp `c424e1c2`). It disarmed on cop-jump 3 times in 26 s (20:32:23, :34, :49) at < 5 A with the wheels nearly still. Raw: 526/603/**1003**/712, 524/586/**1167**/704, then **892**/664/468/**965**.
**Interpretation:** **not new code.** The same build rode fine on 11/22. The spikes swap load across the **back-right ↔ front-left diagonal** (back-right L up while front-left F drops, then the reverse), which looks like the plate rocking on three sensors. The back raise is the prime suspect: it may twist the frame or plate seat. The weaker suspect is the sensor wiring (the spikes grow with motor current). The more level seat may also reduce rider stability, which makes the lean loop swing.
**Next (hardware, when possible):** with the power off, press alternately on the back-right and front-left plate corners to check for rocking; shim the back-right stopper or reseat the plate bolts. In software meanwhile: median filter, a larger deadzone and reach.

**Correction (same night, 21:15): the interpretation above is wrong about the plate. It is electrical.** Write-up with charts: `2026-12-01-same-page-sensor-noise.html`.
- The empty-seat bench run at 19:28:02 (wheels off the ground, nobody on the plate) already shows it. Controllers idle: every channel steady to ±5 counts (F 374–384, B 375–384, L 407–417, R 380–391). Controllers driving: F 259–504, B 271–490, L 137–750, R 254–520. Readings below the no-load level (~372) can't come from force.
- It is not load, speed or vibration: the swing is full size while the controller holds the wheels at 0 RPM and 0 A (bench steps `down1`/`down2`), and absent when the controller is commanded 3 and 5 RPM from rest (below its minimum, so it never energises).
- The four channels move as one pattern: front-left with front-right (r = +0.87, slope +0.95), back-right opposite at twice the size (r = −0.78, slope −2.06), back-left weakly opposite (r = −0.34). That pattern, not the plate, is the "diagonal rocking". The CAL button line glitches in the same seconds, so the phantom CAL presses are the same noise.
- The amplitude drifts between ~35 and ~590 counts (back-right) over tens of seconds with no change in motor state.
- Not present on 11/22: in 16.4 min of LEAN driving on the court the lean reading moved more than 0.75" between 20 Hz samples in 0.03 % of samples; tonight 1.5–6.6 % on every build, including the 11/22 code. There is no empty-seat, controllers-driving recording from 11/22 to compare directly (the 16:44–16:48 windows that day were on USB power with the VESCs in under-voltage).
- The median of 3 (`aa6d0f1`) roughly halves the jumps and does not make the chair rideable: 20:58–21:01, after the wires were moved, the steering sat at full left or right 34 % of the time.
**Open:** where it gets in (board-to-controller ground, the amplifiers' 5 V, or pickup on the sensor cables). Next: a fast ADC burst capture per pin with one controller driving at a time, and a resistance check of the board ground to the right VESC and battery negative.

## E15: braking on the court: regen limit, motor limit, speed-loop gain, and the rider's forward lurch (2026-12-01, 21:39–22:54)
**Setup:** gym court, rider Mason, corner layout, LEAN, speed knob 4 from 21:46 on (it was moved 1 → 3 → 4 in the first minutes). Pack mid-charge, 53.1–53.4 V at rest all night. Start: firmware `fe478f94` (`charles/dev-setup` at `aa6d0f1`), VESCs at `l_current_min` −20 A, `s_pid_kp` 0.004, regen 3 A per side. The session began as low-speed tuning and turned to braking when the court opened.
**Data:** full tap logs `wheelchair-firmware/logs/sessions/2026-12-01-182337.csv.gz` (to 22:01:45), `2026-12-01-220259.csv.gz` (22:03:22–22:09:40), `2026-12-01-221017.csv.gz` (22:10:24–22:56:13). VESC snapshots before each write: `wheelchair-firmware/logs/vesc-snapshots/2026-12-01-22*.json`.
**Spec:** braking is **Spec P**: a controlled stop from maximum speed (11 mph, 4.92 m/s) in 3.0 s or less on a clean indoor court. `brake_report.py` grades every stop against Spec B's 0.5 s, which is about the commanded speed after a fault, not physical stopping; its `B` column is the wrong yardstick for these stops.

**Protocol and results, in order.** Each set: full-speed straight stops by leaning back, then DISARM. "Pack" = peak battery charge current, both VESCs summed. No battery trip and no VESC fault in any set.

| Wall time | Motor limit / kp / regen per side / compensation | Stops | Result | Pack peak, bus peak |
|---|---|---|---|---|
| 21:46:32–21:46:53 | −20 A / 0.004 / 3 A / none | 3 from 4.0–4.3 m/s | 7.2–7.7 m, mean 1.4–1.6 m/s² | 7.5 A, 53.8 V |
| 21:50:49–21:52:41 | −20 / 0.004 / 5 A | 4 from 4.4–5.0 | 6.3–7.8 m, mean 1.8–1.9 | 10.5 A, 54.0 V |
| 21:56:49–21:58:24 | −20 / 0.004 / 6 A | 4 from 4.3–5.3 | 7.1–8.2 m, mean 1.7–2.0 | 12.2 A, 54.2 V |
| 21:59:48–22:00:11 | −20 / 0.004 / 7 A | 2 from 4.8–5.0 | 7.8–8.2 m, mean 1.9–2.0; regen only reached 6.2–6.5 A per side | 12.1 A, 54.2 V |
| 22:04:37–22:05:00 | −22 / 0.004 / 8 A | 2 from 5.2–5.4 | mean 1.6 and 2.2, peak 3.4–4.1 | 12.7 A, 54.3 V |
| 22:07:21–22:07:53 | −24 / 0.004 / 10 A | 2 from 4.8–5.2 | 7.1–8.1 m, mean 2.0–2.1; regen 6.3–6.6 A per side | 12.5 A, 54.3 V |
| 22:18:27–22:20:54 | −20 / **0.006** / 7 A | 7, one from 5.3 | 8.5 m, mean 1.4; −16 A reached in 0.3 s (0.9 s before) | 15.1 A, 54.2 V |
| 22:27:26–22:28:35 | −20 / 0.006 / 7 A, **rider braced on the armrests** | 3 from 4.5–4.9 | 6.0–6.7 m, about 2.1 s, steady 2.3–2.5 m/s² | 14.2 A, 54.4 V |
| 22:35:44–22:39:17 | **−24** / 0.006 / 8.5 A, braced | 2 clean from 4.6–4.8 | 5.5 m, about 2.1 s, 2.6–3.2 m/s² | 14.3 A, 54.3 V |
| 22:44:26–22:45:12 | −24 / 0.006 / **3 A by mistake** (see below), unbraced | 4 from 4.9–5.4 | 9.2–14.0 m; motor current peaked −28 to −33 A | 8.3 A, 53.9 V |
| 22:48:15–22:49:26 | −24 / 0.006 / 8.5 A, unbraced, compensation 0 (new firmware) | 3 from 5.0–5.5 | 6.4 m from 4.95 m/s; deceleration 2.9 fading to 1.5 | 16.7 A, 54.5 V |
| 22:50:49–22:51:29 | same, **compensation 0.3** | 3 from 5.5 | deceleration held at 2.4–3.2 m/s², braking phase about 2.0 s from 5.5 m/s; Mason: "felt good", did not brake more than asked | 17.0 A, 54.5 V |
| 22:52:37–22:53:38 | same, **compensation 0.5** | several | hard stops good (2.4–3.0 held), but the chair dragged at 0.5–1.0 m/s² while he leaned forward (22:53:16–19, 22:53:29–31) | 8.6 A on one side (total not read), 54.4 V |

Times to standstill are read from 0.2–0.25 s buckets of the log (±0.25 s). Distances in `brake_report.py` for the last three sets include coasting before the lean-back; use the deceleration trace (`DBG BLC`, table `blc`) for those.

**Interpretation.**
1. **Raising the regen limit alone did little** (3 → 5 A helped; 5 → 10 A did not). With `s_pid_kp` 0.004 the VESC took about 1.2 s to build braking current: the Teensy's command is capped at 50 RPM below the measured wheel speed (`MAX_RPM_COMMAND_DIFF`), the gap reached that cap in about 0.4 s, and the current then climbed at about 18 A/s. By the time the motor current was high the chair was slow, so the pack never saw more than 6.5 A per side. Stop at 22:07:30: −6 A at 0.4 s, −12 A at 0.7 s, −20 A at 1.1 s, −24 A at 1.4 s.
2. **kp 0.006 fixed the build-up** (−16 A in 0.3 s) but the stop was no shorter, because of 3.
3. **The rider's upper body is thrown forward by the braking and the seat reads it as a forward lean.** Stop at 22:20:32: the lean target fell from 155 to 46 RPM on the lean-back, climbed back to 118 RPM within 0.6 s and sat at 50–80 RPM for the rest of the stop, with the motors at −9 to −13 A. Measured with the new `DBG BLC` line (22:48 set): the CoP drops to within 0.3" of neutral on the lean-back, rebounds to about 1" forward within 0.3–0.5 s as deceleration reaches 2.7–3.3 m/s², and sits 0.75–1.05" forward for the stop. Roughly 0.2–0.6 in per m/s², a loose estimate from three stops.
4. **Bracing confirms it:** with the rider holding the armrests the lean target stayed at 20–36 RPM, the motor current sat on its limit from 0.4 s to standstill, and deceleration was steady. **Braced, the chair meets Spec P with margin** (about 2.1 s from 4.6–4.7 m/s, so about 2.2 s from 4.92 m/s). Bracing lifts weight off the seat (plate load fell from 1,500–1,900 to about 1,050) and an uneven grip reads as a side lean: at 22:28:31 the CoP sat 0.7–1.2" right during the stop and 2.1" right once stopped, and the chair commanded a turn at rest. The end user cannot brace this way.
5. **With the lurch out of the way the motor current limit is the cap:** −20 A gives 2.3–2.5 m/s², −24 A gives 2.6–3.2 m/s². −24 A is the most `vesc_set.py` allows on the left VESC (half its 49 A absolute limit). A reading of 5.8 m/s² in the 22:28:31 stop that looked like a skid was two samples 0.4 s apart with the one between lost on the radio; no skid was felt or measured.
6. **Riding −24 A with regen at 3 A makes the motor current surge** to −28…−33 A as the chair slows and the regen limit relaxes (the 22:44 set). Same mechanism as the 11/22 ABS_OVER_CURRENT fault. The firmware default is still 3 A after every restart.
7. **The battery never tripped.** Most it took: 17.0 A total at 54.5 V (+1.2 V over rest), from a mid-charge pack. The trip point is still unknown, and a full pack has less room below the VESCs' 57 V limit.

**Braking lean compensation (firmware `455a1c12`, commits `3c23520` + `0c4c63f`, flashed 22:43:05).** Subtracts gain × measured deceleration from the CoP's forward coordinate while rolling forward and slowing (`src/brake_lean_comp.h`, setting 97, in per m/s², default 0). At 0.3 the compensated reading still sat 0.35–0.7" forward in hard stops but the brake held; at 0.5 it sat within about 0.3" of neutral, and the feedback it creates (any slowdown shifts the lean back, which slows the chair further) sustained itself during ordinary riding. **Only tested on straight, full-speed stops with one rider.** Nothing is known yet about how it feels in turns, gentle slowing, slopes, reverse, or game play; a setting that felt good in this test is not a setting that feels good everywhere.

**Chair state at the end (22:56).** Firmware `455a1c12`. Stored in VESC flash, both sides: `l_current_min` −24 A, `s_pid_kp` 0.006 (was −20 A, 0.004; the last −20 A snapshot is `2026-12-01-223412.json`). RAM only, gone at the next power-off: regen 8.5 A (back to 3 A) and compensation 0.3 (back to 0).

**Open, in the order I would take them.**
1. Compensation only for hard braking: no shift below about 1 m/s² of deceleration, ramping in above, so gentle speed changes cannot feed themselves. Then retune the gain (0.5 was right for the hard stops) and test it across ordinary riding, turns and game play, and with the end user.
2. Flash the braking turn fade and lateral logging (commit `7b919d3`, built and tested, not flashed, setting 98 default 0): left/right lean counts for less the harder the chair brakes. The lateral acceleration it logs uses a guessed 0.60 m track width; measure it.
3. Make the regen limit a stored default instead of 3 A (needs firmware: `regen_limit.h` resets a VESC that does not hold 3 A). Before trusting 8.5 A: hard stops on a freshly charged pack.
4. The first half second of a stop: the Teensy's command smoother and `s_pid_kp` set how fast the gap opens; both are live settings. Left alone tonight because a sharper onset makes the lurch worse.
5. **The low-speed tuning this session started with was not done.** Baseline at 21:39–21:47 (kp 0.004): targets under 15 RPM tracked with about 6 RPM of error and 550 ms of lag, 1.2 s from a start to passing 5.2 RPM. kp 0.006 should change that; the 60 s routine (three creep starts, a slow spin each way, a slow curve, knob 2) has not been run on it.
6. Bluetooth died twice (22:01:20, 22:08:56) about a second after `vesc_set.py` read the VESC configs, mid `DBG VCONF` dump, and the tap did not reconnect until it was restarted and the chair power-cycled. Four other writes went through with the same timing. Unknown whether the Teensy hung or the radio link did; nobody checked the LEDs.
7. Known and unchanged: CAL line glitches by the thousand while the motors drive (all rejected by the button guard), and a 42 ms control-loop stall on every DISARM → LEAN.

---
## E16: low-speed feel on the court: brakes at low speed, turning, the rider–chair rocking, inertia cancelling (2026-12-02, 19:29–22:51)
**Setup:** gym court, rider Mason, corner layout, LEAN, speed knob 1 and 3 until 22:31, then 4. Pack 53.1–53.6 V at rest. Start: firmware `455a1c12`; VESCs at `l_current_min` −24 A, `s_pid_kp` 0.006, `s_pid_ki` 0.004, `s_pid_min_erpm` 300. Claude led the tuning: ride, say how it felt, change one thing over Bluetooth or flash, ride again. Eight firmware builds in three and a half hours.
**Goal (Charles, 19:46):** a basketball chair. Very fast across the court, and fine control at low speed under the hoop, without giving up either. "The chair should feel like an extension of the body, one to one with the lean."
**Data:** full tap log `wheelchair-firmware/logs/sessions/2026-12-02-185044.csv.gz` (18:50–23:19, 1.34 M lines). VESC snapshots before each write: `wheelchair-firmware/logs/vesc-snapshots/2026-12-02-*.json`. Rider feedback below is quoted from the session chat at the time shown.
**Policy for this session (Charles):** safety checks only log; nothing shuts the chair off until a check has shown no false positives. Every "would have shut off" is listed under Flags.

**Builds.** Stamp = `DBG BOOT stamp=` in the log. All on `charles/dev-setup`.

| First boot | Stamp | Commit | What changed |
|---|---|---|---|
| (start) | `455a1c12` | `0c4c63f` | E15's build |
| 19:16 | `9296a8d2` | `bc381e7` | Regen limit goes to 8.5 A per side by itself after every power-on |
| 19:39 | `61c32e1a` | `67295ce` | Speed knob only caps the top speed (before, it scaled everything, so each position felt like a different chair) |
| 19:54 | `77700062` | `6080ff9` | A wheel held by the stop-band guard is braked by current in proportion to how far it is from the rider's ask, instead of the VESC shorting it; reverse steering switch (off); wheel RPM sent as a fraction, not a whole number |
| 20:27 | `8f30b146` | `76cc35b` | Turn authority fades with measured speed, not asked speed, and stays flat up to 1 m/s |
| 20:45 | `13fe70c0` | `08a0867` | Turn has its own fast smoother (0.04 s, rate-limited); inside wheel may not reverse while rolling; over the knob cap, forward and turn shrink together |
| 20:54 | `b5747a72` | `2b83baf` | Live settings 120–123: turn response time, turn max rate, lean filter time, launch lean compensation |
| 21:40 | `636027ff` | `aa1ac12` | A side lean while rolling carries the turn on the chair's own speed (forward part held at up to 0.8 of measured speed). Defaults: turn rate 120, lean filter off, launch compensation 0.2 |
| 22:01 | `4f2416b7` | `40a67c0` | Setting 124, hold-brake gain (default 1.0 A/RPM); reverse steering default ON; launch compensation default 0.3 |

**Rides, in order.** Reach = inches of lean for full command (left/right, forward, back) read from `DBG CORNER`; see interpretation 1. "Comp" = launch / braking lean compensation in inches per m/s².

| Wall time | Build, knob | Settings that differ from the row above | Reach side / fwd / back | What the rider said, what the data showed |
|---|---|---|---|---|
| 19:29:52–19:34:02 | `9296a8d2`, 1→3 | kp 0.006, ki 0.004, min ERPM 300, forward curve 0.21,0.09, forward smoothing 0.03 s, braking comp 0 | 2.01 / 2.11 / 1.76 | Baseline. "Is the speed knob broken?" Position 2 reads as an open circuit (raw about 4093) and is treated as 1. |
| 19:40:00–19:53:23 | `61c32e1a`, 1 then 3 | min ERPM 150 (19:34) | 2.55 / 2.79 / 1.14 | "Hard time going from turning to going straight, like a delay." "Still, X of left lean turns fast; rolling, the same X turns slow." "No brakes at low speed on 1 or 2." Data: a wheel was being held by the stop-band guard for 35% of the ride. |
| 19:58:35–20:03:24 | `77700062`, 1 | kp 0.012, ki 0.012, forward curve 0.5,0.25 (19:57) | 1.77 / 2.31 / 1.44 | "It feels jerky." "Forward with S-turns feels very off." Wheel holds down to 5–8% of the ride. |
| 20:16:06–20:18:40 | `77700062`, 1→3 | ki 0.006, forward smoothing 0.15 s (20:11) | 1.77 / 2.31 / 1.44 | No separate verdict. |
| 20:29:13–20:45:11 | `8f30b146`, 1→3 | none | 1.60 / 1.74 / 1.11 | "The same but a little smoother." "Feels very different on different speed positions, better on 3 than 1." "Leaning forward, it sometimes gives up on forward and just turns." |
| 20:47:58–20:52:09 | `13fe70c0`, 3 then 1 | none | 1.60 / 1.75 / 1.20 | "It is NOT smooth, but I see the vision." |
| 20:57:04–21:00:55 | `b5747a72`, 3 | lean filter 0.06 s, turn rate 400 | same | "More jerky now than before." Rocking in the lean grew from 0.34 to 0.80 in. |
| 21:07:40–21:08:32 | same | lean filter off (0.001; `set 122 0` got no reply), turn rate 200 | same | "Worse, more jerky." |
| 21:11:57–21:12:59 | same | turn rate 120 | same | "Still very jerky but getting better. The S-turns felt great." |
| 21:13:53–21:16:30 | same | forward smoothing 0.3 s | same | "Took forever to go forward, then turn. Less responsive and still jerky." |
| 21:22:07–21:24:45 | same | forward smoothing 0.15 s, turn curve 0.5,0.25 (square) | 1.60 → 1.90 / 1.88 / 1.59 (reach calibrated 21:23) | "The chair feels awful now." |
| 21:25:08–21:28:30 | same | turn curve back to 0.35,0.2 during the ride | 1.90 / 1.88 / 1.59 | "Going faster and turning tight: the first time that felt good." |
| 21:32:17–21:34:25 | same | comp 0.2 / 0.2 | same | "Responsive and not responsive at the same time. He can't get it to go side to side." Data: the no-reversal rule cut turns to the tiny forward ask (13 RPM of difference where 27 was asked). |
| 21:42:23–21:56:43 | `636027ff`, 3 | comp 0.2 / 0.2 | same | **"We are excited about this build, it is feeling good."** "The more he rides it the more he likes it." Later named the baseline. Mason, asked: yes, speed feels behind the turning. Turn-in 0.35 s on 32 of 32 turns, turn lag about 150 ms, forward lag 350–450 ms. |
| 21:58:33–22:00:40 | same, 1→3 | forward smoothing 0.07 s, comp 0.3 / 0.3, reverse steering ON (four changes at once) | same | No verdict; flashed straight after. |
| 22:03:25–22:04:55 | `4f2416b7`, 3 | hold-brake gain 1.0 | **1.57 / 1.27 / 1.29** (reach calibrated 22:02) | "A few times it turns too much, throwing him a little too far." |
| 22:08:26–22:11:36 | same | side reach set to 1.9 | 1.90 / 1.27 / 1.29 | "Objectively worse. He feels like he is losing control." "The forward-back on this build feels much better though." |
| 22:17:09–22:21:07 | same | side reach 1.57, hold-brake gain 0.5, reverse steering off, comp 0.3 / 0.3 | 1.57 / 1.27 / 1.29 | "Leaning one side then the other with a bit of speed, it doesn't respond to the second lean." Data: braking compensation fed itself and braked the chair to a stop on side-to-side swings, 47 times, shifting the lean by up to 1.2 in. |
| 22:27:57–22:31:45 | same, 3→4 | comp 0.3 / **0.1** (22:27) | 2.13 / 2.23 / 1.13–1.20 (reach calibrated 22:28) | **Drivetrain fault, fixed twice (reported 22:31 and 22:33). Charles: ignore the data from 22:21 to 22:34.** |
| 22:34:36–22:51 | same, 4 (and 1) | after an e-stop: reverse steering **ON** (firmware default; the Bluetooth write to turn it off was refused because the chair had left DISARM), hold-brake gain 0.5 | 2.13 / 2.23 / 1.20, then 2.08 / 1.70 / 1.65 (calibrated 22:39) | No verdict recorded. Fastest riding of the night: 4.54 m/s. Ended for the drivetrain. |

About 85 minutes in LEAN and 3.0 km in total; 13 minutes and 390 m of it on the baseline build.

**Interpretation.**
1. **The lean reach changed nine times and nobody was tracking it.** Every reach calibration (19:29, 19:40, 19:58, 20:29, 21:22, 21:23, 22:02, 22:28, 22:39) rewrote how many inches of lean mean full command: side reach ran from 1.57 to 2.55 in, forward from 1.27 to 2.79 in. That is a 60% change in turn sensitivity and more than double in forward sensitivity, between rides that were being compared for feel. Two conclusions from the night fall with it:
   - The baseline ride (21:42) had side reach **1.90** and forward reach **1.88**. The next build was ridden after a calibration that gave 1.57 and 1.27. "Turning too much, throwing him" matches a 21% more sensitive turn, and "forward-back feels much better" matches a forward lean that asked for half again as much speed. Both were put down to the firmware at the time.
   - The "revert to baseline" at 22:16 set the side reach to 1.57. The baseline was 1.90. The chair never went back to the baseline feel.
   Reach has to be fixed, or at least read back and recorded, before any ride that is compared with another.
2. **Low-speed brakes and the turn-to-straight delay were the stop-band guard.** Below about 11 RPM the VESC's speed loop was told to stop and it shorted the motor; a wheel was in that state for 35% of the 19:40 ride. Braking it by current in proportion to the gap (0.5 A per RPM, 24 A at most) and lowering the VESC's own floor to 150 ERPM took that to 5–8%.
3. **The knob now only caps speed**, and turning is computed from measured speed, so the same lean gives about the same rotation (105–157°/s) at every speed and knob position. Mason's "better on 3 than 1" (20:31) predates the last of these changes and was not asked again.
4. **The jerkiness is the rider and the chair rocking each other, about twice a second.** The chair speeds up, the upper body is left behind, the seat reads "slow down", the chair slows, the body swings forward, the seat reads "go". Logged at 20:48: the lean rocked 0.27 in forward-back and 0.34 in sideways every 0.6 s, the asked speed swung by 21 RPM while the wheels moved 2.6.
5. **Smoothing makes it worse.** Anything that adds delay (lean filter 0.06 s, forward smoothing 0.3 s) made the rocking bigger and the chair slower to answer. The "responsive or smooth, pick one" trade is not the real one: the way to both is to take the chair's own acceleration out of the lean reading (inertia cancelling) and leave the delay out.
6. **Inertia cancelling works on the speeding-up side** (0.2–0.3 in per m/s², no surge seen) **and feeds itself on the braking side** at 0.3: any slowing reads as a back lean, which slows the chair more. It needs a clamp so it can remove a false "go" but never create a "reverse". 0.1 was set at 22:27 and has no clean ride.
7. **A sharper turn curve is wrong** (square, 0.5,0.25: "awful"). **Turn rate 120 RPM/s is right** (S-turns "felt great"; 200 and 400 were jerky).
8. **Hold-brake gain 1.0 and side reach 1.9 were tried together** on a chair whose reach had also just changed. "Objectively worse" belongs to the combination; neither is condemned on its own.

**Flags (would-have-shut-off, faults).**
- `would-disarm why=seat-empty` twice. 21:24:42: seat load fell from 953 to 371 with the chair still rolling at about 0.5 m/s, DISARM was pressed 3 s later and the seat read empty 1 s after that; it looks like the rider starting to get off before the chair had stopped. 21:54:02: chair standing in LEAN with zero command, seat load 34 for a second, then seated again. Both are the seat really unloading, not sensor noise. Nobody was asked what happened either time.
- Right VESC (id 26) reported a `DRV` fault with the bus at 4.8–5.0 V on six of the eight power-downs for flashing (19:39, 19:54, 20:45, 20:54, 21:40, 22:01). The left never did. Looks like a brown-out as the pack is switched off; not investigated.
- No battery trip. Most regen: 15.6 A into the pack, bus 54.3 V (22:50:16).
- The drivetrain fault does not show in the log: left and right wheel-speed error look alike through 22:17–22:51. The VESC measures the motor, so a slip between motor and wheel would be invisible to it. Still unknown: what it was, which side, and when it started. If it was already there at 22:17–22:21, the braking-compensation diagnosis in the table is suspect.

**Not tested.** Reverse steering was on for two stretches (21:58–22:00 and 22:34–22:51) and nobody was asked how reversing felt. Launch compensation above 0.3. Braking compensation 0.1. Hold-brake gain 1.0 on its own. Hard stops from full speed on any of tonight's builds (E15's braking numbers are for `455a1c12`). Any other rider. Knob position 2. Turning above 3 m/s. Slopes.

**Chair state at the end.** Firmware `4f2416b7` (`charles/dev-setup` at `40a67c0`). VESC flash, both sides: `s_pid_kp` 0.012, `s_pid_ki` 0.006, `s_pid_min_erpm` 150, `l_current_min` −24 A; the Teensy raises regen to 8.5 A per side at every boot. Saved on the Teensy: forward curve 0.5,0.25, turn curve 0.35,0.2, forward smoothing 0.07 s, braking compensation 0.1, reach as last calibrated (side 2.08, forward 1.70, back 1.65). At power-on, from firmware defaults: turn rate 120, lean filter off, launch compensation 0.3, hold brake 24 A, **hold-brake gain 1.0 and reverse steering ON** (both differ from what was ridden for most of the night; 0.5 and off must be re-sent, or the defaults changed).

**Open, in the order I would take them.**
1. Find and fix the drivetrain fault, and answer the three questions above.
2. Stop the reach moving: skip reach calibration during tuning, or set 92–95 to the baseline values (side 1.90, forward 1.88, back 1.59) before every compared ride, and print the reach in `chair_status`.
3. Rebuild the baseline exactly (build `636027ff` values: reach above, comp 0.2 / 0.2, forward smoothing 0.15 s, hold-brake gain 0.5, reverse steering off) and confirm it still feels good. Then one change per ride: forward smoothing 0.07, then launch compensation 0.3, then the braking clamp.
4. Firmware: defaults to match the baseline (hold-brake gain 0.5, reverse steering off); the braking-compensation clamp; lock the buttons and flash the LEDs while the Teensy programs the VESCs (riders set off early at 21:15 because nothing showed it was busy).
5. Reverse steering in its own run, with the rider told it is on.
6. Not merged, not flashed: `t3/hard-braking-lean-gate` (`85b2b1b`, compensation only above a deceleration threshold) and `t3/regen-baseline-vesc-imu-telemetry` (`fea0f51`, regen limit that follows pack voltage, VESC IMU logging, flip detector that only logs). Both branch from before most of tonight's commits and will conflict.
7. Hardware, for later: knob position 2 dead; sensor electrical noise (E14); the right VESC's `DRV` fault at power-down.
8. Tools: `chair_config.py set <id> 0` gets no reply for setting 122; settings writes are dropped often enough to need a retry loop; a write sent while the chair is in LEAN is refused and easy to miss.

---
## E17: all-day court tuning: cold-pack regen, turn lean compensation, pivots and the defender (2026-12-05, 10:31–21:11)
**Setup:** court, corner layout, LEAN. Mason is named as the rider at 13:40 and 15:41–15:50. Who rode the other stretches is not recorded. Caleb led the fast-turn work; whether he rode is unknown. The 12/08 notes say Brian felt the cut-in "on 12/05 builds", but the 12/05 record never names him. Start: firmware `4f2416b7` (E16's last build). The pack had been left overnight in a cold shop. Reach was pinned at 1.88 / 1.59 / 1.90 / 1.90 in (forward / back / left / right) "all of 12/05" (`main.cpp` seed comment). Launch and braking compensation were 0.2 / 0.2 and forward smoothing 0.15 s all day (`drive_constants.h`).
**Data:** Bluetooth captures `wheelchair-firmware/logs/live/2026-12-05-103146.csv` (10:31–12:31), `-123314.csv` (12:33–16:21) and `-203821.csv` (20:43–21:11). About 30% of rows were lost on the radio, with a 28-minute hole from 13:02 to 13:30. There was no flash log and no SD card that day. Settings writes show only as `settings rev=N`, never the id or the value, so the values below come from the dated code comments and commit messages.
**How builds were matched:** each stamp was recomputed from its commit's `src/` with the hash in `tools/build_stamp.py`, and it matches the `DBG BOOT stamp=` the chair reported.

**Builds.** First boot is the first `new=1` line. "Armed" is summed from capture rows, so it undercounts.

| First boot | Stamp | Commit | What changed | Armed (min) |
|---|---|---|---|---|
| (start) | `4f2416b7` | `40a67c0` | E16's build | 18 |
| 11:28 | `e0b65382` | `f000832` | Regen: a rise trip on a cold pack lowers the limit to what the measured pack resistance allows (5.5 A floor), and the limit steps back up in DISARM | 9 |
| 11:47 | `66d44cd9` | `3e81df1` | Turn lean compensation, setting 125 (off) | 19 |
| 12:29 | `b622b853` | `205341d` | Track width measured at 0.94 m (0.60 m was a guess); turn compensation on at the value ridden; VESC gyros polled at 20 Hz | 9 |
| 12:44 | `3d1efc55` | `6243a09` | Turn compensation fed by the VESC gyros | 15 |
| 13:35 | `c5052dea` | `0732bca` | Turn carry speed, setting 126 | 7 |
| 13:46 | `dd92e1a2` | `eeac1ea` | Crawl pivot speed, setting 127; carry speed 0.8 | 6 |
| 13:59 | `3539f88c` | `a8b5cc7` | Pivot turn: slow, little forward lean, far side lean → the wheels turn opposite ways | 14 |
| 14:19 | `475991c1` | `8e1b25c` | Pivot spin speed (128, 65 RPM) and pivot turn rate (129, 300 RPM/s) | 7 |
| 14:33 | `aae7b4fc` | `af2f394` | Pivot on at power-on; Bluetooth settings writes accepted in LEAN | 13 |
| 14:53 | `bf68cbca` | `e5f5e80` | One continuous turning rule, no separate pivot mode; the RAM-only tuning settings get their own EEPROM block (the "tuning store") | 17 |
| 15:16 | `abae1b78` | `dc84d63` | Pivot lead limit, setting 130 (off) | 13 |
| 15:39 | `31c58e28` | `9747cdb` | Pivot drift (131), backward only; lead limit 20 | 6 |
| 15:47 | `6dd429c2` | `a3c07a0` | Drift set point, setting 132 (0.5 in) | 6 |
| 15:55 | `5458ec10` | `8969a98` | No step at the drift set point | 7 |
| about 16:05 | `6614db53` | `a478dc7` | Drift off; hold-brake gain 0.75; `TUNING_GENERATION`, so a flash can override the tuning store; lead limit 10 | 3 |
| 16:14 | `8fe3569f` | `37c835e` | Only the wheel that is ahead is held back; drift back on at 25 RPM/in | 7 |
| before 20:43 | `c37f0a0c` | `fe9a681` | New Teensy, seeded once with the old board's saved settings. Also carries `5a44bc7` (the asked targets decide the pivot), committed after the last ride on the old Teensy | 13 |

Over the day: about 175 minutes armed and about 13 km. Fastest: 5.12 m/s, on build `3539f88c`. Both are approximate, from capture rows.

**What the riders and the team said.** Each line is quoted in a code comment or commit message, named in the last column.

| Time | What | Source |
|---|---|---|
| 11:34 | A circle at about 3 m/s comes out as a polygon: the turn command goes 1.0 → about 0 every 0.6 s | `3e81df1` |
| 12:39 | A wide turn held for 10 s: the gyro pulses 0–1.5 rad/s every 0.6 s; the body is thrown about 1.4 in at 4.3 m/s² | `6243a09` |
| — | Turn compensation 0.15: "feels great". That was on the old 0.60 m track scale; it is 0.235 on 0.94 m | `DriveSettings.cpp` (125) |
| 13:36 | Carry speed 0.8: "slightly better". Charles: make it the default | `DriveSettings.cpp` (126) |
| 13:40 | Mason: "too slow when crawling forward". A 180 from standstill did 165–180 °/s; crawling, 90–110 °/s | `eeac1ea`, `lean_wheel_targets.h` |
| 14:50 | "He is turning and then boom, you can see the change activate" | `lean_wheel_targets.h` |
| 15:00 | Charles: every change must survive a power cycle | `main.cpp` (tuning store) |
| 15:21 | Lead limit 20: "much, much better", but the chair still cut into the defender | `DriveSettings.cpp` (130) |
| 15:41–15:50 | Mason: leaning back against a defender feels unnatural | `a3c07a0` |
| 15:48 | "Sometimes it feels great, sometimes it just feels weird"; "not seamless" | `8969a98` |
| 16:00 | Charles: Bluetooth keeps dropping, so changes go in by USB from now on | `4c5cf84` |
| 16:15 | "Still cutting into the defender when he wants it going backwards, but smooth"; then "not cutting in any more, but there is a delay" | `37c835e`, `5a44bc7` |

**What the data showed.**
1. **The cold pack set a low regen ceiling.** Pack resistance was 0.09–0.12 Ω, against 0.065 Ω on 12/02: 12.7 A and 17.0 A of regen lifted the bus by 1.6 V (`f000832`). There were three rise trips (see Flags). At the 3 A fall-back the wheels chattered: 41 wheel-speed jumps in 15 minutes, against none at 8.5 A (`drive_constants.h`).
2. **Turns pulsed because the turn throws the body outward.** That throw reads as leaning out of the turn. Turn compensation fed by the gyros removed the polygon ("feels great"). Every lateral number logged before 12:29 is 1.57× too large, because the 0.60 m track was a guess and the measured track is 0.94 m.
3. **Pivots drove the middle of the chair forward.** The forward wheel answers at once, while the reversing wheel must stop and spin up. Leaning back asked the middle for −17 RPM and got −2 (14:56–15:02); a hard back lean asked for −39 RPM and got +8. Against a defender, that pushes the chair into him. The lead limit (130) cured most of it. One back-off version cut the spin from 158 to 36–56 °/s and was dropped. Before `5a44bc7`, shedding speed into a flick at 1.3 m/s took 0.8 s (about 1.2 m/s²).

How sure: rider verdicts plus logged asks against measured motion; no repeated trials.

**Flags.**
- `would-disarm why=seat-empty` twice: at 15:14:42 in LEAN, and at 21:00:05 in REMOTE, 1 s after LEAN → REMOTE was selected. Nobody was asked what happened either time.
- Three regen trips, all `why=rise`:

  | Time | Bus | Regen current | Fell back to |
  |---|---|---|---|
  | 10:32:51 | 54.6 V | −12.7 A | 3 A |
  | 11:13:36 | 54.9 V | −17.0 A | 3 A |
  | 12:20:32 | — | −12.5 A (measured 0.125 Ω) | 5.5 A |

- Time armed at reduced regen: 9.1 min at 3 A after the first trip and 3.2 min after the second. 12.5 min at 3 A from 14:22:50, after `regen-reset why=vesc-silent id=26` during a profile selection. 3.3 min at 3 A from 16:01 to 16:04, with no cause in the log.
- 12 `DRV` faults, all on the right VESC (id 26), all at power-down with the bus at 4.9–5.0 V. This is E16's brown-out pattern.
- **The Teensy died at 16:21:45.** The chair was in LEAN at about 36 RPM (1.2 m/s). The bus fell from 53 V to 36.4 V, then to 16.1 V a second later, then to 8 V, and the capture ends at 16:21:46.5. The record (`fe9a681`, `main.cpp`) says its 5 V input shorted "after the battery was cut with the wheels still turning". The team later traced it to a damaged USB connector, but that is not in any log or commit. Who cut the battery, and why, is not recorded.
- The new Teensy was in by 20:43 and was seeded once with the old board's saved settings (`fe9a681`). The SD card went in before 2026-12-08; exactly when is not recorded.
- Evening, 20:43–21:11, on the new Teensy: two reach calibrations (20:54:49 → 2.56 / 1.02 / 2.75 / 2.75 in; 21:05:13 → 2.84 / 1.32 / 1.94 / 1.94 in). ASSIST was selected at 20:55:31 and REMOTE at 21:00:04. What the evening was testing is not recorded.

**Not tested.** Hard stops from full speed on any of the day's builds. A rider who cannot brace. Any pivot change with the end user. Lead limit 10 against a defender after `5a44bc7`. Also unknown: whether the reach was set back to the pinned values after the calibrations at 10:38 (2.54 / 1.11 / 2.52 in) and 10:39 (2.19 / 1.12 / 2.18 in); the capture does not show it.

**Chair state at the end.** New Teensy, build `c37f0a0c`, `TUNING_GENERATION` 4. The value of every Bluetooth write except regen is unknown.

---
## E18: a game, three riders, inverted steering; the motion wanted, shown by hand; fixes for backing up and pivots (2026-12-08, 18:12–21:43)
**Setup:** court, corner layout, LEAN. The pack read 53.1–53.3 V at rest (VESC `vin`, 18:35:58). This was the first evening with the SD card: the Teensy logs every control tick (about 48 rows a second) to `LEAN00NN.BIN`, alongside the Bluetooth capture.
**Riders:** Mason rode the game (18:36–19:09) and most other rides. A rider who is not named found the chair unusable (about 19:12–19:26; mostly not captured). Brian, a much bigger professional athlete, rode from about 19:28. Then Mason rode again.
**VESCs:** as in E16 (`s_pid_kp` 0.012, `s_pid_ki` 0.006, min ERPM 150, −24 A). The regen baseline is 7.5 A per side from this evening.
**Session notes:** `wheelchair-firmware/logs/sd/README-2026-12-08.md`, written at 21:33 for the overnight agents. This entry checks those notes against the logs.
**Data:**
- SD logs `wheelchair-firmware/logs/sd/LEAN0001–0026`: `.BIN` is raw, `.csv` is decoded by `tools/sd_decode.py`, `.tap.csv` holds the event lines. Never modify them.
- Bluetooth captures `wheelchair-firmware/logs/live/2026-12-08-181212.csv` (18:12–18:29), `-183556.csv` (18:35–20:25, the game) and `-204913.csv` (from 20:49; still being written at 21:43). Nothing was captured from 20:25 to 20:49.
- Flashes from 20:41 on: `wheelchair-firmware/logs/flash.log`.
- Each stamp was recomputed from its commit's `src/` and matches what the chair reported.

**Builds.**

| First boot | Stamp | Commit (branch) | What changed | Ridden |
|---|---|---|---|---|
| (start, 18:12) | `7e9627a6` | `de6a079` (`main`) | Main as of 12/07; boots with regen at 8.5 A | 18:12–18:29, rider not recorded; a wheel came off about 18:20 |
| 18:24:43 | `517630f1` | `5c8b34f` (`charles/regen-7p5`) | Regen baseline 7.5 A; SD log (saves in DISARM only); lead-limit default 20 | briefly |
| by 18:33 | `8512b7dc` | `ccbcb85` (`charles/regen-7p5`) | Lead-limit default back to 10 | the game, the unnamed rider, Brian |
| 20:02:35 | `ce4fd55b` | `6987d60` (`charles/invert-turn`) | Inverted steering (leaning left turns right); SD card on its own thread | Brian, about 20:17–20:25. The card never mounted (`sd-error why=no-card` from 20:02 to 20:23), so these rides are on Bluetooth only |
| 20:25–20:45 | `8512b7dc` | `ccbcb85` | Back to the game build (LEAN0011–0012, no riding). How it was flashed is not logged; the Flash click at 20:41 failed with no Teensy on USB | no |
| about 20:45 | `d6b316b9` | `e0a1ccd` (`charles/sd-always-on-2`) | SD log saves while riding; card mounted on the main thread | Mason, 20:54–20:57 (LEAN0015) |
| 20:58:38 | `a69129e3` | `34ff218` (`charles/mason-fixes-2`, includes fixes 1) | Reverse brake (133, 24 A) and standstill hold (134, 10%); the pivot lead limit fades in with pivot depth and shares the hold between the wheels; no arming until regen is raised | Mason, 21:01–21:05, 6.5 min armed (LEAN0018–0019) |
| 21:06:38 | `d655fff7` | `3c19b6b` (`charles/mason-fixes-3`) | Reverse brake also on the rider's ask, in proportion; forward smoothing 0.08 s and back reach 1.35 in, "set once by this flash" (but see interpretation 4) | Mason, LEAN0022 and LEAN0024; hand demos in LEAN0022 and LEAN0025 |

Built but never flashed:
- fixes 4, `08b5a87` (stamp `8e59064c`): forward command smoothed in a far side lean.
- fixes 5, `393569b` (`dd6f847c`): reverse curve exponent 1.2.
- fixes 6, `d7a8829` (`9801e1cb`): lead limit 30, `TUNING_GENERATION` 5. This is the build the Flash button is set to (`tools/flash_target.json`).

**Settings.** Bluetooth writes show only as `settings rev=N` (at 19:32, 19:41, 19:48, 20:01 and 20:51), never with an id or value.
- Compensation, from the session notes (braking / launch / turn, in per m/s²): Mason 0.2 / 0.2 / 0.235. Brian 0.3 / 0.35 / 0.3; 0.3 is the cap on the turn setting, and a fit suggested about 1.5.
- Reach in force, read from `DBG CORNER` as full minus neutral: 1.88 / 1.59 / 1.90 / 1.90 in (forward / back / left / right) wherever the line printed numbers (18:25–19:10 and 20:54–21:42), the `d655fff7` rides included. From 19:10 to 20:54 it printed `nan`, so the reach for Brian's rides is unknown.
- Completed reach calibrations changed the reach only until the next power-off: four at 18:14–18:16, and two at 19:10–19:15 (3.42 / 1.13 / 2.03 in and 3.30 / 1.24 / 1.60 in).

**What the riders said.**
- Mason, after the game (4-minute debrief; transcript in OneDrive Meetings):
  1. Quick turns at low or no speed are the biggest problem: with a ball behind him, he cannot flip round the way he would by grabbing one wheel of a normal chair.
  2. Front to back and back to front is "very delayed", with or without speed.
  3. Lining up a shot, his body moves and the chair moves under him.
  4. When he catches and turns to the basket, he under- or overshoots.
  5. The speed is the good part: he beat everyone down the court. But the attacker backs up and goes behind him, and he has neither the quick pivot nor the quick reverse to stay in front.
- Mason on `d655fff7`: pivoting one way for a couple of seconds and then the other "throws me left, throws me right"; backing up is still not responsive.
- Brian: on 12/05 builds a 180 cut in on a defender. Inverted steering (`ce4fd55b`) "felt more natural". The team parked it, because a turn reinforces itself: the turn throws the body outward, which then asks for more turn.
- The unnamed rider: the chair was unusable. Nothing more is recorded.

**Hand demonstration (new; reuse it).** This gives a target that does not depend on the lean. The chair was put in DISARM and moved by hand, with the rider seated and not leaning to drive:

| Motion | Where in the SD log |
|---|---|
| Pushed forward, then pulled back: five from a roll, five from standstill | LEAN0022, from 143 s (the standstill ones at 295–338 s) |
| 180° on the spot, left and right alternately | LEAN0025, 59–89 s |
| Half turn left straight into half turn right | LEAN0025, 109–134 s |
| 180s from a 0.8–1.4 m/s roll | LEAN0025, 150–211 s |

- The SD log records wheel RPM at 50 Hz in DISARM too.
- Speed = mean wheel RPM × 0.0319 m/s. Yaw rate = (right RPM − left RPM) × 0.0319 / 0.94 rad/s. 240 °/s is 62 RPM on each wheel, in opposite directions.
- The chair is heavy to pull, so treat the hand numbers as a floor.
- Ignore LEAN0025 242–328 s ("quarter turn to a target" and "defensive slide"): by the team's account they went badly.

**Targets: by hand against the chair.** "Chair" is Mason riding `d655fff7`. Numbers are from the session notes.

| Motion | Hand | Chair |
|---|---|---|
| Stop from about 1.5 m/s | 0.45–0.85 s (2–3.8 m/s²) | 1.4–2.1 s (0.6–1.1 m/s²) |
| Time near zero (within ±3 RPM) | about 0.1 s | 0.45–1.1 s |
| Zero to 0.5 m/s backward | 0.02–0.4 s | 0.75–1.2 s, or never |
| Standstill to 0.5 m/s backward | 0.02–0.13 s | 1.2 s |
| Top reverse | 0.8–1.7 m/s | 0.3–0.75 m/s |
| 180 on the spot | 0.87–1.0 s; 90° in 0.46–0.52 s; peak 230–265 °/s, reached in 0.41–0.54 s; drift 0.12–0.26 m | 1.4–1.8 s; 90° in 0.70–1.0 s; peak 100–200 °/s |
| Left straight into right | 0.04–0.08 s between the two | not measured; "throws me left, throws me right" |
| 180 from a 0.8–1.4 m/s roll | 0.95–1.25 s; peak 205–255 °/s; 0.5–1.6 m forward while turning (no stop first) | carves for 1.4–8.6 m at about 135 °/s |

**Interpretation.**
1. **Backing up is barely asked for; the chair is not slow to obey.** While the chair stops, Mason's command reads 0.00 for about a second: the body thrown forward cancels the back lean, and what is left sits in the dead zone. Stopped, his back lean reads −0.05 to −0.13, which asks for 7–20 RPM. Against a backrest his weight moves back a third of the back reach at most, and the square-law curve squashes that further (LEAN0022 at 19.1, 24.4 and 31.8 s). Measured.
2. **Low-speed braking is weak.** From 0.5–0.7 m/s the wheels took about 1 s to stop: the hold brake's current fades as the wheel slows. Measured.
3. **Slow turns jitter.** The game had 101 wheel jolts a minute, against 27 on 12/05 (Bluetooth; a jolt is 300 RPM/s or more between two 50 ms rows). The pivot rule switched on and off 150 times a minute. Fixes 2 made it fade in, but jolts stayed at 86 a minute (21 s of slow turning, a small sample). 70% of the remaining jolts had no guard on the wheel: under a held full side lean, the forward command jumped 0.04, 0.92, 1.0, 0.0, 0.64, 0.03 within 0.8 s (LEAN0018, 29.4–30.3 s). Hypothesis, not proven: each jolt comes back through the seat, and through the compensation that lags 90 ms, as a lean that asks for the next jolt. Nothing compensates for yaw acceleration.
4. **Fixes 3's back reach never reached a ride.** The flash seeded back reach 1.35 in and forward smoothing 0.08 s once (`settings-seeded gen=2` in LEAN0021 at 1.3 s, then `settings-saved mainOk=1`). But every later boot read back reach 1.59 in (`DBG CORNER` at 21:08, 21:09, 21:20, 21:39 and 21:42). This is Known issue 1 in `docs/CONTROL-SYSTEM.md`: values written with `Field::update()` do not mark the settings bank dirty, so the save writes nothing. The smoothing is not printed; by the same mechanism it was most likely back at 0.15 s. So the `d655fff7` rides tested the reverse brake on the rider's ask, not the quicker back-up. Measured for the reach, inferred for the smoothing.
5. **Standing still.** Of 61 asks from rest that went nowhere in the game, 34 peaked under 10% of full; none of the 37 real starts did. This is the basis for setting 134.
6. **The evening's pivot-lead-limit default changes never reached the chair** (20 at 18:24, back to 10 at 18:31). `TUNING_GENERATION` stayed at 4, and every boot loaded all 15 stored tuning fields (`tuning-loaded n=15` in every SD file), so 130 kept whatever was last set.
7. **Compensation differs by rider.** A fit from Mason's riding suggests turn 0.31–0.38 (set: 0.235). Brian's fit is about 1.5, against a cap of 0.3. The study `docs/AUTO-LEAN-COMP.md` (branch `charles/auto-lean-comp`) finds that ordinary riding can rank riders' turn gains but cannot give braking or launch; a scripted drive with the rider sitting still could. Brian's reach calibration was refused six times (19:31, 19:32, 19:37 twice, 19:49, 20:12): his back lean never reached the 1.2 in required (best 0.73 in).

**Flags.**
- No `would-disarm` line in any capture or SD file.
- **Two regen trips with the same odd signature:**
  - 19:27:08: `vin=58.4 iin=-0.8 why=over vmin2s=41.0`; both VESCs reported `OVER_VOLTAGE`, with the bus swinging between 43.5 and 57.1 V.
  - 21:20:18 (LEAN0024, 282.8 s): `vin=57.0 iin=-0.5 limit=7.5`. Both motors were at 0 A while the bus swung between 43 and 57 V for 2 s, with the wheels still turning at about 40 RPM. This trip ended LEAN0024's ride.

  Under 1 A of regen cannot raise a connected pack to 57 V; it looks like the pack dropping off the bus and coming back. Cause unknown: check the battery connector and the pack's protection board first. Both times the chair was power-cycled within 4 minutes.
- Regen sat at 3 A for 16.5 minutes of the game. The game build booted at 18:37:08, and the raise to 7.5 A came only at the first DISARM, 18:53:37 (LEAN0003). Fixes 2 now ignores button presses in DISARM for up to 20 s after power-on, until the raise is done.
- `DRV` fault on the right VESC at six power-ons, bus at 4.9 V (E16's pattern).
- SD: three `sd-stop why=stalled` on `8512b7dc` (19:09:48, 19:20:35, 19:35:59), so parts of the unnamed rider's and Brian's rides are missing. No card at all on `ce4fd55b`.
- Hardware:
  - A wheel came off at about 18:20.
  - Early in the evening, the left motor drew about 84% more current than the right at the same steady speed.
  - The chair hit a wall once, after about 21:00.
  - The **left idler pulley** of the drivetrain was found broken at the end of the evening.
- **When the pulley broke:** *[left for the agent working this out from the data; not answered here]*
- The chair was powered on and armed again at 21:39 and 21:42 (`d655fff7`; `DBG M` showed both wheels at about 44 RPM at 21:42:53), after the session notes were written. What that was is not recorded.

**Not tested.**
- Fixes 4, 5 and 6.
- Back reach 1.35 in and forward smoothing 0.08 s: never in force (interpretation 4).
- The reverse brake and standstill hold were on for about 10 minutes of Mason's riding, with no verdict beyond "backing up still not responsive".
- Hard stops from full speed.
- Inverted steering with a rider told what to judge, or with Mason.
- The end user (upper-body lean only).
- Brian with a reach that fits him.
- A full pack.

**Chair state at the end.** Firmware `d655fff7` (`charles/mason-fixes-3` at `3c19b6b`), `TUNING_GENERATION` 4. The left idler pulley is broken: do not ride until it is repaired. Which compensation values are stored, Mason's or Brian's, is not in any log; read back 97, 123, 125 and 130 before the next ride.

## 2026-12-15 — Mason’s Mac, offline preparation

Built main (3767aec0), prepared macOS serial discovery and read-only Chrome capture,
checked simulated logging and historical replay. No chair present, no rider, no reach
measurements, no ride files, no firmware changes or flash. Pairing, telemetry, USB
upload and Parker’s feedback remain untested. See [Mac notes](../ai-context/memory/lean-mac-parker.md).

## 2026-12-16 — Offline guided dashboard rehearsal

No chair or rider present. Added a pressure display, profile 2 reach checkpoint,
one-direction restore, timed attempts, rider ratings, feedback buttons and a
local session report. Simulated the seven seat measurements, copying an empty
profile, changing reach and restoring it, comparing two ratings, switching
riders and missing feedback. No physical calibration, Parker measurements,
Bluetooth write, motor test or flash. Practice numbers are synthetic.

## 2026-12-16 — Replacement Teensy 4.1 first flash

Chair off, USB connected, Mason approved main. 33/33 host groups passed.
Uploaded 3767aec0 via teensy-cli, verified DBG BOOT stamp=3767aec0 new=1
over USB in DISARM. A=-1 B=0 C=0 D=0. Seeded reach F/B/L/R 1.88/1.59/1.90/1.90
in, compensation 0.200/0.200/0.235. USB-only DBG IO act=0 with both knobs
faulted, no SD card, DBG BATT lim=7.5 rbL=-1.0 rbR=7.5. No rider, Parker
measurements or ride test. Powered read-back pending. See wheelchair-firmware/logs/flash.log.

### 2026-12-16 — Profile setup on 3767aec0

All seven slots initially empty. Stored and verified each 408-byte payload by
Bluetooth in DISARM. 4 Mason reconstructed with December 9 reach 1.48/1.20/2.25/2.25
and historical 0.15 s smoothing. Other persistent fields from board read-back.
1 Parker and 3 Caleb are uncalibrated starting copies of the live settings
(1.88/1.35/1.90/1.90, smoothing 0.08 s). Slot 2 empty. No shared setting changes.
Initial TLV backups in wheelchair-firmware/logs/profiles/2026-12-16-initial.json.
Mason seated and leaned in DISARM. No drive test yet. Speed detent 2 faulted,
leave it alone per Mason. Bluetooth logs 132103-native and 133406 in logs/live.
Flashed fc1a1375 for Mason’s request to tap CAL and distinguish failures. First USB write failed, direct Teensy CLI retry succeeded. USB boot stamp matched. Panel feedback and riding still untested.

Mason could not see the original CAL failure reliably. At 13:52:05 the hold was refused at F/B/L/R 0.00/0.38/0.13/0.02 in, preserving his profile. Seat-empty, rail and CoP-jump diagnostics around laptop leans need a normal seated recheck (logs/live/2026-12-16-135155.csv). Flashed a23cf67f for five seconds of panel feedback after failure in free DISARM. Direct CLI retry and USB stamp verified. All 33 suites passed using the clang++ runner. Visibility still untested.
