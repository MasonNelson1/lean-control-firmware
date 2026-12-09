# Auto-tuning lean compensation with isolating moves (Caleb's idea, 2026-12-09)

Caleb's idea, sent to Charles on 2026-12-09: every lean compensation constant gets a move that isolates it. The rider repeats that move while the chair adjusts the constant until the bumps and oscillation are gone, then saves the result as the rider's profile. Optimizers are checked by starting them from random gains on recorded data and seeing whether they reach Mason's numbers.

This page has the brainstorm he asked for, a first probe in the chair twin, what went wrong in that probe, and the order to build it in. Nothing was flashed. The probe scripts are in `tools/autotune_probe/`.

Read this together with `docs/AUTO-LEAN-COMP.md` on branch `charles/auto-lean-comp` (the 12/08 study). That study asked the same question with ordinary riding as the data and hit one wall: **when the rider's lean causes the acceleration, the data can't tell their intent apart from the body being thrown.** For forward/back the plain fit came out with the wrong sign on every ride.

## Verdict

**Caleb's isolating move is what gets past that wall, and that makes it the right idea.** If the rider holds one lean on purpose, the intent is known to be constant, so whatever the CoP does during the hold is the chair throwing the body. That is the same trick as the study's "sit still while the chair drives itself" run, but the rider drives the chair, so it needs no REMOTE script and no laptop driving the motors.

Four parts of the proposal need to change:

1. **Score each rep and change the gain between reps, not continuously.** Updating a gain in the middle of a stop changes the chair the rider is reacting to while it is being scored. Over-compensation is positive feedback (the chair brakes itself, or a turn holds itself), so a continuous update that overshoots runs away. Instead: do a rep, score it, take a bounded step, and do the next rep.
2. **"Smooth" alone is a loss the chair can cheat.** In the twin, too much turn compensation pins the turn at full and the wobble goes to zero. Too much launch compensation takes a gentle lean to 4 m/s, and the speed command is perfectly smooth on the way. The loss needs a second term that catches runaway: the chair doing more than the held lean asks for, or not stopping when the rider sits up.
3. **Mason's numbers are where hand tuning stopped, not the truth.** His turn gain of 0.235 sits under a firmware cap of 0.3. The 12/08 study's fits put his real throw at 0.3–0.4, and the twin's fitted body puts it at 0.52. Use his numbers as a sanity band: an optimizer that gives Mason 0.05 or 1.5 is broken. Do not use them as the target. The real truth test is the twin with a body of known gains, once the twin is fixed (see the next point).
4. **The twin can't referee this yet.** On the court, Mason's turns pulsed with turn comp at 0 and felt great at 0.235. In the twin, the steadiest circle is at 0, whichever comp structure is used, even with the body's true gain plugged in. Something that makes the real chair oscillate is missing from the twin. The best guess is the rider's active reaction: the twin rider replays a fixed lean and never corrects. An optimizer validated on the twin today is validated against a chair that doesn't exist.

## The constants, and a move that isolates each one

Today's firmware (all options off) has three compensation gains and one fade:

| Setting | What it cancels | Isolating move (one rep) | Under-compensated looks like | Over-compensated looks like |
|---|---|---|---|---|
| **123 Launch** (in per m/s²) | body left behind when speeding up → reads "slow down" | From a standstill, lean to a forward mark and **hold** for 4 s. Then sit up gently and coast. | speed command sags then surges at about 1.5 Hz while the lean is held | chair keeps accelerating past what the lean asks for; top speed rises with the gain |
| **97 Braking** | body thrown forward when stopping → reads "go" | Roll at a set speed (knob-capped), lean back to a mark and **hold until stopped** | the 12/01 rebound: speed target drops, then climbs back while the rider is still leaning back; deceleration stalls at 1.5–2 m/s² | slowing reads as more back lean and the chair stops itself; on 12/02 a gain of 0.3 braked to a stop on side-to-side swings 47 times |
| **125 Turn** | body thrown outward in a turn → reads "stop turning" | Roll, then **hold** a side + forward lean on a circle for 8 s. Do both directions, at two speeds. Then sit up. | turn command pulses at about 1.6 Hz (the 12/05 11:34 circle: 1.0 to near 0 every 0.6 s) | the turn tightens on its own, or it doesn't end within about 0.5 s of sitting up |
| **98 Braking turn fade** | sideways wobble in a hard stop steering the chair | Hard straight stops, holding a centred back lean | yaw swings left-right during the stop | steering feels dead in the stop (fade can only take turn away; no runaway) |

Option D (`lean_intent.h`, not ridden) replaces 97/123/125 with a pendulum body model. Its per-rider constants are what an auto-tuner should eventually tune: forward gain, lateral gain, yaw gain, body frequency and damping.

| D constant | Isolating move |
|---|---|
| forward / lateral gain | same as launch+brake / turn above |
| body frequency, damping | the timing of the wobble: same reps, read *when* the residual peaks (frequency) and how fast it rings out (damping) |
| yaw gain (0.34 in per rad/s) | **spins on the spot**: 90° and 180° pivots each way. The "throws me left, throws me right" swing 80–120 ms after a spin-up is this term. |

Reach (92–95) already has its own calibration routine. Leave it out of this, but **re-read it before each tuning set**, because it drifts between rides.

### Order

Tune turn first: it has the clearest symptom, and Mason can already feel it. Then braking, then launch, because launch and braking both act on y. Finish with a mixed ride. Approach every gain **from below**, because over-compensation is the dangerous side. Random starting points are fine in simulation. On the chair, start low.

## The loss, per rep

Each rep has a **hold window**: the stretch where the rider is holding the lean on purpose. Trim the first 0.5 s after the lean arrives. Within it:

- **Wobble:** energy of the steering command (speed for 97/123, turn for 125) in the 1–3 Hz band. That band holds the 0.6 s rocking logged on 12/02, 12/05 and 12/08. Slow drift is the rider; faster than 3 Hz is sensor noise.
- **Runaway:** for launch, wheel speed above what the held lean asks for with comp off. For turn, the turn still on 0.5 s after the rider sits up. For braking, any deceleration while the rider is not leaning back (a check on a cruise rep with a side-to-side wiggle).
- **Signed residual (the useful one):** the correlation between the measured CoP and the chair's acceleration over 0.1–0.6 s lags, inside the hold. A rider holding still still shows the throw: negative means under-compensated, positive means over-compensated. That gives a direction and not just "worse or better", so the search can step straight toward the answer instead of bracketing. It only means something because the hold keeps the intent constant. On free riding it is the wrong-signed fit from the 12/08 study.

## The search

One gain at a time, one rep per step:

1. Start at 0 (or at the rider's last saved value).
2. Do a rep, compute the signed residual, and step the gain by `k × residual`. **Cap each step at 0.05**, and keep the setting's own limits.
3. When the sign of the residual flips, halve the step. Stop when two reps in a row are inside the noise floor. The noise floor is measured in DISARM by asking the rider to sit still for 10 s.
4. If wobble rises two reps running or the runaway check fires, go back to the last good value and stop that gain.
5. If the search pins at a firmware cap, **report "this rider needs more than the firmware allows"**. Don't save the capped value as tuned. (The 12/08 big rider fit at about 1.5 for turn against a cap of 0.3.)

That is about 8–12 reps per gain, roughly 5 minutes per gain including the walk back.

## What the twin probe showed (2026-12-09)

`tools/autotune_probe/probe.py` drives the twin (`tools/twin.py`, the real firmware in closed loop with a fitted chair and rider). It holds one lean, sweeps a gain, and reports the wobble (std of the command around its 0.5 s moving average) for riders whose body gains are known. `probe_d.py` does the same with Option D switched on in a copy of `src/`.

Today's comp, held circle at about 2 m/s, turn command wobble:

| rider lateral throw Kx | turn comp 0 | 0.1 | 0.15 | 0.2 | 0.3 |
|---|---|---|---|---|---|
| 0 (no throw) | 0.016 | | 0.002, **turn pinned at 1.0** | | 0.000, **pinned** |
| 0.52 (Mason's fit) | **0.159** | 0.171 | | 0.254 | 0.482 |
| 1.0 | **0.557** | | 0.814 | | 0.927 |

Launch, a held 1 in forward lean from a standstill, speed command wobble:

| rider fore-aft throw Ky | comp 0 | 0.1 | 0.2 | 0.3 | 0.5 | 0.8 |
|---|---|---|---|---|---|---|
| 0 | **0.009** (top 1.2 m/s) | 0.047 | 0.134 | 0.171 (**4.1 m/s**) | 0.213 | 0.223 |
| 0.28 (Mason's fit) | **0.120** | 0.226 | 0.316 | 0.382 | 0.388 | 0.380 |
| 0.6 | **0.458** | 0.493 | 0.526 | 0.561 | 0.579 | 0.593 |

Braking from 2.5 m/s, a held back lean, rebound of the speed command: with Ky 0.6 the rebound falls steadily as the gain rises (1.36 at 0 to 1.16 at 0.8), and the stop time falls from 1.59 s to 1.30 s. With Ky 0.28 the curve is flat or noisy.

With Option D's lateral gain swept from 0 to 0.8 (pendulum at 0.8 Hz, or matched to the twin body at 2.2 Hz), the circle is also steadiest at 0, even when D's gain equals the body's true 0.52. D's forward gain barely changes the launch rep (0 vs 5.0: 0.466 vs 0.468), probably because D's correction limiter (`limitCorrection`) and its 1.2 in throw cap clip it. That is not checked.

What this means:

- **Runaway is real, and a wobble-only loss would choose it.** See the pinned turn and the 4.1 m/s launch.
- In the twin, **braking is the only gain with a usable slope**, and only for a body that throws hard.
- In the twin, turn and launch compensation only add wobble. The court says otherwise for turn. Either the twin is missing the mechanism the comp is fixing on the real chair, or the comp works on the real chair for a reason other than cancelling the throw (for example by changing how the rider reacts). Either way, **the first job is making the twin reproduce the court**, not writing the optimizer.

Caveats on the probe: one seed, one speed, scripted intents that never react, and a wobble metric that also counts slow sensor noise. It is a probe, not a result.

Reproduce: `python -X utf8 tools\autotune_probe\probe.py turn 0,0.1,0.2,0.3 0,0.52,1.0` (also `launch` and `brake`); `probe_d.py turn 0,0.2,0.35,0.52,0.8 0.52 2.2 0.57` (gains, body gains, D Hz, D damping). `probe_d.py` keeps one `src_d_*` copy per variant, because the twin's build cache doesn't see edits to a copied header.

## Build order

0. **Make the twin pulse the way the court did.** Mason's 12/05 circle (11:34:22–31) should pulse at turn comp 0 and settle near 0.235. Most likely fix: give the twin rider an active correction (re-lean toward the intended lean, with a 150–250 ms reaction delay). Gate: the twin's lowest-wobble turn comp for Mason within ±0.1 of 0.235, and braking at 0.3 showing the self-braking. Laptop only, and doable while the left idler is broken.
1. **Check the scorer on real logs before any new ride.** On 12/05 turn comp was ridden at 0, 0.15 and 0.235, braking at 0.1 and 0.2 (0.3 on 12/02), and launch at 0.2 and 0.3. The per-rep score must rank those windows the way the riders felt them. If it can't, no optimizer built on it will work. (Each window holds different manoeuvres, so pick matching events: held circles, stops from similar speeds.)
2. **Optimizer in the twin.** Random starts, bodies of known gain, and the step rule above. It passes when it lands within ±0.05 of the twin's lowest-wobble gain from 20 random starts and never triggers runaway on the way.
3. **On the chair, laptop in the loop, through Pit Wall.** The page tells the rider "rep 4 of 10: lean to the mark, hold". It scores the rep from the Bluetooth data (a hold of 5–8 s survives the 20 Hz gaps) and proposes the next value as a change card. Charles taps apply. No firmware change: settings 97/123/125 are already writable live. **Caleb's test goes here:** Mason starts with turn comp at 0, and we see whether it lands near 0.235 *and Mason says it feels as good or better*. Judge it by his feel, not by the number.
4. **Firmware shadow mode.** The Teensy scores reps and logs `DBG EVT autotune gain=.. score=.. would-step=..` without changing anything. This follows the house rule for new automatic behaviour: it logs before it acts.
5. **Auto-apply** with the caps above, only between reps, only with a switch, and flagged before the flash (a behaviour change).
6. **Profiles.** 123 and 125 are RAM-only and global today, and the EEPROM is full. Per-rider values go on the SD card (`RIDERS.TXT`, as the 12/08 study proposes) or in a profile rework.

## Disclaimers to keep

- **Tune on the person who will ride.** Parker can lean only with his upper body. A tester who shifts with their hips (Caleb does) tunes the chair for a body Parker doesn't have. Watch for the hip-thrust artifact: leaning back lifts the hips and reads as forward.
- **Parker will have the biggest throw the chair has seen, and nothing to brace with.** Start his reps at half speed and half acceleration.
- **One gain per set.** The reps already do that. Mixing two gains in one rep makes the score unreadable.
- **After any restart, read back 97/123/125 and the regen limit** before the first rep. 123 and 125 reset at power-on.
- **The left idler is broken.** No chair reps until Charles says it's fixed.

## Brief for the Claude that builds this

Start with step 0, not the optimizer. Read this page, `docs/AUTO-LEAN-COMP.md` (branch `charles/auto-lean-comp`), `tools/twin/README.md` and `docs/tuning-options/OPTION-D-intent.md`. The probe scripts show how to drive the twin with a held lean. The twin rider lives in `tools/twin/sim.h` (`Rider::step`); the intent is open loop, and that is the first suspect. Done for step 0 means the twin's lowest-wobble turn comp for Mason's body lands within ±0.1 of 0.235, without breaking `twin.py validate`. Charles approves every motor-commanding change before it runs, and nothing gets flashed without him.
