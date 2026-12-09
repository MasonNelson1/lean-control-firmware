"""The step rule for one gain, one rep per step (docs/AUTO-TUNE-ROUTINE.md, the search).

1. Start low: at 0, or at the rider's last saved value.
2. After each rep, step by -k x residual (the residual is in the gain's own units:
   in force minus the body's measured throw). Each step is capped at 0.05 and
   kept inside the setting's own limits.
3. When the residual changes sign, halve the step cap. Stop when two reps in a
   row are inside the noise floor.
4. If the wobble rises two reps running, or a runaway fires, go back to the last
   good value and stop.
5. If the search pins at the firmware's cap, report "this rider needs more than
   the firmware allows" and do not call the capped value tuned.

Gains with no residual (the braking turn fade, Option D's body timing) are tuned on
wobble alone: step one way, and when the wobble gets worse go back, turn round and
halve the step, until the step is a quarter of where it started.

Nothing here talks to the chair: the engine (engine.py) or a person applies what
it proposes, and check_step() refuses any increase larger than the cap.
"""

import math

K = 0.7               # fraction of the measured residual taken per step
WORSE = 1.10          # wobble counts as rising when it is 10% above the rep before
MAX_REPS = 14
EXPECTED_REPS = 10


class StepRefused(ValueError):
    pass


def check_step(g, current, proposed, revert=False):
    """Raises StepRefused unless moving `current` -> `proposed` is allowed: inside the
    setting's limits and no larger than the gain's step cap (0.05). A revert (back to a
    value already ridden in this session, or the start) may be larger, because it goes
    back to something known."""
    if proposed is None or proposed != proposed:
        raise StepRefused("no value")
    if proposed < g["lo"] - 1e-9 or proposed > g["hi"] + 1e-9:
        raise StepRefused(f"{proposed:.3f} is outside the firmware's limits {g['lo']}..{g['hi']}")
    if current is not None and not revert and abs(proposed - current) > g["step"] + 1e-9:
        raise StepRefused(f"a step of {proposed - current:+.3f} is larger than the {g['step']:.2f} cap")
    return proposed


def _sign(x):
    return 1 if x > 0 else -1 if x < 0 else 0


class Search:
    """One gain's search. Feed it update(score) after each rep (score: reps.score()
    output with 'value' = the gain in force during that rep); it answers what to do."""

    def __init__(self, g, start, k=K, max_reps=MAX_REPS):
        self.g = g
        self.k = k
        self.max_reps = max_reps
        self.start = max(g["lo"], min(g["hi"], start))
        self.value = self.start          # what should be in force for the next rep
        self.cap = g["step"]             # the current step cap (halves on sign flips)
        self.history = []                # [(value, score)]
        self.last_sign = 0
        self.inside = 0
        self.status = "running"
        self.why = ""
        self.result = None               # the tuned value once converged
        self.direction = 1               # wobble-only search
        self.wobble_only = not g.get("residual")
        self.runaways = 0

    # ------------------------------------------------------------ helpers
    @property
    def reps(self):
        return len(self.history)

    def expected(self):
        return max(EXPECTED_REPS, self.reps + (2 if self.status == "running" else 0))

    def good(self):
        """(value, quality) of the best rep so far without a runaway, or None."""
        ok = [(v, s.get("wobble")) for v, s in self.history if not s.get("runaway") and s.get("wobble") is not None]
        if not ok:
            return None
        return min(ok, key=lambda p: p[1])

    def _stop(self, status, why, value=None, result=None):
        self.status, self.why = status, why
        if value is not None:
            self.value = value
        self.result = result
        return self.decision(revert=value is not None)

    def decision(self, revert=False, step=None):
        return dict(status=self.status, why=self.why, next=self.value if self.status == "running" else None,
                    value=self.value, result=self.result, revert=revert, step=step, cap=self.cap, reps=self.reps)

    # ------------------------------------------------------------ the rule
    def update(self, score):
        if self.status != "running":
            return self.decision()
        value = score.get("value", self.value)
        self.history.append((value, score))
        g = self.g

        # 4. runaway: back to the last good value. The check reads ~8% of free-riding
        # turns at comp 0 as runaway (12/05), which cannot be the compensation, so the
        # first one steps back and repeats; a second one stops this gain.
        if score.get("runaway"):
            good = self.good()
            back = good[0] if good else self.start
            if back >= value:
                back = max(g["lo"], min(self.start, value - g["step"]))
            why = "runaway: " + (score.get("runaway_why") or "the chair did more than the lean asked")
            self.runaways += 1
            if self.runaways >= 2:
                return self._stop("rolled_back", why + f". Second runaway: back to {back:.3f}, the last good value, "
                                  "and this gain stops here.", value=back)
            self.value = back
            self.inside = 0
            self.cap = max(self.cap / 2.0, 0.005)
            self.why = why + f". Back to {back:.3f} (the last good value) to repeat; a second runaway stops the search."
            return self.decision(revert=True, step=back - value)
        # 4. wobble rising two reps running
        w = [s.get("wobble") for _, s in self.history[-3:]]
        if len(w) == 3 and None not in w and w[2] > w[1] * WORSE and w[1] > w[0] * WORSE:
            good = self.good()
            back = good[0] if good else self.start
            return self._stop("rolled_back", f"the wobble rose two reps running ({w[0]*100:.1f} -> {w[1]*100:.1f} -> "
                              f"{w[2]*100:.1f}). Back to {back:.3f}, the steadiest value so far.", value=back)
        if self.reps >= self.max_reps:
            good = self.good()
            back = good[0] if good else value
            return self._stop("max_reps", f"{self.reps} reps without settling. Back to {back:.3f}, the steadiest "
                              "so far. Not tuned: read the chart before saving.", value=back)
        if self.wobble_only:
            return self._wobble_step(value, score)
        return self._residual_step(value, score)

    def _residual_step(self, value, score):
        g = self.g
        r, floor = score.get("residual"), score.get("floor") or 0.02
        if r is None:
            # no residual (not enough data in the hold): repeat the rep at the same value
            self.value = value
            self.why = "That rep was too short to read. Same value again."
            return self.decision(step=0.0)
        if abs(r) <= floor:
            self.inside += 1
            if self.inside >= 2:
                return self._stop("converged", f"two reps in a row inside the noise (residual {r:+.3f}, floor "
                                  f"{floor:.3f}). Tuned at {value:.3f}.", value=value, result=value)
            self.value = value
            self.why = f"inside the noise (residual {r:+.3f}, floor {floor:.3f}): one more at the same value to confirm."
            return self.decision(step=0.0)
        self.inside = 0
        s = _sign(r)
        if self.last_sign and s != self.last_sign:
            self.cap = max(self.cap / 2.0, 0.005)
        self.last_sign = s
        step = max(-self.cap, min(self.cap, -self.k * r))
        nxt = value + step
        # 5. the firmware's cap
        if nxt > g["hi"] + 1e-9:
            if value >= g["hi"] - 1e-9:
                return self._stop("capped", f"pinned at the firmware's cap of {g['hi']}: the rep still reads "
                                  f"under-compensated by {-r:.3f}. This rider needs more than the firmware allows. "
                                  "Not saved as tuned.", value=g["hi"])
            nxt = g["hi"]
        if nxt < g["lo"] - 1e-9:
            if value <= g["lo"] + 1e-9:
                return self._stop("pinned_low", f"at {g['lo']} and the rep still reads over-compensated by {r:.3f}. "
                                  "Something else is going on (posture, calibration, hips): check before going on.",
                                  value=g["lo"])
            nxt = g["lo"]
        nxt = round(nxt, 3)
        check_step(g, value, nxt)
        self.value = nxt
        word = "raise" if step > 0 else "lower"
        self.why = (f"residual {r:+.3f} ({'under' if r < 0 else 'over'}-compensated, floor {floor:.3f}): {word} by "
                    f"{abs(nxt - value):.3f} to {nxt:.3f} (step cap {self.cap:.3f}).")
        return self.decision(step=nxt - value)

    def _wobble_step(self, value, score):
        """Walk one way while the wobble improves on the best so far; when a rep is worse
        than the best, turn round from the best with half the step; stop at a quarter."""
        g = self.g
        best = self.good()
        w = score.get("wobble")
        base = value
        if best is not None and len(self.history) >= 2 and w is not None and w > best[1] * 1.02 \
                and best[0] != value:
            self.direction = -self.direction if (value - best[0]) * self.direction > 0 else self.direction
            self.cap /= 2.0
            if self.cap <= g["step"] / 4.0 + 1e-9:
                return self._stop("converged", f"the step is down to {self.cap:.3f}: settled at the steadiest "
                                  f"value, {best[0]:.3f}.", value=best[0], result=best[0])
            base = best[0]
        nxt = round(max(g["lo"], min(g["hi"], base + self.direction * self.cap)), 3)
        if abs(nxt - base) < 1e-9:
            self.direction = -self.direction
            nxt = round(max(g["lo"], min(g["hi"], base + self.direction * self.cap)), 3)
        check_step(g, value, nxt, revert=abs(nxt - value) > g["step"])
        self.value = nxt
        self.why = f"rocking {(w or 0) * 100:.1f}: try {nxt:.3f} (step {self.cap:.3f})."
        return self.decision(step=nxt - value)

    def to_dict(self):
        return dict(start=self.start, value=self.value, cap=self.cap, status=self.status, why=self.why,
                    result=self.result, reps=self.reps, expected=self.expected(),
                    history=[dict(value=v, **{k: s.get(k) for k in ("wobble", "residual", "runaway", "floor")})
                             for v, s in self.history])


def simulate_bowl(g, truth, start=0.0, noise=0.0, seed=1, runaway_above=None, max_reps=MAX_REPS):
    """The search on a synthetic bowl, for the tests: residual = value - truth (+ noise),
    wobble = 0.05 + (value - truth)^2, runaway when value > runaway_above."""
    import random
    rng = random.Random(seed)
    s = Search(g, start, max_reps=max_reps)
    path = [s.value]
    while s.status == "running":
        v = s.value
        r = v - truth + rng.gauss(0.0, noise)
        sc = dict(value=v, residual=r, floor=max(0.02, 2 * noise), wobble=0.05 + (v - truth) ** 2,
                  runaway=runaway_above is not None and v > runaway_above, runaway_why="synthetic")
        s.update(sc)
        path.append(s.value)
        if len(path) > 100:
            break
    return s, path


def isfinite(x):
    return x is not None and not (isinstance(x, float) and (math.isnan(x) or math.isinf(x)))
