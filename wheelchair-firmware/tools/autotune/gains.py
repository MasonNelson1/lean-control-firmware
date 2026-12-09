"""The gains the auto-tuner can tune, as data, and how to read what is in force.

Each gain names its firmware setting by its exact display name (what
tools/chair_config.py matches), the move that isolates it (reps.py), the
firmware's limits, and in plain words what the rider feels when it is too low
or too high. The Pit Wall Tune panel and the search read only this table.

Limits come from src/config/DriveSettings.cpp (2026-12-09):
  97  Braking lean compensation   0..3.0   (brakecomp::MaxGain)
  98  Braking turn fade           0..0.9   (brakecomp::MaxTurnFade)
  123 Launch lean compensation    0..1.5
  125 Turn lean compensation      0..0.3   (brakecomp::MaxLateralGain: the cap that
                                            Mason sits under and the 12/08 big rider
                                            is five times over)
  135-139 Option D (lean_intent.h), live settings since 2026-12-09:
      Intent forward gain 0..1.5, Intent side gain 0..2.0, Intent yaw gain 0..1.5,
      Intent body frequency 0.3..3.0 Hz, Intent body damping 0.1..1.5.
Option D ignores 97/123/125, so the D gains are shown only on a D build.
"""

import json
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
BUILDS = os.path.join(os.path.dirname(HERE), "pitwall", "builds.json")

MAX_STEP = 0.05  # the most one rep may move a gain (AUTO-TUNE-ROUTINE.md, the search)

# residual: which regression gives the signed residual (reps.residual), or None for
# a gain the search can only tune on wobble (fade, the D body's timing).
GAINS = [
    dict(key="turn", id=125, name="Turn lean compensation", label="Turn", unit="in per m/s²",
         lo=0.0, hi=0.3, default=0.235, start=0.0, step=MAX_STEP, d=False, optional=False,
         move="turn", signal="turn", residual="lat", dbg="t", order=1,
         under="Turns pulse: the turn comes and goes about every 0.6 s while you hold the lean.",
         over="The turn tightens on its own, or keeps going after you sit up.",
         why="Turning throws your upper body to the outside, which reads as leaning out of the turn."),
    dict(key="brake", id=97, name="Braking lean compensation", label="Braking", unit="in per m/s²",
         lo=0.0, hi=3.0, default=0.2, start=0.0, step=MAX_STEP, d=False, optional=False,
         move="brake", signal="speed", residual="brake", dbg="b", order=2,
         under="Stops ease off: the chair slows, then pushes on again while you still lean back.",
         over="The chair brakes by itself: slowing down reads as more back lean.",
         why="Stopping throws your upper body forward, which reads as 'go'."),
    dict(key="launch", id=123, name="Launch lean compensation", label="Launch", unit="in per m/s²",
         lo=0.0, hi=1.5, default=0.2, start=0.0, step=MAX_STEP, d=False, optional=False,
         move="launch", signal="speed", residual="launch", dbg="l", order=3,
         under="Take-offs surge and sag while you hold the lean.",
         over="The chair keeps speeding up past what your lean asks for.",
         why="Speeding up leaves your upper body behind, which reads as 'slow down'."),
    dict(key="fade", id=98, name="Braking turn fade", label="Brake turn fade", unit="",
         lo=0.0, hi=0.9, default=0.0, start=0.0, step=MAX_STEP, d=False, optional=True,
         move="brake", signal="turn", residual=None, dbg="bf", order=4,
         under="The chair swings left and right during a hard stop.",
         over="Steering feels dead while you stop (it can only take turn away: no runaway).",
         why="A sideways wobble in a hard stop steers the chair."),
    dict(key="d_side", id=136, name="Intent side gain", label="D: side", unit="in per m/s²",
         lo=0.0, hi=2.0, default=0.35, start=0.0, step=MAX_STEP, d=True, optional=False,
         move="turn", signal="turn", residual="lat", dbg="isg", order=11,
         under="Turns pulse while you hold the lean.",
         over="The turn tightens on its own, or keeps going after you sit up.",
         why="Option D's model of how far turning throws your body sideways."),
    dict(key="d_fwd", id=135, name="Intent forward gain", label="D: forward", unit="in per m/s²",
         lo=0.0, hi=1.5, default=0.30, start=0.0, step=MAX_STEP, d=True, optional=False,
         move="brake", signal="speed", residual="brake", dbg="ifg", order=12,
         under="Stops ease off and take-offs surge.",
         over="The chair brakes by itself or keeps speeding up.",
         why="Option D's model of how far speeding up and stopping throw your body fore-aft."),
    dict(key="d_yaw", id=137, name="Intent yaw gain", label="D: yaw (spins)", unit="in per rad/s",
         lo=0.0, hi=1.5, default=0.34, start=0.0, step=MAX_STEP, d=True, optional=False,
         move="spin", signal="turn", residual="yaw", dbg="iyg", order=13,
         under="A spin throws you left, then right, just after it starts.",
         over="A spin keeps itself going, or stops late.",
         why="Option D's model of how a change in spin rate twists your body."),
    dict(key="d_hz", id=138, name="Intent body frequency", label="D: body frequency", unit="Hz",
         lo=0.3, hi=3.0, default=0.8, start=0.8, step=0.1, d=True, optional=True,
         move="turn", signal="turn", residual=None, dbg="ihz", order=14,
         under="(timing) The rocking you feel peaks later than the chair corrects for it.",
         over="(timing) The correction arrives late, after your body has swung back.",
         why="How quickly your body swings back after a jolt, in Option D's model. Tuned on wobble only."),
    dict(key="d_damp", id=139, name="Intent body damping", label="D: body damping", unit="",
         lo=0.1, hi=1.5, default=0.5, start=0.5, step=MAX_STEP, d=True, optional=True,
         move="turn", signal="turn", residual=None, dbg="iz", order=15,
         under="(timing) The rocking rings on for several swings.",
         over="(timing) The chair feels sluggish to settle.",
         why="How quickly your body stops swinging, in Option D's model. Tuned on wobble only."),
]
BY_KEY = {g["key"]: g for g in GAINS}
BY_NAME = {g["name"]: g for g in GAINS}
BY_DBG = {g["dbg"]: g for g in GAINS}

# Reach (92-95) is read from DBG SET for display only; it has its own calibration.
REACH = {"rf": "reach forward", "rb": "reach back", "rl": "reach left", "rr": "reach right"}


def gain(key):
    return BY_KEY[key]


def visible(d_build):
    """The gains to offer for a build: the D gains on a D build, the others otherwise
    (D ignores 97/123/125). d_build None (unknown) shows the non-D ones."""
    return [g for g in sorted(GAINS, key=lambda g: g["order"]) if g["d"] == bool(d_build)]


def clamp(g, value):
    return max(g["lo"], min(g["hi"], value))


# ---------------------------------------------------------------- what is in force
SET_LINE = re.compile(r"DBG SET (\d+)((?: \w+=\S+)+)")


def parse_set_line(text):
    """'DBG SET <ms> why=.. b=.. bf=.. l=.. t=.. ... d=0|1' -> dict, or None.
    Returns {"ms":, "why":, "d": bool|None, "values": {setting name: float}, "reach": {...}}."""
    m = SET_LINE.search(text)
    if not m:
        return None
    fields = dict(kv.split("=", 1) for kv in m.group(2).split())
    out = dict(ms=int(m.group(1)), why=fields.get("why"), d=None, values={}, reach={})
    if fields.get("d") in ("0", "1"):
        out["d"] = fields["d"] == "1"
    for k, v in fields.items():
        try:
            f = float(v)
        except ValueError:
            continue
        if f != f:
            continue
        if k in BY_DBG:
            out["values"][BY_DBG[k]["name"]] = f
        elif k in REACH:
            out["reach"][REACH[k]] = f
    return out


def builds():
    try:
        with open(BUILDS, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return []


def d_build_for_stamp(stamp, library=None):
    """True/False when the stamp is a library build (a 'D' in its name means Option D
    is on), None when the stamp is unknown."""
    if not stamp:
        return None
    for b in library if library is not None else builds():
        if b.get("stamp") == stamp:
            return "D" in b.get("name", "").split("+") or b.get("name", "").startswith("D")
    return None


def defaults():
    """The firmware defaults (what a chair with an empty tuning store starts with)."""
    return {g["name"]: g["default"] for g in GAINS}
