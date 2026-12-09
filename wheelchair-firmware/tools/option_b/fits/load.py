"""Loader for the Option B fits (docs/tuning-options/OPTION-B-torque.md).

Reads the decoded SD CSVs (tools/sd_decode.py output). The SD folder is
logs/sd of this checkout, or LEAN_SD if set (a worktree has no logs/sd:
point it at the main clone's). Standard library only (Windows Python has no numpy).
Run from this folder:  python -X utf8 fit.py [LEAN0018 ...]
"""
import csv
import os

SD = os.environ.get("LEAN_SD") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "logs", "sd")


def load(name):
    rows = []
    with open(os.path.join(SD, name + ".csv"), newline="") as f:
        for r in csv.DictReader(f):
            d = {}
            for k, v in r.items():
                if k == "mode":
                    d[k] = v
                    continue
                try:
                    d[k] = float(v)
                except (TypeError, ValueError):
                    d[k] = float("nan")
            rows.append(d)
    return rows
