"""Rider profiles: each rider's compensation values, with every previous set kept.

The seed is tools/pitwall/riders.json (tracked: Mason's and Brian's hand-tuned
values). The working copy lives next to the Pit Wall history
(logs/pitwall/riders.json, or $PITWALL_HOME/riders.json), so a test run never
touches the real one and the tracked seed is never rewritten by a session.

    {"riders": {"Mason": {"current": {"values": {"Turn lean compensation": 0.235, ...},
                                       "at": "2026-12-05T13:36", "how": "hand-tuned on the court",
                                       "note": "..."},
                          "history": [ older sets, newest last ]}}}

Values are keyed by the setting's display name (what tools/chair_config.py matches),
so one profile can hold both the 97/123/125 values and Option D's.
"""

import copy
import datetime as dt
import json
import os
import threading

HERE = os.path.dirname(os.path.abspath(__file__))
SEED = os.path.join(os.path.dirname(HERE), "pitwall", "riders.json")
HISTORY_KEEP = 50


def _now():
    return dt.datetime.now().isoformat(timespec="seconds")


class Profiles:
    def __init__(self, path, seed=SEED):
        self.path = path
        self.lock = threading.RLock()
        self.data = None
        self.seed = seed
        self.load()

    def load(self):
        with self.lock:
            for p in (self.path, self.seed):
                try:
                    with open(p, encoding="utf-8") as f:
                        self.data = json.load(f)
                    break
                except (OSError, ValueError):
                    continue
            if not isinstance(self.data, dict) or "riders" not in self.data:
                self.data = {"riders": {}}
            return self.data

    def _write(self):
        os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8", newline="\n") as f:
            json.dump(self.data, f, indent=1, ensure_ascii=False)
            f.write("\n")
        os.replace(tmp, self.path)

    def names(self):
        return sorted(self.data["riders"])

    def get(self, rider):
        r = self.data["riders"].get(rider)
        return copy.deepcopy(r) if r else None

    def current(self, rider):
        r = self.data["riders"].get(rider)
        return dict(r["current"]["values"]) if r and r.get("current") else {}

    def save(self, rider, values, how, note=""):
        """Make `values` (merged over the rider's current set) the rider's current set;
        the old current goes on the history. Returns the new current set."""
        with self.lock:
            r = self.data["riders"].setdefault(rider, {"current": None, "history": []})
            merged = dict(r["current"]["values"]) if r.get("current") else {}
            merged.update({k: round(float(v), 4) for k, v in values.items()})
            if r.get("current"):
                r["history"].append(r["current"])
                r["history"] = r["history"][-HISTORY_KEEP:]
            r["current"] = dict(values=merged, at=_now(), how=how, note=note)
            self._write()
            return copy.deepcopy(r["current"])

    def revert(self, rider):
        """Put the previous set back as current. The replaced set is kept under
        "reverted" (so nothing is lost, and a second revert goes one further back).
        Returns the new current, or None when there is nothing to go back to."""
        with self.lock:
            r = self.data["riders"].get(rider)
            if not r or not r.get("history"):
                return None
            prev = r["history"].pop()
            gone = dict(r["current"])
            gone["note"] = (gone.get("note", "") + " (reverted " + _now() + ")").strip()
            r.setdefault("reverted", []).append(gone)
            restored = dict(prev)
            restored["at"] = _now()
            restored["how"] = "revert to the set of " + prev.get("at", "?") + ": " + prev.get("how", "")
            r["current"] = restored
            self._write()
            return copy.deepcopy(r["current"])

    def diff(self, rider, in_force, names=None):
        """[(name, profile value, in-force value)] where they differ by more than 0.002.
        names limits the comparison (e.g. only the gains the running build uses)."""
        cur = self.current(rider)
        out = []
        for name, v in cur.items():
            if names is not None and name not in names:
                continue
            f = in_force.get(name)
            if f is None or abs(f - v) > 0.002:
                out.append((name, v, f))
        return out
