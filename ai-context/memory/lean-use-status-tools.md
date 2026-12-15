---
name: lean-use-status-tools
description: "During chair sessions read state through the digest/watch tools (chair_status.py, chair_watch.py, *_report.py), not by grepping the raw tap log"
metadata:
  node_type: memory
  type: feedback
  originSessionId: bd780485-9401-4ce1-88d8-c5c7f12b3f58
  modified: 2026-12-02T02:34:13.098Z
---

Charles (2026-12-01): "I'm not sure it's wisest for you to be reading the log directly". He wants scripts over the log that cover everything and are easy for Claude to read and act on live.

**Why:** grepping raw lines was slow and error-prone (a mis-parsed awk, merged and clipped lines), and a raw-line Monitor flooded the thread.

**How to apply:**
- Get state with `python -X utf8 tools\chair_status.py --last N` (alerts first).
- Background-watch with `tools\chair_watch.py` (aggregated events) as the Monitor command.
- Analyse with `brake_report`, `lowspeed_report`, `drag_asym` and `bench_report`.
- Only drop to `chair_sql` or raw lines when a tool lacks something, then add that to the tool rather than repeating the grep.

Related: [[quiet-on-monitor-events]], [[lean-see-all-data]].
