# Mason's Mac, 2026-12-15

Offline preparation only. No live pairing, USB upload, or Parker baseline yet.
Run from wheelchair-firmware with .venv/bin/python. Use tools/run_tests.py on Mac
for Clang, exact float regression checks and viewer dependencies. Historical replay
of the three known December 8 stamps requires git commit 31ca12c in local history.

For the agent at the chair

1. Check for an existing tap or mac_capture process. Only one receiver client and
   one writer to logs/live/current.csv. Pair LEANReciever in macOS Bluetooth if needed.
2. Try .venv/bin/python tools/doctor.py --bt then .venv/bin/python tools/chair_tap.py
   if the named serial port works. Keep the tap running and read logs/live/current.csv.
3. If no port appears or it fails, stop the tap and run .venv/bin/python tools/mac_capture.py.
   In Chrome choose Connect receiver and select LEANReciever. This uses Web Serial SPP,
   reads only, and writes current.csv plus a timestamped Chrome CSV. Reconnect after
   power cycling. No 8766 bridge on this path. Inspect fresh data directly, including
   DBG BOOT, BATT, SET, TUNE, CORNER and EVT. Browser timestamps are receipt times.
4. Check stamp against src/build_stamp.h and follow AGENTS.md before any ride or flash.
   Neither Bluetooth path has been tested on the physical chair yet.
