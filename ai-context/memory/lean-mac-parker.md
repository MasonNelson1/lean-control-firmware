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

December 10 clue for the first check with Parker

See notes/claude-sessions/2026-12-10-main-abb01f2a.md lines 894–923. The session
reports six neutral calibration refusals with front-right R raw 380–381 (empty
400, cutoff <382) at 17:59–18:01. Rider unconfirmed. The chat called Parker
the latest rider, but Mason clarified that many people rode that day, including
him several times. No independent rider tag was shown for these events.
Treat this as a possible failure mode only, never as Parker's baseline or a
diagnosis. Label fresh captures by rider and time, including empty seat.
Mason reports similar body weights and that he drove right
afterward without changes. Do not infer body weight from the counts. Check plate
contact, preload, wiring and four raw readings empty and seated before tuning.
Mason thinks his slot is 1. Verify and back up first, inspect 2 before using it
for Parker, confirm DBG EVT profile slot=2 before calibration. Reach persists per
profile, loadTuning restores shared settings. Do not assume a knob turn succeeded.
