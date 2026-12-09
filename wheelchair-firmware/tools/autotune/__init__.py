"""Auto-tuning of the rider's lean compensation (docs/AUTO-TUNE-ROUTINE.md).

Stdlib only: Pit Wall imports it. The pieces:

    gains.py     the gains that can be tuned, as data (setting id, name, limits, move)
    reps.py      finding the isolating move (a rep) in the data, and scoring it
    search.py    the step rule: start low, step <= 0.05, halve on a sign flip, stop
                 inside the noise floor, roll back on worse/runaway, report a cap
    profiles.py  rider profiles with a history of every previous set
    engine.py    a live tuning session, fed line by line (what Pit Wall runs)
    fits.py      the 12/08 study's fits: sit-still (REMOTE run) and arx turn
    remote.py    the "chair drives, rider sits still" script and its guarded sender
    sim.py       a small chair + rider for the tests: held leans with a known body

The same code reads live Bluetooth lines and SD logs: both go through
lean_comp_fit.read_tap (tools/lean_comp_fit.py), which turns tap-format lines
into 50 ms tracks of CoP, wheel speed, acceleration and yaw.
"""
