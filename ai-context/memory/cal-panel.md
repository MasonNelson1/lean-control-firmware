# CAL panel, 2026-12-16
Mason reported the old success and failure blinks were hard to distinguish. From fc1a1375 tap for neutral, hold four seconds for reach. Two long flashes indicate success. Three groups of three rapid flashes mean rejection or unconfirmed save. USB boot verified, physical feedback awaits testing.

Update a23cf67f supersedes the failure pattern. Mason missed the short pulses. A 200 ms gap now precedes five seconds at 2 Hz across all four LEDs in DISARM with brake released, CAL alone in LEAN or braking DISARM. Success unchanged. USB verified. On this Mac the last two PlatformIO uploads failed writing after reboot. With the board still in HalfKay, direct teensy_loader_cli --mcu=TEENSY41 -v .pio/build/teensy41/firmware.hex succeeded. Verify boot stamp every time.
