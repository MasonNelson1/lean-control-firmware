# Tuning the chair from Linux

Every command runs from `wheelchair-firmware/`. The tools use `.venv/bin/python`,
which `linux_setup.sh` builds from the distro's `/usr/bin/python3`. Pythons from uv or pyenv
can't open Bluetooth sockets, so don't use them for the tap. Debian/Ubuntu commands are shown.
On other distros, swap in your own package manager.

## 1. Clone and set up (once)

```bash
git clone https://github.com/MasonNelson1/lean-control-firmware.git
cd lean-control-firmware/wheelchair-firmware
bash tools/linux_setup.sh            # uv, PlatformIO, .venv with pyserial; lists the sudo steps still needed
bash tools/linux_setup.sh --sudo     # same, and it runs those sudo steps (udev rule, dialout, bluez)
```

You can run it again at any time. If it added you to `dialout`, log out and back in.
Doing it by hand means the Teensy udev rule (`sudo cp tools/00-teensy.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger`, then replug)
plus `sudo apt install bluez g++`.

## 2. Doctor

```bash
.venv/bin/python tools/doctor.py               # PASS/WARN/FAIL per check, and a fix line for each problem. Exits 1 on any FAIL
.venv/bin/python tools/doctor.py --build       # also runs `pio run`. The first run downloads the Teensy toolchain (minutes)
.venv/bin/python tools/doctor.py --tests       # also runs the native C++ and tools tests
.venv/bin/python tools/doctor.py --usb         # FAIL (not WARN) if no Teensy is on USB
.venv/bin/python tools/doctor.py --bt          # opens the Bluetooth link and waits for telemetry (chair on)
```

Before working on the chair, every line should read PASS except `Teensy on USB`, which only matters while flashing.

## 3. Pair the HC-06 (once)

The chair's Bluetooth module is a **classic** SPP module named `LEANReciever`, MAC `98:DA:60:0A:41:3C`, PIN `8976`.
It can also show up as a BLE entry. That one has no serial channel, so don't use it.

```bash
bash tools/bt_pair.sh                      # chair battery on. Scans, pairs with PIN 8976, trusts. Ends with PAIRED or FAIL
bash tools/bt_pair.sh 98:DA:60:0A:41:3C    # skip the name lookup
```

If the script fails, pair by hand. Run `bluetoothctl`, then `power on`, `agent KeyboardOnly`, `default-agent`,
`scan on` (wait for LEANReciever), `scan off`, `pair 98:DA:60:0A:41:3C` (type `8976` when it asks), `trust 98:DA:60:0A:41:3C`, `quit`.
**Never run `bluetoothctl connect`**: the tools open the link themselves, and the HC-06 only accepts **one connection at a time**.

## 4. Build and flash (USB)

Power the chair **off** (battery switch or e-stop) and plug USB into the Teensy. USB powers the Teensy by itself.

```bash
.venv/bin/python tools/flash.py      # pulls the SD card logs first, builds, uploads (3 tries), checks the chair's reported stamp
                                     # last line: FLASH OK / FLASH FAILED / FLASH UNCONFIRMED. Exit 0 only on OK
pio run                              # just build
pio run -t upload                    # just upload (the first try after plugging in often fails; run it again)
```

If `pio` isn't on PATH, use `~/.local/bin/pio` (uv or pipx installs) or `~/.platformio/penv/bin/pio`. flash.py finds it on its own.

Every `flash.py` run adds a line to `logs/flash.log`. If upload fails with a permission or "waiting for device" error,
the udev rule is missing (doctor will say so). `tools/flash_target.json` is Charles's file and isn't in git. Without it,
flash.py builds this checkout.

## 5. Start the tap (Bluetooth telemetry, in the background)

Chair battery on. Only one program can hold the HC-06, and the tap is that program. Everything else goes through it.

```bash
mkdir -p logs/live
nohup .venv/bin/python tools/chair_tap.py > logs/live/tap.out 2>&1 &   # finds LEANReciever via bluetoothctl
tail -n 5 logs/live/tap.out          # "TAP link up on bt:98:DA:..." then "N lines, M skipped" every 10 s
pkill -f "[c]hair_tap.py"            # stop it (the brackets keep pkill from matching your own shell)
```

Data lands in `logs/live/current.csv`, a copy of the newest `logs/live/<date>-<time>.csv` with one line per telemetry row
or firmware message, prefixed by the laptop's time. The tap reconnects by itself after an e-stop or power cycle.
It also serves `ws://127.0.0.1:8766`, which the settings tools below talk through.
Other ways to connect: `--bt 98:DA:60:0A:41:3C` (explicit MAC), or `sudo rfcomm bind 0 98:DA:60:0A:41:3C 1` and then `--port /dev/rfcomm0`.

## 6. Read the data

```bash
.venv/bin/python tools/chair_status.py                 # the last 30 s on one screen: ALERTS, link, firmware, mode, VESCs, regen
.venv/bin/python tools/chair_status.py --last 120
.venv/bin/python tools/chair_status.py --since 19:28:00 --until 19:29:10
.venv/bin/python tools/chair_watch.py                  # follows current.csv: one line per real event (faults, mode changes, link drops)
.venv/bin/python tools/chair_sql.py --schema           # tables and columns
.venv/bin/python tools/chair_sql.py --trend 5          # 5-second buckets of the main signals
.venv/bin/python tools/chair_sql.py "SELECT host_time, speed, turn, leftActualRPM, rightActualRPM FROM t ORDER BY s DESC LIMIT 20"
.venv/bin/python tools/get_data.py 6                   # what share of the last 6 minutes arrived (starts the tap if needed)
```

## 7. Change settings over Bluetooth

The tap has to be running, and the chair must be in **DISARM**. Outside DISARM the firmware refuses with exit code 3.

```bash
.venv/bin/python tools/chair_config.py list                   # id, group, name, value, default, limits, units
.venv/bin/python tools/chair_config.py get "turn reach"       # case-insensitive substring, or the id
.venv/bin/python tools/chair_config.py set "braking current" -20 "max rpm" 3000   # RAM only. Prints old -> new as the chair acks it
.venv/bin/python tools/chair_config.py save                   # persist to EEPROM
.venv/bin/python tools/chair_config.py revert                 # throw away unsaved RAM changes
.venv/bin/python tools/vesc_set.py show                       # VESC settings (vesc_set.py set writes VESC flash: read its --help first)
```

## 8. Pull the ride logs

```bash
.venv/bin/python tools/sd_pull.py --list       # USB in, chair in DISARM. Lists what's on the card
.venv/bin/python tools/sd_pull.py              # copies new logs to logs/sd/ and decodes them. Ends: PULL OK: n files, x MB
.venv/bin/python tools/bt_pull.py --last 60    # no card or USB: the last 60 s over Bluetooth through the tap (DISARM)
.venv/bin/python tools/chair_sql.py --file logs/sd/LEAN0007.BIN "SELECT COUNT(*) FROM t"
```

## 9. Tests (no hardware)

```bash
.venv/bin/python tools/run_tests.py native     # C++ firmware tests with g++ (cached, parallel)
.venv/bin/python tools/run_tests.py tools      # laptop tools tests
./run-tests.sh native                          # the same native tests, uncached
```

`run_tests.py` with no argument also runs the dashboard suites, which need node and a debugViewer venv.
