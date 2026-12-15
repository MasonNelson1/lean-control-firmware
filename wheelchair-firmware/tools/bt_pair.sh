#!/usr/bin/env bash
# Pair this Linux laptop with the chair's HC-06 over classic Bluetooth, once.
#   bash tools/bt_pair.sh                  # scan for "LEANReciever", pair with PIN 8976, trust it
#   bash tools/bt_pair.sh 98:DA:60:0A:41:3C  # a known MAC, no name lookup
# Chair battery on (the HC-06's LED blinks fast while nobody is connected).
# Never `bluetoothctl connect` it afterwards: the tools open the serial channel
# themselves, and the HC-06 takes one connection at a time.
set -u
NAME=LEANReciever
PIN=8976
KNOWN=98:DA:60:0A:41:3C

command -v bluetoothctl >/dev/null || { echo "FAIL: bluetoothctl missing. Fix: sudo apt install bluez"; exit 1; }
if ! timeout 5 bluetoothctl show >/dev/null 2>&1; then
    echo "FAIL: no Bluetooth controller (or bluetoothd not running). Fix: sudo systemctl enable --now bluetooth; rfkill unblock bluetooth"
    exit 1
fi
bluetoothctl power on >/dev/null

find_mac() {  # the classic entry named $NAME (the module may also show a BLE one)
    local macs
    macs=$(bluetoothctl devices 2>/dev/null | awk -v n="$NAME" '$1=="Device" && $3==n {print toupper($2)}')
    if echo "$macs" | grep -qx "$KNOWN"; then echo "$KNOWN"; return; fi
    for m in $macs; do bluetoothctl info "$m" | grep -q "Class:" && { echo "$m"; return; }; done
    echo "$macs" | head -n1
}

mac=${1:-}
if [ -z "$mac" ]; then
    mac=$(find_mac)
    if [ -z "$mac" ]; then
        echo "Scanning 20 s for $NAME (chair battery on)..."
        bluetoothctl --timeout 20 scan on >/dev/null 2>&1
        mac=$(find_mac)
    fi
fi
[ -n "$mac" ] || { echo "FAIL: $NAME not seen. Chair on and within a few metres? Then run again, or pass the MAC ($KNOWN on this chair)."; exit 1; }
echo "HC-06: $mac"

if bluetoothctl info "$mac" | grep -q "Paired: yes"; then
    echo "Already paired."
else
    echo "Pairing with PIN $PIN..."
    # bluetoothctl reads the commands, and the PIN when its agent asks, from this pipe.
    {
        echo "agent KeyboardOnly"; echo "default-agent"; sleep 1
        echo "pair $mac"; sleep 6
        echo "$PIN"; sleep 5
        echo "quit"
    } | bluetoothctl >/tmp/lean-bt-pair.log 2>&1
fi
bluetoothctl trust "$mac" >/dev/null 2>&1

if bluetoothctl info "$mac" | grep -q "Paired: yes"; then
    echo "PAIRED: $mac (trusted). Next: .venv/bin/python tools/chair_tap.py"
    exit 0
fi
cat <<MSG
FAIL: not paired (log: /tmp/lean-bt-pair.log). Pair by hand, typing $PIN when asked:
    bluetoothctl
    agent KeyboardOnly
    default-agent
    pair $mac
    (Enter PIN code: $PIN)
    trust $mac
    quit
MSG
exit 1
