#!/usr/bin/env bash
# One-time (and safe to re-run) setup of a Linux laptop for the LEAN chair:
# PlatformIO, a Python venv with pyserial, the Teensy udev rule, serial groups, BlueZ.
#
#   bash tools/linux_setup.sh          # installs what needs no root; prints the sudo commands for the rest
#   bash tools/linux_setup.sh --sudo   # also runs those sudo commands (sudo asks for the password)
#
# Then: python3 tools/doctor.py
# Nothing is run with sudo unless you pass --sudo.
set -u
cd "$(dirname "$0")/.." || exit 1     # wheelchair-firmware/
USE_SUDO=0; [ "${1:-}" = "--sudo" ] && USE_SUDO=1
todo=()     # root commands still to run
ok()   { printf '  ok    %s\n' "$*"; }
did()  { printf '  done  %s\n' "$*"; }
need() { printf '  TODO  %s\n' "$*"; }
root() {    # root() "why" cmd...: run with sudo if --sudo, else remember it
    local why=$1; shift
    if [ "$(id -u)" = 0 ]; then "$@" && did "$why"; return; fi
    if [ $USE_SUDO = 1 ]; then echo "  sudo  $*"; sudo "$@" && did "$why" || need "$why (sudo failed)"; return; fi
    need "$why"; todo+=("sudo $*")
}
have() { command -v "$1" >/dev/null 2>&1; }

echo "== Python"
SYSPY=/usr/bin/python3; [ -x "$SYSPY" ] || SYSPY=$(command -v python3 || true)
if [ -z "$SYSPY" ]; then
    root "install python3" apt-get install -y python3 python3-venv
else
    ok "$SYSPY $("$SYSPY" -c 'import sys; print(sys.version.split()[0])')"
    "$SYSPY" -c 'import socket; socket.AF_BLUETOOTH' 2>/dev/null && ok "it has Bluetooth RFCOMM sockets" \
        || need "$SYSPY has no Bluetooth sockets: install the distro python3, or use --port /dev/rfcomm0 later"
fi

echo "== uv (installs PlatformIO without root)"
export PATH="$HOME/.local/bin:$PATH"
if have uv; then ok "uv $(uv --version | cut -d' ' -f2)"
elif have pipx; then ok "pipx (no uv; using pipx)"
else
    echo "  installing uv into ~/.local/bin (https://astral.sh/uv)"
    if have curl; then curl -LsSf https://astral.sh/uv/install.sh | sh >/dev/null && did "uv"
    elif have wget; then wget -qO- https://astral.sh/uv/install.sh | sh >/dev/null && did "uv"
    else need "uv: install curl first (sudo apt install curl), then re-run"; fi
fi

echo "== Python venv for the tools (.venv, from the distro Python so Bluetooth sockets work)"
if [ -n "$SYSPY" ] && [ ! -x .venv/bin/python ]; then
    if have uv; then uv venv --quiet --python "$SYSPY" .venv && did ".venv"
    else "$SYSPY" -m venv .venv && did ".venv" || need ".venv: sudo apt install python3-venv, then re-run"; fi
fi
if [ -x .venv/bin/python ]; then
    if .venv/bin/python -c 'import serial' 2>/dev/null; then ok "pyserial in .venv"
    elif have uv; then uv pip install --quiet --python .venv/bin/python pyserial && did "pyserial in .venv"
    else .venv/bin/python -m pip install --quiet pyserial && did "pyserial in .venv"; fi
    .venv/bin/python -c 'import socket; socket.AF_BLUETOOTH' 2>/dev/null && ok ".venv has Bluetooth sockets" \
        || need ".venv/bin/python has no Bluetooth sockets: rm -rf .venv and re-run (it must come from /usr/bin/python3)"
fi

echo "== PlatformIO"
PIO=$(command -v pio || command -v platformio || true)
[ -z "$PIO" ] && [ -x "$HOME/.platformio/penv/bin/pio" ] && PIO=$HOME/.platformio/penv/bin/pio
if [ -n "$PIO" ]; then ok "$PIO ($("$PIO" --version 2>/dev/null))"
elif have uv; then uv tool install --quiet platformio && did "platformio (uv tool, ~/.local/bin/pio)"
elif have pipx; then pipx install platformio >/dev/null && did "platformio (pipx, ~/.local/bin/pio)"
else need "platformio: install uv (above) and re-run"; fi
grep -qs '.local/bin' "$HOME/.profile" "$HOME/.bashrc" || need "add ~/.local/bin to PATH: echo 'export PATH=\$HOME/.local/bin:\$PATH' >> ~/.bashrc"

echo "== C++ compiler (native tests)"
if have g++ || have clang++; then ok "$(command -v g++ || command -v clang++)"
else root "g++ for the native tests" apt-get install -y g++; fi

echo "== Teensy udev rule (USB upload without root)"
if grep -qsi '16c0' /etc/udev/rules.d/*.rules /lib/udev/rules.d/*.rules /usr/lib/udev/rules.d/*.rules; then
    ok "a rule for vendor 16c0 is installed ($(grep -lsi 16c0 /etc/udev/rules.d/*.rules /lib/udev/rules.d/*.rules /usr/lib/udev/rules.d/*.rules | head -n1))"
else
    root "Teensy udev rule" cp tools/00-teensy.rules /etc/udev/rules.d/00-teensy.rules
    root "reload udev rules" udevadm control --reload-rules
    root "apply udev rules" udevadm trigger
fi

echo "== Serial groups"
for g in dialout plugdev; do
    getent group "$g" >/dev/null || continue
    if id -nG | tr ' ' '\n' | grep -qx "$g"; then ok "in group $g"
    elif getent group "$g" | cut -d: -f4 | tr ',' '\n' | grep -qx "$USER"; then need "in group $g after you log out and in again"
    else root "add $USER to $g (log out and in afterwards)" usermod -aG "$g" "$USER"; fi
done

echo "== Bluetooth (BlueZ)"
if have bluetoothctl; then ok "bluetoothctl"
else root "BlueZ" apt-get install -y bluez; fi
if have systemctl && ! systemctl is-active --quiet bluetooth 2>/dev/null; then
    root "start bluetoothd" systemctl enable --now bluetooth
else ok "bluetooth service active"; fi

echo
if [ ${#todo[@]} -gt 0 ]; then
    echo "Still to do as root (or re-run with --sudo):"
    printf '    %s\n' "${todo[@]}"
    echo
fi
echo "Next: .venv/bin/python tools/doctor.py   then   bash tools/bt_pair.sh"
