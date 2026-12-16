#!/bin/zsh
cd "$(dirname "$0")" || exit 1
echo "Keep this window open during the session. Press Control-C when finished."
exec .venv/bin/python tools/mac_capture.py
