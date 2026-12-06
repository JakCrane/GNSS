#!/usr/bin/env bash
# Galileo IF-filter test: 5 min 2.5 MHz -> 2 min 4.2 MHz -> 2 min 2.5 MHz, logging NMEA,
# then a summary + plot. Keeps the laptop awake.   ./galileo.sh [port] [--no-show]
set -euo pipefail
cd "$(dirname "$0")"
if command -v systemd-inhibit >/dev/null; then
    exec systemd-inhibit --what=sleep:idle:handle-lid-switch --why="GNSS Galileo test" python3 galileo_test.py "$@"
else
    exec python3 galileo_test.py "$@"
fi
