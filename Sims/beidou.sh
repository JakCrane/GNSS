#!/usr/bin/env bash
# BeiDou check: logs everything the board prints (log_board.py, into Sims/runs/<time>_beidou/)
# and shows only the BeiDou events as they happen - above all when a BeiDou satellite is
# used in the position fix. Keeps the laptop awake. Ctrl-C stops it all.
#     ./beidou.sh [port]          (default /dev/ttyACM0)
#     python3 beidou_watch.py Sims/runs/<run>/log.txt --once     (the same, on a finished log)
set -uo pipefail
cd "$(dirname "$0")"
OUT="runs/$(date +%Y%m%d_%H%M%S)_beidou"
mkdir -p "$OUT"
PIDS=()
cleanup() {
    trap - EXIT INT TERM
    kill "${PIDS[@]}" 2>/dev/null
    wait "${PIDS[@]}" 2>/dev/null
    echo; echo "log saved in Sims/$OUT"
}
trap cleanup EXIT
trap 'exit 130' INT TERM
# keep the laptop awake while this runs (lid closed included)
if command -v systemd-inhibit >/dev/null; then
    systemd-inhibit --what=sleep:idle:handle-lid-switch --why="GNSS BeiDou test" sleep infinity >/dev/null 2>&1 &
    PIDS+=($!)
fi
python3 log_board.py "$@" --out "$OUT" > "$OUT/logger.txt" 2>&1 &
PIDS+=($!)
sleep 1
if ! kill -0 "${PIDS[-1]}" 2>/dev/null; then cat "$OUT/logger.txt"; exit 1; fi
python3 beidou_watch.py "$OUT/log.txt"
