#!/bin/bash
# Starts two passive observers only, no command API. Uses separate new folders.
set -eo pipefail
cd "$(dirname "$0")/.."
[[ "${ROS_DOMAIN_ID:-}" == 78 && "${ROS_AUTOMATIC_DISCOVERY_RANGE:-}" == LOCALHOST ]] || { echo 'Need domain 78 localhost';exit 2; }
case "$1" in
    hold|hold_alt|tcp) seconds=30 ;;
    A|J4plus|J4minus|A50|Aspline|gain|gravity) seconds=150 ;;
    *) echo 'Usage: bash diagnostics/record_pair.sh {hold|hold_alt|tcp|A|J4plus|J4minus|A50|Aspline|gain|gravity}';exit 2 ;;
esac
dir="diagnostics/field/$(date +%Y%m%d_%H%M%S_%N)_$1"
mkdir -p "$dir"
echo "Run: $dir"
python3 -u diagnostics/socket_trace.py --output "$dir/wire" --seconds "$((seconds+4))" >"$dir/wire.log" 2>&1 &
wp=$!
rp=''
stop_observers(){
    kill -TERM "$wp" 2>/dev/null || true
    if [[ -n "$rp" ]]; then kill -TERM "$rp" 2>/dev/null || true; fi
    wait || true
}
trap stop_observers EXIT
trap 'exit 130' INT TERM
sleep 1
kill -0 "$wp" || { cat "$dir/wire.log";exit 3; }
python3 -u motion_recorder.py --mode real --output "$dir/ros" --seconds "$seconds" --no-plot >"$dir/ros.log" 2>&1 &
rp=$!
ready=no
while kill -0 "$rp" 2>/dev/null; do
    kill -0 "$wp" 2>/dev/null || { cat "$dir/wire.log"; echo 'Wire capture stopped early';exit 3; }
    if [[ "$ready" == no ]] && grep -q 'Recording: both arms detected' "$dir/ros.log" && grep -q 'all TX and RX IDs seen' "$dir/wire.log"; then
        echo "ROS streams detected. Wire TX/RX IDs seen. $seconds s total. This does not verify wiring."
        ready=yes
    fi
    sleep 1
done
wait "$rp" || { cat "$dir/ros.log";exit 4; }
rp=''
wait "$wp" || { cat "$dir/wire.log";exit 5; }
trap - EXIT INT TERM
cat "$dir/ros.log" "$dir/wire.log"
echo "Run directory: $dir"
