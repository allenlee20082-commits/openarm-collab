#!/usr/bin/env bash
# Run only in a disposable network and shared-memory namespace.
set -eo pipefail
script=$(realpath -- "${BASH_SOURCE[0]}")
cd -- "$(dirname -- "$script")/.."
if [[ "${1:-}" != --isolated ]]; then
    admin=false
    if [[ "${1:-}" == --sudo-isolation ]]; then
        admin=true
        shift
    fi
    [[ $# == 1 && -f "$1" && -r "$1" ]] || {
        printf '%s\n' 'Usage: bash diagnostics/play_mock_path.sh [--sudo-isolation] trajectory.csv' >&2
        exit 2
    }
    trajectory=$(realpath -e -- "$1")
    original_net=$(readlink /proc/self/ns/net)
    original_shm=$(stat -c %d /dev/shm)
    args=("$script" --isolated "$trajectory" "$original_net" "$original_shm")
    if "$admin"; then
        # Run only namespace setup as root. Drop privileges before loading any workspace code.
        [[ $EUID != 0 ]] || { printf '%s\n' '請用一般帳號執行本腳本。' >&2; exit 2; }
        exec sudo -- /usr/bin/unshare --net --ipc --mount --propagation private -- /bin/bash -ec '
            /usr/sbin/ip link set lo up
            /usr/bin/mount -t tmpfs -o mode=1777,nosuid,nodev tmpfs /dev/shm
            account=$1
            shift
            exec /usr/sbin/runuser -u "$account" -- /bin/bash "$@"
        ' openarm-mock-namespace "$(id -un)" "${args[@]}"
    fi
    if ! command -v bwrap >/dev/null; then
        printf '%s\n' '找不到 Bubblewrap。可由具 sudo 權限的操作員加上 --sudo-isolation。' >&2
        exit 1
    fi
    exec bwrap --unshare-net --unshare-ipc --ro-bind / / --bind /tmp /tmp \
        --dev /dev --tmpfs /dev/shm -- /bin/bash "${args[@]}"
fi
[[ $# == 4 && $(readlink /proc/self/ns/net) != "$3" && $(stat -c %d /dev/shm) != "$4" \
    && $(awk -F: 'NR > 2 {gsub(/ /,"",$1); print $1}' /proc/net/dev) == lo ]] || {
    printf '%s\n' 'STOP Mock 需要只有 lo 的獨立網路和獨立共享記憶體。' >&2
    exit 1
}
source /opt/ros/jazzy/setup.bash
source /home/openarm/openarm_ws/install/setup.bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export PYTHONDONTWRITEBYTECODE=1
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE

run=$(mktemp -d /tmp/openarm-mock-path.XXXXXX)
export ROS_HOME="$run/ros_home"
printf 'Mock 紀錄 %s\n' "$run"
launch_pid= recorder_pid=
finish() {
    if [[ -n "$recorder_pid" ]]; then
        kill -TERM "$recorder_pid" 2>/dev/null || true
        wait "$recorder_pid" || true
    fi
    if [[ -n "$launch_pid" ]]; then
        kill -INT "$launch_pid" 2>/dev/null || true
        wait "$launch_pid" || true
    fi
}
trap finish EXIT
trap 'exit 130' INT TERM
env --default-signal=INT ros2 launch ./arm_only_bringup.launch.py hardware:=mock update_rate:=100 > "$run/launch.log" 2>&1 &
launch_pid=$!
python3 -B motion_recorder.py --mode mock --no-plot --output "$run/ros" > "$run/recorder.log" 2>&1 &
recorder_pid=$!
for ((attempt=0; attempt<150; attempt++)); do
    if grep -q 'Recording: both arms detected' "$run/recorder.log"; then break; fi
    if ! kill -0 "$launch_pid" "$recorder_pid" 2>/dev/null; then break; fi
    sleep .1
done
if ! grep -q 'Recording: both arms detected' "$run/recorder.log"; then
    printf 'STOP Mock 或錄製器未就緒，請看 %s\n' "$run" >&2
    exit 1
fi
python3 -B diagnostics/play_mock_path.py "$2"
