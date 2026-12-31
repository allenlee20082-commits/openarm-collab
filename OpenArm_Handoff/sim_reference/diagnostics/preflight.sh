#!/bin/bash
# Read-only checks only. No controller activation, goals, topic publications, or SocketCAN.
set -eo pipefail
cd "$(dirname "$0")/.."
source diagnostics/field_env.bash
mkdir -p diagnostics/field
file="diagnostics/field/preflight_$(date +%Y%m%d_%H%M%S_%N).log"
exec > >(tee "$file") 2>&1
echo "Preflight log: $file"
python3 diagnostics/inspect_runtime.py || echo "Mapping unconfirmed (exit $?). See above."
ip -details -statistics link show type can
timeout 10 ros2 node list --no-daemon --spin-time 3 || echo "Node query failed (exit $?). State unknown."
pgrep -af 'ros2_control_node|ik_control_node.py|arm_only_bringup.launch.py' || echo "No visible matching processes"
df -h .
echo "Physical arm assignment requires on-site identification. No motion authorized."
