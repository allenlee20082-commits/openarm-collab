#!/bin/bash
# No launch, publication, interface set, parameter set, goal or service that changes state.
set -eo pipefail
cd "$(dirname "$0")/.."
[[ "${ROS_DOMAIN_ID:-}" == 78 && "${ROS_AUTOMATIC_DISCOVERY_RANGE:-}" == LOCALHOST ]] || { echo "Need domain 78 localhost"; exit 2; }
dest="diagnostics/field/check_$(date +%Y%m%d_%H%M%S_%N)"
mkdir -p "$dest"
echo "Log directory: $dest"
exec > >(tee "$dest/status.log") 2>&1
ip -details -statistics link show type can
python3 diagnostics/inspect_runtime.py || { echo 'STOP: no verified controller mapping'; exit 2; }
timeout 10 ros2 node list --no-daemon --spin-time 3
timeout 12 ros2 param get --no-daemon --spin-time 3 /controller_manager update_rate
timeout 12 ros2 param get --no-daemon --spin-time 3 /controller_manager enforce_command_limits
timeout 12 ros2 param get --no-daemon --spin-time 3 /right_joint_trajectory_controller interpolation_method
timeout 12 ros2 control list_hardware_components --verbose
timeout 12 ros2 control list_controllers --verbose
timeout 12 ros2 control list_hardware_interfaces
timeout 10 ros2 topic info /joint_states --verbose --no-daemon --spin-time 3
timeout 10 ros2 topic echo /joint_states --once --timeout 5
timeout 10 ros2 action info /right_joint_trajectory_controller/follow_joint_trajectory
python3 check_can_feedback.py
python3 inspect_right_hold.py
ip -details -statistics link show type can
echo "Read-only queries completed. Review output, no motion authorized."
