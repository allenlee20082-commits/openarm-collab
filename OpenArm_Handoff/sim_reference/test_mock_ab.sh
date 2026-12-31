#!/bin/bash
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source ~/openarm_ws/install/setup.bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
export ROS_HOME=$(mktemp -d)
echo "$ROS_HOME"
cat >"$ROS_HOME/dds.xml" <<EOF
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"><participant profile_name="private" is_default_profile="true"><rtps><port><portBase>31000</portBase></port></rtps></participant></profiles>
EOF
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROS_HOME/dds.xml" FASTDDS_DEFAULT_PROFILES_FILE="$ROS_HOME/dds.xml"
python3 - <<'PY'
import rclpy
rclpy.init()
n=rclpy.create_node('mock_preflight')
import time
time.sleep(2)
if any(n.count_publishers(t) for t in ['/joint_states','/robot_description']) or len(n.get_node_names())!=1:
    raise SystemExit(str(n.get_node_names()))
PY
env --default-signal=INT ros2 launch ./arm_only_bringup.launch.py hardware:=mock update_rate:=100 >"$ROS_HOME/launch.txt" 2>&1 &
launch_pid=$!
trap 'kill -INT "$launch_pid" 2>/dev/null || true; if [[ -n "$ik_pid" ]]; then kill -TERM "$ik_pid" 2>/dev/null || true; fi; wait || true' EXIT
sleep 5
python3 -u ik_control_node.py --mode mock >"$ROS_HOME/ik.txt" 2>&1 &
ik_pid=$!
wait_for_line() {
  for i in {1..150}; do
    if [[ $(grep -c "^$1" "$ROS_HOME/ik.txt") -ge $2 ]]; then return; fi
    kill -0 "$ik_pid" || break
    sleep .1
  done
  tail "$ROS_HOME/launch.txt"
  cat "$ROS_HOME/ik.txt"
  exit 1
}
wait_for_line Ready 1
timeout 10 ros2 param get --no-daemon --spin-time 3 /controller_manager update_rate | grep -E 'value is: 100$' 
timeout 10 ros2 topic pub --once /ik/right/target std_msgs/msg/Float64MultiArray '{data: [0.01, -0.1525, 0.266, 0.0, 0.0, 0.0]}'
wait_for_line PASS 1
timeout 10 ros2 topic pub --once /ik/right/target std_msgs/msg/Float64MultiArray '{data: [0.02, -0.1525, 0.271, 0.0, 0.0, 0.0]}'
wait_for_line PASS 2
cat "$ROS_HOME/ik.txt"
