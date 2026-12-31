#!/bin/bash
# This harness has no real-hardware option.
set -e
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source ~/openarm_ws/install/setup.bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_LOCALHOST_ONLY
export ROS_HOME=$(mktemp -d)
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
echo "$ROS_HOME"
cat >"$ROS_HOME/dds.xml" <<EOF
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"><participant profile_name="private" is_default_profile="true"><rtps><port><portBase>32600</portBase></port></rtps></participant></profiles>
EOF
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROS_HOME/dds.xml" FASTDDS_DEFAULT_PROFILES_FILE="$ROS_HOME/dds.xml"
export RESULT_DIR="$PWD/frequency_test/$(date +%Y%m%d_%H%M%S)"
mkdir "$RESULT_DIR"
echo "Results $RESULT_DIR"
cp trajectory_client.py ik_control_node.py check_kinematics.py openarm_v20_bimanual.urdf arm_checks.py check_can_feedback.py motion_checks.py frequency_test/compare.py "$ROS_HOME/"
python3 - <<'PY'
from pathlib import Path
import os,rclpy,time
p = Path(os.environ['ROS_HOME'])/'trajectory_client.py'
s = p.read_text()
key = 'n = math.ceil(seconds / 0.02)'
if s.count(key)!=1: raise SystemExit("Review trajectory implementation first")
p.write_text(s.replace(key,'require(not self.real, "Mock only")\n        n = math.ceil(seconds*self.mock_hz)'))
rclpy.init(args=[])
node=rclpy.create_node('mock_check_empty')
time.sleep(2)
if len(node.get_node_names())!=1 or any(node.count_publishers(k) for k in ('/robot_description','/joint_states')):
    raise SystemExit('Domain in use')
node.destroy_node()
rclpy.shutdown()
PY
env --default-signal=INT ros2 launch ./arm_only_bringup.launch.py hardware:=mock update_rate:=100 >"$RESULT_DIR/launch.log" 2>&1 &
launch_pid=$!
stop_mock() {
    kill -INT "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" || true
}
trap stop_mock EXIT
sleep 5
timeout 10 ros2 param get --no-daemon --spin-time 3 /controller_manager update_rate | grep -E 'value is: 100$'
python3 -u "$ROS_HOME/compare.py"
stop_mock
trap - EXIT
python3 frequency_test/summarize.py "$RESULT_DIR"
cat "$RESULT_DIR/summary.csv"
