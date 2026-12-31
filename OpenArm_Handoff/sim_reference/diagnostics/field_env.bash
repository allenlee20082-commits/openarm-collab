# Source in each field terminal. Sets shell variables only.
cd /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference || return 1
source /opt/ros/jazzy/setup.bash || return 1
source /home/openarm/openarm_ws/install/setup.bash || return 1
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_LOCALHOST_ONLY
export PYTHONDONTWRITEBYTECODE=1
