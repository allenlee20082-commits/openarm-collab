"""Official OpenArm model and RViz config, with IK replacing the slider node."""
import os
import sys
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    if os.environ.get("ROS_DOMAIN_ID") != "77":
        raise RuntimeError("Set ROS_DOMAIN_ID=77 for isolated visualization.")
    here = Path(__file__).resolve().parent
    urdf = here / "openarm_v20_bimanual.urdf"
    config = Path(get_package_share_directory("openarm_description")) / "rviz" / "bimanual.rviz"
    if not config.is_file():
        raise FileNotFoundError(config)
    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            parameters=[{"robot_description":ParameterValue(urdf.read_text(),value_type=str)}],
            remappings=[("joint_states","/ik_joint_states")],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d",str(config)],
            output="screen",
        ),
        ExecuteProcess(
            cmd=[sys.executable,str(here/"ik_node.py")],
            cwd=str(here),
            output="screen",
        ),
    ])
