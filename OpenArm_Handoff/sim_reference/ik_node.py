"""ROS 2 bridge for the revised check_kinematics.py; visualization only."""
import math
import os
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from check_kinematics import model, rpy, rotation_error

class IKNode(Node):
    def __init__(self):
        super().__init__("ik_node")
        self.robot = model()
        self.side = "right"
        self.q = self.robot.seed(self.side)
        self.pub = self.create_publisher(JointState, "/ik_joint_states", 10)
        self.sub = self.create_subscription(
            Float64MultiArray, "/ik/right/target", self.on_target, 10
        )
        self.timer = self.create_timer(0.05, self.publish_state)
        p,R,_ = self.robot.fk(self.side,self.q)
        pitch = math.atan2(-R[2,0], math.hypot(R[0,0],R[1,0]))
        if abs(math.cos(pitch)) > 1e-8:
            roll = math.atan2(R[2,1],R[2,2])
            yaw = math.atan2(R[1,0],R[0,0])
        else:
            roll = 0.0
            yaw = math.atan2(-R[0,1],R[1,1])
        pose = np.r_[p, np.rad2deg([roll,pitch,yaw])]
        self.get_logger().info(
            "Ready: J7 child frame = " + self.robot.tips[self.side] +
            "; initial XYZ (m), RPY (deg): " +
            str([round(float(x),8) for x in pose]) +
            ". Send six values to /ik/right/target."
        )

    def publish_state(self):
        values = self.robot.visual_state(self.side,self.q)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(values)
        msg.position = list(values.values())
        self.pub.publish(msg)

    def on_target(self,msg):
        target = np.asarray(msg.data,dtype=float)
        if target.shape != (6,) or not np.isfinite(target).all():
            self.get_logger().error("Expected 6 finite numbers: X,Y,Z in meters; roll,pitch,yaw in degrees.")
            return
        p_goal = target[:3]
        R_goal = rpy(np.deg2rad(target[3:]))
        q = self.robot.solve(self.side,p_goal,R_goal,self.q)
        if q is None:
            self.get_logger().warning("IK did not converge. Previous pose retained.")
            return
        p,R,_ = self.robot.fk(self.side,q)
        self.q = q
        self.get_logger().info(
            f"IK (deg): {np.round(np.rad2deg(q),4).tolist()}; "
            f"position error: {1000*np.linalg.norm(p-p_goal):.6f} mm; "
            f"orientation error: {np.rad2deg(np.linalg.norm(rotation_error(R,R_goal))):.6f} deg"
        )

def main():
    if os.environ.get("ROS_DOMAIN_ID") != "77":
        raise SystemExit("Set ROS_DOMAIN_ID=77 for isolated visualization.")
    rclpy.init()
    node = None
    try:
        node = IKNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
