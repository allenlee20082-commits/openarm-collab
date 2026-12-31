"""Read-only right controller reference, output and feedback. No action client."""
import time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from control_msgs.msg import JointTrajectoryControllerState
from check_kinematics import model, rotation_error


def main():
    robot = model()
    samples = []
    rclpy.init(args=[])
    node = rclpy.create_node('inspect_right_hold')
    topic = '/right_joint_trajectory_controller/controller_state'

    def receive(msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if not 0 <= node.get_clock().now().nanoseconds - stamp < 300000000:
            return
        if samples and samples[-1][0] >= stamp:
            return
        indices = [msg.joint_names.index(j) for j in robot.names['right']]
        points = [np.array(p.positions)[indices] if len(p.positions)==7 else np.full(7,np.nan)
                  for p in (msg.reference,msg.feedback,msg.output)]
        samples.append((stamp,*points))

    try:
        node.create_subscription(JointTrajectoryControllerState,topic,receive,qos_profile_sensor_data)
        end = time.monotonic()+8
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.1)
            if samples and samples[-1][0]-samples[0][0]>=3e9:
                break
        if len(samples)<2 or node.count_publishers(topic)!=1 or samples[-1][0]-samples[0][0]<3e9:
            raise SystemExit('Insufficient data or unexpected publisher count')
        ref,actual,output = np.array([s[1:] for s in samples]).transpose(1,0,2)
        if not np.isfinite([ref,actual]).all():
            raise SystemExit('Invalid controller state')
        print('samples',len(samples),'max interval ms',max(np.diff([s[0] for s in samples]))/1e6)
        for label,q in [('reference',ref),('feedback',actual),('output',output),('feedback-reference',actual-ref)]:
            print(label,'deg',np.rad2deg(q[-1]).round(4),'span deg',np.rad2deg(np.ptp(q,axis=0)).round(4))
        errors = []
        for target,q in zip(ref,actual):
            p,R,_ = robot.fk('right',q)
            t,T,_ = robot.fk('right',target)
            errors.append([np.max(np.abs(np.rad2deg(q-target))),1000*np.linalg.norm(p-t),np.rad2deg(np.linalg.norm(rotation_error(R,T)))])
        print('Reference XYZ m',t,'feedback XYZ m',p)
        print('min/max [joint deg, position mm, rotation deg]',np.min(errors,axis=0),np.max(errors,axis=0))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
