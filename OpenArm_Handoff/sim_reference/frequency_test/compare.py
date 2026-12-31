"""Mock-only benchmark, called via run_mock.sh inside an isolated ROS 2 environment."""
import csv
from pathlib import Path
import os
import subprocess
from argparse import Namespace
import numpy as np
import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from std_msgs.msg import Float64MultiArray
from ik_control_node import IKControlNode
from arm_checks import require, ARMS

if os.environ.get('ROS_DOMAIN_ID')!='77' or Path(__file__).parent != Path(os.environ['ROS_HOME']):
    raise SystemExit('Run via run_mock.sh')
outdir=Path(os.environ['RESULT_DIR'])
with open('motion_logs/20261222_232637_630020_real/controller.csv') as log:
    initial={}
    for row in csv.DictReader(log):
        if row['side']=='right':
            initial[int(row['joint'])]=float(row['feedback_deg'])
        if len(initial)==7: break
seed=np.deg2rad([initial[i] for i in range(1,8)])
rclpy.init(args=[])
node=IKControlNode(Namespace(mode='mock',execute=False,duration=17.600250833614254))
rows=[]
def record(m):
    order=[m.joint_names.index(n) for n in ARMS['right']]
    if len(m.output.positions)==7:
        rows.append((m.header.stamp.sec*10**9+m.header.stamp.nanosec,
                     *np.rad2deg(m.output.positions)[order],*np.rad2deg(m.feedback.positions)[order]))
try:
    node.verify()
    node.create_subscription(JointTrajectoryControllerState,'/right_joint_trajectory_controller/controller_state',record,500)
    node.create_subscription(Float64MultiArray,'/ik/right/target',node.on_target,1)
    for rate in (50,100,75,200):
        require(not node.real and node.count_subscribers('/ik/right/target')==1,'Expected only mock IK')
        node.mock_hz=50
        node.execute(seed,node.verify(),duration=6.)
        require(np.max(abs(node.current()-seed))<1e-7,'Incorrect start pose')
        node.mock_hz=rate
        print('Start mock A',rate,flush=True)
        node.pending=None
        subprocess.run(['ros2','topic','pub','--once','/ik/right/target','std_msgs/msg/Float64MultiArray',
                        '{data: [0.010, -0.1525, 0.266, 0.0, 0.0, 0.0]}'],check=True,timeout=12)
        node.wait(lambda:node.pending is not None,3)
        require(np.array_equal(node.pending,[.01,-.1525,.266,0.,0.,0.]),'Unexpected pose')
        node.busy=True
        rows.clear()
        node.run_target(node.pending)
        node.busy=False
        with (outdir/f'mock_{rate}.csv').open('x') as f:
            w=csv.writer(f)
            w.writerow(['stamp_ns']+[f'{k}_J{j}_deg' for k in ('out','feedback') for j in range(1,8)])
            w.writerows(rows)
        print('Samples',rate,len(rows),flush=True)
finally:
    node.destroy_node()
    rclpy.try_shutdown()
