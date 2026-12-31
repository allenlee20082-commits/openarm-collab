"""OpenArm v2 bimanual, right arm only. Default: read-only preview.
No MoveIt; no automatic collision checking. For a locally supervised bench test.
"""
import argparse
import math
import os
import time
import tempfile
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import ListHardwareComponents, ListControllers
from check_kinematics import model, Robot, rpy, rotation_error

NAMES = [f'openarm_right_joint{i}' for i in range(1,8)]
LEFT = [f'openarm_left_joint{i}' for i in range(1,8)]
CTRL = 'right_joint_trajectory_controller'
ACTION = '/' + CTRL + '/follow_joint_trajectory'
TARGETS = {'A': np.array([.01,-.1525,.266]), 'B': np.array([.02,-.1525,.271])}
SPEED = .025  # peak requested joint speed, rad/s, not a measured safety limit
MAX_STEP = math.radians(25)
NEAR_ZERO = math.radians(3)

class Test(Node):
    def __init__(self):
        super().__init__('ik_real_test')
        self.robot = model()
        self.q = self.left = self.stamp = None
        self.received = 0.0
        self.description = None
        self.test_goal_handle = None
        self.pending_goal = None
        self.create_subscription(JointState,'/joint_states',self.state,qos_profile_sensor_data)
        self.create_subscription(String,'/robot_description',self.desc,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
        self.hw = self.create_client(ListHardwareComponents,'/controller_manager/list_hardware_components')
        self.ctrl = self.create_client(ListControllers,'/controller_manager/list_controllers')
        self.action = ActionClient(self,FollowJointTrajectory,ACTION)
    def state(self,m):
        if len(m.name)!=len(m.position) or len(set(m.name))!=len(m.name): return
        v=dict(zip(m.name,m.position))
        if any(n not in v for n in NAMES+LEFT): return
        q=np.array([v[n] for n in NAMES+LEFT])
        stamp=(m.header.stamp.sec,m.header.stamp.nanosec)
        if not np.isfinite(q).all() or stamp==(0,0) or (self.stamp is not None and stamp<=self.stamp): return
        self.q,self.left=q[:7],q[7:]
        self.stamp=stamp
        self.received=time.monotonic()
    def desc(self,m): self.description=m.data
    def wait(self,pred,seconds):
        end=time.monotonic()+seconds
        while rclpy.ok() and time.monotonic()<end:
            if pred(): return
            rclpy.spin_once(self,timeout_sec=.04)
        if not pred(): raise RuntimeError('Timed out waiting for ROS data/service')
    def fresh(self):
        if self.q is None or time.monotonic()-self.received>.3: raise RuntimeError('Joint feedback stale')
        return self.q.copy()
    def call(self,client,request):
        if not client.wait_for_service(timeout_sec=3): raise RuntimeError('Controller manager service unavailable')
        f=client.call_async(request)
        self.wait(f.done,3)
        if f.result() is None: raise RuntimeError('Empty service reply')
        return f.result()
    def verify(self,execute=False):
        self.wait(lambda:self.description is not None and self.q is not None,8)
        old=self.stamp
        self.wait(lambda:self.stamp!=old,2)
        if any(self.count_publishers(t)!=1 for t in ['/joint_states','/robot_description']): raise RuntimeError('Duplicate or missing state/description publisher')
        cs=self.call(self.hw,ListHardwareComponents.Request()).component
        if {c.name for c in cs}!={'openarm_right_hardware_interface','openarm_left_hardware_interface'} or any(c.plugin_name!='openarm_hardware/OpenArmHW' or c.state.label!='active' for c in cs): raise RuntimeError('Expected exactly two active OpenArmHW components')
        for side,names in [('right',NAMES),('left',LEFT)]:
            c=next(x for x in cs if x.name==f'openarm_{side}_hardware_interface')
            if not all(any(i.name==n+'/position' and i.is_available and i.is_claimed for i in c.command_interfaces) for n in names): raise RuntimeError('Arm position interfaces not active/claimed')
        ctrls=self.call(self.ctrl,ListControllers.Request()).controller
        rc=[c for c in ctrls if c.name==CTRL and c.state=='active' and c.type=='joint_trajectory_controller/JointTrajectoryController']
        if len(rc)!=1 or set(rc[0].claimed_interfaces)!={n+'/position' for n in NAMES}: raise RuntimeError('Unexpected right controller configuration')
        root=ET.fromstring(self.description)
        plugins=[(p.text or '').strip() for p in root.findall('ros2_control/hardware/plugin')]
        if plugins!=['openarm_hardware/OpenArmHW']*2: raise RuntimeError('Live URDF is not dual real hardware')
        for h in root.findall('ros2_control'):
            params={p.get('name'):(p.text or '').strip() for p in h.findall('hardware/param')}
            side='right' if 'right' in h.get('name','') else 'left'
            if params.get('can_interface')!=('can0' if side=='right' else 'can1') or params.get('can_fd','').lower() not in ('false','0'): raise RuntimeError('Expected right can0, left can1, classic CAN (verify wiring)')
        # Do not command the known mismatched gripper configuration.
        extras=[i.name for c in cs for i in c.command_interfaces if i.name.split('/')[0] not in NAMES+LEFT]
        if extras:
            print('WARNING: configured non-arm interfaces:', extras,flush=True)
            if execute: raise RuntimeError('No physical grippers: configure verified arm-only hardware first. No motion sent.')
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'live.urdf'; path.write_text(self.description); live=Robot(path)
        a,b=self.robot.chains['right'],live.chains['right']
        if len(a)!=len(b) or self.robot.names['right']!=live.names['right'] or self.robot.tips['right']!=live.tips['right'] or not np.allclose(self.robot.limits['right'],live.limits['right'],atol=1e-9,rtol=0): raise RuntimeError('Local/live IK model mismatch; verify same base and J7 TCP')
        for x,y in zip(a,b):
            for u,v in zip(x,y):
                if (u is None)!=(v is None) or (u is not None and not np.allclose(u,v,atol=1e-9,rtol=0)): raise RuntimeError('Local/live IK geometry differs')
        if not self.action.server_is_ready(): raise RuntimeError('Trajectory action unavailable')
        return self.fresh()
    def calc(self,q,label):
        if label=='J1':
            out=q.copy(); out[0]+=math.radians(1); return out
        out=self.robot.solve('right',TARGETS[label],np.eye(3),q)
        if out is None: raise RuntimeError(f'{label}: IK did not converge')
        p,R,_=self.robot.fk('right',out)
        if np.linalg.norm(p-TARGETS[label])>1e-5 or np.linalg.norm(rotation_error(R,np.eye(3)))>1e-4: raise RuntimeError('IK residual too large')
        return out
    def plan(self,start,q):
        lo,hi=self.robot.limits['right'].T
        if not np.isfinite(q).all() or np.any(start<lo) or np.any(start>hi) or np.any(q<lo) or np.any(q>hi): raise RuntimeError('Joint limit violation')
        delta=float(np.max(np.abs(q-start)))
        if delta>MAX_STEP: raise RuntimeError('Motion exceeds 25 deg maximum step')
        sec=max(8.,1.5*delta/SPEED)
        return sec
    def cancel(self):
        if self.test_goal_handle is None and self.pending_goal is not None:
            try:
                self.wait(self.pending_goal.done,2)
                h=self.pending_goal.result()
                if h is not None and h.accepted: self.test_goal_handle=h
            except Exception: print('Goal acceptance uncertain. Use physical E-stop if unsafe.')
        if self.test_goal_handle is not None:
            try:
                f=self.test_goal_handle.cancel_goal_async(); self.wait(f.done,2)
                print('Cancellation requested. Use physical E-stop if needed; cancellation is not guaranteed stop.')
            except Exception: print('Could not confirm cancellation. Use physical E-stop if unsafe.')
    def move(self,label):
        start=self.verify(True); left=self.left.copy(); q=self.calc(start,label); sec=self.plan(start,q)
        print(f'{label}: current deg={np.round(np.rad2deg(start),3)} target deg={np.round(np.rad2deg(q),3)} duration={sec:.1f}s',flush=True)
        if input(f'Local operator: verify swept area, mounting, calibration, E-stop and single command source. Type MOVE {label}: ')!=f'MOVE {label}': raise RuntimeError('Operator declined')
        now=self.verify(True)
        if np.max(np.abs(now-start))>math.radians(.3) or np.max(np.abs(self.left-left))>math.radians(.3): raise RuntimeError('Pose changed while waiting; recalculate')
        # Recompute from the latest measured starting pose.
        start=now; left=self.left.copy(); updated=self.calc(start,label)
        if np.max(np.abs(updated-q))>math.radians(.3): raise RuntimeError('IK changed after operator approval; restart preview')
        q=updated; sec=self.plan(start,q)
        goal=FollowJointTrajectory.Goal(); goal.trajectory.joint_names=NAMES
        count=math.ceil(sec/.02)
        for k in range(count+1):
            u=k/count; point=JointTrajectoryPoint(); point.positions=(start+(q-start)*(3*u*u-2*u*u*u)).tolist(); point.time_from_start=Duration(seconds=sec*u).to_msg(); goal.trajectory.points.append(point)
        self.test_goal_handle=None
        f=self.action.send_goal_async(goal)
        self.pending_goal=f
        self.wait(f.done,4)
        self.test_goal_handle=f.result()
        self.pending_goal=None
        if self.test_goal_handle is None or not self.test_goal_handle.accepted: raise RuntimeError('Goal rejected')
        result=self.test_goal_handle.get_result_async(); end=time.monotonic()+sec+5
        while not result.done():
            rclpy.spin_once(self,timeout_sec=.04); actual=self.fresh()
            # Detect large excursions, NOT safety-rated or collision detection.
            if np.any(actual<np.minimum(start,q)-math.radians(3)) or np.any(actual>np.maximum(start,q)+math.radians(3)) or np.max(np.abs(self.left-left))>math.radians(2): raise RuntimeError('Unexpected arm motion')
            if time.monotonic()>end or not rclpy.ok(): raise RuntimeError('Trajectory timed out/interrupted')
        reply=result.result()
        if reply is None or reply.status!=GoalStatus.STATUS_SUCCEEDED or reply.result.error_code!=FollowJointTrajectory.Result.SUCCESSFUL: raise RuntimeError('Controller did not report success')
        self.test_goal_handle=None
        old=self.stamp; self.wait(lambda:self.stamp!=old,2); actual=self.fresh()
        error=np.max(np.abs(q-actual)); p,R,_=self.robot.fk('right',actual)
        print(f'{label}: measured joint deg {np.round(np.rad2deg(actual),3)}, max joint error {math.degrees(error):.3f} deg; FK XYZ {np.round(p,6)} m')
        if label in TARGETS:
            pe=np.linalg.norm(p-TARGETS[label]); re=math.degrees(np.linalg.norm(rotation_error(R,np.eye(3))))
            print(f'{label}: FK position error {1000*pe:.3f} mm, orientation error {re:.3f} deg')
            if pe>.005 or re>2: raise RuntimeError('Final FK error exceeds first-test threshold')
        if error>math.radians(1): raise RuntimeError('Final joint error exceeds 1 deg')

def main():
    parser=argparse.ArgumentParser(description=__doc__); parser.add_argument('--execute',action='store_true'); args=parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='78': raise SystemExit('Use ROS_DOMAIN_ID=78 for all real nodes')
    rclpy.init(); n=None
    try:
        n=Test(); q=n.verify(False)
        print('Current right deg:',np.round(np.rad2deg(q),3),'left deg:',np.round(np.rad2deg(n.left),3))
        print('Tip:',n.robot.tips['right'],'current FK:',n.robot.fk('right',q)[0])
        if np.max(np.abs(np.r_[q,n.left]))>NEAR_ZERO: raise RuntimeError('First test requires both measured arms within 3 deg of calibrated zero; do not command home blindly')
        for label in ['J1','A','B']:
            out=n.calc(q,label); sec=n.plan(q,out); print(f'PREVIEW {label}: {np.round(np.rad2deg(out),3)} deg, {sec:.1f}s'); q=out
        if not args.execute: print('Read-only preview complete. No goal was sent.'); return
        n.verify(True)
        for label in ['J1','A','B']: n.move(label)
        print('Completed J1, A and B. No automatic home motion.')
    except (Exception,KeyboardInterrupt) as e:
        if n is not None: n.cancel()
        print('STOP:',e,'Do not retry until investigated. For uncertain/unexpected motion use physical E-stop.')
        raise SystemExit(1)
    finally:
        if n is not None: n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
