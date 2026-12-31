"""First OpenArm ROS 2 Control test: right arm, guarded real and mock."""
import os
import time
import math
import sys
import secrets
import select
from motion_checks import CanGuard, StableWindow
from xml.etree import ElementTree as ET
import argparse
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
from check_kinematics import model
from arm_checks import ARMS, PLUGINS, require, validate

SIDE = "right"
ACTION = "/right_joint_trajectory_controller/follow_joint_trajectory"
NAMES = [f"openarm_right_joint{i}" for i in range(1, 8)]
MAX_STEP_RAD = math.radians(25)


class TrajectoryClient(Node):
    def __init__(self, name="trajectory_client", mode="mock", execute=False):
        require(mode in PLUGINS and os.getenv("ROS_DOMAIN_ID")==("77" if mode=="mock" else "78"),
                "Require mock domain 77 or real domain 78")
        super().__init__(name)
        self.mode = mode
        self.real = mode=="real"
        self.preview = self.real and not execute
        self.used = False
        self.can_guard = None
        self.robot = model()
        self.q = self.left = self.description = None
        self.stamp = 0
        self.busy = False
        self.goal_handle = self.pending_goal = None
        self.ctrl = self.create_client(ListControllers, "/controller_manager/list_controllers")
        self.create_subscription(JointState, "/joint_states", self.on_state, qos_profile_sensor_data)
        self.create_subscription(String, "/robot_description", self.on_description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.action = None if self.preview else ActionClient(self, FollowJointTrajectory, ACTION)
        self.hardware = self.create_client(ListHardwareComponents, "/controller_manager/list_hardware_components")


    def start_monitor(self):
        if self.real:
            self.can_guard = CanGuard()
            self.can_guard.start()

    def monitor(self):
        if self.real:
            require(self.can_guard is not None, "CAN guard required")
            self.can_guard.assert_healthy()

    def settle(self, start, goal, left, *, accept=None):
        window = StableWindow()
        after = self.get_clock().now().nanoseconds
        deadline = time.monotonic()+3
        while time.monotonic()<deadline and rclpy.ok():
            previous = self.stamp
            rclpy.spin_once(self,timeout_sec=.02)
            actual = self.current()
            if self.stamp<=max(previous,after):
                continue
            self.check_excursion(actual,start,goal,left)
            if accept is not None and not accept(actual, goal):
                window.samples.clear()
                continue
            if window.add(self.stamp,np.r_[actual,self.left]):
                self.settled = np.array([q[:7] for _,q in window.samples])
                return actual
        if accept is not None:
            raise RuntimeError('Waypoint did not hold within tolerance for 0.5 s within the 3 s deadline')
        raise RuntimeError("No stable 0.5 s feedback window within 3 s")

    def check_excursion(self,actual,start,goal,left):
        require(np.all(actual>=np.minimum(start,goal)-math.radians(3))
                and np.all(actual<=np.maximum(start,goal)+math.radians(3))
                and np.max(np.abs(self.left-left))<=math.radians(2), "Unexpected motion")

    def on_state(self, msg):
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        require(stamp > 0 and len(msg.name)==len(msg.position)==14
                and set(msg.name)==set(NAMES+ARMS['left']), "Invalid joint feedback")
        if stamp <= self.stamp:
            return
        values = dict(zip(msg.name,msg.position))
        for side,names in ARMS.items():
            q = np.array([values[n] for n in names])
            lo,hi = self.robot.limits[side].T
            require(np.isfinite(q).all() and np.all(q>=lo) and np.all(q<=hi),
                    f"{side} feedback outside limits: {q}")
            if side==SIDE:
                self.q = q
            else:
                self.left = q
        self.stamp = stamp
        self.received = time.monotonic()

    def on_description(self,msg):
        require(self.description in (None,msg.data), "Description changed")
        self.description = msg.data

    def source_id(self):
        sources = self.get_publishers_info_by_topic('/joint_states')
        require(len(sources)==1, "Ambiguous feedback")
        return bytes(sources[0].endpoint_gid).hex()

    def current(self):
        age = (self.get_clock().now().nanoseconds-self.stamp)*1e-9
        require(self.q is not None and 0<=age<=.3 and time.monotonic()-self.received<=.3,
                "Stale joint feedback")
        self.monitor()
        return self.q.copy()

    def wait(self,pred,seconds):
        end=time.monotonic()+seconds
        while rclpy.ok() and time.monotonic()<end:
            if pred(): return
            rclpy.spin_once(self,timeout_sec=.04)
        if not pred(): raise RuntimeError('Timed out waiting for ROS data/service')
    def call(self,client,request):
        if not client.wait_for_service(timeout_sec=3): raise RuntimeError('Controller manager service unavailable')
        f=client.call_async(request)
        self.wait(f.done,3)
        if f.result() is None: raise RuntimeError('Empty service reply')
        return f.result()

    def verify(self):
        self.wait(lambda: self.description is not None and self.q is not None, 8)
        validate(ET.fromstring(self.description),self.mode)
        components = self.call(self.hardware,ListHardwareComponents.Request()).component
        controllers = self.call(self.ctrl,ListControllers.Request()).controller
        require(len(components)==2 and len(controllers)==3, "Expected two systems and three controllers")
        require(any(c.name=='joint_state_broadcaster' and c.state=='active' for c in controllers),
                "Missing broadcaster")
        for side,names in ARMS.items():
            hw = next((c for c in components if c.name==f'openarm_{side}_hardware_interface'),None)
            require(hw and hw.plugin_name==PLUGINS[self.mode] and hw.state.label=='active',
                    f"Unexpected {side} hardware")
            positions = {n+'/position' for n in names}
            require({i.name for i in hw.command_interfaces if i.is_available and i.is_claimed}==positions
                    and all(i.name.split('/')[0] in names for i in [*hw.command_interfaces,*hw.state_interfaces]),
                    f"Unexpected {side} interfaces")
            require(any(c.name==side+'_joint_trajectory_controller' and c.state=='active'
                        and c.type=='joint_trajectory_controller/JointTrajectoryController'
                        and set(c.claimed_interfaces)==positions for c in controllers), "Unexpected JTC")
        if self.action:
            require(self.action.wait_for_server(timeout_sec=3), "Missing trajectory action")
        for topic in ('/joint_states','/robot_description'):
            require(self.count_publishers(topic)==1, f"Expected one publisher for {topic}")
        old = max(self.stamp,self.get_clock().now().nanoseconds)
        self.wait(lambda:self.stamp>old,2)
        return self.current()

    def pose_values(self):
        q = self.current()
        p, R, _ = self.robot.fk(SIDE, q)
        pitch = math.atan2(-R[2,0], math.hypot(R[0,0],R[1,0]))
        if abs(math.cos(pitch)) > 1e-8:
            roll = math.atan2(R[2,1],R[2,2])
            yaw = math.atan2(R[1,0],R[0,0])
        else:
            roll = 0.0
            yaw = math.atan2(-R[0,1],R[1,1])
        return np.r_[p, np.rad2deg([roll,pitch,yaw])]

    def plan(self,start,q,duration=None):
        lo,hi = self.robot.limits[SIDE].T
        if q.shape != (7,) or not np.isfinite(q).all():
            raise ValueError("Expected seven finite target angles in radians.")
        if np.any(start<lo-1e-6) or np.any(start>hi+1e-6) or np.any(q<lo) or np.any(q>hi):
            raise ValueError("Current or target joint angle violates URDF limits.")
        delta = float(np.max(np.abs(q-start)))
        if delta > MAX_STEP_RAD:
            raise ValueError("Single test step exceeds 25 degrees; choose a closer target.")
        # Zero endpoint velocities give cubic interpolation with peak speed 1.5*dq/T.
        minimum_seconds = max(8. if self.real else 5., 1.5*delta/(.025 if self.real else .08))
        seconds = minimum_seconds if duration is None else float(duration)
        if not math.isfinite(seconds) or seconds < minimum_seconds or seconds > 60:
            raise ValueError(f"Requested duration must be between {minimum_seconds:.2f} and 60 seconds for this test.")
        return seconds

    def execute(self, goal_q, seed, duration=None, solve=None, *, settle_accept=None,
                read_command_start=None, before_send=None):
        require(not self.preview and not self.used, "Execution disabled")
        q = np.asarray(goal_q,dtype=float)
        seconds = self.plan(seed,q,duration)
        left = self.left.copy()
        if self.real:
            source = self.source_id()
            self.used = True
            require(sys.stdin.isatty() and solve is not None, "Local terminal and IK required")
            code = 'MOVE '+secrets.token_hex(3)
            print(f"Check both arms, swept volume, calibration, sole command source and E-stop. Type {code}: ",end="",flush=True)
            deadline = time.monotonic()+60
            while not select.select([sys.stdin],[],[],0)[0]:
                require(time.monotonic()<deadline and rclpy.ok(), "Confirmation timed out")
                rclpy.spin_once(self,timeout_sec=.02)
                now = self.current()
                require(np.max(np.abs(np.r_[now-seed,self.left-left]))<=math.radians(.3),
                        "Arms moved during confirmation")
            answer = input()
            require(answer==code, "Declined")
        start = self.verify()
        require(np.max(np.abs(np.r_[start-seed,self.left-left]))<=math.radians(.3), "Arms moved during review")
        left = self.left.copy()
        if self.real:
            require(source==self.source_id(), "Feedback source changed")
            updated = solve(start)
            require(np.max(np.abs(updated-q))<=math.radians(.3), "IK changed after approval")
            q = updated
            seconds = self.plan(start,q,duration)
        # A diagnostic can preserve the controller's held command at goal handoff.
        # Feedback remains the start used for excursion and freshness checks.
        command_start = start
        if read_command_start is not None:
            command_start = read_command_start()
            seconds = self.plan(command_start, q, seconds)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = NAMES
        # 每 10 ms 建立一個軌跡點（100 Hz）
        n = math.ceil(seconds / 0.01)

        for i in range(n + 1):
            s = i / n

            # 三次平滑插值
            u = 3*s**2 - 2*s**3

            angles = command_start + u * (q - command_start)

            velocity = (6*s - 6*s**2) * (q - command_start) / seconds

            point = JointTrajectoryPoint()
            point.positions = angles.tolist()
            point.velocities = velocity.tolist()
            point.time_from_start = Duration(
                seconds=seconds*s
            ).to_msg()

            goal.trajectory.points.append(point)

        self.get_logger().info(f"Sending right arm target (deg): {np.round(np.rad2deg(q),4).tolist()}, time={seconds:.2f}s")
        before = self.get_clock().now().nanoseconds
        self.wait(lambda:self.stamp>before,1)
        require(np.max(np.abs(np.r_[self.current()-start,self.left-left]))<=math.radians(.3), "Stale start")
        if self.real:
            require(source==self.source_id(), "Feedback source changed")
        if read_command_start is not None:
            require(np.array_equal(command_start, read_command_start()), "Held command changed")
        if before_send is not None:
            before_send()
        try:
            self.pending_goal = self.action.send_goal_async(goal)
            self.wait(lambda: self.current() is not None and self.pending_goal.done(),4)
            self.goal_handle = self.pending_goal.result()
            self.pending_goal = None
            require(self.goal_handle and self.goal_handle.accepted, "Goal rejected")
            result = self.goal_handle.get_result_async()
            end = time.monotonic()+seconds+5
            while not result.done():
                require(rclpy.ok() and time.monotonic()<end, "Action timeout or shutdown")
                rclpy.spin_once(self,timeout_sec=.04)
                actual = self.current()
                self.check_excursion(actual,start,q,left)
            reply = result.result()
            require(reply and reply.status==GoalStatus.STATUS_SUCCEEDED
                    and reply.result.error_code==FollowJointTrajectory.Result.SUCCESSFUL, "Action failed")
            self.goal_handle = None
        except BaseException:
            self.cancel()
            raise
        actual = self.settle(start,q,left,accept=settle_accept)
        print("Measured deg",np.rad2deg(actual),"joint error deg",np.rad2deg(actual-q))
        print("Max joint error deg",np.max(np.abs(np.rad2deg(actual-q))))
        return actual,q

    def cancel(self):
        if self.goal_handle is None and self.pending_goal is not None:
            try:
                self.wait(self.pending_goal.done,2)
                h=self.pending_goal.result()
                if h is not None and h.accepted: self.goal_handle=h
            except Exception: print('Goal acceptance uncertain. Use physical E-stop if unsafe.')
        if self.goal_handle is not None and self.goal_handle.accepted:
            try:
                f=self.goal_handle.cancel_goal_async(); self.wait(f.done,2)
                require(f.result() and f.result().goals_canceling, "Cancel rejected")
                print('Cancellation requested. Use physical E-stop if needed; cancellation is not guaranteed stop.')
            except Exception: print('Could not confirm cancellation. Use physical E-stop if unsafe.')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--test",action="store_true",help="Move J1 by 2 degrees from current mock feedback.")
    mode.add_argument("--home",action="store_true",help="Move to nominal zero joint angles clipped to official URDF limits.")
    mode.add_argument("--pose",action="store_true",help="Read current right-arm joints and FK pose; no movement.")
    parser.add_argument("--duration",type=float,default=None,help="Requested motion duration in seconds, subject to test limits.")
    args = parser.parse_args()
    rclpy.init()
    node=None
    try:
        node=TrajectoryClient()
        node.verify()
        q=node.current()
        if args.pose:
            pose=node.pose_values()
            print("Right-arm current joint angles (deg):",np.round(np.rad2deg(q),5).tolist())
            print("J7 child frame:",node.robot.tips[SIDE])
            print("XYZ (m), RPY (deg):",np.round(pose,8).tolist())
            return
        if args.home:
            goal=node.robot.seed(SIDE)
        else:
            goal=q.copy()
            lo,hi=node.robot.limits[SIDE].T
            step=math.radians(2)
            goal[0] += step if q[0]+step<=hi[0] else -step
        actual,goal=node.execute(goal,seed=q,duration=args.duration)
        require(np.max(np.abs(actual-goal))<=math.radians(1),"Joint error >1 deg")
    except (RuntimeError,ValueError) as exc:
        print(f"Test stopped: {exc}")
        raise SystemExit(1)
    except KeyboardInterrupt:
        if node is not None and node.goal_handle is not None:
            node.goal_handle.cancel_goal_async()
    finally:
        if node is not None: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == "__main__":
    main()
