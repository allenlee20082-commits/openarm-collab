"""Right J7 pose in world, XYZ metres and RPY degrees."""
import argparse
import json
import math
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64MultiArray

from arm_checks import require
from trajectory_client import TrajectoryClient, SIDE
from check_kinematics import rpy, rotation_error

RECEIPT = Path(os.getenv("XDG_RUNTIME_DIR", str(Path.home())))/".openarm_last_success"
WAYPOINT_JOINT_TOLERANCE_DEG = 1.6


class IKControlNode(TrajectoryClient):
    def __init__(self,args):
        super().__init__("ik_control_node", args.mode, args.execute)
        self.duration = args.duration
        self.previous_pass = False
        self.pending = None

    def on_target(self,msg):
        if self.busy or self.pending is not None:
            self.get_logger().warning("Busy, ignoring target")
            return
        target = np.array(msg.data)
        if target.shape!=(6,) or not np.isfinite(target).all():
            self.get_logger().error("Expected six finite values")
            return
        self.pending = target

    def check_start(self,seed, *, allow_waypoint=False):
        both = np.r_[seed,self.left]
        if not self.previous_pass and np.max(np.abs(both))<=math.radians(3):
            return
        reason = "Outside initial 3 deg and no matching verified move within 300 s. Do not force home."
        require(RECEIPT.is_file(), reason)
        prev = json.loads(RECEIPT.read_text())
        require(prev.get("result", "PASS") in (("PASS", "WAYPOINT OK") if allow_waypoint else ("PASS",)), reason)
        require(prev["source"]==self.source_id() and 0<=time.monotonic()-prev["time"]<=300
                and np.max(np.abs(both-prev["positions"]))<=math.radians(.3), reason)

    def run_target(self,target, *, intermediate=False, allow_waypoint=False):
        seed = self.verify()
        p_goal = target[:3]
        R_goal = rpy(np.deg2rad(target[3:]))

        def solve(start):
            q = self.robot.solve(SIDE,p_goal,R_goal,start)
            require(q is not None, "IK failed")
            p,R,_ = self.robot.fk(SIDE,q)
            require(np.linalg.norm(p-p_goal)<=1e-5 and np.linalg.norm(rotation_error(R,R_goal))<=1e-4,
                    "IK residual too large")
            return q

        q = solve(seed)
        seconds = self.plan(seed,q,self.duration)
        print("PREVIEW world -> openarm_right_ee_base_link",target.tolist(),
              "\nRight deg",np.rad2deg(seed),"\nLeft deg",np.rad2deg(self.left),
              "\nIK deg",np.rad2deg(q),"seconds",seconds,flush=True)
        if self.preview:
            return
        if self.real:
            self.check_start(seed, allow_waypoint=allow_waypoint or intermediate)
            source = self.source_id()
            RECEIPT.unlink(missing_ok=True)
            self.previous_pass = False
        if intermediate:
            def waypoint_in_tolerance(actual, goal):
                _, errors = pose_error(self.robot,actual,goal,p_goal,R_goal)
                return within_tolerance(errors, WAYPOINT_JOINT_TOLERANCE_DEG)

            actual,q = self.execute(q,seed,self.duration,solve,settle_accept=waypoint_in_tolerance)
        else:
            actual,q = self.execute(q,seed,self.duration,solve)
        validate_settled(self.robot,self.settled,q,p_goal,R_goal,intermediate=intermediate)
        self.monitor()
        result = "WAYPOINT OK" if intermediate else "PASS"
        if self.real:
            require(source==self.source_id(), "Feedback publisher changed")
            with RECEIPT.open("x") as output:
                json.dump(dict(source=source,time=time.monotonic(),positions=np.r_[actual,self.left].tolist(),result=result),output)
        self.previous_pass = True
        print(result,flush=True)


def pose_error(robot,sample,goal,p_goal,R_goal):
    p,R,_ = robot.fk(SIDE,sample)
    return p, (np.max(np.abs(np.rad2deg(sample-goal))),
               1000*np.linalg.norm(p-p_goal),
               np.rad2deg(np.linalg.norm(rotation_error(R,R_goal))))


def within_tolerance(errors,joint_limit):
    return np.all(np.less_equal(errors, (joint_limit, 5, 2)))


def validate_settled(robot,samples,goal,p_goal,R_goal, *, intermediate=False):
    positions, errors = zip(*(pose_error(robot,sample,goal,p_goal,R_goal) for sample in samples))
    joint,mm,deg = np.max(errors,axis=0)
    p = positions[-1]
    print(f"Settled FK XYZ m {p}, worst joint error {joint:.5f} deg, "
          f"position error {mm:.6f} mm, orientation error {deg:.6f} deg",flush=True)
    joint_limit = WAYPOINT_JOINT_TOLERANCE_DEG if intermediate else 1
    reason = "Waypoint tolerance exceeded" if intermediate else "Final tolerance exceeded"
    require(within_tolerance((joint,mm,deg),joint_limit), reason)


def main():
    parser = argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    parser.add_argument("--mode",choices=["mock","real"],required=True)
    parser.add_argument("--execute",action="store_true")
    parser.add_argument("--continuous",action="store_true",
                        help="After PASS wait for another target. Each real goal requires separate approval.")
    parser.add_argument("--duration",type=float)
    args = parser.parse_args()
    if args.execute and args.mode!="real":
        parser.error("--execute requires real")
    if args.continuous and not args.execute:
        parser.error("--continuous requires --mode real --execute")
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = IKControlNode(args)
        node.start_monitor()
        node.verify()
        node.create_subscription(Float64MultiArray,"/ik/right/target",node.on_target,1)
        print("Ready",args.mode,"preview only" if node.preview else "motion",node.pose_values(),flush=True)
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.1)
            node.monitor()
            if node.pending is None:
                continue
            node.busy = True
            node.run_target(node.pending)
            if args.execute and not args.continuous:
                return
            node.pending = None
            node.busy = False
            if args.continuous:
                node.used = False
                print("Ready for next target. New confirmation required.",flush=True)
    except (Exception,KeyboardInterrupt) as exc:
        raise SystemExit(f"STOP {exc}. Check hardware before retrying. Use physical E-stop for unexpected motion.")
    finally:
        if node is not None:
            if node.can_guard is not None:
                node.can_guard.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=="__main__":
    main()
