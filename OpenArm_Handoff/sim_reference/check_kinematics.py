"""OpenArm URDF FK/DLS IK and isolated RViz visualization. No hardware commands."""
from pathlib import Path
from xml.etree import ElementTree as ET
import argparse
import math
import os
import subprocess
import tempfile
import numpy as np

SOURCE = Path(__file__).with_name("openarm_v20_bimanual.urdf")
SIDES = ("right", "left")  # Preserve original side=0 (right).
DAMPING = 0.015
WEIGHT = 0.20

def rotation(axis, angle):
    x, y, z = axis
    K = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3) + math.sin(angle)*K + (1-math.cos(angle))*(K@K)

def rpy(angles):
    r, p, y = angles
    return rotation([0,0,1], y) @ rotation([0,1,0], p) @ rotation([1,0,0], r)

def vec(s):
    v = np.fromstring(s, sep=" ")
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError(f"Invalid vector: {s}")
    return v

class Robot:
    def __init__(self, path):
        self.path = Path(path)
        self.xml = self.path.read_text()
        root = ET.fromstring(self.xml)
        self.joints = {j.get("name"):j for j in root.findall("joint")}
        self.by_child = {j.find("child").get("link"):j for j in self.joints.values()}
        self.chains, self.limits, self.tips, self.names = {}, {}, {}, {}
        for side in SIDES:
            names = [f"openarm_{side}_joint{i}" for i in range(1,8)]
            if not all(n in self.joints for n in names):
                raise ValueError(f"Missing expected joints: {[n for n in names if n not in self.joints]}")
            tip = self.joints[names[-1]].find("child").get("link")
            chain = []
            found = []
            link = tip
            while link in self.by_child:
                j = self.by_child[link]
                o = j.find("origin")
                t = vec(o.get("xyz","0 0 0")) if o is not None else np.zeros(3)
                R = rpy(vec(o.get("rpy","0 0 0"))) if o is not None else np.eye(3)
                ax = None
                if j.get("type") == "revolute":
                    a = j.find("axis")
                    ax = vec(a.get("xyz") if a is not None else "1 0 0")
                    norm = np.linalg.norm(ax)
                    if norm == 0: raise ValueError(f"Zero joint axis: {j.get('name')}")
                    ax /= norm
                    found.append(j.get("name"))
                elif j.get("type") != "fixed":
                    raise ValueError(f"Unexpected joint in arm chain: {j.get('name')}")
                chain.append((t,R,ax))
                link = j.find("parent").get("link")
            if found[::-1] != names:
                raise ValueError(f"Unexpected base-to-tip joint sequence: {found[::-1]}")
            limits = []
            for n in names:
                l = self.joints[n].find("limit")
                limits.append([float(l.get("lower")),float(l.get("upper"))])
            limits = np.array(limits)
            if not np.isfinite(limits).all() or np.any(limits[:,0]>limits[:,1]):
                raise ValueError("Invalid URDF joint limits")
            self.chains[side] = chain[::-1]
            self.limits[side] = limits
            self.names[side], self.tips[side] = names, tip

    def fk(self, side, q, tcp_xyz=None, tcp_R=None):
        p, R = np.zeros(3), np.eye(3)
        pivots, axes = [], []
        for t, origin_R, ax in self.chains[side]:
            p = p + R@t
            R = R@origin_R
            if ax is not None:
                pivots.append(p.copy())
                axes.append(R@ax)
                R = R@rotation(ax,q[len(axes)-1])
        if tcp_xyz is not None: p = p + R@tcp_xyz
        if tcp_R is not None: R = R@tcp_R
        J = np.vstack((np.cross(axes,p-np.array(pivots)).T,np.array(axes).T))
        return p,R,J

    def seed(self, side):
        lo,hi = self.limits[side].T
        return np.clip(np.zeros(7),lo,hi)

    def solve(self, side, target_p, target_R, seed, tcp_xyz=None, tcp_R=None):
        lo,hi = self.limits[side].T
        q = np.clip(np.array(seed,dtype=float),lo,hi)
        for _ in range(90):
            p,R,J = self.fk(side,q,tcp_xyz,tcp_R)
            dx,dw = target_p-p,rotation_error(R,target_R)
            if np.linalg.norm(dx)<1e-6 and np.linalg.norm(dw)<5e-6:
                return q
            J[3:] *= WEIGHT
            delta = J.T @ np.linalg.solve(J@J.T+DAMPING**2*np.eye(6),np.r_[dx,WEIGHT*dw])
            q = np.clip(q+np.clip(delta,-.12,.12),lo,hi)
        p,R,_ = self.fk(side,q,tcp_xyz,tcp_R)
        if np.linalg.norm(target_p-p)<1e-6 and np.linalg.norm(rotation_error(R,target_R))<5e-6:
            return q
        return None

    def visual_state(self, side, q):
        values = {}
        for n,j in self.joints.items():
            if j.get("type") not in ("revolute","continuous","prismatic") or j.find("mimic") is not None:
                continue
            l = j.find("limit")
            low = float(l.get("lower","-inf")) if l is not None else -np.inf
            high = float(l.get("upper","inf")) if l is not None else np.inf
            values[n] = float(np.clip(0.,low,high))
        values.update(zip(self.names[side],map(float,q)))
        return values

def rotation_error(current,target):
    relative = target@current.T
    angle = math.acos(float(np.clip((np.trace(relative)-1)/2,-1,1)))
    axis_sine = .5*np.cross(current.T,target.T).sum(axis=0)
    if angle<1e-5: return axis_sine
    if math.pi-angle<1e-4:
        _,axes = np.linalg.eigh((relative+relative.T)*.5)
        axis = axes[:,-1]
        return angle*(axis if np.dot(axis,axis_sine)>=0 else -axis)
    return axis_sine*(angle/math.sin(angle))

# Compatibility with the original right-arm FK / IK functions.
# Model is loaded lazily so importing the module is safe.
_model = None
def model():
    global _model
    if _model is None: _model = Robot(SOURCE)
    return _model

def kinematics(side,q):
    return model().fk(SIDES[side] if isinstance(side,int) else side,np.asarray(q))

def solve(side,target_p,target_R,seed):
    return model().solve(SIDES[side] if isinstance(side,int) else side,np.asarray(target_p),np.asarray(target_R),seed)

def visualize(robot,side,q):
    # A private ROS domain avoids mixing synthetic joint states with the real robot.
    if os.environ.get("ROS_DOMAIN_ID") != "77":
        raise RuntimeError("Run visualization with ROS_DOMAIN_ID=77 (dedicated test domain).")
    import rclpy
    import yaml
    from sensor_msgs.msg import JointState
    from ament_index_python.packages import get_package_share_directory
    children = []
    initialized = False
    node = None
    with tempfile.TemporaryDirectory() as d:
        p = Path(d)/"robot.yaml"
        p.write_text(yaml.safe_dump({"robot_state_publisher":{"ros__parameters":{"robot_description":robot.xml}}}))
        try:
            rclpy.init()
            initialized = True
            node = rclpy.create_node("ik_visualization")
            pub = node.create_publisher(JointState,"/joint_states",10)
            values = robot.visual_state(side,q)
            def tick():
                msg = JointState()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.name = list(values)
                msg.position = list(values.values())
                pub.publish(msg)
            node.create_timer(.05,tick)
            children.append(subprocess.Popen(["ros2","run","robot_state_publisher","robot_state_publisher","--ros-args","--params-file",str(p)]))
            config = Path(get_package_share_directory("openarm_description"))/"rviz/bimanual.rviz"
            command = ["rviz2"] + (["-d",str(config)] if config.is_file() else [])
            children.append(subprocess.Popen(command))
            print("Visualization only; no controller or CAN hardware started. Ctrl+C to quit.")
            while rclpy.ok() and all(c.poll() is None for c in children):
                rclpy.spin_once(node,timeout_sec=.1)
        except KeyboardInterrupt:
            pass
        finally:
            for c in children:
                if c.poll() is None: c.terminate()
            for c in children:
                try: c.wait(timeout=3)
                except subprocess.TimeoutExpired: c.kill(); c.wait()
            if node is not None: node.destroy_node()
            if initialized and rclpy.ok(): rclpy.shutdown()

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--side",choices=SIDES,default="right")
    parser.add_argument("--xyz",nargs=3,type=float,metavar=("X","Y","Z"),help="Target XYZ in meters in URDF root frame")
    parser.add_argument("--rpy-deg",nargs=3,type=float,metavar=("R","P","Y"),help="Target orientation in degrees; default: demo/seed orientation")
    parser.add_argument("--seed-deg",nargs=7,type=float,help="Optional seed angles in degrees")
    parser.add_argument("--tcp-xyz",nargs=3,type=float,default=[0,0,0],help="TCP offset relative to J7 child frame in meters")
    parser.add_argument("--tcp-rpy-deg",nargs=3,type=float,default=[0,0,0],help="TCP rotation relative to J7 child frame")
    parser.add_argument("--rviz",action="store_true",help="Start isolated pure visualization, no hardware")
    args = parser.parse_args()
    robot = model()
    side = args.side
    tcp = np.array(args.tcp_xyz)
    tcp_R = rpy(np.deg2rad(args.tcp_rpy_deg))
    lo,hi = robot.limits[side].T
    seed = robot.seed(side) if args.seed_deg is None else np.clip(np.deg2rad(args.seed_deg),lo,hi)
    if args.xyz is None:
        # Nearby reachable target chosen from FK, rather than an arbitrary XYZ.
        demo = np.clip(seed+np.array([.12,.10,-.08,.16,.08,0,.05]),lo,hi)
        target_p,target_R,_ = robot.fk(side,demo,tcp,tcp_R)
    else:
        target_p = np.array(args.xyz)
        _,target_R,_ = robot.fk(side,seed,tcp,tcp_R)
    if args.rpy_deg is not None: target_R = rpy(np.deg2rad(args.rpy_deg))
    print("URDF:",robot.path)
    print("Side:",side,"J7 child frame:",robot.tips[side])
    print("Target XYZ (m):",target_p)
    q = robot.solve(side,target_p,target_R,seed,tcp,tcp_R)
    if q is None:
        raise SystemExit("IK did not converge; no visualization goal published. Try another seed/target.")
    p,R,_ = robot.fk(side,q,tcp,tcp_R)
    print("Joint names:",robot.names[side])
    print("IK angles (deg):",np.rad2deg(q))
    print("FK position (m):",p)
    print("Position error (mm):",1000*np.linalg.norm(p-target_p))
    print("Orientation error (deg):",np.rad2deg(np.linalg.norm(rotation_error(R,target_R))))
    if args.rviz: visualize(robot,side,q)

if __name__ == "__main__":
    main()
