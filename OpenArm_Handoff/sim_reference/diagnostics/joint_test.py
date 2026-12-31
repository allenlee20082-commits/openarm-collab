"""Preview, record and run one operator-confirmed OpenArm single-axis test."""

import argparse
import json
import signal
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from control_msgs.msg import JointTrajectoryControllerState
from rcl_interfaces.srv import GetParameters
from rclpy.action.graph import get_action_client_names_and_types_by_node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation

from arm_checks import ARMS, require
from check_kinematics import model
from diagnostics.model_geometry import mesh_distances
from diagnostics.point_recording import record_point
from ik_control_node import IKControlNode, RECEIPT, validate_settled


AXES = {"J1": 0, "J4": 3, "J6": 5}
CONTROLLERS = {side: f"/{side}_joint_trajectory_controller" for side in ARMS}
ACTIONS = {name + "/follow_joint_trajectory" for name in CONTROLLERS.values()}
ROOT = Path(__file__).resolve().parents[1]
REAL_URDF = ROOT / "arm_only_config/real.urdf"
SECONDS = 8.
MAX_STEP = np.deg2rad(3.)
MAX_IDLE_DRIFT = np.deg2rad(.5)
ACTIVE = {GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING}


def joint_target(robot, held, measured, axis, degrees):
    goal = held.copy()
    goal[axis] = np.deg2rad(degrees)
    low, high = robot.limits["right"].T
    require(np.all(np.isfinite(goal)) and np.all(goal >= low) and np.all(goal <= high)
            and np.all(held >= low) and np.all(held <= high)
            and np.all(measured >= low) and np.all(measured <= high), "目標、保持命令或回授超出 URDF 限位")
    step = goal[axis] - held[axis]
    require(abs(step) > 1e-8, "目標與目前控制器保持命令相同")
    require(abs(step) <= MAX_STEP and abs(goal[axis] - measured[axis]) <= MAX_STEP,
            "單軸測試的命令與實測起點距離均須在 3° 以內")
    return goal


def check_geometry(root, measured, held, goal, left):
    # Include the current measured pose and the held-command pose in the sweep.
    right = np.concatenate((np.linspace(measured, goal, 21), np.linspace(held, goal, 21)))
    links, _, gaps = mesh_distances(root, right, left)
    _, a, b, gap = gaps[np.argmin(gaps[:, 3])]
    require(gap > 0, f"模型路徑有接觸 {links[int(a)]} / {links[int(b)]}")
    return gap * 1000


def review_geometry(node, root, start, held, goal, confirm_hold):
    left = node.left.copy()
    # Mesh evaluation can take longer than the feedback freshness limit.
    # Keep ROS callbacks on the main thread while the model runs in a worker.
    with ThreadPoolExecutor(max_workers=1) as worker:
        result = worker.submit(check_geometry, root, start, held, goal, left)

        def review_complete():
            actual = node.current()
            confirm_hold()
            require(np.max(np.abs(np.r_[actual - start, node.left - left])) <= np.deg2rad(.3),
                    "複核掃掠路徑期間雙臂已移動，請重新預覽")
            return result.done()

        node.wait(review_complete, 15)
        return result.result()


def show_preview(robot, axis, measured, held, goal, left, gap):
    p, rotation, _ = robot.fk("right", goal)
    rpy = Rotation.from_matrix(rotation).as_euler("xyz", degrees=True)
    delta = np.rad2deg(goal - held)
    print(f"{axis} 目標 {np.rad2deg(goal[AXES[axis]]):.3f}°，指令變化 {delta[AXES[axis]]:+.3f}°，{SECONDS:g} 秒",
          f"\n右臂實測 {np.round(np.rad2deg(measured), 3)}°",
          f"\n右臂保持命令 {np.round(np.rad2deg(held), 3)}°",
          f"\n右臂目標 {np.round(np.rad2deg(goal), 3)}°",
          f"\n左臂實測 {np.round(np.rad2deg(left), 3)}°", flush=True)
    print(f"最高規劃速度 {1.5 * np.max(np.abs(delta)) / SECONDS:.3f}°/s，"
          f"模型取樣最小間距 {gap:.2f} mm。現場桌面、工具與人員須另行核對。", flush=True)
    return p, rotation, np.r_[p, rpy].tolist()


class JointTest(IKControlNode):
    def __init__(self, options):
        super().__init__(argparse.Namespace(mode="real", execute=options.execute, duration=SECONDS))
        self.axis = AXES[options.axis]
        self.output = None
        self.output_stamp = self.output_steady_since = 0
        self.check_recording = None
        self.active_goals = {}
        self.create_subscription(
            JointTrajectoryControllerState, CONTROLLERS["right"] + "/controller_state",
            self.on_output, qos_profile_sensor_data,
        )
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        for action in ACTIONS:
            def on_status(msg, name=action):
                self.active_goals[name] = any(goal.status in ACTIVE for goal in msg.status_list)

            self.create_subscription(GoalStatusArray, action + "/_action/status", on_status, status_qos)

    def on_output(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if stamp <= self.output_stamp:
            return
        require(len(msg.joint_names) == len(msg.output.positions) == 7
                and set(msg.joint_names) == set(ARMS["right"]), "控制器位置輸出不完整")
        indexed = dict(zip(msg.joint_names, msg.output.positions))
        angles = np.array([indexed[name] for name in ARMS["right"]])
        require(np.isfinite(angles).all(), "控制器位置輸出無效")
        if not np.array_equal(angles, self.output) or stamp - self.output_stamp > 300_000_000:
            self.output_steady_since = stamp
        self.output, self.output_stamp = angles, stamp

    def held_is_fresh(self):
        age = self.get_clock().now().nanoseconds - self.output_stamp
        return (self.output is not None and 0 <= age <= 300_000_000
                and self.output_stamp - self.output_steady_since >= 500_000_000)

    def held_command(self):
        require(self.held_is_fresh(), "控制器保持命令過期或未持續 0.5 秒")
        topic = CONTROLLERS["right"] + "/controller_state"
        sources = self.get_publishers_info_by_topic(topic)
        require(len(sources) == 1 and sources[0].node_name == CONTROLLERS["right"][1:],
                "右臂控制器輸出來源不唯一或不符")
        return self.output.copy()

    def assert_command_ownership(self):
        require(not any(self.active_goals.values()), "控制器已有 Action 執行中")
        require(not self.count_publishers("/ik/right/target")
                and not self.count_subscribers("/ik/right/target"), "請先結束其他 IK 節點或目標發布端")
        require(not any(self.count_publishers(name + "/joint_trajectory") for name in CONTROLLERS.values()),
                "已有其他 JTC 軌跡發布端")
        own = (self.get_name(), self.get_namespace())
        nodes = self.get_node_names_and_namespaces()
        require(nodes.count(own) == 1, "存在同名 IK／單軸測試節點")
        for name, namespace in nodes:
            if (name, namespace) != own:
                clients = get_action_client_names_and_types_by_node(self, name, namespace)
                require(not any(action in ACTIONS for action, _ in clients),
                        f"已有其他雙臂 Action Client：{namespace}/{name}")

    def check_baseline(self):
        for name, key, field, expected in (
            ("/controller_manager", "update_rate", "integer_value", 100),
            (CONTROLLERS["right"], "interpolation_method", "string_value", "none"),
        ):
            client = self.create_client(GetParameters, name + "/get_parameters")
            try:
                values = self.call(client, GetParameters.Request(names=[key])).values
                require(len(values) == 1 and getattr(values[0], field) == expected,
                        f"{name} {key} 須為 {expected}")
            finally:
                self.destroy_client(client)

    def monitor(self):
        super().monitor()
        if self.check_recording is not None:
            self.check_recording()

    def check_excursion(self, actual, start, goal, left):
        super().check_excursion(actual, start, goal, left)
        other = np.arange(7) != self.axis
        require(np.max(np.abs(actual[other] - start[other])) <= MAX_IDLE_DRIFT
                and np.max(np.abs(self.left - left)) <= MAX_IDLE_DRIFT,
                "未測試的關節偏移超過 0.5°，中止單軸測試")


def run_trial(node, options):
    measured = node.verify()
    node.check_baseline()
    measured = node.current()
    measured = node.settle(measured, measured, node.left.copy())
    node.wait(node.held_is_fresh, 4)
    measured = node.current()
    held, left = node.held_command(), node.left.copy()
    goal = joint_target(node.robot, held, measured, node.axis, options.degrees)
    node.plan(held, goal, SECONDS)
    root = ET.fromstring(node.description)
    gap = check_geometry(root, measured, held, goal, left)
    p_goal, rotation, pose = show_preview(node.robot, options.axis, measured, held, goal, left, gap)
    if node.preview:
        print("預覽完成。")
        return

    node.assert_command_ownership()
    node.check_start(measured)
    source = node.source_id()

    def confirmed_hold():
        current = node.held_command()
        require(np.array_equal(current, held), "保持命令已變動，請重新預覽")
        return current

    def confirm_plan(start):
        confirmed_hold()
        joint_target(node.robot, held, start, node.axis, options.degrees)
        print("正在複核模型掃掠路徑與即時回授。", flush=True)
        review_geometry(node, root, start, held, goal, confirmed_hold)
        return goal

    trial = dict(start_measured_deg=np.rad2deg(measured).tolist(),
                 start_held_deg=np.rad2deg(held).tolist(), goal_deg=np.rad2deg(goal).tolist(),
                 right_axis=options.axis, duration_s=SECONDS, mesh_clearance_mm=gap)
    with record_point(pose, joint_test=trial) as check_recording:
        cutoff = node.get_clock().now().nanoseconds
        node.wait(lambda: node.stamp > cutoff and node.held_is_fresh() and node.output_stamp > cutoff, 3)
        require(np.max(np.abs(np.r_[node.current() - measured, node.left - left])) <= np.deg2rad(.3),
                "雙臂在錄製期間已移動，請重新預覽")
        confirmed_hold()

        def before_send():
            node.assert_command_ownership()
            node.check_start(node.current())
            require(source == node.source_id(), "回授發布端已變更")
            confirmed_hold()
            check_recording()
            RECEIPT.unlink(missing_ok=True)
            trial["send_ns"] = time.time_ns()

        node.check_recording = check_recording
        try:
            actual, final_goal = node.execute(goal, measured, SECONDS, confirm_plan,
                                              read_command_start=confirmed_hold, before_send=before_send)
            validate_settled(node.robot, node.settled, final_goal, p_goal, rotation)
            node.monitor()
            require(source == node.source_id(), "回授發布端已變更")
            with RECEIPT.open("x") as output:
                json.dump(dict(source=source, time=time.monotonic(), result="PASS",
                               positions=np.r_[actual, node.left].tolist()), output)
            print("PASS", flush=True)
        finally:
            node.check_recording = None


def run_live(options):
    require(not options.execute or sys.stdin.isatty(), "實機執行需要互動終端")

    def interrupt(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = JointTest(options)
        node.start_monitor()
        for bus in ("can0", "can1"):
            serial = (Path("/sys/class/net") / bus / "device/../serial").read_text().strip()
            print(f"{bus} USB 序號 {serial}", flush=True)
        run_trial(node, options)
    finally:
        if node is not None:
            if node.can_guard is not None:
                node.can_guard.close()
            node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(prog="bash openarm_joint_test.sh", description=__doc__, allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--offline", action="store_true", help="使用模型姿態預覽，無 ROS 連線")
    mode.add_argument("--execute", action="store_true", help="同步錄製並執行一段，仍需 MOVE 六碼")
    parser.add_argument("--start-deg", type=float, help="僅離線預覽可指定測試軸起點；其他軸為模型零位")
    parser.add_argument("axis", type=str.upper, choices=AXES, help="右臂測試軸")
    parser.add_argument("degrees", type=float, help="絕對目標角度（度）")
    options = parser.parse_args()
    if options.start_deg is not None and not options.offline:
        parser.error("--start-deg 僅能搭配 --offline")
    try:
        if not options.offline:
            run_live(options)
            return
        start, left = np.zeros(7), np.zeros(7)
        axis = AXES[options.axis]
        if options.start_deg is not None:
            start[axis] = np.deg2rad(options.start_deg)
        robot = model()
        goal = joint_target(robot, start, start, axis, options.degrees)
        gap = check_geometry(ET.parse(REAL_URDF).getroot(), start, start, goal, left)
        show_preview(robot, options.axis, start, start, goal, left, gap)
        print("離線預覽完成。")
    except KeyboardInterrupt:
        parser.exit(130, "\nSTOP 單軸測試已中斷。若有非預期動作，依現場流程使用實體急停。\n")
    except Exception as exc:
        parser.exit(1, f"STOP {exc}。\n")


if __name__ == "__main__":
    main()
