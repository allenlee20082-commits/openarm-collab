"""Replay an offline waypoint CSV against a verified, isolated Mock JTC."""

import csv
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions

from plan_waypoints import MAX_SPEED, SAMPLE_HZ

from arm_checks import require
from ik_control_node import validate_settled
from trajectory_client import Duration, FollowJointTrajectory, GoalStatus, JointTrajectoryPoint, NAMES, TrajectoryClient


def read_path(path):
    angles = [f'J{i}_rad' for i in range(1, 8)]
    velocities = [f'J{i}_rad_s' for i in range(1, 8)]
    with path.open() as handle:
        rows = csv.DictReader(handle)
        samples = np.asarray([[float(row[key]) for key in ['time_s', *angles, *velocities]] for row in rows])
    require(len(samples) >= 2 and np.isfinite(samples).all(), 'Trajectory CSV needs at least two finite samples')
    t, q, dq = samples[:, 0], samples[:, 1:8], samples[:, 8:]
    require(t[0] == 0. and np.allclose(np.diff(t), 1 / SAMPLE_HZ, rtol=0, atol=1e-8), 'Expected a 100 Hz trajectory starting at t=0')
    require(np.max(np.abs(dq)) <= MAX_SPEED + 1e-8
            and np.max(np.abs(np.diff(q, axis=0))) * SAMPLE_HZ <= MAX_SPEED + 1e-6,
            'Trajectory exceeds configured speed cap')
    require(np.max(np.abs(dq[[0, -1]])) <= 1e-8, 'Expected zero start and end velocity')
    return t, q, dq


def play(client, times, q, dq):
    start = client.verify()  # Verifies both plugins are mock_components/GenericSystem.
    require(np.max(np.abs(np.r_[start, client.left])) < np.deg2rad(.05), 'Mock must start at both arms zero')
    require(np.max(np.abs(start - q[0])) < np.deg2rad(.05), 'CSV must start at model zero for this Mock replay')
    low, high = client.robot.limits['right'].T
    require(np.all((q >= low - 1e-8) & (q <= high + 1e-8)), 'Trajectory exceeds URDF joint limits')
    left = client.left.copy()
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = NAMES
    for tick, (positions, velocities) in enumerate(zip(q, dq)):
        point = JointTrajectoryPoint(
            positions=positions.tolist(), velocities=velocities.tolist(),
            time_from_start=Duration(nanoseconds=tick * (10**9 // SAMPLE_HZ)).to_msg(),
        )
        goal.trajectory.points.append(point)
    print(f'Mock 送出一個 Action，{len(times)} 點，{times[-1]:.2f} 秒。', flush=True)
    try:
        client.pending_goal = client.action.send_goal_async(goal)
        client.wait(client.pending_goal.done, 4)
        client.goal_handle = client.pending_goal.result()
        client.pending_goal = None
        require(client.goal_handle is not None and client.goal_handle.accepted, 'Mock rejected action')
        result = client.goal_handle.get_result_async()
        deadline = time.monotonic() + times[-1] + 5
        margin = np.deg2rad(.5)
        bounds = (q.min(axis=0) - margin, q.max(axis=0) + margin)
        while not result.done():
            require(time.monotonic() < deadline, 'Mock action timeout')
            rclpy.spin_once(client, timeout_sec=.04)
            actual = client.current()
            require(np.all((actual >= bounds[0]) & (actual <= bounds[1]))
                    and np.max(np.abs(client.left - left)) <= margin, 'Mock feedback left the planned envelope')
        reply = result.result()
        require(reply and reply.status == GoalStatus.STATUS_SUCCEEDED
                and reply.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL, 'Mock action failed')
        client.goal_handle = None
    except BaseException:
        client.cancel()
        raise

    final = q[-1]
    client.settle(start, final, left)
    position, orientation, _ = client.robot.fk('right', final)
    validate_settled(client.robot, client.settled, final, position, orientation)
    print('MOCK PATH PASS', flush=True)


def main(path):
    interfaces = {line.split(':', 1)[0].strip() for line in Path('/proc/net/dev').read_text().splitlines()[2:]}
    require(interfaces == {'lo'}, 'Only run in isolated Mock network using play_mock_path.sh')
    times, q, dq = read_path(path)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    client = None
    try:
        client = TrajectoryClient('mock_waypoint_replay', 'mock', True)
        play(client, times, q, dq)
    finally:
        if client is not None:
            client.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    try:
        main(Path(sys.argv[1]))
    except (RuntimeError, OSError, ValueError, KeyError, KeyboardInterrupt) as exc:
        raise SystemExit(f'STOP Mock {exc}') from None
