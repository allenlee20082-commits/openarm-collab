"""Plan and inspect one continuous OpenArm trajectory, offline."""

import argparse
import csv
from datetime import datetime
from pathlib import Path
import subprocess
import sys
import tempfile
from xml.etree import ElementTree as ET

import numpy as np
from scipy.interpolate import CubicHermiteSpline, PchipInterpolator, PPoly
from scipy.spatial.transform import Rotation, Slerp

from model_geometry import mesh_distances

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from check_kinematics import Robot, rotation_error, rpy

URDF = ROOT / 'arm_only_config/real.urdf'
SAMPLE_HZ = 100
MAX_SPEED = .025  # rad/s, current single-point real planning cap
MAX_STEP = np.deg2rad(25.)
DEMO = [[.020, -.1525, .266, 0, 0, 0], [.035, -.1525, .266, 0, 0, 0],
        [.050, -.1525, .266, 0, 0, 0], [.060, -.1525, .267, 0, 0, 0]]


def read_targets():
    print('每行輸入一個 X Y Z（公尺），可加 Roll Pitch Yaw（度）。空白行完成。')
    targets = []
    for line in sys.stdin:
        if not line.strip():
            break
        values = [float(value) for value in line.split()]
        if len(values) == 3:
            values += [0., 0., 0.]
        if len(values) != 6 or not np.isfinite(values).all():
            raise ValueError(f'第 {len(targets) + 1} 點應有三個或六個有限數字')
        targets.append(values)
    if len(targets) < 2:
        raise ValueError('至少輸入一個中繼點與一個最終點')
    return targets


def read_seed(path):
    """Read the first complete two-arm state from a recorder CSV."""
    required = {(side, j) for side in ('right', 'left') for j in range(1, 8)}
    by_stamp = {}
    with path.open() as handle:
        for row in csv.DictReader(handle):
            key = row['side'], int(row['joint'])
            if key not in required:
                continue
            values = by_stamp.setdefault(row['stamp_ns'], {})
            values[key] = float(row['position_deg'])
            if values.keys() == required:
                return np.deg2rad([[values[side, j] for j in range(1, 8)] for side in ('right', 'left')])
    raise ValueError(f'找不到完整雙臂回授 {path}')


def joint_knots(robot, start, targets):
    knots = [np.asarray(start, dtype=float)]
    for index, target in enumerate(targets, 1):
        position = np.asarray(target[:3])
        rotation = rpy(np.deg2rad(target[3:]))
        goal = robot.solve('right', position, rotation, knots[-1])
        if goal is None:
            raise ValueError(f'第 {index} 點 IK 無解')
        solved_p, solved_r, _ = robot.fk('right', goal)
        if (np.linalg.norm(position - solved_p) > 1e-5
                or np.linalg.norm(rotation_error(solved_r, rotation)) > 1e-4):
            raise ValueError(f'第 {index} 點 IK 殘差超標')
        step = np.max(np.abs(goal - knots[-1]))
        if step > MAX_STEP:
            raise ValueError(f'第 {index} 段最大單軸角度 {np.rad2deg(step):.2f}°，超過 25°')
        if step < 1e-8:
            raise ValueError(f'第 {index} 點與前一點重複，請移除')
        knots.append(goal)
    return np.asarray(knots)


def extrema(poly):
    roots = poly.derivative().roots(extrapolate=False)
    return poly(np.r_[poly.x, roots[np.isfinite(roots)]])


def make_curve(knots, limits):
    steps = np.max(np.abs(np.diff(knots, axis=0)), axis=1)
    ticks = np.ceil(SAMPLE_HZ * np.maximum(8., 1.5 * steps / MAX_SPEED)).astype(int)
    for _ in range(4):
        times = np.r_[0, np.cumsum(ticks)] / SAMPLE_HZ
        slopes = PchipInterpolator(times, knots).derivative()(times)
        slopes[[0, -1]] = 0.
        curve = CubicHermiteSpline(times, knots, slopes)
        peak = 0.
        for joint, (low, high) in enumerate(limits):
            poly = PPoly(curve.c[:, :, joint], times, extrapolate=False)
            angles = extrema(poly)
            if not np.isfinite(angles).all() or angles.min() < low - 1e-9 or angles.max() > high + 1e-9:
                raise ValueError(f'連續軌跡超出 J{joint + 1} 的 URDF 關節限制')
            peak = max(peak, float(np.max(np.abs(extrema(poly.derivative())))))
        if peak <= MAX_SPEED:
            return curve, peak, ticks
        ticks = np.ceil(ticks * (peak / MAX_SPEED) * 1.001).astype(int)
    raise ValueError('無法在既有關節速度上限內完成配時')


def cartesian_deviation(positions, knots, indices):
    bounds = []
    for i, (first, last) in enumerate(zip(indices[:-1], indices[1:])):
        p, q = knots[i:i + 2]
        path = q - p
        offset = positions[first:last + 1] - p
        length_squared = path @ path
        if length_squared > 0:
            offset -= np.clip((offset @ path) / length_squared, 0., 1.)[:, None] * path
        bounds.append(float(np.max(np.linalg.norm(offset, axis=1))) * 1000.)
    return bounds


def orientation_deviation(rotations, indices):
    bounds = []
    for first, last in zip(indices[:-1], indices[1:]):
        # Reference orientation advances along the shortest arc with the
        # same smooth phase used for a rest-to-rest segment.
        phase = np.linspace(0, 1, last - first + 1)
        basis = Slerp([0., 1.], rotations[[first, last]])
        reference = basis(3 * phase**2 - 2 * phase**3)
        residual = (reference.inv() * rotations[first:last + 1]).magnitude()
        bounds.append(float(np.rad2deg(np.max(residual))))
    return bounds


def save_preview(folder, times, q, dq, xyz, rotations, ticks):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    labels = ['time_s', 'X_m', 'Y_m', 'Z_m', 'qx', 'qy', 'qz', 'qw']
    labels += [f'J{i}_rad' for i in range(1, 8)] + [f'J{i}_rad_s' for i in range(1, 8)]
    matrix = np.column_stack((times, xyz, rotations.as_quat(), q, dq))
    np.savetxt(folder / 'trajectory.csv', matrix, delimiter=',', header=','.join(labels), comments='', fmt='%.10g')
    fig, (path, speed) = plt.subplots(2, 1, figsize=(9, 6), layout='constrained')
    path.plot(xyz[:, 0] * 1000, xyz[:, 2] * 1000, color='#176B71')
    path.scatter(xyz[ticks, 0] * 1000, xyz[ticks, 2] * 1000, color='#176B71')
    for i, row in enumerate(xyz[ticks]):
        path.annotate('Start' if i == 0 else f'P{i}', (row[0] * 1000, row[2] * 1000),
                      xytext=(0, 7), textcoords='offset points', ha='center')
    path.set(xlabel='World X (mm)', ylabel='World Z (mm)', title='Planned right-arm end effector, X–Z projection')
    speed.plot(times, np.max(np.abs(np.rad2deg(dq)), axis=1), color='#176B71')
    speed.axhline(np.rad2deg(MAX_SPEED), color='#9F3B29', linestyle='--', label='Joint-speed limit')
    for knot in times[ticks[1:-1]]:
        speed.axvline(knot, color='#577189', linewidth=.8, alpha=.6)
    speed.set(xlabel='Time (s)', ylabel='Max axis speed (deg/s)')
    speed.legend(loc='upper right')
    for axis in (path, speed):
        axis.grid(alpha=.22)
    fig.savefig(folder / 'trajectory.png', dpi=135)
    plt.close(fig)


def preview(targets, seed, corridor_mm, orientation_limit):
    robot = Robot(URDF)
    for side, angles in zip(('right', 'left'), seed):
        low, high = robot.limits[side].T
        if not np.all(np.isfinite(angles) & (angles >= low) & (angles <= high)):
            raise ValueError(f'{side} 起始角度超出 URDF 關節限制')
    knots = joint_knots(robot, seed[0], targets)
    curve, peak, steps = make_curve(knots, robot.limits['right'])
    ticks = np.r_[0, np.cumsum(steps)]
    times = np.arange(ticks[-1] + 1) / SAMPLE_HZ
    q, dq = curve(times), curve(times, 1)
    positions_and_frames = [robot.fk('right', angles)[:2] for angles in q]
    positions, frames = zip(*positions_and_frames)
    xyz = np.asarray(positions)
    rotations = Rotation.from_matrix(np.asarray(frames))
    deviations = cartesian_deviation(xyz, xyz[ticks], ticks)
    angle_errors = orientation_deviation(rotations, ticks)
    for i, (tick, deviation, angle) in enumerate(zip(ticks[1:], deviations, angle_errors), 1):
        kind = '最終' if i == len(targets) else '中繼'
        rate = np.max(np.abs(np.rad2deg(dq[tick])))
        print(f'P{i} {kind}：{times[tick]:.2f} s，通過時最大軸速 {rate:.3f}°/s，'
              f'XYZ 直線偏差 {deviation:.3f} mm，姿態偏差 {angle:.3f}°', flush=True)
        if kind == '中繼' and rate < 1e-6:
            print(f'  P{i} 為反轉或停留點，規劃速度降至零。')
    if corridor_mm is not None and max(deviations) > corridor_mm:
        raise ValueError(f'超出指定的 XYZ 路徑容許距離 {corridor_mm:.3f} mm')
    if orientation_limit is not None and max(angle_errors) > orientation_limit:
        raise ValueError(f'超出指定的路徑姿態偏差 {orientation_limit:.3f}°')

    # Every 100 ms plus all exact knot times. This is sampled model geometry.
    mesh_ticks = np.union1d(ticks, np.arange(0, len(times), SAMPLE_HZ // 10))
    print(f'正在檢查模型掃掠路徑（{len(mesh_ticks)} 個姿態，左臂固定）。', flush=True)
    links, _, distances = mesh_distances(ET.parse(URDF).getroot(), q[mesh_ticks], seed[1])
    index, first, second, gap = distances[distances[:, 3].argmin()]
    when = times[mesh_ticks[int(index)]]
    pair = f'{links[int(first)]} ↔ {links[int(second)]}'
    if gap <= 0:
        raise ValueError(f'{when:.2f} s 有模型網格接觸 {pair}')
    print(f'模型取樣最小表面間距 {gap * 1000:.2f} mm（{when:.2f} s，{pair}）。')
    print(f'全段最高單軸速度 {peak:.5f} rad/s，上限 {MAX_SPEED:.3f} rad/s。')
    print('間距只包含 URDF 非相鄰網格取樣；現場障礙、真實偏差與兩取樣間的間距仍需驗證。')

    parent = ROOT / 'diagnostics/path_plans'
    parent.mkdir(exist_ok=True)
    folder = Path(tempfile.mkdtemp(prefix=datetime.now().strftime('%Y%m%d_%H%M%S_'), dir=parent))
    save_preview(folder, times, q, dq, xyz, rotations, ticks)
    print(f'離線規劃已完成。CSV 與圖表在 {folder}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--demo', action='store_true', help='使用既有三個中繼點與最終點')
    parser.add_argument('--seed-joints', type=Path, help='使用錄製 joints.csv 的第一筆完整雙臂姿態')
    parser.add_argument('--corridor-mm', type=float, help='各段相對兩端 XYZ 連線的最大容許偏差（mm）')
    parser.add_argument('--orientation-corridor-deg', type=float, help='相對各段姿態參考的最大容許偏差（度）')
    args = parser.parse_args()
    for name, value in (('--corridor-mm', args.corridor_mm),
                        ('--orientation-corridor-deg', args.orientation_corridor_deg)):
        if value is not None and not (np.isfinite(value) and value > 0):
            parser.error(f'{name} 必須是有限正數')
    try:
        seed = read_seed(args.seed_joints) if args.seed_joints else np.zeros((2, 7))
        print(f'離線起點 {args.seed_joints or "雙臂模型零位"}', flush=True)
        preview(DEMO if args.demo else read_targets(), seed,
                args.corridor_mm, args.orientation_corridor_deg)
    except (ValueError, OSError, KeyError, subprocess.CalledProcessError) as exc:
        parser.exit(1, f'STOP 離線規劃 {exc}\n')
    except KeyboardInterrupt:
        parser.exit(130, '\n已中止離線預覽。\n')


if __name__ == '__main__':
    main()
