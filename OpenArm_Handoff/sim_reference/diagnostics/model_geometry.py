"""Offline geometry shared by the OpenArm path and historical diagnostics."""

from itertools import combinations
import io
from pathlib import Path
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation


def transform(position=None, rotation=None):
    matrix = np.eye(4)
    if position is not None:
        matrix[:3, 3] = position
    if rotation is not None:
        matrix[:3, :3] = rotation
    return matrix


def origin(element):
    data = element.find('origin')
    if data is None:
        return transform()
    xyz = np.fromstring(data.get('xyz', '0 0 0'), sep=' ')
    rpy = np.fromstring(data.get('rpy', '0 0 0'), sep=' ')
    return transform(xyz, Rotation.from_euler('xyz', rpy).as_matrix())


def link_transforms(root, right, left):
    positions = {f'openarm_{side}_joint{i}': angle
                 for side, angles in (('right', right), ('left', left))
                 for i, angle in enumerate(angles, 1)}
    frames = {'world': np.eye(4)}
    pending = root.findall('joint')
    while pending:
        ready = [joint for joint in pending if joint.find('parent').get('link') in frames]
        if not ready:
            raise ValueError('URDF joint tree is disconnected from world')
        for joint in ready:
            pending.remove(joint)
            frame = frames[joint.find('parent').get('link')] @ origin(joint)
            if joint.get('type') == 'revolute':
                axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
                vector = positions[joint.get('name')] * axis / np.linalg.norm(axis)
                frame = frame @ transform(rotation=Rotation.from_rotvec(vector).as_matrix())
            frames[joint.find('child').get('link')] = frame
    return frames


def mesh_distances(root, right_samples, left):
    """Sample nonadjacent URDF mesh pairs involving at least one right-arm link."""
    description = Path.home() / 'openarm_ws/src/openarm_description'
    items = []
    for link in root.findall('link'):
        for collision in link.findall('collision'):
            mesh = collision.find('geometry/mesh')
            if mesh is None:
                raise ValueError(f'Unsupported collision geometry for {link.get("name")}')
            package, rel = mesh.get('filename').removeprefix('package://').split('/', 1)
            path = (description if package == 'openarm_description' else Path('/opt/ros/jazzy/share') / package) / rel
            if not path.is_file():
                raise FileNotFoundError(path)
            items.append((link.get('name'), path, origin(collision), mesh.get('scale', '1 1 1')))
    parents = {j.find('child').get('link'): j.find('parent').get('link') for j in root.findall('joint')}
    right_links = {j.find('child').get('link') for j in root.findall('joint')
                   if j.get('name').startswith('openarm_right_joint') and j.get('type') == 'revolute'}
    pairs = []
    for a, b in combinations(range(len(items)), 2):
        first, second = items[a][0], items[b][0]
        if (first != second and parents.get(first) != second and parents.get(second) != first
                and right_links.intersection((first, second))):
            pairs.append((a, b))
    if not pairs:
        raise ValueError('No right-arm model collision pairs')

    request = io.StringIO()
    print(len(items), len(pairs), file=request)
    for _, path, _, scale in items:
        print(path, scale, file=request)
    for a, b in pairs:
        print(a, b, file=request)
    for i, right in enumerate(right_samples):
        frames = link_transforms(root, right, left)
        print(i, file=request)
        for name, _, offset, _ in items:
            print(*(frames[name] @ offset)[:3, :].ravel(), file=request)

    checker = Path(__file__).with_name('bin') / 'mesh'
    raw = subprocess.check_output([checker], input=request.getvalue(), text=True)
    distances = np.loadtxt(io.StringIO(raw), ndmin=2)
    if distances.shape != (len(right_samples) * len(pairs), 4) or not np.isfinite(distances).all():
        raise ValueError('Incomplete mesh distance sampling')
    return [item[0] for item in items], pairs, distances
