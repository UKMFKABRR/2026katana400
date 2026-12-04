"""The URDF must have exactly the geometry used by kinematics.py: walk the URDF joint chain
and compare the tool frame with kinematics.fk() for random joint angles."""
import math
import os
import random
import xml.etree.ElementTree as ET

from katana400_ros2 import kinematics as kin

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, '..', 'urdf', 'katana400.urdf.xacro')
CONTROLLERS = os.path.join(HERE, '..', 'config', 'katana400_controllers.yaml')


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def rpy_xyz(rpy, xyz):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    R = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
         [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
         [-sp, cp * sr, cp * cr]]
    return [R[0] + [xyz[0]], R[1] + [xyz[1]], R[2] + [xyz[2]], [0, 0, 0, 1]]


def axis_angle(axis, q):
    x, y, z = axis
    c, s, t = math.cos(q), math.sin(q), 1 - math.cos(q)
    R = [[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
         [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
         [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]
    return [R[0] + [0], R[1] + [0], R[2] + [0], [0, 0, 0, 1]]


def load_chain():
    root = ET.parse(URDF).getroot()
    joints = {j.find('child').get('link'): j for j in root.findall('joint')}
    chain, link = [], 'katana_gripper_tool_frame'
    while link in joints:
        j = joints[link]
        chain.insert(0, j)
        link = j.find('parent').get('link')
    assert link == 'world'
    return root, chain


def urdf_fk(chain, q_deg):
    q = dict(zip(kin.JOINT_NAMES, (math.radians(v) for v in q_deg)))
    T = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    for j in chain:
        o = j.find('origin')
        xyz = [float(v) for v in o.get('xyz').split()]
        rpy = [float(v) for v in o.get('rpy').split()]
        T = matmul(T, rpy_xyz(rpy, xyz))
        if j.get('type') == 'revolute':
            axis = [float(v) for v in j.find('axis').get('xyz').split()]
            T = matmul(T, axis_angle(axis, q[j.get('name')]))
    return T


def test_urdf_tool_frame_matches_kinematics():
    _, chain = load_chain()
    rng = random.Random(2)
    for _ in range(500):
        q = [rng.uniform(lo, hi) for lo, hi in kin.LIMITS_DEG]
        T = urdf_fk(chain, q)
        p = [T[0][3] * 1000.0, T[1][3] * 1000.0, T[2][3] * 1000.0]
        assert math.dist(p, kin.fk(q)) < 1e-6


def test_tool_z_axis_is_gripper_direction():
    _, chain = load_chain()
    T = urdf_fk(chain, [0, 0, 0, 0, 0])
    assert [round(T[i][2], 9) for i in range(3)] == [0, 0, -1]  # approach points down at home


def test_joint_names_and_limits():
    root, chain = load_chain()
    rev = [j for j in chain if j.get('type') == 'revolute']
    assert [j.get('name') for j in rev] == kin.JOINT_NAMES
    for j, (lo, hi) in zip(rev, kin.LIMITS_DEG):
        lim = j.find('limit')
        assert math.degrees(float(lim.get('lower'))) == lo
        assert math.degrees(float(lim.get('upper'))) == hi
    ctrl = [j.get('name') for j in root.find('ros2_control').findall('joint')]
    assert ctrl == kin.JOINT_NAMES
    text = open(CONTROLLERS).read()
    for n in kin.JOINT_NAMES:
        assert f'- {n}' in text


def test_mesh_files_exist():
    root, _ = load_chain()
    meshes = [m.get('filename') for m in root.iter('mesh')]
    assert meshes
    prefix = 'file://$(find katana400_ros2)/'
    for f in meshes:
        assert f.startswith(prefix)
        assert os.path.isfile(os.path.join(HERE, '..', f[len(prefix):])), f
