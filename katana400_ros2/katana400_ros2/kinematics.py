"""Forward and inverse kinematics of the Katana 400 (6M90A with angle gripper).

Pure Python (no ROS imports) so it can be used in class, in tests and in the nodes.

Geometry (millimetres), from the Katana kinematics library KNI 4.3.0
(Link_length_90A_G in lib/kinematics/kinematics.h) and katana_description (base height):
    D1 = 201.5   table to shoulder (joint 2) axis
    L2 = 190.0   upper arm   (joint 2 -> joint 3)
    L3 = 139.0   forearm     (joint 3 -> joint 4)
    L4 = 147.3   wrist link  (joint 4 -> wrist roll centre, along the arm)
    L5 = 150.5   angle gripper (wrist roll centre -> tool point, perpendicular to L4)

Joint convention (degrees), identical to the URDF in this package:
    th1  base pan about the vertical axis, counter-clockwise seen from above
    th2  shoulder: elevation of the upper arm above horizontal, positive = up
    th3  elbow, relative to the upper arm, positive = up
    th4  wrist pitch, relative to the forearm, positive = up
    th5  wrist roll about link 4. th5 = 0: gripper lies in the arm plane,
         rotated 90 deg clockwise from link 4 (points straight down when link 4 is level)

psi   = th2 + th3 + th4          pitch of link 4 above horizontal
pitch = psi - 90 deg             direction of the gripper in the arm plane (th5 = 0),
                                 -90 deg = pointing straight down (top grasp)
"""
import math

D1, L2, L3, L4, L5 = 201.5, 190.0, 139.0, 147.3, 150.5

JOINT_NAMES = [
    'katana_motor1_pan_joint',
    'katana_motor2_lift_joint',
    'katana_motor3_lift_joint',
    'katana_motor4_lift_joint',
    'katana_motor5_wrist_roll_joint',
]

# Joint limits in degrees (from katana_description, joint 4 expressed in this package's sign convention)
LIMITS_DEG = [
    (math.degrees(-3.025528), math.degrees(2.891097)),
    (math.degrees(-0.135228), math.degrees(2.168572)),
    (math.degrees(-2.221804), math.degrees(2.054223)),
    (math.degrees(-1.876133), math.degrees(2.033309)),
    (math.degrees(-2.993240), math.degrees(2.870985)),
]


def fk(joints_deg):
    """Tool point (x, y, z) in mm in the world frame (z measured from the table)."""
    th1, th2, th3, th4, th5 = (math.radians(v) for v in joints_deg)
    psi = th2 + th3 + th4
    r = L2 * math.cos(th2) + L3 * math.cos(th2 + th3) + L4 * math.cos(psi)
    z = D1 + L2 * math.sin(th2) + L3 * math.sin(th2 + th3) + L4 * math.sin(psi)
    # angle gripper: in-plane part cos(th5) * (sin psi, -cos psi), sideways part -sin(th5)
    r += L5 * math.cos(th5) * math.sin(psi)
    z -= L5 * math.cos(th5) * math.cos(psi)
    side = -L5 * math.sin(th5)
    x = r * math.cos(th1) - side * math.sin(th1)
    y = r * math.sin(th1) + side * math.cos(th1)
    return x, y, z


def within_limits(joints_deg, tol=1e-9):
    return all(lo - tol <= q <= hi + tol for q, (lo, hi) in zip(joints_deg, LIMITS_DEG))


def _wrap180(a):
    a = (a + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


def ik(x, y, z, pitch_deg=-90.0, roll_deg=0.0):
    """Closed-form IK by decoupling, with the gripper kept in the arm plane (th5 = roll_deg = 0).

    Steps (the same as the lecture):
      1. th1 = atan2(y, x)                       base pan
      2. step back from the tool to joint 4:     subtract L5 along the gripper, then L4 along link 4
      3. two-link IK (L2, L3) in the vertical plane for th2, th3 (elbow-up and elbow-down)
      4. th4 = psi - th2 - th3

    'pitch_deg' is the gripper direction in the vertical plane through the base axis and the target,
    measured from the horizontal direction pointing away from the base (-90 = straight down).
    Besides the two 'front' solutions, the arm can also turn th1 by 180 deg and reach back over
    its own base ('over' solutions); these are returned too, so up to four solutions.

    Returns a dict with the intermediate values (front branch) and a list 'solutions' (empty if
    unreachable). Each solution: {'elbow': 'up'|'down', 'branch': 'front'|'over',
    'joints_deg': [th1..th5], 'within_limits': bool}.
    """
    if abs(roll_deg) > 1e-12:
        raise ValueError('this solver keeps the gripper in the arm plane: roll_deg must be 0')
    th1 = math.atan2(y, x)
    r0 = math.hypot(x, y)
    h = z - D1
    out = {'th1_deg': math.degrees(th1), 'r': r0, 'h': h, 'solutions': []}
    branches = (('front', th1, r0, pitch_deg), ('over', th1 + math.pi, -r0, 180.0 - pitch_deg))
    for branch, t1, r, pd in branches:
        pitch = math.radians(pd)
        psi = pitch + math.pi / 2.0
        rw = r - L5 * math.cos(pitch) - L4 * math.cos(psi)
        hw = h - L5 * math.sin(pitch) - L4 * math.sin(psi)
        c3 = (rw * rw + hw * hw - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)
        if branch == 'front':
            out.update({'psi_deg': math.degrees(psi), 'wrist_r': rw, 'wrist_h': hw,
                        'wrist_dist': math.hypot(rw, hw), 'c3': c3, 'reachable': abs(c3) <= 1.0})
        if abs(c3) > 1.0:
            continue
        for sign, name in ((-1.0, 'up'), (1.0, 'down')):
            s3 = sign * math.sqrt(max(0.0, 1.0 - c3 * c3))
            th3 = math.atan2(s3, c3)
            th2 = math.atan2(hw, rw) - math.atan2(L3 * s3, L2 + L3 * c3)
            th4 = psi - th2 - th3
            q = [_wrap180(math.degrees(t1)), _wrap180(math.degrees(th2)), math.degrees(th3),
                 _wrap180(math.degrees(th4)), 0.0]
            out['solutions'].append({'elbow': name, 'branch': branch, 'joints_deg': q,
                                     'within_limits': within_limits(q)})
    out['reachable'] = len(out['solutions']) > 0
    return out


def choose(result, elbow='auto'):
    """Pick a solution: 'up' or 'down', or 'auto' = the first one inside the joint limits
    (order: front elbow-up, front elbow-down, over elbow-up, over elbow-down)."""
    sols = result['solutions']
    if elbow in ('up', 'down'):
        sols = [s for s in sols if s['elbow'] == elbow]
    for s in sols:
        if s['within_limits']:
            return s
    return None
