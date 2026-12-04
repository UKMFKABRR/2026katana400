"""Checks of the closed-form IK: FK round trip, the lecture's numbers, and the Katana
manufacturer's own forward kinematics (KNI 4.3.0 Kinematics6M90G::directKinematics)."""
import math
import random

import pytest

from katana400_ros2 import kinematics as kin


def kni_fk(q_deg):
    """Port of KNI 4.3.0 Kinematics6M90G::directKinematics (position), lengths in mm.
    KNI angles from this package's angles: a0 = th1, a1 = 180 - th2, a2 = 180 - th3,
    a3 = 180 + th4, a4 = th5 + 180 (degrees). Result is relative to the shoulder height D1."""
    th = [math.radians(v) for v in q_deg]
    a = [th[0], math.pi - th[1], math.pi - th[2], math.pi + th[3], th[4] + math.pi]
    seg = [kin.L2, kin.L3, kin.L4, kin.L5]
    c = list(a)
    c[1] -= math.pi / 2
    c[2] -= math.pi
    c[3] = math.pi - c[3]
    ang = list(c)
    ang[2] = ang[1] + ang[2]
    ang[3] = ang[2] + ang[3]
    s = [math.sin(v) for v in ang]
    co = [math.cos(v) for v in ang]
    x = co[0] * s[1] * seg[0] + co[0] * s[2] * seg[1] + co[0] * s[3] * seg[2] + (-co[0] * co[3] * co[4] - s[0] * s[4]) * seg[3]
    y = s[0] * s[1] * seg[0] + s[0] * s[2] * seg[1] + s[0] * s[3] * seg[2] + (-s[0] * co[3] * co[4] + co[0] * s[4]) * seg[3]
    z = co[1] * seg[0] + co[2] * seg[1] + co[3] * seg[2] + co[4] * s[3] * seg[3]
    return x, y, z + kin.D1


def test_fk_matches_kni_random():
    rng = random.Random(0)
    for _ in range(5000):
        q = [rng.uniform(-180, 180) for _ in range(5)]
        assert math.dist(kin.fk(q), kni_fk(q)) < 1e-9


def test_home_pose():
    x, y, z = kin.fk([0, 0, 0, 0, 0])
    assert x == pytest.approx(kin.L2 + kin.L3 + kin.L4)
    assert y == pytest.approx(0.0, abs=1e-12)
    assert z == pytest.approx(kin.D1 - kin.L5)


@pytest.mark.parametrize('target', [(300.0, 200.0, 50.0), (250.0, 250.0, 60.0), (350.0, 0.0, 100.0)])
def test_ik_round_trip(target):
    res = kin.ik(*target, pitch_deg=-90.0)
    assert res['reachable']
    front = [s for s in res['solutions'] if s['branch'] == 'front']
    assert len(front) == 2
    for s in res['solutions']:
        assert math.dist(kin.fk(s['joints_deg']), target) < 1e-9
        assert math.dist(kni_fk(s['joints_deg']), target) < 1e-9
    for s in front:
        assert s['joints_deg'][1] + s['joints_deg'][2] + s['joints_deg'][3] == pytest.approx(0.0, abs=1e-9)


def test_lecture_worked_example():
    res = kin.ik(300.0, 200.0, 50.0, pitch_deg=-90.0)
    front = [s for s in res['solutions'] if s['branch'] == 'front']
    up = [s for s in front if s['elbow'] == 'up'][0]
    down = [s for s in front if s['elbow'] == 'down'][0]
    assert [round(v, 2) for v in up['joints_deg']] == [33.69, 39.53, -100.85, 61.32, 0.0]
    assert [round(v, 2) for v in down['joints_deg']] == [33.69, -40.07, 100.85, -60.78, 0.0]
    assert up['within_limits'] and not down['within_limits']
    best = kin.choose(res)
    assert best['elbow'] == 'up' and best['branch'] == 'front'


def test_out_of_reach():
    res = kin.ik(500.0, 0.0, 50.0, pitch_deg=-90.0)
    assert not res['reachable'] and res['solutions'] == []
    assert kin.choose(res) is None


def test_random_reachable_targets():
    rng = random.Random(1)
    n = 0
    while n < 3000:
        q = [rng.uniform(lo, hi) for lo, hi in kin.LIMITS_DEG[:4]] + [0.0]
        target = kin.fk(q)
        pitch = q[1] + q[2] + q[3] - 90.0
        # pitch is measured from the direction pointing away from the base towards the target:
        # if the tool ended up behind the base axis (reach-over pose), mirror it
        if target[0] * math.cos(math.radians(q[0])) + target[1] * math.sin(math.radians(q[0])) < 0:
            pitch = 180.0 - pitch
        if math.hypot(target[0], target[1]) < 1e-6:
            continue
        res = kin.ik(*target, pitch_deg=pitch)
        assert res['reachable']
        assert any(math.dist(kin.fk(s['joints_deg']), target) < 1e-7 for s in res['solutions'])
        n += 1
