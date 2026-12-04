"""Move the Katana 400 tool to (x, y, z) using closed-form inverse kinematics.

Example (millimetres, gripper pointing straight down):
    ros2 run katana400_ros2 ik_move --ros-args -p x:=300.0 -p y:=200.0 -p z:=50.0
"""
import math

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from katana400_ros2 import kinematics as kin

TOPIC = '/arm_controller/joint_trajectory'


def make_trajectory(points_deg, seconds_per_move):
    """JointTrajectory through the given joint configurations (degrees)."""
    traj = JointTrajectory()
    traj.joint_names = list(kin.JOINT_NAMES)
    for i, q in enumerate(points_deg):
        p = JointTrajectoryPoint()
        p.positions = [math.radians(v) for v in q]
        t = seconds_per_move * (i + 1)
        p.time_from_start = Duration(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))
        traj.points.append(p)
    return traj


def send(node, traj, wait_s=10.0):
    """Publish once a controller is listening. Returns True on success."""
    pub = node.create_publisher(JointTrajectory, TOPIC, 10)
    waited = 0.0
    while pub.get_subscription_count() == 0 and waited < wait_s:
        rclpy.spin_once(node, timeout_sec=0.1)
        waited += 0.1
    if pub.get_subscription_count() == 0:
        node.get_logger().error(f'No subscriber on {TOPIC}. Is the simulation running?')
        return False
    pub.publish(traj)
    for _ in range(5):  # give the message time to leave the process
        rclpy.spin_once(node, timeout_sec=0.1)
    return True


class IKMove(Node):
    def __init__(self):
        super().__init__('ik_move')
        self.declare_parameter('x', 300.0)        # mm
        self.declare_parameter('y', 200.0)        # mm
        self.declare_parameter('z', 50.0)         # mm
        self.declare_parameter('pitch', -90.0)    # deg, gripper direction in the arm plane
        self.declare_parameter('elbow', 'auto')   # auto | up | down
        self.declare_parameter('duration', 3.0)   # s

    def run(self):
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        x, y, z, pitch = float(g('x')), float(g('y')), float(g('z')), float(g('pitch'))
        log = self.get_logger()
        res = kin.ik(x, y, z, pitch)
        log.info(f'Target ({x:.1f}, {y:.1f}, {z:.1f}) mm, gripper pitch {pitch:.1f} deg')
        log.info(f"th1 = atan2(y, x) = {res['th1_deg']:.2f} deg;  wrist point r = {res['wrist_r']:.2f} mm, "
                 f"h = {res['wrist_h']:.2f} mm;  cos(th3) = {res['c3']:.4f}")
        if not res['reachable']:
            log.error('Target out of reach: |cos(th3)| > 1. Nothing sent.')
            return False
        for s in res['solutions']:
            q = ', '.join(f'{v:.2f}' for v in s['joints_deg'])
            fx, fy, fz = kin.fk(s['joints_deg'])
            log.info(f"{s['branch']} elbow-{s['elbow']}: [{q}] deg  limits {'OK' if s['within_limits'] else 'VIOLATED'}  "
                     f'FK check ({fx:.2f}, {fy:.2f}, {fz:.2f}) mm')
        sol = kin.choose(res, str(g('elbow')))
        if sol is None:
            log.error('No solution inside the joint limits for this elbow choice. Nothing sent.')
            return False
        log.info(f"Sending {sol['branch']} elbow-{sol['elbow']} solution to {TOPIC}")
        return send(self, make_trajectory([sol['joints_deg']], float(g('duration'))))


def main(args=None):
    rclpy.init(args=args)
    node = IKMove()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
