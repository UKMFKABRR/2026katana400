"""Print the Katana 400 joint angles and the tool position computed by forward kinematics.

    ros2 run katana400_ros2 fk_monitor
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from katana400_ros2 import kinematics as kin


class FKMonitor(Node):
    def __init__(self):
        super().__init__('fk_monitor')
        self.declare_parameter('period', 1.0)  # s between printouts
        self.last = None
        self.create_subscription(JointState, '/joint_states', self.cb, 10)

    def cb(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if not all(n in pos for n in kin.JOINT_NAMES):
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last is not None and now - self.last < float(self.get_parameter('period').value):
            return
        self.last = now
        q = [math.degrees(pos[n]) for n in kin.JOINT_NAMES]
        x, y, z = kin.fk(q)
        self.get_logger().info('joints [' + ', '.join(f'{v:.2f}' for v in q) + f'] deg  ->  tool ({x:.1f}, {y:.1f}, {z:.1f}) mm')


def main(args=None):
    rclpy.init(args=args)
    node = FKMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
