"""Pick-and-place style demo: visit the lecture's worked-example points, then return home.

    ros2 run katana400_ros2 ik_demo
"""
import rclpy
from rclpy.node import Node

from katana400_ros2 import kinematics as kin
from katana400_ros2.ik_move import make_trajectory, send

# (x, y, z) in mm, gripper pointing straight down (pitch = -90 deg)
DEMO_POINTS = [
    (300.0, 200.0, 50.0),   # Worked example (lecture)
    (300.0, 200.0, 150.0),  # lift
    (250.0, 250.0, 150.0),  # move above the second point
    (250.0, 250.0, 60.0),   # In-class exercise point (lecture)
    (250.0, 250.0, 150.0),  # lift
]
HOME = [0.0, 90.0, -90.0, 0.0, 0.0]  # ready pose the simulation starts in


def main(args=None):
    rclpy.init(args=args)
    node = Node('ik_demo')
    log = node.get_logger()
    try:
        configs = []
        for p in DEMO_POINTS:
            sol = kin.choose(kin.ik(*p, pitch_deg=-90.0))
            if sol is None:
                log.error(f'{p} has no solution inside the joint limits; demo stopped.')
                return
            configs.append(sol['joints_deg'])
            log.info(f"{p} mm -> elbow-{sol['elbow']} [" + ', '.join(f'{v:.2f}' for v in sol['joints_deg']) + '] deg')
        configs.append(HOME)
        send(node, make_trajectory(configs, 3.0))
        log.info(f'Sent {len(configs)} waypoints, 3 s apart.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
