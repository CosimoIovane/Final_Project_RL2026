#!/usr/bin/env python3
"""Detaches all Ignition Fortress DetachableJoints shortly after robot spawn."""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty


class InitialDetachNode(Node):
    """Publishes Empty to all armando/fra2mo detach topics at startup (Fortress attaches by default)."""

    TOPICS = (
        '/armando/detach_vial_red',
        '/armando/detach_vial_yellow',
        '/armando/detach_vial_blue',
        '/fra2mo/detach_vial_red',
        '/fra2mo/detach_vial_yellow',
        '/fra2mo/detach_vial_blue',
    )

    def __init__(self) -> None:
        super().__init__('initial_detach_node')
        self.pubs = [self.create_publisher(Empty, t, 10) for t in self.TOPICS]
        self.count = 0
        self.timer = self.create_timer(1.5, self._on_timer)

    def _on_timer(self) -> None:
        self.count += 1
        if self.count >= 2:
            msg = Empty()
            for pub in self.pubs:
                pub.publish(msg)
            self.get_logger().info(f'Detached all vials from armando & fra2mo (pass {self.count - 1}/2).')
        if self.count >= 3:
            self.timer.cancel()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = InitialDetachNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
