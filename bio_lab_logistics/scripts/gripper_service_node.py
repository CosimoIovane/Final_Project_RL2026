#!/usr/bin/env python3
"""Gripper Service Node: detaches all vials on startup and serves /lab/set_gripper via DetachableJoint."""

import time
from typing import Dict

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty

from bio_lab_interfaces.srv import SetGripper


class GripperServiceNode(Node):
    """Bridges /lab/set_gripper calls to Ignition Fortress DetachableJoint attach/detach topics."""

    MODELS = ('vial_red', 'vial_yellow', 'vial_blue')
    ROBOTS = ('armando', 'fra2mo')

    def __init__(self) -> None:
        super().__init__('gripper_service_node')
        self.pubs: Dict[str, rclpy.publisher.Publisher] = {}

        for robot in self.ROBOTS:
            for model in self.MODELS:
                for action in ('attach', 'detach'):
                    topic = f'/{robot}/{action}_{model}'
                    self.pubs[topic] = self.create_publisher(Empty, topic, 10)

        self.srv = self.create_service(SetGripper, '/lab/set_gripper', self._handle_set_gripper)
        self.get_logger().info('GripperServiceNode ready on /lab/set_gripper.')

    def _handle_set_gripper(
        self, request: SetGripper.Request, response: SetGripper.Response
    ) -> SetGripper.Response:
        action = 'attach' if request.attach else 'detach'
        topic = f'/{request.robot_name}/{action}_{request.target_model}'

        if topic not in self.pubs:
            response.success = False
            response.message = f'Unknown gripper target topic: {topic}'
            self.get_logger().error(response.message)
            return response

        msg = Empty()
        self.pubs[topic].publish(msg)
        time.sleep(0.08)
        self.pubs[topic].publish(msg)
        time.sleep(0.12)

        response.success = True
        response.message = f'Triggered {topic}'
        self.get_logger().info(response.message)
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GripperServiceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
