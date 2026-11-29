#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class GripperRVIZ(Node):

    def __init__(self):
        super().__init__('gripper_rviz')

        self.joints = [
            'joint_1',
            'joint_2',
            'joint_3',
            'joint_4',
            'joint_5',
            'gripper',
            'gripper_mimic'
        ]

        for joint in self.joints[:5]:
            self.declare_parameter(joint, 0.0)

        self.declare_parameter('aperture_mm', 0.0)

        self.publisher = self.create_publisher(
            JointState,
            '/joint_states',
            10
        )

        self.timer = self.create_timer(0.05, self.publish_state)

        self.get_logger().info(
            'Publicador iniciado: 5 articulaciones + pinza acoplada'
        )

    def publish_state(self):

        positions = [
            float(self.get_parameter(joint).value)
            for joint in self.joints[:5]
        ]

        aperture = float(
            self.get_parameter('aperture_mm').value
        )

        aperture = max(0.0, min(75.0, aperture))
        q = aperture / 2000.0

        positions.extend([q, q])

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joints
        msg.position = positions

        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GripperRVIZ()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
