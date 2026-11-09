#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState


class GripperDiagnostic(Node):

    def __init__(self):
        super().__init__('gripper_diagnostic')

        self.command = None
        self.positions = {
            'gripper': None,
            'gripper_mimic': None
        }

        self.create_subscription(
            Float64MultiArray,
            '/gripper_controller/commands',
            self.command_callback,
            10
        )

        self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_callback,
            10
        )

        self.create_timer(1.0, self.report)

    def command_callback(self, msg):
        if msg.data:
            self.command = msg.data[0]

    def joint_callback(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name in self.positions:
                self.positions[name] = position

    def report(self):
        master = self.positions['gripper']
        mimic = self.positions['gripper_mimic']

        cmd = 'SIN COMANDO' if self.command is None else f'{self.command:+.5f}'

        if master is None or mimic is None:
            return

        self.get_logger().info(
            f'CMD: {cmd} | '
            f'MAESTRO: {master:+.6f} | '
            f'MIMIC: {mimic:+.6f} | '
            f'ERROR: {self.command - master:+.6f}'
            if self.command is not None else
            f'CMD: {cmd} | MAESTRO: {master:+.6f} | '
            f'MIMIC: {mimic:+.6f}'
        )


def main():
    rclpy.init()
    node = GripperDiagnostic()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
