#!/usr/bin/env python3

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


class GripperDiagnostic(Node):

    def __init__(self):
        super().__init__('gripper_diagnostic')

        self.joint_positions = {}

        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/gripper_trajectory_controller/follow_joint_trajectory'
        )

        self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        self.timer = self.create_timer(0.5, self.start_test)
        self.started = False

    def joint_state_callback(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name in ('gripper', 'gripper_mimic'):
                self.joint_positions[name] = position

    def start_test(self):

        if self.started:
            return

        if not all(
            joint in self.joint_positions
            for joint in ('gripper', 'gripper_mimic')
        ):
            self.get_logger().info(
                'Esperando /joint_states: '
                f'{self.joint_positions}'
            )
            return

        self.started = True

        initial_gripper = self.joint_positions['gripper']
        initial_mimic = self.joint_positions['gripper_mimic']

        self.get_logger().info(
            f'Posición inicial: '
            f'gripper={initial_gripper:.6f}, '
            f'gripper_mimic={initial_mimic:.6f}'
        )

        if not self.action_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error(
                'Action server no disponible.'
            )
            rclpy.shutdown()
            return

        goal = FollowJointTrajectory.Goal()

        goal.trajectory.joint_names = [
            'gripper',
            'gripper_mimic'
        ]

        point = JointTrajectoryPoint()

        point.positions = [
            0.05,
            -0.05
        ]

        point.time_from_start.sec = 3

        goal.trajectory.points.append(point)

        self.get_logger().info(
            'Enviando: gripper=0.05, gripper_mimic=-0.05'
        )

        future = self.action_client.send_goal_async(goal)

        future.add_done_callback(self.goal_response)

    def goal_response(self, future):

        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error(
                'Goal rechazado por gripper_trajectory_controller.'
            )
            rclpy.shutdown()
            return

        self.get_logger().info(
            'Goal aceptado.'
        )

        result_future = goal_handle.get_result_async()

        result_future.add_done_callback(
            self.result_callback
        )

    def result_callback(self, future):

        result = future.result().result

        self.get_logger().info(
            f'error_code={result.error_code}'
        )

        self.get_logger().info(
            f'error_string="{result.error_string}"'
        )

        self.get_logger().info(
            f'Posición actual: {self.joint_positions}'
        )

        gripper = self.joint_positions.get('gripper')
        mimic = self.joint_positions.get('gripper_mimic')

        if gripper is None or mimic is None:

            self.get_logger().error(
                'No existe feedback de los joints.'
            )

        elif abs(gripper - 0.05) < 1e-3 and \
             abs(mimic + 0.05) < 1e-3:

            self.get_logger().info(
                'OK: ambos joints alcanzaron la posición.'
            )

        else:

            self.get_logger().error(
                'FAIL: el controlador terminó el goal, '
                'pero los joints no alcanzaron la posición.'
            )

        rclpy.shutdown()


def main(args=None):

    rclpy.init(args=args)

    node = GripperDiagnostic()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
