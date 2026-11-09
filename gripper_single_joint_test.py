#!/usr/bin/env python3

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


class GripperSingleJointTest(Node):

    def __init__(self):
        super().__init__('gripper_single_joint_test')

        self.current = None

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

        self.timer = self.create_timer(1.0, self.run_test)
        self.started = False

    def joint_state_callback(self, msg):
        if 'gripper' in msg.name:
            index = msg.name.index('gripper')
            self.current = msg.position[index]

    def run_test(self):
        if self.started:
            return

        self.started = True

        if not self.action_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('Action server no disponible.')
            rclpy.shutdown()
            return

        self.get_logger().info(
            f'Posición inicial gripper: {self.current}'
        )

        goal = FollowJointTrajectory.Goal()

        goal.trajectory.joint_names = ['gripper']

        point = JointTrajectoryPoint()
        point.positions = [0.05]
        point.time_from_start.sec = 3

        goal.trajectory.points.append(point)

        self.get_logger().info(
            'Enviando gripper -> 0.05 rad'
        )

        future = self.action_client.send_goal_async(goal)

        future.add_done_callback(self.goal_response)

    def goal_response(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Goal rechazado.')
            rclpy.shutdown()
            return

        self.get_logger().info('Goal aceptado.')

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def result_callback(self, future):
        result = future.result().result

        self.get_logger().info(
            f'error_code={result.error_code}'
        )

        self.get_logger().info(
            f'error_string="{result.error_string}"'
        )

        self.get_logger().info(
            f'Posición final gripper: {self.current}'
        )

        if self.current is not None and abs(self.current - 0.05) > 1e-3:
            self.get_logger().error(
                'FAIL: el controlador acepta el goal pero gripper no alcanza 0.05.'
            )
        else:
            self.get_logger().info(
                'OK: gripper alcanzó la posición solicitada.'
            )

        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)

    node = GripperSingleJointTest()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
