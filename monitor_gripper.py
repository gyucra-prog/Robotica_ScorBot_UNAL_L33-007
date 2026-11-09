#!/usr/bin/env python3

import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


class GripperTest(Node):

    def __init__(self):
        super().__init__('gripper_test')

        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/gripper_trajectory_controller/follow_joint_trajectory'
        )

        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_states_callback,
            qos_profile_sensor_data
        )

        self.target = 0.0
        self.actual = 0.0
        self.error = 0.0

        self.gripper_state = 0.0
        self.mimic_state = 0.0

        self.feedback_received = False
        self.state_received = False

        self.cycle = 0
        self.opening = True
        self.busy = False

        self.monitor_timer = self.create_timer(
            0.2, self.print_status
        )

        self.start_timer = self.create_timer(
            1.0, self.start_test
        )

        self.get_logger().info('Esperando servidor de trayectoria...')

    def start_test(self):
        self.start_timer.cancel()

        if not self.action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Action server no disponible')
            return

        self.get_logger().info('Servidor disponible. Iniciando prueba.')
        self.send_command()

    def send_command(self):

        if self.busy:
            return

        self.busy = True

        self.target = 0.035 if self.opening else 0.0
        self.cycle += 1

        point = JointTrajectoryPoint()
        point.positions = [self.target]
        point.time_from_start.sec = 2

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['gripper']
        goal.trajectory.points = [point]

        self.feedback_received = False

        operation = 'APERTURA' if self.opening else 'CIERRE'

        self.get_logger().info(
            f'CICLO {self.cycle} | {operation} | '
            f'COMANDO={self.target:.5f} rad'
        )

        future = self.action_client.send_goal_async(
            goal,
            feedback_callback=self.feedback_callback
        )

        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):

        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Objetivo rechazado')
            self.busy = False
            return

        self.get_logger().info('Objetivo aceptado')

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_msg):

        feedback = feedback_msg.feedback

        if feedback.actual.positions:
            self.actual = feedback.actual.positions[0]

        if feedback.error.positions:
            self.error = feedback.error.positions[0]

        self.feedback_received = True

    def result_callback(self, future):

        result = future.result()
        error_code = result.result.error_code

        if error_code == 0:
            self.get_logger().info('Trayectoria completada')
        else:
            self.get_logger().error(
                f'Error de trayectoria: {error_code} | '
                f'{result.result.error_string}'
            )

        self.busy = False
        self.opening = not self.opening

        self.next_timer = self.create_timer(
            0.5, self.next_command
        )

    def next_command(self):

        self.next_timer.cancel()
        self.send_command()

    def joint_states_callback(self, msg):

        joints = dict(zip(msg.name, msg.position))

        if 'gripper' in joints:
            self.gripper_state = joints['gripper']
            self.state_received = True

        if 'gripper_mimic' in joints:
            self.mimic_state = joints['gripper_mimic']

    def print_status(self):

        if not self.state_received:
            return

        feedback = (
            f'Deseada={self.actual + self.error:+.5f} '
            f'Real={self.actual:+.5f} '
            f'Error={self.error:+.5f}'
            if self.feedback_received else
            'Feedback=NO RECIBIDO'
        )

        print(
            f'\rCMD={self.target:+.5f} | '
            f'{feedback} | '
            f'JS Gripper={self.gripper_state:+.5f} | '
            f'JS Mimic={self.mimic_state:+.5f}   ',
            end='',
            flush=True
        )


def main():

    rclpy.init()
    node = GripperTest()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        print('\nPrueba detenida.')

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
