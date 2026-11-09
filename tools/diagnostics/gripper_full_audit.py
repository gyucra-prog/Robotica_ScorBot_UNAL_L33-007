#!/usr/bin/env python3

import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import DynamicJointState
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from controller_manager_msgs.srv import (
    ListHardwareInterfaces,
    ListControllers
)


class GripperFullAudit(Node):

    def __init__(self):
        super().__init__('gripper_full_audit')

        self.joints = ['gripper', 'gripper_mimic']
        self.target = [0.05, -0.05]

        self.initial_joint_states = {}
        self.final_joint_states = {}
        self.dynamic_states = {}
        self.feedback = None

        self.goal_done = False
        self.audit_started = False
        self.start_time = time.monotonic()

        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/gripper_trajectory_controller/follow_joint_trajectory'
        )

        self.hardware_client = self.create_client(
            ListHardwareInterfaces,
            '/controller_manager/list_hardware_interfaces'
        )

        self.controllers_client = self.create_client(
            ListControllers,
            '/controller_manager/list_controllers'
        )

        self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            20
        )

        self.create_subscription(
            DynamicJointState,
            '/dynamic_joint_states',
            self.dynamic_state_callback,
            20
        )

        self.timer = self.create_timer(0.5, self.run_audit)

        self.get_logger().info('Auditoría integral iniciada.')

    def joint_state_callback(self, msg):

        for name, position in zip(msg.name, msg.position):
            if name in self.joints:
                self.final_joint_states[name] = position

                if name not in self.initial_joint_states:
                    self.initial_joint_states[name] = position

    def dynamic_state_callback(self, msg):

        for index, joint_name in enumerate(msg.joint_names):

            if joint_name not in self.joints:
                continue

            interfaces = msg.interface_values[index]

            self.dynamic_states[joint_name] = {
                name: value
                for name, value in zip(
                    interfaces.interface_names,
                    interfaces.values
                )
            }

    def run_audit(self):

        if self.audit_started:
            return

        if not all(j in self.initial_joint_states for j in self.joints):
            return

        if not self.hardware_client.service_is_ready():
            return

        if not self.controllers_client.service_is_ready():
            return

        if not self.action_client.wait_for_server(timeout_sec=0.1):
            return

        self.audit_started = True

        self.get_logger().info('Consultando hardware interfaces...')
        self.hardware_client.call_async(
            ListHardwareInterfaces.Request()
        ).add_done_callback(self.hardware_callback)

        self.get_logger().info('Consultando controladores...')
        self.controllers_client.call_async(
            ListControllers.Request()
        ).add_done_callback(self.controllers_callback)

        self.send_trajectory()

    def hardware_callback(self, future):

        try:
            response = future.result()

            self.get_logger().info('=== HARDWARE INTERFACES ===')

            for interface in response.command_interfaces:
                if any(j in interface.name for j in self.joints):
                    self.get_logger().info(
                        f'COMMAND {interface.name}: '
                        f'available={interface.is_available}, '
                        f'claimed={interface.is_claimed}'
                    )

            for interface in response.state_interfaces:
                if any(j in interface.name for j in self.joints):
                    self.get_logger().info(
                        f'STATE {interface.name}: '
                        f'available={interface.is_available}, '
                        f'claimed={interface.is_claimed}'
                    )

        except Exception as error:
            self.get_logger().error(f'Hardware service: {error}')

    def controllers_callback(self, future):

        try:
            response = future.result()

            self.get_logger().info('=== CONTROLLERS ===')

            for controller in response.controller:
                self.get_logger().info(
                    f'{controller.name}: '
                    f'state={controller.state}, '
                    f'claimed={controller.claimed_interfaces}'
                )

        except Exception as error:
            self.get_logger().error(f'Controller service: {error}')

    def send_trajectory(self):

        goal = FollowJointTrajectory.Goal()

        goal.trajectory.joint_names = self.joints

        point = JointTrajectoryPoint()
        point.positions = self.target
        point.time_from_start.sec = 3

        goal.trajectory.points.append(point)

        self.get_logger().info('=== CONTROLLER ===')
        self.get_logger().info(
            f'Initial positions: {self.initial_joint_states}'
        )
        self.get_logger().info(
            f'Command target: {self.target}'
        )

        future = self.action_client.send_goal_async(
            goal,
            feedback_callback=self.feedback_callback
        )

        future.add_done_callback(self.goal_response)

    def feedback_callback(self, feedback_msg):

        feedback = feedback_msg.feedback

        self.feedback = {
            'desired': list(feedback.desired.positions),
            'actual': list(feedback.actual.positions),
            'error': list(feedback.error.positions)
        }

    def goal_response(self, future):

        handle = future.result()

        if not handle.accepted:
            self.get_logger().error('CONTROLLER: GOAL REJECTED')
            self.finish()
            return

        self.get_logger().info('CONTROLLER: GOAL ACCEPTED')

        handle.get_result_async().add_done_callback(
            self.result_callback
        )

    def result_callback(self, future):

        result = future.result().result

        self.get_logger().info(
            f'CONTROLLER RESULT: {result.error_code}'
        )

        self.get_logger().info(
            f'CONTROLLER MESSAGE: {result.error_string}'
        )

        self.goal_done = True

        self.create_timer(2.0, self.finish)

    def inspect_gazebo(self):

        self.get_logger().info('=== GAZEBO TRANSPORT ===')

        try:
            result = subprocess.run(
                ['gz', 'topic', '-l'],
                capture_output=True,
                text=True,
                timeout=5
            )

            topics = result.stdout.splitlines()

            matches = [
                topic for topic in topics
                if 'gripper' in topic.lower()
                or 'joint' in topic.lower()
            ]

            for topic in matches:
                self.get_logger().info(f'GZ TOPIC: {topic}')

            if not matches:
                self.get_logger().warning(
                    'No se encontraron tópicos de joints en Gazebo.'
                )

        except Exception as error:
            self.get_logger().error(f'Gazebo inspection: {error}')

    def finish(self):

        self.timer.cancel()

        self.get_logger().info('=== FINAL AUDIT ===')

        self.get_logger().info(
            f'JOINT_STATES INITIAL: {self.initial_joint_states}'
        )

        self.get_logger().info(
            f'JOINT_STATES FINAL: {self.final_joint_states}'
        )

        self.get_logger().info(
            f'DYNAMIC_JOINT_STATES: {self.dynamic_states}'
        )

        self.get_logger().info(
            f'ACTION FEEDBACK: {self.feedback}'
        )

        for joint in self.joints:

            initial = self.initial_joint_states.get(joint)
            final = self.final_joint_states.get(joint)

            if initial is not None and final is not None:

                delta = final - initial

                self.get_logger().info(
                    f'{joint}: initial={initial:.8f}, '
                    f'final={final:.8f}, delta={delta:.8f}'
                )

        self.inspect_gazebo()

        self.get_logger().warning(
            'NOTA: los valores internos de write() de GazeboSimSystem '
            'no son accesibles mediante las interfaces ROS estándar.'
        )

        self.get_logger().info('AUDITORÍA FINALIZADA.')

        rclpy.shutdown()


def main(args=None):

    rclpy.init(args=args)

    node = GripperFullAudit()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
