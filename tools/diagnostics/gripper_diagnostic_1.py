#!/usr/bin/env python3

import time
import xml.etree.ElementTree as ET
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class GripperDiagnostic(Node):

    def __init__(self):
        super().__init__('gripper_diagnostic')

        self.joints = ['gripper', 'gripper_mimic']
        self.action_name = (
            '/gripper_trajectory_controller/follow_joint_trajectory'
        )

        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            self.action_name
        )

        self.positions = {}
        self.samples = deque(maxlen=10000)

        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            50
        )

    def joint_state_callback(self, msg):
        current = dict(zip(msg.name, msg.position))

        for joint in self.joints:
            if joint in current:
                self.positions[joint] = current[joint]

        if all(j in current for j in self.joints):
            self.samples.append((
                time.monotonic(),
                [current[j] for j in self.joints]
            ))

    def wait_for_state(self, timeout=10.0):
        start = time.monotonic()

        while time.monotonic() - start < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)

            if all(j in self.positions for j in self.joints):
                return True

        return False

    def audit_sdf(self, path):
        print('\n========== SDF AUDIT ==========')

        root = ET.parse(path).getroot()

        for name in self.joints:
            joint = root.find(f".//joint[@name='{name}']")

            print(f'\nJoint: {name}')

            if joint is None:
                print('ERROR: Joint not found in SDF')
                continue

            def value(element, tag):
                item = element.find(tag)
                return item.text.strip() if item is not None else 'N/A'

            print('Type:', joint.get('type'))
            print('Parent:', value(joint, 'parent'))
            print('Child:', value(joint, 'child'))
            print('Pose:', value(joint, 'pose'))

            axis = joint.find('axis')

            if axis is not None:
                print('Axis:', value(axis, 'xyz'))

                limit = axis.find('limit')

                if limit is not None:
                    for field in (
                        'lower', 'upper', 'effort', 'velocity'
                    ):
                        print(f'{field}:', value(limit, field))

            axis2 = joint.find('axis2')

            if axis2 is not None:
                print('Axis2:', value(axis2, 'xyz'))

    def wait_future(self, future, timeout=15.0):
        start = time.monotonic()

        while not future.done():
            rclpy.spin_once(self, timeout_sec=0.05)

            if time.monotonic() - start > timeout:
                raise TimeoutError('Action future timeout')

        return future.result()

    def execute_trajectory(self, label, targets, duration=3):
        print(f'\n========== {label} ==========')

        if not self.action_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('Gripper action server unavailable')

        initial = {
            j: self.positions[j] for j in self.joints
        }

        sample_start = len(self.samples)

        trajectory = JointTrajectory()
        trajectory.joint_names = self.joints

        point = JointTrajectoryPoint()
        point.positions = targets
        point.velocities = [0.0, 0.0]
        point.time_from_start = Duration(sec=duration)

        trajectory.points.append(point)

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory

        send_future = self.action_client.send_goal_async(goal)
        goal_handle = self.wait_future(send_future)

        if not goal_handle.accepted:
            raise RuntimeError('Trajectory goal rejected')

        print('Goal accepted:', targets)

        result_future = goal_handle.get_result_async()
        result = self.wait_future(result_future, timeout=duration + 20)

        time.sleep(0.5)

        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.05)

        final = {
            j: self.positions.get(j, float('nan'))
            for j in self.joints
        }

        observed = list(self.samples)[sample_start:]

        print('Action status:', result.status)
        print('Controller error code:', result.result.error_code)
        print('Controller error:', result.result.error_string)

        print('\nJoint measurements:')

        for index, joint in enumerate(self.joints):
            start = initial[joint]
            end = final[joint]
            delta = end - start

            values = [sample[1][index] for sample in observed]

            minimum = min(values) if values else float('nan')
            maximum = max(values) if values else float('nan')

            print(f'\n{joint}')
            print(f'  Initial: {start:.6f}')
            print(f'  Target:  {targets[index]:.6f}')
            print(f'  Final:   {end:.6f}')
            print(f'  Delta:   {delta:.6f}')
            print(f'  Range:   {minimum:.6f} to {maximum:.6f}')
            print(f'  Samples: {len(values)}')

            if abs(delta) < 0.001:
                print('  RESULT: NO SIGNIFICANT FINAL MOVEMENT')
            else:
                print('  RESULT: POSITION CHANGED')

        return result.result.error_code

    def run_diagnostic(self, sdf_path):
        self.audit_sdf(sdf_path)

        print('\n========== INITIAL STATE ==========')

        if not self.wait_for_state():
            raise RuntimeError('Joint states not received')

        for joint in self.joints:
            print(f'{joint}: {self.positions[joint]:.6f}')

        print('\n========== ACTION SERVER ==========')

        if not self.action_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('Action server unavailable')

        self.execute_trajectory(
            'OPEN GRIPPER',
            [0.025, -0.025]
        )

        self.execute_trajectory(
            'CLOSE GRIPPER',
            [0.0, 0.0]
        )

        print('\n========== DIAGNOSTIC FINISHED ==========')


def main():
    rclpy.init()

    node = GripperDiagnostic()

    sdf_path = (
        '/tmp/scorbot_test.sdf'
    )

    try:
        node.run_diagnostic(sdf_path)

    except Exception as error:
        node.get_logger().error(str(error))

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
