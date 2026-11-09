#!/usr/bin/env python3

import csv
import time
from pathlib import Path
from datetime import datetime

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from control_msgs.msg import JointTrajectoryControllerState


class ScorbotMonitor(Node):

    def __init__(self):
        super().__init__('scorbot_monitor')

        self.period = 0.1
        self.last_joint_sample = 0.0
        self.last_controller_sample = 0.0
        self.latest_positions = {}
        self.latest_joint_stamp = ''

        base = Path.home() / 'robotica/robot_description_ws/logs'
        base.mkdir(parents=True, exist_ok=True)

        session = datetime.now().strftime('%Y%m%d_%H%M%S')

        self.files = {
            'joint': open(base / f'joint_states_{session}.csv',
                          'w', newline=''),
            'controller': open(base / f'controller_state_{session}.csv',
                               'w', newline=''),
            'comparison': open(base / f'comparison_{session}.csv',
                               'w', newline='')
        }

        self.writers = {
            'joint': csv.writer(self.files['joint']),
            'controller': csv.writer(self.files['controller']),
            'comparison': csv.writer(self.files['comparison'])
        }

        self.writers['joint'].writerow([
            'timestamp', 'joint', 'position', 'velocity', 'effort'
        ])

        self.writers['controller'].writerow([
            'timestamp', 'joint', 'desired', 'actual', 'error'
        ])

        self.writers['comparison'].writerow([
            'timestamp', 'joint', 'desired', 'actual',
            'error', 'joint_states', 'actual_minus_joint_states'
        ])

        self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_callback,
            10
        )

        self.create_subscription(
            JointTrajectoryControllerState,
            '/joint_trajectory_controller/controller_state',
            self.controller_callback,
            10
        )

        self.get_logger().info(
            f'Registrando datos en: {base}'
        )

    def stamp(self, header):
        return (
            f'{header.stamp.sec}.'
            f'{header.stamp.nanosec:09d}'
        )

    def joint_callback(self, msg):
        now = time.monotonic()

        if now - self.last_joint_sample < self.period:
            return

        self.last_joint_sample = now
        timestamp = self.stamp(msg.header)
        self.latest_joint_stamp = timestamp

        for i, name in enumerate(msg.name):
            position = msg.position[i] if i < len(msg.position) else ''
            velocity = msg.velocity[i] if i < len(msg.velocity) else ''
            effort = msg.effort[i] if i < len(msg.effort) else ''

            self.latest_positions[name] = position

            self.writers['joint'].writerow([
                timestamp, name, position, velocity, effort
            ])

        self.files['joint'].flush()

    def controller_callback(self, msg):
        now = time.monotonic()

        if now - self.last_controller_sample < self.period:
            return

        self.last_controller_sample = now
        timestamp = self.stamp(msg.header)

        for i, name in enumerate(msg.joint_names):
            desired = (
                msg.reference.positions[i]
                if i < len(msg.reference.positions) else ''
            )

            actual = (
                msg.feedback.positions[i]
                if i < len(msg.feedback.positions) else ''
            )

            error = (
                msg.error.positions[i]
                if i < len(msg.error.positions) else ''
            )

            measured = self.latest_positions.get(name, '')

            self.writers['controller'].writerow([
                timestamp, name, desired, actual, error
            ])

            difference = (
                actual - measured
                if isinstance(actual, (int, float))
                and isinstance(measured, (int, float))
                else ''
            )

            self.writers['comparison'].writerow([
                timestamp,
                name,
                desired,
                actual,
                error,
                measured,
                difference
            ])

        for file in self.files.values():
            file.flush()

    def destroy_node(self):
        for file in self.files.values():
            file.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = ScorbotMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
