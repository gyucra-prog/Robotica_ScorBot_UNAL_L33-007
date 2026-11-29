#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from control_msgs.msg import JointTrajectoryControllerState
from sensor_msgs.msg import JointState


JOINTS = ("gripper", "gripper_mimic")

CONTROLLER_STATE_TOPIC = (
    "/gripper_trajectory_controller/controller_state"
)

JOINT_STATE_TOPIC = "/joint_states"


class GripperDiagnostics(Node):

    def __init__(self):
        super().__init__("gripper_diagnostics")

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.controller_state = None
        self.joint_state = None

        self.controller_time = None
        self.joint_time = None

        self.create_subscription(
            JointTrajectoryControllerState,
            CONTROLLER_STATE_TOPIC,
            self.controller_callback,
            qos,
        )

        self.create_subscription(
            JointState,
            JOINT_STATE_TOPIC,
            self.joint_callback,
            qos,
        )

        self.create_timer(0.2, self.print_diagnostics)

        self.get_logger().info(
            "Monitor de diagnostico del gripper iniciado."
        )

    def controller_callback(self, msg):
        self.controller_state = msg
        self.controller_time = self.get_clock().now()

    def joint_callback(self, msg):
        self.joint_state = msg
        self.joint_time = self.get_clock().now()

    @staticmethod
    def get_position(names, positions, joint):
        if joint not in names:
            return None

        index = names.index(joint)

        if index >= len(positions):
            return None

        return positions[index]

    @staticmethod
    def format_value(value):
        if value is None:
            return "SIN DATO"

        return f"{value:+.6f}"

    def print_diagnostics(self):
        if self.controller_state is None:
            self.get_logger().warning(
                "Esperando controller_state...",
                throttle_duration_sec=3.0,
            )
            return

        if self.joint_state is None:
            self.get_logger().warning(
                "Esperando /joint_states...",
                throttle_duration_sec=3.0,
            )
            return

        msg = self.controller_state

        print("\n" + "=" * 72)
        print("             DIAGNOSTICO DE LA PINZA")
        print("=" * 72)

        print(
            f"{'ARTICULACION':<18}"
            f"{'REFERENCE':>14}"
            f"{'FEEDBACK':>14}"
            f"{'ERROR':>14}"
            f"{'JOINT_STATE':>14}"
        )

        for joint in JOINTS:
            reference = self.get_position(
                msg.joint_names,
                msg.reference.positions,
                joint,
            )

            feedback = self.get_position(
                msg.joint_names,
                msg.feedback.positions,
                joint,
            )

            error = self.get_position(
                msg.joint_names,
                msg.error.positions,
                joint,
            )

            joint_state = self.get_position(
                self.joint_state.name,
                self.joint_state.position,
                joint,
            )

            print(
                f"{joint:<18}"
                f"{self.format_value(reference):>14}"
                f"{self.format_value(feedback):>14}"
                f"{self.format_value(error):>14}"
                f"{self.format_value(joint_state):>14}"
            )

        print("-" * 72)
        print(
            f"Controller state: {self.controller_time.nanoseconds / 1e9:.3f}"
        )
        print(
            f"Joint state:      {self.joint_time.nanoseconds / 1e9:.3f}"
        )
        print("=" * 72, flush=True)


def main(args=None):
    rclpy.init(args=args)

    node = GripperDiagnostics()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
