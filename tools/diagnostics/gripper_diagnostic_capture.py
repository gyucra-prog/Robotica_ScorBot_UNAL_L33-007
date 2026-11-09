#!/usr/bin/env python3

import csv
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from sensor_msgs.msg import JointState
from control_msgs.msg import DynamicJointState
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


JOINTS = ["gripper", "gripper_mimic"]
ACTION = "/gripper_trajectory_controller/follow_joint_trajectory"


class GripperDiagnostic(Node):

    def __init__(self):
        super().__init__("gripper_diagnostic_capture")

        self.client = ActionClient(
            self, FollowJointTrajectory, ACTION
        )

        self.controller_state = None
        self.joint_state = None
        self.dynamic_state = None

        self.samples = []
        self.actions = []
        self.stage = "IDLE"
        self.start_time = time.monotonic()

        self.create_subscription(
            JointTrajectoryControllerState,
            "/gripper_trajectory_controller/controller_state",
            self.controller_callback, 10
        )

        self.create_subscription(
            JointState, "/joint_states",
            self.joint_callback, 10
        )

        self.create_subscription(
            DynamicJointState, "/dynamic_joint_states",
            self.dynamic_callback, 10
        )

        self.create_timer(0.02, self.capture)

    def controller_callback(self, msg):
        self.controller_state = msg

    def joint_callback(self, msg):
        self.joint_state = msg

    def dynamic_callback(self, msg):
        self.dynamic_state = msg

    def capture(self):
        if self.stage == "IDLE" or self.controller_state is None:
            return

        state = self.controller_state
        elapsed = time.monotonic() - self.start_time

        for joint in JOINTS:
            row = {
                "time": round(elapsed, 4),
                "stage": self.stage,
                "joint": joint
            }

            if joint in state.joint_names:
                i = state.joint_names.index(joint)

                for field in ("reference", "feedback", "error", "output"):
                    point = getattr(state, field)
                    values = point.positions
                    row[field] = values[i] if i < len(values) else None
            else:
                for field in ("reference", "feedback", "error", "output"):
                    row[field] = None

            msg = self.joint_state
            if msg and joint in msg.name:
                i = msg.name.index(joint)
                for field in ("position", "velocity", "effort"):
                    values = getattr(msg, field)
                    row["joint_" + field] = (
                        values[i] if i < len(values) else None
                    )
            else:
                for field in ("position", "velocity", "effort"):
                    row["joint_" + field] = None

            dynamic = self.dynamic_state
            row["dynamic_effort"] = None

            if dynamic and joint in dynamic.joint_names:
                i = dynamic.joint_names.index(joint)
                interfaces = dynamic.interface_values[i]

                if "effort" in interfaces.interface_names:
                    j = interfaces.interface_names.index("effort")
                    row["dynamic_effort"] = interfaces.values[j]

            self.samples.append(row)

    def wait_until(self, condition, timeout, description, executor):
        deadline = time.monotonic() + timeout

        while rclpy.ok() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)

            if condition():
                return True

        self.get_logger().error(f"Timeout: {description}")
        return False

    def execute(self, stage, positions, executor):
        self.stage = stage

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS

        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start = Duration(sec=3)

        goal.trajectory.points = [point]
        goal.goal_time_tolerance = Duration(sec=2)

        self.get_logger().info(
            f"{stage}: objetivo {positions}"
        )

        send_future = self.client.send_goal_async(goal)

        executor.spin_until_future_complete(
            send_future, timeout_sec=10.0
        )

        if not send_future.done():
            self.actions.append({"stage": stage, "error": "Goal timeout"})
            self.stage = "IDLE"
            return

        handle = send_future.result()

        if not handle.accepted:
            self.actions.append({"stage": stage, "accepted": False})
            self.stage = "IDLE"
            return

        result_future = handle.get_result_async()

        executor.spin_until_future_complete(
            result_future, timeout_sec=15.0
        )

        if not result_future.done():
            self.actions.append({"stage": stage, "error": "Result timeout"})
        else:
            response = result_future.result()
            self.actions.append({
                "stage": stage,
                "accepted": True,
                "status": response.status,
                "error_code": response.result.error_code,
                "error_string": response.result.error_string
            })

        self.stage = "IDLE"

    def save(self):
        if not self.samples:
            self.get_logger().error("No hay muestras")
            return

        filename = (
            "/tmp/gripper_capture_"
            + datetime.now().strftime("%Y%m%d_%H%M%S")
            + ".csv"
        )

        with open(filename, "w", newline="") as f:
            writer = csv.DictWriter(
                f, fieldnames=self.samples[0].keys()
            )
            writer.writeheader()
            writer.writerows(self.samples)

        print("\nACCIONES")
        for action in self.actions:
            print(action)

        print("\nRESUMEN")

        fields = [
            "reference", "feedback", "error", "output",
            "joint_position", "joint_velocity",
            "joint_effort", "dynamic_effort"
        ]

        for stage in ("OPEN", "CLOSE"):
            for joint in JOINTS:
                rows = [
                    r for r in self.samples
                    if r["stage"] == stage and r["joint"] == joint
                ]

                print(f"\n{stage} / {joint}")

                for field in fields:
                    values = [
                        r[field] for r in rows
                        if r[field] is not None
                    ]

                    if values:
                        print(
                            f"{field}: "
                            f"inicial={values[0]:.6f}, "
                            f"final={values[-1]:.6f}, "
                            f"min={min(values):.6f}, "
                            f"max={max(values):.6f}"
                        )
                    else:
                        print(f"{field}: N/A")

        print(f"\nCSV: {filename}")


def main():
    rclpy.init()

    node = GripperDiagnostic()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    try:
        print("Esperando servidor de acciones...")

        if not node.client.wait_for_server(timeout_sec=15):
            raise RuntimeError("Servidor de acciones no disponible")

        print("Esperando mensajes de ROS...")

        if not node.wait_until(
            lambda: (
                node.controller_state is not None
                and node.joint_state is not None
            ),
            15,
            "controller_state o joint_states",
            executor
        ):
            return

        print("Captura inicializada.")

        node.execute("OPEN", [0.025, -0.025], executor)
        time.sleep(1)

        node.execute("CLOSE", [0.0, 0.0], executor)
        time.sleep(1)

        node.save()

    except Exception as exc:
        node.get_logger().error(str(exc))

    finally:
        executor.remove_node(node)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
