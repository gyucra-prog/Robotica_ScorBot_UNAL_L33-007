#!/usr/bin/env python3

import csv
import os
import re
import subprocess
import time
import xml.etree.ElementTree as ET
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


ROOT = "/home/lee/robotica/robot_description_ws"
SDF = "/tmp/scorbot_test.sdf"

JOINTS = ["gripper", "gripper_mimic"]

ACTION = (
    "/gripper_trajectory_controller/"
    "follow_joint_trajectory"
)

STATE_TOPIC = (
    "/gripper_trajectory_controller/controller_state"
)

GAZEBO_TOPICS = [
    "/world/scorbot_world/pose/info",
    "/world/scorbot_world/dynamic_pose/info"
]


class FullDiagnostic(Node):

    def __init__(self, output_dir):
        super().__init__("scorbot_full_diagnostic")

        self.output_dir = output_dir
        self.client = ActionClient(
            self, FollowJointTrajectory, ACTION
        )

        self.controller = None
        self.joints = None
        self.dynamic = None

        self.stage = "IDLE"
        self.samples = []
        self.actions = []

        self.start = time.monotonic()

        self.create_subscription(
            JointTrajectoryControllerState,
            STATE_TOPIC,
            self.controller_cb, 20
        )

        self.create_subscription(
            JointState,
            "/joint_states",
            self.joints_cb, 20
        )

        self.create_subscription(
            DynamicJointState,
            "/dynamic_joint_states",
            self.dynamic_cb, 20
        )

        self.create_timer(0.02, self.capture)

    def controller_cb(self, msg):
        self.controller = msg

    def joints_cb(self, msg):
        self.joints = msg

    def dynamic_cb(self, msg):
        self.dynamic = msg

    def capture(self):
        if self.stage == "IDLE":
            return

        elapsed = time.monotonic() - self.start

        for joint in JOINTS:
            row = {
                "time": round(elapsed, 4),
                "stage": self.stage,
                "joint": joint
            }

            state = self.controller

            if state and joint in state.joint_names:
                i = state.joint_names.index(joint)

                for field in (
                    "reference", "feedback", "error", "output"
                ):
                    values = getattr(state, field).positions
                    row[field] = values[i] if i < len(values) else None
            else:
                for field in (
                    "reference", "feedback", "error", "output"
                ):
                    row[field] = None

            msg = self.joints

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

            msg = self.dynamic
            row["dynamic_effort"] = None

            if msg and joint in msg.joint_names:
                i = msg.joint_names.index(joint)
                interfaces = msg.interface_values[i]

                if "effort" in interfaces.interface_names:
                    j = interfaces.interface_names.index("effort")
                    row["dynamic_effort"] = interfaces.values[j]

            self.samples.append(row)

    def wait_for_topics(self, executor, timeout=20):
        deadline = time.monotonic() + timeout

        while rclpy.ok() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)

            if self.controller is not None and self.joints is not None:
                return True

        return False

    def execute(self, executor, stage, positions):
        self.stage = stage

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS

        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start = Duration(sec=3)

        goal.trajectory.points = [point]
        goal.goal_time_tolerance = Duration(sec=2)

        print(f"\n[{stage}] Objetivo: {positions}")

        future = self.client.send_goal_async(goal)

        executor.spin_until_future_complete(
            future, timeout_sec=10
        )

        if not future.done():
            self.actions.append({
                "stage": stage,
                "error": "Timeout enviando objetivo"
            })
            self.stage = "IDLE"
            return

        handle = future.result()

        if not handle.accepted:
            self.actions.append({
                "stage": stage,
                "accepted": False
            })
            self.stage = "IDLE"
            return

        result = handle.get_result_async()

        executor.spin_until_future_complete(
            result, timeout_sec=20
        )

        if not result.done():
            self.actions.append({
                "stage": stage,
                "accepted": True,
                "error": "Timeout esperando resultado"
            })
        else:
            response = result.result()

            self.actions.append({
                "stage": stage,
                "accepted": True,
                "status": response.status,
                "error_code": response.result.error_code,
                "error_string": response.result.error_string
            })

        self.stage = "IDLE"

    def save_csv(self):
        if not self.samples:
            return None

        path = os.path.join(self.output_dir, "ros_capture.csv")

        with open(path, "w", newline="") as f:
            writer = csv.DictWriter(
                f, fieldnames=self.samples[0].keys()
            )
            writer.writeheader()
            writer.writerows(self.samples)

        return path


def run_command(name, command, report, timeout=20):
    report.write(f"\n\n========== {name} ==========\n")
    report.flush()

    try:
        result = subprocess.run(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=timeout
        )
        report.write(result.stdout)
        report.write(f"\nEXIT CODE: {result.returncode}\n")
    except Exception as exc:
        report.write(f"ERROR: {exc}\n")

    report.flush()


def inspect_sdf(report):
    report.write("\n\n========== SDF JOINTS ==========\n")

    if not os.path.isfile(SDF):
        report.write(f"No existe: {SDF}\n")
        return

    try:
        root = ET.parse(SDF).getroot()

        found = False

        for joint in root.iter("joint"):
            if joint.get("name") not in JOINTS:
                continue

            found = True
            report.write(f"\nJoint: {joint.get('name')}\n")
            report.write(f"Type: {joint.get('type')}\n")

            for tag in ("parent", "child"):
                element = joint.find(tag)
                report.write(
                    f"{tag}: {element.text if element is not None else 'MISSING'}\n"
                )

            axis = joint.find("axis/xyz")
            report.write(
                f"Axis: {axis.text if axis is not None else 'MISSING'}\n"
            )

            for tag in ("lower", "upper", "effort", "velocity"):
                element = joint.find(f"axis/limit/{tag}")
                report.write(
                    f"{tag}: {element.text if element is not None else 'MISSING'}\n"
                )

            report.write(
                f"Physics block: {'YES' if joint.find('physics') is not None else 'NO'}\n"
            )

        if not found:
            report.write("No se encontraron los dos joints en el SDF.\n")

    except Exception as exc:
        report.write(f"Error leyendo SDF: {exc}\n")

def gazebo_log_name(topic):
    if topic.endswith("/dynamic_pose/info"):
        return "dynamic_pose_info.log"
    return "pose_info.log"

def inspect_gazebo_logs(output_dir, report):
    report.write("\n\n========== GAZEBO POSE ANALYSIS ==========\n")

    for topic in GAZEBO_TOPICS:
        filename = gazebo_log_name(topic)
        path = os.path.join(output_dir, filename)

        report.write(f"\nTopic: {topic}\n")

        if not os.path.isfile(path):
            report.write("Archivo no disponible\n")
            continue

        content = open(path).read()

        report.write(f"Bytes capturados: {len(content)}\n")

        for name in (
            "gripper_left",
            "gripper_right",
            "gripper_left_visual",
            "gripper_right_visual",
            "link_5"
        ):
            count = len(re.findall(re.escape(name), content))
            report.write(f"{name}: {count} apariciones\n")

        report.write(
            "Contenido completo disponible en: " + path + "\n"
        )


def main():
    rclpy.init()

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output_dir = f"/tmp/scorbot_diagnostic_{timestamp}"
    os.makedirs(output_dir)

    report_path = os.path.join(output_dir, "report.txt")
    report = open(report_path, "w")

    node = FullDiagnostic(output_dir)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    processes = []
    handles = []

    try:
        print(f"Resultados: {output_dir}")

        # 1. Inspección ROS 2
        commands = [
            (
                "HARDWARE INTERFACES",
                ["ros2", "control", "list_hardware_interfaces", "-v"]
            ),
            (
                "HARDWARE COMPONENTS",
                ["ros2", "control", "list_hardware_components", "-v"]
            ),
            (
                "CONTROLLERS",
                ["ros2", "control", "list_controllers", "-v"]
            ),
            (
                "CONTROLLER STATE TOPIC",
                ["ros2", "topic", "info", STATE_TOPIC, "-v"]
            ),
            (
                "JOINT STATES TOPIC",
                ["ros2", "topic", "info", "/joint_states", "-v"]
            ),
            (
                "DYNAMIC JOINT STATES TOPIC",
                ["ros2", "topic", "info", "/dynamic_joint_states", "-v"]
            ),
            (
                "ACTION INFO",
                ["ros2", "action", "info", ACTION]
            ),
            (
                "GAZEBO TOPICS",
                ["gz", "topic", "-l"]
            )
        ]

        for name, command in commands:
            run_command(name, command, report)

        # 2. Inspección SDF
        inspect_sdf(report)

        # 3. Iniciar captura de Gazebo Transport
        for topic in GAZEBO_TOPICS:
            filename = gazebo_log_name(topic)
            path = os.path.join(output_dir, filename)
            handle = open(path, "w")
            handles.append(handle)

            process = subprocess.Popen(
                ["gz", "topic", "-e", "-t", topic],
                stdout=handle,
                stderr=subprocess.STDOUT,
                text=True
            )

            processes.append(process)

        # 4. Esperar ROS
        print("\nEsperando mensajes ROS 2...")

        if not node.wait_for_topics(executor):
            raise RuntimeError(
                "No se reciben controller_state y joint_states"
            )

        if not node.client.wait_for_server(timeout_sec=15):
            raise RuntimeError("Action server no disponible")

        print("Captura ROS y Gazebo inicializada.")

        # 5. Captura inicial
        node.stage = "BASELINE"
        end = time.monotonic() + 2

        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.02)

        node.stage = "IDLE"

        # 6. Apertura
        node.execute(executor, "OPEN", [0.025, -0.025])

        end = time.monotonic() + 2
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.02)

        # 7. Cierre
        node.execute(executor, "CLOSE", [0.0, 0.0])

        end = time.monotonic() + 2
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.02)

        node.save_csv()

        # 8. Resultados de acciones
        report.write("\n\n========== ACTION RESULTS ==========\n")

        for action in node.actions:
            report.write(str(action) + "\n")

        # 9. Resumen de ROS
        report.write("\n\n========== ROS DATA SUMMARY ==========\n")

        for stage in ("BASELINE", "OPEN", "CLOSE"):
            for joint in JOINTS:
                rows = [
                    row for row in node.samples
                    if row["stage"] == stage
                    and row["joint"] == joint
                ]

                report.write(f"\n{stage} / {joint}\n")

                fields = [
                    "reference", "feedback", "error", "output",
                    "joint_position", "joint_velocity",
                    "joint_effort", "dynamic_effort"
                ]

                for field in fields:
                    values = [
                        row[field] for row in rows
                        if row[field] is not None
                    ]

                    if values:
                        report.write(
                            f"{field}: "
                            f"first={values[0]:.8f}, "
                            f"last={values[-1]:.8f}, "
                            f"min={min(values):.8f}, "
                            f"max={max(values):.8f}\n"
                        )
                    else:
                        report.write(f"{field}: N/A\n")

        # 10. Detener Gazebo captures
        for process in processes:
            process.terminate()

        for process in processes:
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

        for handle in handles:
            handle.close()

        inspect_gazebo_logs(output_dir, report)

        print("\n========== ACTION RESULTS ==========")
        for action in node.actions:
            print(action)

        print("\n========== ARCHIVOS GENERADOS ==========")
        print(f"Informe: {report_path}")
        print(f"CSV ROS: {output_dir}/ros_capture.csv")
        print(f"Gazebo: {output_dir}/pose_info.log")
        print(f"Gazebo dinámico: {output_dir}/dynamic_pose_info.log")

    except Exception as exc:
        print(f"\nERROR: {exc}")
        report.write(f"\nERROR GENERAL: {exc}\n")

    finally:
        for process in processes:
            if process.poll() is None:
                process.terminate()

        for handle in handles:
            if not handle.closed:
                handle.close()

        report.close()
        executor.remove_node(node)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
