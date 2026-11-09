#!/usr/bin/env python3

import time
import math
import xml.etree.ElementTree as ET
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor

from sensor_msgs.msg import JointState
from control_msgs.msg import (
    JointTrajectoryControllerState,
    FollowJointTrajectory
)
from trajectory_msgs.msg import JointTrajectoryPoint


JOINTS = ["gripper", "gripper_mimic"]

SDF_FILE = "/tmp/scorbot_test.sdf"

ACTION = "/gripper_trajectory_controller/follow_joint_trajectory"
STATE_TOPIC = "/gripper_trajectory_controller/controller_state"
JOINT_STATE_TOPIC = "/joint_states"

OPEN_POSITION = [0.025, -0.025]
CLOSE_POSITION = [0.0, 0.0]


class GripperDiagnostic(Node):

    def __init__(self):
        super().__init__("gripper_diagnostic")

        self.joint_samples = deque(maxlen=10000)
        self.controller_samples = deque(maxlen=10000)

        self.joint_state = None
        self.controller_state = None

        self.create_subscription(
            JointState,
            JOINT_STATE_TOPIC,
            self.joint_callback,
            10
        )

        self.create_subscription(
            JointTrajectoryControllerState,
            STATE_TOPIC,
            self.controller_callback,
            10
        )

        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            ACTION
        )

    def joint_callback(self, msg):
        data = dict(zip(msg.name, msg.position))

        if not all(j in data for j in JOINTS):
            return

        effort = dict(zip(msg.name, msg.effort)) if msg.effort else {}

        sample = {
            "time": time.monotonic(),
            "positions": [data[j] for j in JOINTS],
            "effort": [effort.get(j, float("nan")) for j in JOINTS]
        }

        self.joint_state = sample
        self.joint_samples.append(sample)

    def controller_callback(self, msg):
        names = list(msg.joint_names)

        def ordered_positions(point):
            values = list(point.positions)
            data = dict(zip(names, values))
            return [data.get(j, float("nan")) for j in JOINTS]

        sample = {
            "time": time.monotonic(),
            "reference": ordered_positions(msg.reference),
            "feedback": ordered_positions(msg.feedback),
            "error": ordered_positions(msg.error),
            "output": ordered_positions(msg.output)
        }

        self.controller_state = sample
        self.controller_samples.append(sample)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def audit_sdf(self):
        print("\n========== AUDITORÍA SDF ==========")

        try:
            root = ET.parse(SDF_FILE).getroot()

            for name in JOINTS:
                joint = root.find(f".//joint[@name='{name}']")

                if joint is None:
                    print(f"{name}: NO ENCONTRADA")
                    continue

                axis = joint.find("axis")
                limit = axis.find("limit") if axis is not None else None

                xyz = axis.findtext("xyz") if axis is not None else None

                print(f"\n{name}")
                print(f"  Tipo:   {joint.get('type')}")
                print(f"  Padre:  {joint.findtext('parent')}")
                print(f"  Hijo:   {joint.findtext('child')}")
                print(f"  Eje:    {xyz}")

                if limit is not None:
                    print(f"  Lower:  {limit.findtext('lower')}")
                    print(f"  Upper:  {limit.findtext('upper')}")
                    print(f"  Effort: {limit.findtext('effort')}")
                    print(f"  Vel.:   {limit.findtext('velocity')}")

        except Exception as exc:
            print(f"ERROR leyendo SDF: {exc}")

    def send_trajectory(self, label, positions):
        print(f"\n========== {label} ==========")
        print(f"Objetivo: {positions}")

        if not self.action_client.wait_for_server(timeout_sec=5.0):
            print("ERROR: servidor de acción no disponible")
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS

        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start.sec = 3

        goal.trajectory.points = [point]

        start_joint_index = len(self.joint_samples)
        start_controller_index = len(self.controller_samples)

        send_future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)

        if send_future.result() is None:
            print("ERROR: no se recibió respuesta del servidor")
            return False

        goal_handle = send_future.result()

        if not goal_handle.accepted:
            print("ERROR: trayectoria rechazada")
            return False

        print("Goal aceptado")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        if result_future.result() is None:
            print("ERROR: no se recibió resultado")
            return False

        result = result_future.result().result

        print(f"Estado acción: {result_future.result().status}")
        print(f"Error code:    {result.error_code}")
        print(f"Error string:  {result.error_string}")

        joint_data = list(self.joint_samples)[start_joint_index:]
        controller_data = list(self.controller_samples)[start_controller_index:]

        self.print_measurements(
            positions,
            joint_data,
            controller_data
        )

        return True

    def print_measurements(self, target, joint_data, controller_data):

        print("\n--- RESPUESTA DEL CONTROLADOR ---")

        if not controller_data:
            print("SIN DATOS de controller_state")
        else:
            for field in ["reference", "feedback", "error", "output"]:
                values = [s[field] for s in controller_data]
                last = values[-1]
                maximum = [
                    max(abs(v[i]) for v in values if math.isfinite(v[i]))
                    for i in range(2)
                ]

                print(
                    f"{field:10} final={last} "
                    f"máximo_abs={maximum}"
                )

        print("\n--- MOVIMIENTO REAL: /joint_states ---")

        if not joint_data:
            print("SIN DATOS de joint_states")
            return

        initial = joint_data[0]["positions"]
        final = joint_data[-1]["positions"]

        print(f"Muestras:  {len(joint_data)}")
        print(f"Inicial:   {initial}")
        print(f"Final:     {final}")
        print(f"Objetivo:  {target}")

        for i, joint in enumerate(JOINTS):
            values = [s["positions"][i] for s in joint_data]
            delta = final[i] - initial[i]
            variation = max(values) - min(values)
            error = abs(target[i] - final[i])

            efforts = [
                s["effort"][i]
                for s in joint_data
                if math.isfinite(s["effort"][i])
            ]

            effort_text = (
                f"{max(abs(e) for e in efforts):.6f}"
                if efforts else "no disponible"
            )

            print(
                f"{joint}: delta={delta:.6f}, "
                f"rango={variation:.6f}, "
                f"error_final={error:.6f}, "
                f"esfuerzo_max={effort_text}"
            )

    def run(self):
        self.audit_sdf()

        print("\n========== CONEXIONES ==========")

        self.spin_for(2.0)

        print(f"joint_states recibido: {'SI' if self.joint_state else 'NO'}")
        print(f"controller_state recibido: {'SI' if self.controller_state else 'NO'}")

        if self.joint_state:
            print(f"Posición inicial: {self.joint_state['positions']}")

        if not self.joint_state or not self.controller_state:
            print("\nERROR: faltan datos de estado. No se ejecutan trayectorias.")
            return

        self.send_trajectory("APERTURA", OPEN_POSITION)
        self.spin_for(1.0)

        self.send_trajectory("CIERRE", CLOSE_POSITION)

        print("\n========== DIAGNÓSTICO TERMINADO ==========")


def main():
    rclpy.init()
    node = GripperDiagnostic()

    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
