#!/usr/bin/env python3

import math
import time
import csv
from dataclasses import dataclass
from typing import Dict, List

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory


@dataclass
class GripperSample:
    aperture_mm: float
    target_q: float
    gripper_q: float
    gripper_mimic_q: float
    mean_q: float
    symmetry_error_mm: float
    aperture_from_joints_mm: float
    command_error_mm: float
    sample_age_s: float


class GripperEvaluator(Node):
    def __init__(self):
        super().__init__("gripper_evaluator")

        self.declare_parameter("controller", "/gripper_trajectory_controller")
        self.declare_parameter("joint_state_topic", "/joint_states")
        self.declare_parameter("settle_time", 1.5)
        self.declare_parameter("sample_time", 0.8)
        self.declare_parameter("position_tolerance_mm", 0.5)
        self.declare_parameter("command_duration", 2.0)
        self.declare_parameter("output_csv", "/tmp/gripper_evaluation.csv")

        controller = self.get_parameter("controller").value
        joint_state_topic = self.get_parameter("joint_state_topic").value

        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            f"{controller}/follow_joint_trajectory",
        )

        self.subscription = self.create_subscription(
            JointState,
            joint_state_topic,
            self.joint_state_callback,
            20,
        )

        self.latest_state: Dict[str, float] = {}
        self.latest_state_time = None
        self.results: List[GripperSample] = []

    def joint_state_callback(self, msg: JointState):
        for name, position in zip(msg.name, msg.position):
            if name in ("gripper", "gripper_mimic"):
                self.latest_state[name] = position

        if "gripper" in self.latest_state and "gripper_mimic" in self.latest_state:
            self.latest_state_time = self.get_clock().now()

    def wait_for_joint_state(self, timeout=5.0):
        start = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

            if (
                "gripper" in self.latest_state
                and "gripper_mimic" in self.latest_state
            ):
                return True

            if time.monotonic() - start > timeout:
                return False

        return False

    def wait_for_action_server(self, timeout=10.0):
        self.get_logger().info("Esperando action server...")
        return self.action_client.wait_for_server(timeout_sec=timeout)

    def send_position(self, q: float, duration: float):
        trajectory = JointTrajectory()
        trajectory.joint_names = ["gripper", "gripper_mimic"]

        point = JointTrajectoryPoint()
        point.positions = [q, q]
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = int(
            (duration - int(duration)) * 1e9
        )

        trajectory.points = [point]

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = trajectory

        future = self.action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error(f"Objetivo rechazado para q={q:.6f}")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result

        if result.error_code != 0:
            self.get_logger().error(
                f"Trajectory error: code={result.error_code}, "
                f"message='{result.error_string}'"
            )
            return False

        return True

    def collect_sample(self, aperture_mm: float):
        target_q = aperture_mm / 2000.0

        settle_time = float(self.get_parameter("settle_time").value)
        sample_time = float(self.get_parameter("sample_time").value)

        time.sleep(settle_time)

        samples = []
        start = time.monotonic()

        while rclpy.ok() and time.monotonic() - start < sample_time:
            rclpy.spin_once(self, timeout_sec=0.05)

            if (
                "gripper" in self.latest_state
                and "gripper_mimic" in self.latest_state
            ):
                samples.append(
                    (
                        self.latest_state["gripper"],
                        self.latest_state["gripper_mimic"],
                    )
                )

        if not samples:
            raise RuntimeError("No se recibieron estados de gripper.")

        g = sum(x[0] for x in samples) / len(samples)
        gm = sum(x[1] for x in samples) / len(samples)

        mean_q = (g + gm) / 2.0

        # En el modelo actual ambos joints reciben q positivo.
        # La apertura física total esperada es 2000*q [mm].
        aperture_from_joints_mm = mean_q * 2000.0

        # Diferencia angular equivalente a diferencia de recorrido físico.
        symmetry_error_mm = abs(g - gm) * 1000.0

        command_error_mm = aperture_from_joints_mm - aperture_mm

        age = 0.0
        if self.latest_state_time is not None:
            age = (
                self.get_clock().now() - self.latest_state_time
            ).nanoseconds / 1e9

        return GripperSample(
            aperture_mm=aperture_mm,
            target_q=target_q,
            gripper_q=g,
            gripper_mimic_q=gm,
            mean_q=mean_q,
            symmetry_error_mm=symmetry_error_mm,
            aperture_from_joints_mm=aperture_from_joints_mm,
            command_error_mm=command_error_mm,
            sample_age_s=age,
        )

    def print_sample(self, direction: str, sample: GripperSample):
        tol = float(
            self.get_parameter("position_tolerance_mm").value
        )

        status = "OK" if abs(sample.command_error_mm) <= tol else "REVISAR"

        print(
            f"\n[{direction}] Apertura objetivo: "
            f"{sample.aperture_mm:7.2f} mm"
        )
        print(f"  q objetivo           : {sample.target_q: .6f} m")
        print(f"  gripper              : {sample.gripper_q: .6f} m")
        print(f"  gripper_mimic        : {sample.gripper_mimic_q: .6f} m")
        print(f"  q medio              : {sample.mean_q: .6f} m")
        print(
            f"  apertura inferida    : "
            f"{sample.aperture_from_joints_mm:7.2f} mm"
        )
        print(
            f"  error apertura       : "
            f"{sample.command_error_mm:+7.3f} mm"
        )
        print(
            f"  error simetria       : "
            f"{sample.symmetry_error_mm:7.3f} mm"
        )
        print(f"  estado               : {status}")

    def run(self):
        if not self.wait_for_joint_state():
            raise RuntimeError(
                "No llegan /joint_states con gripper y gripper_mimic."
            )

        if not self.wait_for_action_server():
            raise RuntimeError(
                "No está disponible el action server "
                "/gripper_trajectory_controller/follow_joint_trajectory."
            )

        apertures = [0.0, 18.75, 37.5, 56.25, 75.0]

        print("\n=== EVALUACIÓN DEL GRIPPER ===")
        print("Puntos: 0, 18.75, 37.5, 56.25 y 75 mm")
        print("Cada prueba se ejecuta en apertura y cierre.")
        print("Relación actual evaluada: q = apertura_mm / 2000")
        print()

        # Apertura
        for aperture in apertures:
            q = aperture / 2000.0
            print(
                f"\nMoviendo a {aperture:.2f} mm "
                f"(q={q:.6f} m)..."
            )

            if not self.send_position(
                q,
                float(self.get_parameter("command_duration").value),
            ):
                continue

            sample = self.collect_sample(aperture)
            self.results.append(sample)
            self.print_sample("APERTURA", sample)

        # Cierre
        for aperture in reversed(apertures[:-1]):
            q = aperture / 2000.0
            print(
                f"\nMoviendo a {aperture:.2f} mm "
                f"(q={q:.6f} m)..."
            )

            if not self.send_position(
                q,
                float(self.get_parameter("command_duration").value),
            ):
                continue

            sample = self.collect_sample(aperture)
            self.results.append(sample)
            self.print_sample("CIERRE", sample)

        self.print_summary()
        self.write_csv()

    def print_summary(self):
        if not self.results:
            return

        errors = [abs(x.command_error_mm) for x in self.results]
        symmetry = [x.symmetry_error_mm for x in self.results]

        max_error = max(errors)
        mean_error = sum(errors) / len(errors)
        max_symmetry = max(symmetry)

        print("\n" + "=" * 60)
        print("RESUMEN DE PARÁMETROS A EVALUAR")
        print("=" * 60)

        print(f"1. Error máximo de apertura : {max_error:.3f} mm")
        print(f"2. Error medio de apertura  : {mean_error:.3f} mm")
        print(f"3. Error máximo de simetría : {max_symmetry:.3f} mm")

        print("\n4. Relación comando -> apertura")
        print("   Actual: apertura_mm = 2000 * q")
        print("   Revisar si esta relación coincide con la geometría real.")

        print("\n5. Simetría de los dos joints")
        print("   Ideal: gripper ≈ gripper_mimic")
        print("   Si divergen, revisar ejes/orígenes/limitaciones.")

        print("\n6. Límites mecánicos")
        print("   q actual esperado: 0.000000 ... 0.037500 m")
        print("   Apertura física esperada: 0 ... 75 mm")

        print("\n7. Dinámica")
        print("   Revisar overshoot, oscilación y tiempo de asentamiento.")
        print("   El script espera antes de medir para separar movimiento de error estático.")

        print("\n8. Control")
        print("   Revisar position_proportional_gain, damping/fricción")
        print("   y la respuesta de gz_ros2_control si hay error dinámico.")

        print("\n9. Geometría")
        print("   Si los joints reportan q correcto pero la apertura visual")
        print("   es incorrecta, el problema está en origin/axis/mesh/escala.")

        print("\n10. Resultado")
        print("   Si falla q -> revisar controlador/ros2_control.")
        print("   Si q es correcto pero falla apertura -> revisar URDF/mesh.")
        print("   Si apertura estática es correcta pero oscila -> revisar dinámica.")

    def write_csv(self):
        path = self.get_parameter("output_csv").value

        with open(path, "w", newline="") as f:
            writer = csv.writer(f)

            writer.writerow([
                "aperture_target_mm",
                "target_q_m",
                "gripper_q_m",
                "gripper_mimic_q_m",
                "mean_q_m",
                "aperture_from_joints_mm",
                "command_error_mm",
                "symmetry_error_mm",
                "state_age_s",
            ])

            for r in self.results:
                writer.writerow([
                    f"{r.aperture_mm:.4f}",
                    f"{r.target_q:.8f}",
                    f"{r.gripper_q:.8f}",
                    f"{r.gripper_mimic_q:.8f}",
                    f"{r.mean_q:.8f}",
                    f"{r.aperture_from_joints_mm:.4f}",
                    f"{r.command_error_mm:.4f}",
                    f"{r.symmetry_error_mm:.4f}",
                    f"{r.sample_age_s:.4f}",
                ])

        print(f"\nCSV generado: {path}")


def main():
    rclpy.init()

    node = GripperEvaluator()

    try:
        node.run()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        node.get_logger().error(str(exc))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
