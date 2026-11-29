#!/usr/bin/env python3

import csv
import math
import statistics
import time

from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.parameter import Parameter

from action_msgs.msg import GoalStatus
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


class ScorbotValidation(Node):

    def __init__(self):
        super().__init__(
            'scorbot_validation_10_cycles',
            parameter_overrides=[
                Parameter('use_sim_time', value=True)
            ]
        )

        self.joints = [
            'joint_1',
            'joint_2',
            'joint_3',
            'joint_4',
            'joint_5'
        ]

        self.limits = {
            'joint_1': (-3.14, 3.14, 1.5),
            'joint_2': (-1.57, 1.57, 1.5),
            'joint_3': (-1.57, 1.57, 1.5),
            'joint_4': (-1.83, 1.83, 2.0),
            'joint_5': (-1.22, 1.22, 2.0)
        }

        self.offsets = {
            'joint_1': 0.25,
            'joint_2': 0.20,
            'joint_3': -0.20,
            'joint_4': 0.25,
            'joint_5': -0.15
        }

        self.positions = {}
        self.samples = []

        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.state_callback,
            100
        )

        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/joint_trajectory_controller/follow_joint_trajectory'
        )

        self.output_dir = (
            Path.home() /
            'robotica' /
            'scorbot_resultados_10_ciclos'
        )

        self.output_dir.mkdir(
            parents=True,
            exist_ok=True
        )

        self.get_logger().info(
            'Validador SCORBOT de 10 ciclos iniciado.'
        )

    # -------------------------------------------------
    # RECEPCION DE ESTADOS
    # -------------------------------------------------

    def state_callback(self, msg):

        stamp_ns = (
            msg.header.stamp.sec * 1_000_000_000
            + msg.header.stamp.nanosec
        )

        if stamp_ns <= 0:
            return

        indices = {
            name: i
            for i, name in enumerate(msg.name)
        }

        positions = {}
        velocities = {}
        efforts = {}

        for joint in self.joints:

            if joint not in indices:
                return

            i = indices[joint]

            if i >= len(msg.position):
                return

            position = msg.position[i]

            if not math.isfinite(position):
                return

            positions[joint] = position

            velocity = (
                msg.velocity[i]
                if i < len(msg.velocity)
                else float('nan')
            )

            velocities[joint] = (
                velocity if math.isfinite(velocity)
                else float('nan')
            )

            effort = (
                msg.effort[i]
                if i < len(msg.effort)
                else float('nan')
            )

            efforts[joint] = (
                effort if math.isfinite(effort)
                else float('nan')
            )

        self.positions = positions

        self.samples.append({
            'stamp_ns': stamp_ns,
            'position': positions.copy(),
            'velocity': velocities,
            'effort': efforts
        })

    # -------------------------------------------------
    # ESPERA Y SINCRONIZACION
    # -------------------------------------------------

    def spin_until(self, future, timeout=60.0):

        start = time.monotonic()

        while rclpy.ok() and not future.done():

            rclpy.spin_once(
                self,
                timeout_sec=0.02
            )

            if time.monotonic() - start > timeout:
                raise TimeoutError(
                    'Tiempo de espera agotado.'
                )

        if not future.done():
            raise RuntimeError('ROS 2 dejó de ejecutarse.')

        return future.result()

    def wait_for_clock(self):

        deadline = time.monotonic() + 15.0

        while rclpy.ok():

            now = self.get_clock().now().nanoseconds

            if now > 0:
                return

            rclpy.spin_once(self, timeout_sec=0.1)

            if time.monotonic() > deadline:
                raise TimeoutError(
                    'No se recibió el reloj de simulación.'
                )

        raise RuntimeError('ROS 2 detenido.')

    def wait_for_state(self):

        self.get_logger().info(
            'Esperando posiciones articulares...'
        )

        deadline = time.monotonic() + 15.0

        while rclpy.ok():

            rclpy.spin_once(self, timeout_sec=0.1)

            if all(j in self.positions for j in self.joints):
                return

            if time.monotonic() > deadline:
                raise TimeoutError(
                    'No se recibieron los cinco ejes.'
                )

        raise RuntimeError('ROS 2 detenido.')

    def wait_until_sim_time(self, target_ns):

        deadline = time.monotonic() + 60.0

        while rclpy.ok():

            now = self.get_clock().now().nanoseconds

            if now >= target_ns:
                return

            rclpy.spin_once(self, timeout_sec=0.02)

            if time.monotonic() > deadline:
                raise TimeoutError(
                    'El reloj de simulación no avanzó.'
                )

    # -------------------------------------------------
    # VALIDACION DE POSICIONES
    # -------------------------------------------------

    def validate_target(self, initial, target):

        for joint in self.joints:

            lower, upper, max_velocity = self.limits[joint]

            if not lower <= target[joint] <= upper:
                raise ValueError(
                    f'{joint}: objetivo fuera de límites.'
                )

            if max_velocity <= 0:
                raise ValueError(
                    f'{joint}: límite de velocidad inválido.'
                )

    # -------------------------------------------------
    # GENERACION DE TRAYECTORIA
    # -------------------------------------------------

    def make_point(self, positions, seconds):

        point = JointTrajectoryPoint()

        point.positions = [
            positions[j] for j in self.joints
        ]

        point.velocities = [
            0.0 for _ in self.joints
        ]

        point.accelerations = [
            0.0 for _ in self.joints
        ]

        point.time_from_start = Duration(
            seconds=float(seconds)
        ).to_msg()

        return point

    def execute_cycle(self, initial, target, cycle):

        # Verificar que el ciclo anterior terminó
        # correctamente en la posición inicial.

        for joint in self.joints:

            error = abs(
                self.positions[joint] - initial[joint]
            )

            if error > 0.02:
                raise RuntimeError(
                    f'{joint}: posición incorrecta antes '
                    f'del ciclo {cycle}. Error={error:.5f} rad'
                )

        self.samples.clear()

        goal = FollowJointTrajectory.Goal()

        goal.trajectory.joint_names = self.joints

        # Inicio programado con reloj de simulación.
        start_time = (
            self.get_clock().now()
            + Duration(seconds=2.0)
        )

        start_ns = start_time.nanoseconds

        goal.trajectory.header.stamp = (
            start_time.to_msg()
        )

        # Una única trayectoria coordinada.
        #
        # 0 s  : posición inicial
        # 5 s  : objetivo
        # 7 s  : fin de pausa en objetivo
        # 12 s : regreso
        # 16 s : fin de pausa final

        goal.trajectory.points = [
            self.make_point(initial, 0),
            self.make_point(target, 5),
            self.make_point(target, 7),
            self.make_point(initial, 12),
            self.make_point(initial, 16)
        ]

        self.get_logger().info(
            f'Ciclo {cycle}/10: enviando trayectoria.'
        )

        self.get_logger().info(
            f'Ciclo {cycle}: inicio programado = {start_ns / 1e9:.6f} s'
        )

        for joint in self.joints:
            self.get_logger().info(
                f'Ciclo {cycle}: {joint}: '
                f'inicial={initial[joint]:.6f} rad, '
                f' objetivo={target[joint]:.6f} rad'
            )

        send_future = self.action_client.send_goal_async(
            goal
        )

        goal_handle = self.spin_until(
            send_future,
            timeout=20.0
        )

        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError(
                f'Ciclo {cycle}: trayectoria rechazada.'
            )

        result_future = goal_handle.get_result_async()

        wrapped_result = self.spin_until(
            result_future,
            timeout=60.0
        )

        if wrapped_result is None:
            raise RuntimeError(
                'No se recibió resultado del controlador.'
            )

        if wrapped_result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(
                f'Ciclo {cycle}: estado de acción '
                f'{wrapped_result.status}.'
            )

        result = wrapped_result.result

        if result.error_code != (
            FollowJointTrajectory.Result.SUCCESSFUL
        ):
            raise RuntimeError(
                f'Ciclo {cycle}: '
                f'{result.error_string}'
            )

        end_ns = start_ns + 16_000_000_000

        # Asegurar que el reloj ha alcanzado
        # el final programado de la trayectoria.

        self.wait_until_sim_time(end_ns)

        self.get_logger().info(
            f'Ciclo {cycle}: trayectoria completada.'
        )

        return start_ns, end_ns

    # -------------------------------------------------
    # SELECCION DE VENTANAS TEMPORALES
    # -------------------------------------------------

    def get_window(self, start_ns, start_sec, end_sec):

        a = start_ns + int(start_sec * 1e9)
        b = start_ns + int(end_sec * 1e9)

        return [
            s for s in self.samples
            if a <= s['stamp_ns'] <= b
        ]

    @staticmethod
    def calculate_effort_stats(samples, joint):
        values = [
            sample['effort'][joint]
            for sample in samples
            if math.isfinite(sample['effort'][joint])
        ]
        missing = len(samples) - len(values)

        if not values:
            return {
                'max_abs': float('nan'),
                'min': float('nan'),
                'max': float('nan'),
                'mean': float('nan'),
                'rms': float('nan'),
                'valid': 0,
                'missing': missing
            }

        return {
            'max_abs': max(abs(value) for value in values),
            'min': min(values),
            'max': max(values),
            'mean': statistics.mean(values),
            'rms': math.sqrt(statistics.mean(value * value for value in values)),
            'valid': len(values),
            'missing': missing
        }

    # -------------------------------------------------
    # CALCULO DE METRICAS
    # -------------------------------------------------

    def calculate_metrics(
        self,
        initial,
        target,
        start_ns
    ):

        target_samples = self.get_window(
            start_ns, 5, 7
        )

        return_samples = self.get_window(
            start_ns, 14, 16
        )

        movement_samples = (
            self.get_window(start_ns, 0, 5)
            + self.get_window(start_ns, 7, 12)
        )

        if len(target_samples) < 5:
            raise RuntimeError(
                'Muestras insuficientes en objetivo.'
            )

        if len(return_samples) < 5:
            raise RuntimeError(
                'Muestras insuficientes en reposo final.'
            )

        metrics = {}

        for joint in self.joints:

            target_errors = [
                s['position'][joint] - target[joint]
                for s in target_samples
            ]

            return_errors = [
                s['position'][joint] - initial[joint]
                for s in return_samples
            ]

            velocities = [
                abs(s['velocity'][joint])
                for s in movement_samples
                if math.isfinite(s['velocity'][joint])
            ]

            stable_positions = [
                s['position'][joint]
                for s in return_samples
            ]

            effort_phases = {
                'movement': self.calculate_effort_stats(movement_samples, joint),
                'target': self.calculate_effort_stats(target_samples, joint),
                'return': self.calculate_effort_stats(return_samples, joint)
            }

            final_sample = max(
                return_samples,
                key=lambda s: s['stamp_ns']
            )

            final_position = (
                final_sample['position'][joint]
            )

            final_error = (
                final_position - initial[joint]
            )

            metrics[joint] = {

                'target_mean_abs': statistics.mean(
                    abs(x) for x in target_errors
                ),

                'target_max_abs': max(
                    abs(x) for x in target_errors
                ),

                'target_rms': math.sqrt(
                    statistics.mean(
                        x * x for x in target_errors
                    )
                ),

                'return_mean_abs': statistics.mean(
                    abs(x) for x in return_errors
                ),

                'return_max_abs': max(
                    abs(x) for x in return_errors
                ),

                'return_rms': math.sqrt(
                    statistics.mean(
                        x * x for x in return_errors
                    )
                ),

                'max_velocity': (
                    max(velocities)
                    if velocities else float('nan')
                ),

                'rms_velocity': (
                    math.sqrt(
                        statistics.mean(
                            x * x for x in velocities
                        )
                    )
                    if velocities else float('nan')
                ),

                'stability_range': (
                    max(stable_positions)
                    - min(stable_positions)
                ),

                'stability_std': statistics.pstdev(
                    stable_positions
                ),

                'final_position': final_position,
                'final_error': final_error,

                'target_samples': len(target_samples),
                'return_samples': len(return_samples)
            }

            for phase, values in effort_phases.items():
                for metric, value in values.items():
                    metrics[joint][f'{phase}_effort_{metric}'] = value

        return metrics

    # -------------------------------------------------
    # GUARDAR RESULTADOS
    # -------------------------------------------------

    def save_cycle_samples(
        self,
        cycle,
        samples,
        start_ns,
        end_ns
    ):

        filename = (
            self.output_dir
            / f'ciclo_{cycle:02d}.csv'
        )

        with open(
            filename,
            'w',
            newline=''
        ) as f:

            writer = csv.writer(f)

            writer.writerow([
                'sim_time_s',
                'joint',
                'position_rad',
                'velocity_rad_s',
                'effort'
            ])

            for sample in samples:

                stamp = sample['stamp_ns']

                if not start_ns <= stamp <= end_ns:
                    continue

                elapsed = (
                    stamp - start_ns
                ) / 1e9

                for joint in self.joints:

                    writer.writerow([
                        f'{elapsed:.6f}',
                        joint,
                        sample['position'][joint],
                        sample['velocity'][joint],
                        sample['effort'][joint]
                    ])

        return filename

    def save_metrics(self, all_results):

        filename = (
            self.output_dir
            / 'resumen_ciclos_1.csv'
        )

        fields = [
            'cycle',
            'joint',
            'target_mean_abs',
            'target_max_abs',
            'target_rms',
            'return_mean_abs',
            'return_max_abs',
            'return_rms',
            'max_velocity',
            'rms_velocity',
            'stability_range',
            'stability_std',
            'final_position',
            'final_error',
            'target_samples',
            'return_samples',
            *[
                f'{phase}_effort_{metric}'
                for phase in ('movement', 'target', 'return')
                for metric in ('max_abs', 'min', 'max', 'mean', 'rms', 'valid', 'missing')
            ]
        ]

        with open(filename, 'w', newline='') as f:

            writer = csv.DictWriter(
                f,
                fieldnames=fields
            )

            writer.writeheader()

            for cycle, metrics in all_results:

                for joint in self.joints:

                    row = {
                        'cycle': cycle,
                        'joint': joint,
                        **metrics[joint]
                    }

                    writer.writerow(row)

        return filename

    # -------------------------------------------------
    # INFORME GLOBAL
    # -------------------------------------------------

    def generate_report(self, all_results):

        filename = (
            self.output_dir
            / 'informe_final_1.txt'
        )

        with open(filename, 'w') as f:

            f.write(
                'VALIDACION SCORBOT-ER 5PLUS\n'
                'REPETIBILIDAD: 10 CICLOS\n\n'
            )

            f.write(
                f'Ciclos completados: {len(all_results)}/10\n\n'
            )

            f.write(
                'ESTADISTICAS DE POSICION FINAL\n\n'
            )

            for joint in self.joints:

                positions = [
                    metrics[joint]['final_position']
                    for _, metrics in all_results
                ]

                errors = [
                    metrics[joint]['final_error']
                    for _, metrics in all_results
                ]

                f.write(f'{joint}\n')

                f.write(
                    f'  Error medio absoluto: '
                    f'{statistics.mean(abs(x) for x in errors):.8f} rad\n'
                )

                f.write(
                    f'  Error máximo absoluto: '
                    f'{max(abs(x) for x in errors):.8f} rad\n'
                )

                f.write(
                    f'  Desviación entre ciclos: '
                    f'{statistics.pstdev(positions):.8f} rad\n'
                )

                f.write(
                    f'  Posición media final: '
                    f'{statistics.mean(positions):.8f} rad\n\n'
                )

            f.write('ESTADISTICAS DE EFFORT POR ARTICULACION\\n')
            f.write('Unidades esperadas: N·m para joints rotacionales.\\n')
            f.write('max_abs: maximo valor absoluto; RMS: valor eficaz.\\n\\n')

            for joint in self.joints:
                f.write(f'{joint}\\n')

                for phase, label in (
                    ('movement', 'Movimiento'),
                    ('target', 'Pausa en objetivo'),
                    ('return', 'Pausa en retorno')
                ):
                    rows = [metrics[joint] for _, metrics in all_results]
                    valid = sum(row[f'{phase}_effort_valid'] for row in rows)
                    missing = sum(row[f'{phase}_effort_missing'] for row in rows)

                    max_abs_values = [
                        row[f'{phase}_effort_max_abs'] for row in rows
                        if math.isfinite(row[f'{phase}_effort_max_abs'])
                    ]
                    min_values = [
                        row[f'{phase}_effort_min'] for row in rows
                        if math.isfinite(row[f'{phase}_effort_min'])
                    ]
                    max_values = [
                        row[f'{phase}_effort_max'] for row in rows
                        if math.isfinite(row[f'{phase}_effort_max'])
                    ]
                    means = [
                        row[f'{phase}_effort_mean'] for row in rows
                        if math.isfinite(row[f'{phase}_effort_mean'])
                    ]
                    rms_terms = [
                        (row[f'{phase}_effort_rms'], row[f'{phase}_effort_valid'])
                        for row in rows
                        if math.isfinite(row[f'{phase}_effort_rms'])
                        and row[f'{phase}_effort_valid'] > 0
                    ]

                    total_valid = sum(count for _, count in rms_terms)
                    rms_value = (
                        math.sqrt(sum(rms ** 2 * count for rms, count in rms_terms) / total_valid)
                        if total_valid else float('nan')
                    )

                    f.write(
                        f'  {label}: max_abs={max(max_abs_values, default=float("nan")):.6f} N·m | '
                        f'min={min(min_values, default=float("nan")):.6f} N·m | '
                        f'max={max(max_values, default=float("nan")):.6f} N·m | '
                        f'media={statistics.mean(means) if means else float("nan"):.6f} N·m | '
                        f'RMS={rms_value:.6f} N·m | validas={valid} | ausentes={missing}\\n'
                    )

                f.write('\\n')

            f.write(
                'Los resultados representan estados simulados '
                'de Gazebo, no mediciones de un robot físico.\n'
            )

        return filename

    # -------------------------------------------------
    # DIAGNOSTICO EFFORT
    # -------------------------------------------------

    def report_effort(self, all_results):

        print('\\nDIAGNOSTICO DE INTERFAZ EFFORT POR CICLO')

        for joint in self.joints:
            valid = sum(
                metrics[joint]['movement_effort_valid']
                + metrics[joint]['target_effort_valid']
                + metrics[joint]['return_effort_valid']
                for _, metrics in all_results
            )
            missing = sum(
                metrics[joint]['movement_effort_missing']
                + metrics[joint]['target_effort_missing']
                + metrics[joint]['return_effort_missing']
                for _, metrics in all_results
            )

            print(
                f'{joint}: muestras válidas={valid} | '
                f'muestras ausentes/NaN={missing}'
            )

    # -------------------------------------------------
    # EJECUCION COMPLETA
    # -------------------------------------------------

    def run_test(self):

        self.wait_for_clock()
        self.wait_for_state()

        if not self.action_client.wait_for_server(
            timeout_sec=10.0
        ):
            raise RuntimeError(
                'Action server no disponible.'
            )

        initial = {
            j: self.positions[j]
            for j in self.joints
        }

        target = {
            j: initial[j] + self.offsets[j]
            for j in self.joints
        }

        self.validate_target(initial, target)

        print('\nPOSICIONES INICIALES')

        for j in self.joints:
            print(f'{j}: {initial[j]:.6f} rad')

        print('\nPOSICIONES OBJETIVO')

        for j in self.joints:
            print(f'{j}: {target[j]:.6f} rad')

        print('\nPROTOCOLO: 10 CICLOS')
        print('Duración por ciclo: 16 segundos de simulación.')

        input(
            '\nVerifica el entorno de simulación. '
            'Pulsa ENTER para iniciar...'
        )

        all_results = []

        for cycle in range(1, 11):

            print(
                f'\n========== CICLO {cycle}/10 =========='
            )

            start_ns, end_ns = self.execute_cycle(
                initial,
                target,
                cycle
            )

            # Copiar muestras antes de comenzar
            # el siguiente ciclo.

            cycle_samples = list(self.samples)

            metrics = self.calculate_metrics(
                initial,
                target,
                start_ns
            )

            self.save_cycle_samples(
                cycle,
                cycle_samples,
                start_ns,
                end_ns
            )

            all_results.append(
                (cycle, metrics)
            )

            print('\nRESULTADOS DEL CICLO')

            for joint in self.joints:

                m = metrics[joint]

                print(
                    f'{joint}: '
                    f'error objetivo={m["target_mean_abs"]:.6f} rad | '
                    f'error retorno={m["final_error"]:+.8f} rad | '
                    f'velocidad máxima={m["max_velocity"]:.4f} rad/s | '
                    f'effort máx. movimiento={m["movement_effort_max_abs"]:.5f} N·m | '
                    f'effort RMS movimiento={m["movement_effort_rms"]:.5f} N·m | '
                    f'estabilidad={m["stability_std"]:.8f} rad'
                )

            failed = [
                j for j in self.joints
                if abs(metrics[j]['final_error']) > 0.02
            ]

            if failed:

                raise RuntimeError(
                    'Retorno fuera de tolerancia en '
                    + ', '.join(failed)
                    + '. Se detienen los ciclos restantes.'
                )

            print(
                f'\nCiclo {cycle} completado y validado.'
            )

        summary_file = self.save_metrics(all_results)

        report_file = self.generate_report(all_results)

        self.report_effort(all_results)

        print('\n========== VALIDACION COMPLETADA ==========')

        print(f'Ciclos: {len(all_results)}/10')
        print(f'Resultados: {self.output_dir}')

        print(f'Resumen CSV: {summary_file}')
        print(f'Informe: {report_file}')


def main():

    rclpy.init()

    node = ScorbotValidation()

    try:
        node.run_test()

    except KeyboardInterrupt:
        print('\nPrueba interrumpida por el usuario.')

    except Exception as error:
        node.get_logger().error(str(error))

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
