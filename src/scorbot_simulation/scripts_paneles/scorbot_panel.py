#!/usr/bin/env python3
"""Panel SCORBOT-ER 5Plus: ROS 2 Jazzy, Gazebo Harmonic y PySide6."""

import json
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QApplication, QAbstractItemView, QDoubleSpinBox, QFileDialog,
    QGridLayout, QGroupBox, QHBoxLayout, QHeaderView, QLabel,
    QMainWindow, QMessageBox, QPushButton, QSlider, QTabWidget,
    QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)


AXES = [
    ("joint_1", "J1", "Base — rotación", -155.0, 155.0),
    ("joint_2", "J2", "Hombro — elevación", -35.0, 130.0),
    ("joint_3", "J3", "Codo — flexión", -130.0, 130.0),
    ("joint_4", "J4", "Muñeca — inclinación", -130.0, 130.0),
    ("joint_5", "J5", "Muñeca — giro", -570.0, 570.0),
]

# En el modelo actual son dos articulaciones prismáticas independientes.
GRIPPER_JOINTS = ("gripper", "gripper_mimic")
GRIPPER_MAX_MM = 75.0

ARM_ACTION = "/joint_trajectory_controller/follow_joint_trajectory"
GRIPPER_ACTION = "/gripper_trajectory_controller/follow_joint_trajectory"

# Límites de velocidad usados para estimar la duración de las trayectorias.
MAX_VELOCITY_RAD_S = {
    "joint_1": 1.5,
    "joint_2": 1.5,
    "joint_3": 1.5,
    "joint_4": 2.0,
    "joint_5": 2.0,
}
GRIPPER_MAX_VELOCITY_M_S = 0.025


class ScorbotNode(Node):
    def __init__(self):
        super().__init__("scorbot_pyside6_panel")
        self.positions = {}
        self.last_state_time = None

        self.arm_client = ActionClient(
            self, FollowJointTrajectory, ARM_ACTION
        )
        self.gripper_client = ActionClient(
            self, FollowJointTrajectory, GRIPPER_ACTION
        )

        self.create_subscription(
            JointState, "/joint_states", self.on_joint_state, 10
        )

    def on_joint_state(self, msg):
        valid = {axis[0] for axis in AXES} | set(GRIPPER_JOINTS)
        for name, position in zip(msg.name, msg.position):
            if name in valid and math.isfinite(position):
                self.positions[name] = float(position)

        required = valid
        if required.issubset(self.positions):
            self.last_state_time = time.monotonic()


class AxisRow:
    def __init__(self, axis, grid, row, changed):
        self.joint, self.axis_id, self.name, self.low, self.high = axis

        self.name_label = QLabel(f"{self.axis_id}  {self.name}")
        self.actual = QLabel("Real: —")
        self.actual.setMinimumWidth(82)

        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(round(self.low * 10), round(self.high * 10))
        self.slider.setValue(0)

        self.spin = QDoubleSpinBox()
        self.spin.setRange(self.low, self.high)
        self.spin.setDecimals(1)
        self.spin.setSingleStep(1.0)
        self.spin.setSuffix("°")
        self.spin.setValue(0.0)
        self.spin.setFixedWidth(90)

        grid.addWidget(self.name_label, row, 0)
        grid.addWidget(self.actual, row, 1)
        grid.addWidget(self.slider, row, 2)
        grid.addWidget(self.spin, row, 3)

        self.slider.valueChanged.connect(self.from_slider)
        self.spin.valueChanged.connect(self.from_spin)
        self.spin.valueChanged.connect(changed)
        self.slider.valueChanged.connect(changed)

    def from_slider(self, value):
        self.spin.blockSignals(True)
        self.spin.setValue(value / 10.0)
        self.spin.blockSignals(False)

    def from_spin(self, value):
        self.slider.blockSignals(True)
        self.slider.setValue(round(value * 10))
        self.slider.blockSignals(False)

    def set_target(self, degrees):
        degrees = max(self.low, min(self.high, float(degrees)))
        self.slider.blockSignals(True)
        self.spin.blockSignals(True)
        self.slider.setValue(round(degrees * 10))
        self.spin.setValue(degrees)
        self.slider.blockSignals(False)
        self.spin.blockSignals(False)

    def set_actual(self, radians):
        self.actual.setText(f"{math.degrees(radians):.1f}°")


class Panel(QMainWindow):
    def __init__(self, node):
        super().__init__()
        self.node = node

        self.active = False
        self.goal_handles = {}
        self.initialized = False
        self.gripper_initialized = False

        self.program_steps = []
        self.program_file = None
        self.program_running = False
        self.program_stop_requested = False
        self.program_index = 0
        self.program_pending = set()
        self.program_failures = []

        self.rows = []

        self.setWindowTitle("SCORBOT-ER 5Plus · Panel de control")
        self.setMinimumSize(720, 540)
        self.resize(820, 650)

        root = QWidget()
        root_layout = QVBoxLayout(root)
        root_layout.setContentsMargins(6, 6, 6, 6)

        self.tabs = QTabWidget()
        root_layout.addWidget(self.tabs)

        self._build_manual_tab()
        self._build_program_tab()

        self.setCentralWidget(root)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll_ros)
        self.timer.start(10)

    def _build_manual_tab(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(8, 7, 8, 7)
        layout.setSpacing(5)

        title = QLabel("SCORBOT-ER 5Plus")
        title.setStyleSheet("font-size:15px;font-weight:700")
        layout.addWidget(title)

        self.connection = QLabel("Conectando con ROS 2…")
        layout.addWidget(self.connection)

        group = QGroupBox("Ejes articulares · posición real y objetivo")
        grid = QGridLayout(group)
        grid.addWidget(QLabel("Articulación"), 0, 0)
        grid.addWidget(QLabel("Real"), 0, 1)
        grid.addWidget(QLabel("Objetivo"), 0, 2)
        grid.addWidget(QLabel("Valor"), 0, 3)

        for index, axis in enumerate(AXES, 1):
            self.rows.append(
                AxisRow(axis, grid, index, self.targets_changed)
            )

        grid.setColumnStretch(2, 1)
        layout.addWidget(group)

        gripper_group = QGroupBox("Pinza paralela · apertura objetivo")
        gripper_layout = QGridLayout(gripper_group)

        gripper_layout.addWidget(QLabel("Apertura"), 0, 0)
        self.gripper_slider = QSlider(Qt.Orientation.Horizontal)
        self.gripper_slider.setRange(0, int(GRIPPER_MAX_MM))
        self.gripper_slider.setValue(0)
        gripper_layout.addWidget(self.gripper_slider, 0, 1)

        self.gripper_target = QDoubleSpinBox()
        self.gripper_target.setRange(0.0, GRIPPER_MAX_MM)
        self.gripper_target.setDecimals(1)
        self.gripper_target.setSingleStep(1.0)
        self.gripper_target.setSuffix(" mm")
        self.gripper_target.setFixedWidth(90)
        gripper_layout.addWidget(self.gripper_target, 0, 2)

        self.gripper_actual = QLabel("Apertura real estimada: —")
        gripper_layout.addWidget(self.gripper_actual, 1, 0, 1, 3)

        self.gripper_slider.valueChanged.connect(
            self._gripper_from_slider
        )
        self.gripper_target.valueChanged.connect(
            self._gripper_from_spin
        )

        gripper_buttons = QHBoxLayout()
        self.gripper_send_button = QPushButton("Aplicar apertura")
        self.gripper_send_button.clicked.connect(self.send_gripper_goal)

        self.gripper_close_button = QPushButton("Cerrar")
        self.gripper_close_button.clicked.connect(
            lambda: self.set_gripper_target(0.0)
        )

        self.gripper_open_button = QPushButton("Abrir 75 mm")
        self.gripper_open_button.clicked.connect(
            lambda: self.set_gripper_target(GRIPPER_MAX_MM)
        )

        gripper_buttons.addWidget(self.gripper_send_button)
        gripper_buttons.addWidget(self.gripper_close_button)
        gripper_buttons.addWidget(self.gripper_open_button)
        gripper_layout.addLayout(gripper_buttons, 2, 0, 1, 3)
        layout.addWidget(gripper_group)

        speed_row = QHBoxLayout()
        speed_row.addWidget(QLabel("Velocidad de los ejes"))
        self.speed = QSlider(Qt.Orientation.Horizontal)
        self.speed.setRange(10, 100)
        self.speed.setValue(50)
        speed_row.addWidget(self.speed, 1)
        self.speed_label = QLabel("50 %")
        self.speed_label.setMinimumWidth(55)
        speed_row.addWidget(self.speed_label)
        self.speed.valueChanged.connect(
            lambda value: self.speed_label.setText(f"{value} %")
        )
        layout.addLayout(speed_row)

        buttons = QHBoxLayout()

        self.send_button = QPushButton("Mover ejes")
        self.send_button.clicked.connect(self.send_arm_goal)

        self.zero_button = QPushButton("Ir a 0°")
        self.zero_button.setToolTip(
            "Ordena cero articular; no ejecuta homing mecánico."
        )
        self.zero_button.clicked.connect(self.go_zero)

        self.sync_button = QPushButton("Leer posición actual")
        self.sync_button.clicked.connect(self.sync_targets)

        self.cancel_button = QPushButton("Cancelar")
        self.cancel_button.setEnabled(False)
        self.cancel_button.clicked.connect(self.cancel_goals)

        buttons.addWidget(self.send_button, 2)
        buttons.addWidget(self.zero_button)
        buttons.addWidget(self.sync_button)
        buttons.addWidget(self.cancel_button)
        layout.addLayout(buttons)

        self.status = QLabel("Estado: esperando datos articulares.")
        self.status.setWordWrap(True)
        layout.addWidget(self.status)

        note = QLabel(
            "Control para simulación Gazebo. Los ejes y la pinza utilizan "
            "controladores FollowJointTrajectory independientes. "
            "Ir a 0° no representa una rutina de homing."
        )
        note.setWordWrap(True)
        note.setStyleSheet("color:#80651f")
        layout.addWidget(note)

        self.tabs.addTab(page, "Control manual")

    def _build_program_tab(self):
        page = QWidget()
        layout = QVBoxLayout(page)

        group = QGroupBox("Secuencia de movimientos")
        group_layout = QVBoxLayout(group)

        self.program_table = QTableWidget(0, 8)
        self.program_table.setHorizontalHeaderLabels([
            "Paso", "J1°", "J2°", "J3°", "J4°", "J5°",
            "Pinza mm", "Duración s",
        ])
        self.program_table.setSelectionBehavior(
            QAbstractItemView.SelectionBehavior.SelectRows
        )
        self.program_table.setSelectionMode(
            QAbstractItemView.SelectionMode.SingleSelection
        )
        self.program_table.setEditTriggers(
            QAbstractItemView.EditTrigger.NoEditTriggers
        )
        self.program_table.horizontalHeader().setSectionResizeMode(
            QHeaderView.ResizeMode.Stretch
        )
        self.program_table.verticalHeader().setVisible(False)
        group_layout.addWidget(self.program_table)

        row1 = QHBoxLayout()
        self.add_step_button = QPushButton("Añadir objetivos actuales")
        self.add_step_button.clicked.connect(self.add_program_step)
        self.remove_step_button = QPushButton("Eliminar paso")
        self.remove_step_button.clicked.connect(self.remove_program_step)
        self.clear_steps_button = QPushButton("Vaciar")
        self.clear_steps_button.clicked.connect(self.clear_program)
        row1.addWidget(self.add_step_button)
        row1.addWidget(self.remove_step_button)
        row1.addWidget(self.clear_steps_button)
        group_layout.addLayout(row1)

        row2 = QHBoxLayout()
        self.load_button = QPushButton("Cargar JSON")
        self.load_button.clicked.connect(self.load_program)
        self.save_button = QPushButton("Guardar JSON")
        self.save_button.clicked.connect(self.save_program)
        self.run_button = QPushButton("Ejecutar")
        self.run_button.clicked.connect(self.run_program)
        self.stop_button = QPushButton("Detener programa")
        self.stop_button.setEnabled(False)
        self.stop_button.clicked.connect(self.stop_program)
        row2.addWidget(self.load_button)
        row2.addWidget(self.save_button)
        row2.addWidget(self.run_button)
        row2.addWidget(self.stop_button)
        group_layout.addLayout(row2)

        self.program_status = QLabel(
            "Programa vacío. Añade un paso o carga un archivo JSON."
        )
        self.program_status.setWordWrap(True)
        group_layout.addWidget(self.program_status)

        layout.addWidget(group)
        self.tabs.addTab(page, "Programas")

    def _fresh_state(self):
        return (
            self.node.last_state_time is not None
            and time.monotonic() - self.node.last_state_time < 2.0
        )

    def _gripper_from_slider(self, value):
        self.gripper_target.blockSignals(True)
        self.gripper_target.setValue(float(value))
        self.gripper_target.blockSignals(False)

    def _gripper_from_spin(self, value):
        self.gripper_slider.blockSignals(True)
        self.gripper_slider.setValue(round(value))
        self.gripper_slider.blockSignals(False)

    def set_gripper_target(self, value):
        self.gripper_target.setValue(
            max(0.0, min(GRIPPER_MAX_MM, float(value)))
        )
        self.send_gripper_goal()

    def _set_manual_enabled(self, enabled):
        arm_ready = self.node.arm_client.server_is_ready()
        gripper_ready = self.node.gripper_client.server_is_ready()

        self.send_button.setEnabled(enabled and arm_ready)
        self.zero_button.setEnabled(enabled and arm_ready)
        self.sync_button.setEnabled(enabled and self._fresh_state())
        self.gripper_send_button.setEnabled(enabled and gripper_ready)
        self.gripper_close_button.setEnabled(enabled and gripper_ready)
        self.gripper_open_button.setEnabled(enabled and gripper_ready)
        self.cancel_button.setEnabled(
            self.active and bool(self.goal_handles)
        )

    def _make_point(self, positions, duration):
        point = JointTrajectoryPoint()
        point.positions = list(positions)
        duration = max(0.15, float(duration))
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = int(
            (duration - int(duration)) * 1e9
        )
        return point

    def _make_goal(self, joint_names, positions, duration):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joint_names)
        goal.trajectory.points = [
            self._make_point(positions, duration)
        ]
        goal.goal_time_tolerance.sec = 3
        return goal

    def _send_action(self, client, key, goal, callback):
        future = client.send_goal_async(goal)
        future.add_done_callback(
            lambda result_future: callback(key, result_future)
        )

    def send_arm_goal(self):
        if self.program_running or self.active:
            return
        if not self._fresh_state():
            QMessageBox.warning(
                self, "Estado no disponible",
                "No hay datos articulares recientes en /joint_states."
            )
            return
        if not self.node.arm_client.server_is_ready():
            QMessageBox.warning(
                self, "Controlador no disponible",
                f"No está disponible {ARM_ACTION}."
            )
            return

        current = []
        target = []

        for row in self.rows:
            value = self.node.positions.get(row.joint)
            if value is None or not math.isfinite(value):
                QMessageBox.warning(
                    self, "Estado inválido",
                    f"No hay posición válida para {row.axis_id}."
                )
                return

            current_deg = math.degrees(value)
            target_deg = row.spin.value()

            if not row.low <= target_deg <= row.high:
                QMessageBox.warning(
                    self, "Límite excedido",
                    f"Objetivo fuera de límites en {row.axis_id}."
                )
                return

            if not row.low - 1.0 <= current_deg <= row.high + 1.0:
                QMessageBox.warning(
                    self, "Posición actual fuera de límites",
                    f"{row.axis_id}: posición actual {current_deg:.1f}°."
                )
                return

            current.append(value)
            target.append(math.radians(target_deg))

        factor = self.speed.value() / 100.0
        duration = max(
            0.25,
            *[
                abs(t - c) / (
                    MAX_VELOCITY_RAD_S[row.joint] * factor
                )
                for row, c, t in zip(self.rows, current, target)
            ],
        )

        goal = self._make_goal(
            [axis[0] for axis in AXES], target, duration
        )
        self._start_manual_action(
            self.node.arm_client, "arm", goal,
            f"Ejes: trayectoria enviada; duración estimada {duration:.2f} s."
        )

    def send_gripper_goal(self):
        if self.program_running or self.active:
            QMessageBox.information(
                self, "Movimiento activo",
                "Espera a que termine o cancela el movimiento actual."
            )
            return
        if not self._fresh_state():
            QMessageBox.warning(
                self, "Estado no disponible",
                "No hay datos articulares recientes."
            )
            return
        if not self.node.gripper_client.server_is_ready():
            QMessageBox.warning(
                self, "Controlador no disponible",
                f"No está disponible {GRIPPER_ACTION}."
            )
            return
        if not all(
            joint in self.node.positions for joint in GRIPPER_JOINTS
        ):
            QMessageBox.warning(
                self, "Pinza no disponible",
                "No se reciben los estados de ambas articulaciones."
            )
            return

        aperture_mm = self.gripper_target.value()

        # Cada articulación recorre la mitad de la apertura total.
        # q=0.0375 m por lado corresponde a 75 mm de recorrido combinado.
        q = aperture_mm / 2000.0

        current = [
            self.node.positions[joint] for joint in GRIPPER_JOINTS
        ]
        duration = max(
            0.25,
            max(abs(q - value) for value in current)
            / GRIPPER_MAX_VELOCITY_M_S,
        )

        goal = self._make_goal(
            GRIPPER_JOINTS, [q, q], duration
        )
        self._start_manual_action(
            self.node.gripper_client, "gripper", goal,
            f"Pinza: objetivo {aperture_mm:.1f} mm; "
            f"duración estimada {duration:.2f} s."
        )

    def _start_manual_action(self, client, key, goal, message):
        self.active = True
        self.goal_handles.clear()
        self.status.setText(message)
        self._set_manual_enabled(False)
        self._send_action(
            client, key, goal, self._manual_goal_response
        )

    def _manual_goal_response(self, key, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self._finish_manual(
                    f"El controlador rechazó la trayectoria ({key})."
                )
                return
            self.goal_handles[key] = handle
            handle.get_result_async().add_done_callback(
                lambda result_future: self._manual_goal_result(
                    key, result_future
                )
            )
        except Exception as exc:
            self._finish_manual(f"Error al enviar la trayectoria: {exc}")

    def _manual_goal_result(self, key, future):
        try:
            wrapped = future.result()
            result = wrapped.result
            if (
                wrapped.status == GoalStatus.STATUS_SUCCEEDED
                and result.error_code == 0
            ):
                message = f"Movimiento {key} completado."
            else:
                message = (
                    f"Movimiento {key} finalizado con error "
                    f"{result.error_code}: {result.error_string}"
                )
        except Exception as exc:
            message = f"Error al recibir resultado: {exc}"

        self._finish_manual(message)

    def _finish_manual(self, message):
        self.active = False
        self.goal_handles.clear()
        self.status.setText(message)
        self._set_manual_enabled(True)

    def cancel_goals(self):
        if not self.goal_handles:
            self.status.setText(
                "No hay una trayectoria aceptada para cancelar."
            )
            return

        for handle in list(self.goal_handles.values()):
            handle.cancel_goal_async()

        self.status.setText(
            "Cancelación solicitada; esperando respuesta de los controladores."
        )

    def go_zero(self):
        if self.active or self.program_running:
            return
        for row in self.rows:
            row.set_target(0.0)
        self.send_arm_goal()

    def sync_targets(self):
        if self.active or not self._fresh_state():
            return
        for row in self.rows:
            row.set_target(
                math.degrees(self.node.positions[row.joint])
            )
        self.status.setText(
            "Objetivos de los ejes sincronizados con /joint_states."
        )

    def targets_changed(self):
        if self.active:
            self.status.setText(
                "Movimiento activo: espera o cancela antes de enviar otro objetivo."
            )

    def _current_program_step(self):
        joints = {}
        for row in self.rows:
            value = float(row.spin.value())
            if not row.low <= value <= row.high:
                raise ValueError(
                    f"{row.axis_id}: objetivo fuera de límites."
                )
            joints[row.joint] = value

        return {
            "name": f"Paso {len(self.program_steps) + 1}",
            "joints_deg": joints,
            "gripper_mm": float(self.gripper_target.value()),
            "minimum_duration_s": 1.0,
        }

    def _refresh_program_table(self):
        self.program_table.setRowCount(len(self.program_steps))

        for index, step in enumerate(self.program_steps):
            values = [
                step.get("name", f"Paso {index + 1}"),
                *[
                    f"{step['joints_deg'][axis[0]]:.1f}"
                    for axis in AXES
                ],
                f"{step['gripper_mm']:.1f}",
                f"{step.get('minimum_duration_s', 1.0):.1f}",
            ]
            for column, value in enumerate(values):
                self.program_table.setItem(
                    index, column, QTableWidgetItem(str(value))
                )

        self.program_status.setText(
            f"{len(self.program_steps)} paso(s) · "
            + (
                f"archivo: {self.program_file}"
                if self.program_file else "sin guardar"
            )
        )

    def add_program_step(self):
        if self.active or self.program_running or not self._fresh_state():
            QMessageBox.warning(
                self, "Estado no disponible",
                "Se requiere el robot detenido y datos articulares recientes."
            )
            return

        try:
            step = self._current_program_step()
        except ValueError as exc:
            QMessageBox.warning(self, "Paso inválido", str(exc))
            return

        step["name"] = f"Paso {len(self.program_steps) + 1}"
        self.program_steps.append(step)
        self._refresh_program_table()

    def remove_program_step(self):
        if self.program_running:
            return
        index = self.program_table.currentRow()
        if index < 0:
            return

        self.program_steps.pop(index)
        for number, step in enumerate(self.program_steps, 1):
            step["name"] = f"Paso {number}"
        self._refresh_program_table()

    def clear_program(self):
        if self.program_running:
            return
        if self.program_steps:
            answer = QMessageBox.question(
                self, "Vaciar programa",
                "¿Eliminar todos los pasos?",
            )
            if answer != QMessageBox.StandardButton.Yes:
                return

        self.program_steps.clear()
        self.program_file = None
        self._refresh_program_table()

    def save_program(self):
        if not self.program_steps:
            QMessageBox.information(
                self, "Programa vacío",
                "Añade al menos un paso antes de guardar."
            )
            return

        path, _ = QFileDialog.getSaveFileName(
            self, "Guardar programa SCORBOT",
            self.program_file or "programa_scorbot.json",
            "Programa SCORBOT (*.json)",
        )
        if not path:
            return
        if not path.lower().endswith(".json"):
            path += ".json"

        payload = {
            "format": "scorbot_ros2_program",
            "version": 1,
            "robot": "SCORBOT-ER 5Plus",
            "target": "Gazebo Harmonic / ROS 2 Jazzy",
            "steps": self.program_steps,
        }

        try:
            with open(path, "w", encoding="utf-8") as file:
                json.dump(payload, file, ensure_ascii=False, indent=2)
            self.program_file = path
            self._refresh_program_table()
            self.program_status.setText(f"Programa guardado: {path}")
        except OSError as exc:
            QMessageBox.critical(self, "Error al guardar", str(exc))

    def load_program(self):
        if self.active or self.program_running:
            return

        path, _ = QFileDialog.getOpenFileName(
            self, "Cargar programa SCORBOT", "",
            "Programa SCORBOT (*.json);;Todos los archivos (*)",
        )
        if not path:
            return

        try:
            with open(path, "r", encoding="utf-8") as file:
                payload = json.load(file)

            if (
                payload.get("format") != "scorbot_ros2_program"
                or payload.get("version") != 1
            ):
                raise ValueError("Formato o versión no reconocidos.")

            steps = payload.get("steps")
            if not isinstance(steps, list) or not steps:
                raise ValueError("El archivo no contiene pasos.")

            expected = {axis[0] for axis in AXES}
            validated = []

            for number, step in enumerate(steps, 1):
                joints = step.get("joints_deg", {})
                if set(joints) != expected:
                    raise ValueError(
                        f"Paso {number}: articulaciones incorrectas."
                    )

                clean = {}
                for joint, axis_id, _, low, high in AXES:
                    value = float(joints[joint])
                    if (
                        not math.isfinite(value)
                        or not low <= value <= high
                    ):
                        raise ValueError(
                            f"Paso {number}: {axis_id} fuera de límites."
                        )
                    clean[joint] = value

                aperture = float(step.get("gripper_mm", 0.0))
                duration = float(
                    step.get("minimum_duration_s", 1.0)
                )

                if (
                    not math.isfinite(aperture)
                    or not 0.0 <= aperture <= GRIPPER_MAX_MM
                ):
                    raise ValueError(
                        f"Paso {number}: apertura de pinza inválida."
                    )
                if (
                    not math.isfinite(duration)
                    or not 0.2 <= duration <= 3600.0
                ):
                    raise ValueError(
                        f"Paso {number}: duración inválida."
                    )

                validated.append({
                    "name": str(step.get("name", f"Paso {number}")),
                    "joints_deg": clean,
                    "gripper_mm": aperture,
                    "minimum_duration_s": duration,
                })

            self.program_steps = validated
            self.program_file = path
            self._refresh_program_table()
            self.program_status.setText(
                f"Programa validado y cargado: {path}"
            )

        except (
            OSError, json.JSONDecodeError, TypeError,
            KeyError, ValueError,
        ) as exc:
            QMessageBox.critical(
                self, "No se pudo cargar el programa", str(exc)
            )

    def run_program(self):
        if self.active or self.program_running:
            return
        if not self.program_steps:
            QMessageBox.information(
                self, "Programa vacío",
                "Añade pasos o carga un archivo JSON."
            )
            return
        if not self._fresh_state():
            QMessageBox.warning(
                self, "Estado no disponible",
                "No hay datos articulares recientes."
            )
            return
        if not self.node.arm_client.server_is_ready():
            QMessageBox.warning(
                self, "Controlador no disponible",
                f"No está disponible {ARM_ACTION}."
            )
            return
        if not self.node.gripper_client.server_is_ready():
            QMessageBox.warning(
                self, "Controlador no disponible",
                f"No está disponible {GRIPPER_ACTION}."
            )
            return

        answer = QMessageBox.warning(
            self, "Ejecutar programa en Gazebo",
            "Se enviarán trayectorias coordinadas a los controladores "
            "del brazo y de la pinza. Verifica que el entorno esté despejado.",
            QMessageBox.StandardButton.Yes
            | QMessageBox.StandardButton.Cancel,
            QMessageBox.StandardButton.Cancel,
        )
        if answer != QMessageBox.StandardButton.Yes:
            return

        self.program_running = True
        self.program_stop_requested = False
        self.program_index = 0
        self.run_button.setEnabled(False)
        self.stop_button.setEnabled(True)
        self.add_step_button.setEnabled(False)
        self.remove_step_button.setEnabled(False)
        self.clear_steps_button.setEnabled(False)
        self.load_button.setEnabled(False)
        self.save_button.setEnabled(False)
        self._run_next_program_step()

    def _run_next_program_step(self):
        if not self.program_running:
            return
        if self.program_stop_requested:
            self._finish_program("Programa detenido por el usuario.")
            return
        if self.program_index >= len(self.program_steps):
            self._finish_program("Programa finalizado correctamente.")
            return
        if not self._fresh_state():
            self._finish_program(
                "Programa detenido: se perdieron datos de /joint_states."
            )
            return

        step = self.program_steps[self.program_index]
        current_arm = [
            self.node.positions.get(axis[0]) for axis in AXES
        ]
        current_gripper = [
            self.node.positions.get(joint)
            for joint in GRIPPER_JOINTS
        ]

        all_current = current_arm + current_gripper
        if any(
            value is None or not math.isfinite(value)
            for value in all_current
        ):
            self._finish_program(
                "Programa detenido: estado articular incompleto."
            )
            return

        target_arm = [
            math.radians(step["joints_deg"][axis[0]])
            for axis in AXES
        ]
        q = step["gripper_mm"] / 2000.0
        speed_factor = self.speed.value() / 100.0

        arm_duration = max(
            0.15,
            *[
                abs(target - current)
                / (MAX_VELOCITY_RAD_S[axis[0]] * speed_factor)
                for axis, current, target in zip(
                    AXES, current_arm, target_arm
                )
            ],
        )
        gripper_duration = max(
            0.15,
            max(abs(q - current) for current in current_gripper)
            / GRIPPER_MAX_VELOCITY_M_S,
        )

        minimum = float(step.get("minimum_duration_s", 1.0))
        arm_duration = max(arm_duration, minimum)
        gripper_duration = max(gripper_duration, minimum)

        arm_goal = self._make_goal(
            [axis[0] for axis in AXES],
            target_arm,
            arm_duration,
        )
        gripper_goal = self._make_goal(
            GRIPPER_JOINTS, [q, q], gripper_duration
        )

        self.active = True
        self.goal_handles.clear()
        self.program_pending = {"arm", "gripper"}
        self.program_failures = []

        self.status.setText(
            f"Programa: paso {self.program_index + 1}/"
            f"{len(self.program_steps)}."
        )
        self.program_status.setText(
            f"Ejecutando paso {self.program_index + 1}/"
            f"{len(self.program_steps)}: "
            f"{step.get('name', 'Paso')}."
        )
        self._set_manual_enabled(False)

        self._send_action(
            self.node.arm_client, "arm", arm_goal,
            self._program_goal_response,
        )
        self._send_action(
            self.node.gripper_client, "gripper", gripper_goal,
            self._program_goal_response,
        )

    def _program_goal_response(self, key, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self.program_failures.append(
                    f"El controlador rechazó {key}."
                )
                self.program_pending.discard(key)
                self._check_program_step()
                return

            self.goal_handles[key] = handle
            if self.program_stop_requested:
                handle.cancel_goal_async()

            handle.get_result_async().add_done_callback(
                lambda result_future: self._program_goal_result(
                    key, result_future
                )
            )
        except Exception as exc:
            self.program_failures.append(f"{key}: {exc}")
            self.program_pending.discard(key)
            self._check_program_step()

    def _program_goal_result(self, key, future):
        try:
            wrapped = future.result()
            result = wrapped.result
            success = (
                wrapped.status == GoalStatus.STATUS_SUCCEEDED
                and result.error_code == 0
            )
            if not success:
                self.program_failures.append(
                    f"{key}: error {result.error_code} "
                    f"{result.error_string}"
                )
        except Exception as exc:
            self.program_failures.append(f"{key}: {exc}")

        self.goal_handles.pop(key, None)
        self.program_pending.discard(key)
        self._check_program_step()

    def _check_program_step(self):
        if self.program_pending:
            return

        self.active = False

        if self.program_failures:
            self._finish_program(
                "Programa detenido por fallo: "
                + "; ".join(self.program_failures)
            )
            return

        if self.program_stop_requested:
            self._finish_program("Programa detenido por el usuario.")
            return

        self.program_index += 1
        self._run_next_program_step()

    def stop_program(self):
        if not self.program_running:
            return

        self.program_stop_requested = True
        self.program_status.setText(
            "Solicitando cancelación de las trayectorias activas…"
        )

        for handle in list(self.goal_handles.values()):
            handle.cancel_goal_async()

        if not self.program_pending:
            self._finish_program("Programa detenido por el usuario.")

    def _finish_program(self, message):
        self.program_running = False
        self.program_stop_requested = False
        self.active = False
        self.goal_handles.clear()
        self.program_pending.clear()

        self.run_button.setEnabled(True)
        self.stop_button.setEnabled(False)
        self.add_step_button.setEnabled(True)
        self.remove_step_button.setEnabled(True)
        self.clear_steps_button.setEnabled(True)
        self.load_button.setEnabled(True)
        self.save_button.setEnabled(True)

        self.program_status.setText(message)
        self.status.setText(message)
        self._set_manual_enabled(True)

    def poll_ros(self):
        try:
            rclpy.spin_once(self.node, timeout_sec=0.0)
        except Exception as exc:
            self.connection.setText(f"Error ROS 2: {exc}")
            return

        fresh = self._fresh_state()
        arm_ready = self.node.arm_client.server_is_ready()
        gripper_ready = self.node.gripper_client.server_is_ready()

        if not fresh:
            self.connection.setText(
                "Sin datos articulares recientes en /joint_states."
            )
            if not self.active:
                self._set_manual_enabled(False)
            return

        if not self.initialized:
            for row in self.rows:
                row.set_target(
                    math.degrees(self.node.positions[row.joint])
                )
            self.initialized = True

        for row in self.rows:
            row.set_actual(self.node.positions[row.joint])

        if all(
            joint in self.node.positions for joint in GRIPPER_JOINTS
        ):
            # Apertura estimada: suma de ambos desplazamientos en mm.
            aperture = 1000.0 * sum(
                self.node.positions[joint]
                for joint in GRIPPER_JOINTS
            )
            aperture = max(0.0, min(GRIPPER_MAX_MM, aperture))
            self.gripper_actual.setText(
                f"Apertura real estimada: {aperture:.1f} mm"
            )

            if not self.gripper_initialized:
                self.gripper_target.blockSignals(True)
                self.gripper_target.setValue(aperture)
                self.gripper_slider.setValue(round(aperture))
                self.gripper_target.blockSignals(False)
                self.gripper_initialized = True

        self.connection.setText(
            "ROS 2 conectado · "
            f"brazo {'listo' if arm_ready else 'esperando'} · "
            f"pinza {'lista' if gripper_ready else 'esperando'}"
        )

        if not self.active:
            self._set_manual_enabled(True)

    def closeEvent(self, event):
        if self.active or self.program_running:
            QMessageBox.warning(
                self, "Movimiento activo",
                "Detén las trayectorias y espera a que los controladores "
                "resuelvan la cancelación antes de cerrar."
            )
            event.ignore()
            return

        self.timer.stop()
        event.accept()


def main():
    rclpy.init()
    node = ScorbotNode()
    app = QApplication(sys.argv)
    window = Panel(node)
    window.show()

    try:
        code = app.exec()
    finally:
        window.timer.stop()
        node.destroy_node()
        rclpy.shutdown()

    sys.exit(code)


if __name__ == "__main__":
    main()
