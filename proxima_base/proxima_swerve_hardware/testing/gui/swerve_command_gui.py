#!/usr/bin/env python3
"""GUI z suwakami dla kontrolerów testowych swerve (forward_command_controller).

Jointy i interfejs (position / velocity) każdego kontrolera pochodzą z pliku parametrów
controller_managera (domyślnie testing/config/swerve_test_controllers.yaml). Dzięki temu kolejność
wartości w komendzie Float64MultiArray zgadza się z listą `joints` kontrolera.

Zasady bezpieczeństwa:
- suwaki kontrolera działają tylko, gdy kontroler jest `active` i przyszły odczyty jego jointów,
- w chwili aktywacji kontrolera pozycji suwaki przyjmują pozycję odczytaną z HI (/joint_states)
  i nic nie jest wysyłane, dopóki nie ruszysz suwakiem (HI trzyma komendę startową z on_activate),
- w chwili aktywacji kontrolera prędkości wysyłane jest 0,
- STOP, Dezaktywuj i zamknięcie okna wysyłają zerowe prędkości.

Użycie:
  ros2 run proxima_swerve_hardware swerve_command_gui
  ros2 run proxima_swerve_hardware swerve_command_gui --ros-args -p controllers_file:=<plik.yaml>
Uruchamiany też przez swerve_test.launch.py (gui:=false wyłącza).
"""

import math
import os
import signal
import sys
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers, SwitchController
from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtWidgets import (
    QApplication,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

PACKAGE = 'proxima_swerve_hardware'
DEFAULT_CONTROLLERS = ['steer_position_controller', 'wheel_velocity_controller']
SLIDER_SCALE = 1000  # 1 krok suwaka = 0.001 rad albo 0.001 rad/s
GUI_PERIOD_MS = 50  # odświeżanie okna (odczyty, stany kontrolerów)
LIST_TIMEOUT_S = 3.0  # po tym czasie bez odpowiedzi controller_manager uznajemy za niedostępny


# --- Konfiguracja (bez Qt i ROS) ----------------------------------------------------------------


def load_controllers(path, names):
    """Zwraca {kontroler: (interface_name, [jointy])} z pliku parametrów controller_managera."""
    with open(path, encoding='utf-8') as f:
        params = yaml.safe_load(f) or {}
    controllers = {}
    for name in names:
        section = (params.get(name) or {}).get('ros__parameters') or {}
        joints = [str(joint) for joint in section.get('joints') or []]
        interface = section.get('interface_name')
        if not joints or interface not in ('position', 'velocity'):
            raise ValueError(
                f'{path}: {name} needs `joints` and `interface_name` (position or velocity)'
            )
        controllers[name] = (interface, joints)
    return controllers


def _to_float(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return None


def parse_joint_limits(urdf_xml):
    """Zwraca {joint: (lower, upper, velocity)} z <limit> w URDF. Brak wartości = None."""
    limits = {}
    for joint in ET.fromstring(urdf_xml).findall('joint'):
        limit = joint.find('limit')
        if limit is None:
            continue
        lower, upper = _to_float(limit.get('lower')), _to_float(limit.get('upper'))
        if joint.get('type') == 'continuous':
            lower = upper = None
        limits[joint.get('name')] = (lower, upper, _to_float(limit.get('velocity')))
    return limits


def position_range(limits, joint):
    lower, upper, _ = limits.get(joint, (None, None, None))
    if lower is None or upper is None or lower >= upper:
        return -math.pi, math.pi
    return lower, upper


def velocity_range(limits, joint, default_limit):
    _, _, velocity = limits.get(joint, (None, None, None))
    limit = velocity if velocity is not None and velocity > 0 else default_limit
    return -limit, limit


# --- ROS (działa w wątku executora; GUI czyta stan przez snapshot()) ----------------------------


class RosBridge(Node):
    def __init__(self):
        super().__init__('swerve_command_gui')
        default_file = os.path.join(
            get_package_share_directory(PACKAGE),
            'testing',
            'config',
            'swerve_test_controllers.yaml',
        )
        self.declare_parameter('controllers_file', default_file)
        self.declare_parameter('controllers', DEFAULT_CONTROLLERS)
        self.declare_parameter('default_velocity_limit', 5.0)
        self.declare_parameter('publish_rate', 20.0)

        self.controllers_file = self.get_parameter('controllers_file').value
        self.controllers = load_controllers(
            self.controllers_file, list(self.get_parameter('controllers').value)
        )
        self.default_velocity_limit = float(self.get_parameter('default_velocity_limit').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)

        self._lock = threading.Lock()
        self._positions = {}
        self._velocities = {}
        self._limits = None
        self._controller_states = None  # None = controller_manager nie odpowiada
        self._list_sent_at = None

        self._command_publishers = {
            name: self.create_publisher(Float64MultiArray, f'/{name}/commands', 10)
            for name in self.controllers
        }
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/robot_description', self._on_description, latched)
        self._list_client = self.create_client(
            ListControllers, '/controller_manager/list_controllers'
        )
        self._switch_client = self.create_client(
            SwitchController, '/controller_manager/switch_controller'
        )
        self.create_timer(1.0, self.poll_controllers)

        for name, (interface, joints) in self.controllers.items():
            self.get_logger().info(f'{name}: {interface} {joints}')

    # Subskrypcje

    def _on_joint_states(self, msg):
        with self._lock:
            for i, joint in enumerate(msg.name):
                if i < len(msg.position):
                    self._positions[joint] = msg.position[i]
                if i < len(msg.velocity):
                    self._velocities[joint] = msg.velocity[i]

    def _on_description(self, msg):
        try:
            limits = parse_joint_limits(msg.data)
        except ET.ParseError as error:
            self.get_logger().error(f'robot_description is not valid XML: {error}')
            return
        with self._lock:
            self._limits = limits

    # controller_manager

    def poll_controllers(self):
        now = time.monotonic()
        if self._list_sent_at is not None and now - self._list_sent_at < LIST_TIMEOUT_S:
            return  # poprzednie zapytanie jeszcze czeka na odpowiedź
        if not self._list_client.service_is_ready():
            with self._lock:
                self._controller_states = None
            return
        self._list_sent_at = now
        future = self._list_client.call_async(ListControllers.Request())
        future.add_done_callback(self._on_controller_list)

    def _on_controller_list(self, future):
        self._list_sent_at = None
        try:
            states = {c.name: c.state for c in future.result().controller}
        except Exception as error:  # noqa: BLE001 - każdy błąd = brak informacji o stanie
            self.get_logger().warn(f'list_controllers failed: {error}')
            states = None
        with self._lock:
            self._controller_states = states

    def switch(self, activate=(), deactivate=()):
        if not self._switch_client.service_is_ready():
            self.get_logger().warn('controller_manager is not available, cannot switch')
            return
        request = SwitchController.Request()
        request.activate_controllers = list(activate)
        request.deactivate_controllers = list(deactivate)
        request.strictness = SwitchController.Request.STRICT
        request.activate_asap = True
        request.timeout.sec = 5
        future = self._switch_client.call_async(request)
        future.add_done_callback(lambda f: self._on_switched(f, activate, deactivate))

    def _on_switched(self, future, activate, deactivate):
        try:
            ok = future.result().ok
        except Exception as error:  # noqa: BLE001
            self.get_logger().error(f'switch_controller failed: {error}')
            return
        log = self.get_logger().info if ok else self.get_logger().error
        log(f'switch_controller activate={list(activate)} deactivate={list(deactivate)}: ok={ok}')
        self._list_sent_at = None
        self.poll_controllers()

    # Dla GUI

    def snapshot(self):
        with self._lock:
            states = None if self._controller_states is None else dict(self._controller_states)
            return dict(self._positions), dict(self._velocities), self._limits, states

    def publish(self, controller, values):
        msg = Float64MultiArray()
        msg.data = [float(value) for value in values]
        self._command_publishers[controller].publish(msg)


# --- GUI ----------------------------------------------------------------------------------------


class JointRow:
    """Suwak + pole liczbowe + odczyt dla jednego jointa."""

    def __init__(self, grid, row, joint, unit, on_user_change):
        self.joint = joint
        self.unit = unit
        self._on_user_change = on_user_change
        self._updating = False

        self.slider = QSlider(Qt.Horizontal)
        self.slider.setMinimumWidth(320)
        self.spin = QDoubleSpinBox()
        self.spin.setDecimals(3)
        self.spin.setSingleStep(0.01)
        self.spin.setSuffix(f' {unit}')
        self.spin.setKeyboardTracking(False)  # wpisana wartość idzie dopiero po Enter
        self.measured = QLabel('odczyt: -')
        self.measured.setMinimumWidth(170)

        grid.addWidget(QLabel(joint), row, 0)
        grid.addWidget(self.slider, row, 1)
        grid.addWidget(self.spin, row, 2)
        grid.addWidget(self.measured, row, 3)

        self.slider.valueChanged.connect(self._slider_changed)
        self.spin.valueChanged.connect(self._spin_changed)
        self.set_enabled(False)

    def set_range(self, lower, upper):
        self._updating = True
        self.slider.setRange(round(lower * SLIDER_SCALE), round(upper * SLIDER_SCALE))
        self.spin.setRange(lower, upper)
        self._updating = False

    def include_in_range(self, value):
        """Rozszerza zakres, żeby objął value. Zwraca True, jeśli było trzeba."""
        lower, upper = self.spin.minimum(), self.spin.maximum()
        if lower <= value <= upper:
            return False
        self.set_range(min(lower, value), max(upper, value))
        return True

    def value(self):
        return self.spin.value()

    def set_value(self, value):
        """Ustawienie z programu: bez wysyłania komendy."""
        self._updating = True
        self.spin.setValue(value)
        self.slider.setValue(round(value * SLIDER_SCALE))
        self._updating = False

    def set_enabled(self, enabled):
        self.slider.setEnabled(enabled)
        self.spin.setEnabled(enabled)

    def show_measured(self, value, note=''):
        text = 'odczyt: -' if value is None else f'odczyt: {value:+.3f} {self.unit}'
        self.measured.setText(f'{text} {note}'.strip())

    def _slider_changed(self, raw):
        if self._updating:
            return
        self._updating = True
        self.spin.setValue(raw / SLIDER_SCALE)
        self._updating = False
        self._on_user_change()

    def _spin_changed(self, value):
        if self._updating:
            return
        self._updating = True
        self.slider.setValue(round(value * SLIDER_SCALE))
        self._updating = False
        self._on_user_change()


class ControllerSection:
    """Jeden kontroler: stan, przyciski i suwaki jego jointów."""

    def __init__(self, ros, name, interface, joints):
        self.ros = ros
        self.name = name
        self.is_position = interface == 'position'
        self.unit = 'rad' if self.is_position else 'rad/s'
        self.state = None  # ostatni znany stan kontrolera
        self.ready = False  # suwaki zsynchronizowane po aktywacji, można zadawać
        self.ranges_set = False
        self.dirty = False
        self.out_of_range = set()

        self.box = QGroupBox(f'{name}  ({interface}, {self.unit})')
        layout = QVBoxLayout(self.box)
        header = QHBoxLayout()
        self.state_label = QLabel('stan: ?')
        self.activate_button = QPushButton('Aktywuj')
        self.deactivate_button = QPushButton('Dezaktywuj')
        if self.is_position:
            self.extra_button = QPushButton('Synchronizuj z odczytem')
            self.extra_button.setToolTip(
                'Suwaki = aktualne pozycje z /joint_states, bez wysyłania'
            )
            self.extra_button.clicked.connect(self._resync)
        else:
            self.extra_button = QPushButton('STOP (0)')
            self.extra_button.setToolTip('Wszystkie prędkości = 0, wysłane od razu')
            self.extra_button.clicked.connect(self.stop)
        header.addWidget(self.state_label)
        header.addStretch()
        for button in (self.activate_button, self.deactivate_button, self.extra_button):
            header.addWidget(button)
        layout.addLayout(header)

        grid = QGridLayout()
        layout.addLayout(grid)
        self.rows = [
            JointRow(grid, i, joint, self.unit, self._mark_dirty) for i, joint in enumerate(joints)
        ]

        self.activate_button.clicked.connect(lambda: self.ros.switch(activate=[self.name]))
        self.deactivate_button.clicked.connect(self._deactivate)

    # Wywoływane z timera okna

    def refresh(self, positions, velocities, limits, states):
        measured = positions if self.is_position else velocities
        if limits is not None and not self.ranges_set:
            for row in self.rows:
                if self.is_position:
                    row.set_range(*position_range(limits, row.joint))
                else:
                    row.set_range(
                        *velocity_range(limits, row.joint, self.ros.default_velocity_limit)
                    )
            self.ranges_set = True

        for row in self.rows:
            if row.joint not in measured:
                row.show_measured(None, '(brak w /joint_states)')
            else:
                note = '(poza limitem URDF)' if row.joint in self.out_of_range else ''
                row.show_measured(measured[row.joint], note)

        state = None if states is None else states.get(self.name, 'brak')
        if state != 'active':
            self.ready = False
            self.dirty = False
        elif not self.ready and self.ranges_set and all(r.joint in measured for r in self.rows):
            self._sync(measured)
            self.ready = True
            if not self.is_position:
                self.dirty = True  # prędkość: od razu wysyłamy 0
        self.state = state

        self.state_label.setText(f'stan: {"brak controller_managera" if state is None else state}')
        for row in self.rows:
            row.set_enabled(self.ready)
        self.activate_button.setEnabled(state == 'inactive')
        self.deactivate_button.setEnabled(state == 'active')
        self.extra_button.setEnabled(self.ready)

    def publish_if_dirty(self):
        if self.ready and self.dirty:
            self.ros.publish(self.name, [row.value() for row in self.rows])
            self.dirty = False

    def stop(self):
        """Prędkości = 0, wysłane od razu (tylko kontroler prędkości)."""
        if self.is_position or not self.ready:
            return
        for row in self.rows:
            row.set_value(0.0)
        self.ros.publish(self.name, [0.0] * len(self.rows))
        self.dirty = False

    # Wewnętrzne

    def _mark_dirty(self):
        self.dirty = True

    def _sync(self, measured):
        """Pozycja: suwaki = odczyt z HI (zakres rozszerzony, jeśli trzeba). Prędkość: 0."""
        for row in self.rows:
            if self.is_position:
                value = measured[row.joint]
                if row.include_in_range(value):
                    self.out_of_range.add(row.joint)
                    self.ros.get_logger().warn(
                        f'{row.joint}: position {value:.3f} rad is outside the URDF limits'
                    )
            else:
                value = 0.0
            row.set_value(value)
        self.dirty = False

    def _resync(self):
        positions, _, _, _ = self.ros.snapshot()
        if self.ready and all(row.joint in positions for row in self.rows):
            self._sync(positions)

    def _deactivate(self):
        self.ready = False
        for row in self.rows:
            row.set_enabled(False)
        if self.is_position:
            self.ros.switch(deactivate=[self.name])
            return
        # Prędkość: HI trzyma ostatnią komendę także po dezaktywacji kontrolera,
        # więc najpierw zera, a przełączenie chwilę później.
        for row in self.rows:
            row.set_value(0.0)
        self.ros.publish(self.name, [0.0] * len(self.rows))
        QTimer.singleShot(200, lambda: self.ros.switch(deactivate=[self.name]))


class CommandWindow(QMainWindow):
    def __init__(self, ros):
        super().__init__()
        self.ros = ros
        self.setWindowTitle('Swerve test: komendy kontrolerów')

        central = QWidget()
        layout = QVBoxLayout(central)
        self.sections = [
            ControllerSection(ros, name, interface, joints)
            for name, (interface, joints) in ros.controllers.items()
        ]
        for section in self.sections:
            layout.addWidget(section.box)
        layout.addStretch()
        self.setCentralWidget(central)
        self.statusBar().showMessage('Czekam na ROS...')

        self._refresh_timer = QTimer(self)
        self._refresh_timer.timeout.connect(self._refresh)
        self._refresh_timer.start(GUI_PERIOD_MS)
        self._publish_timer = QTimer(self)
        self._publish_timer.timeout.connect(self._publish)
        self._publish_timer.start(max(1, round(1000.0 / ros.publish_rate)))

    def _refresh(self):
        positions, velocities, limits, states = self.ros.snapshot()
        for section in self.sections:
            section.refresh(positions, velocities, limits, states)

        def ok(flag):
            return 'OK' if flag else 'czekam'

        self.statusBar().showMessage(
            f'/joint_states: {ok(positions)}   |   controller_manager: {ok(states is not None)}'
            f'   |   /robot_description: {ok(limits is not None)}'
        )

    def _publish(self):
        for section in self.sections:
            section.publish_if_dirty()

    def stop_wheels(self):
        """Zerowe prędkości dla aktywnych kontrolerów prędkości. Zwraca True, jeśli coś wysłano."""
        sent = False
        for section in self.sections:
            if not section.is_position and section.ready:
                section.stop()
                sent = True
        return sent

    def closeEvent(self, event):  # noqa: N802 - nazwa z Qt
        if self.stop_wheels():
            time.sleep(0.2)  # niech zera wyjdą, zanim proces się zamknie
        event.accept()


def main():
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    try:
        ros = RosBridge()
    except (OSError, ValueError) as error:
        print(f'swerve_command_gui: {error}', file=sys.stderr)
        rclpy.try_shutdown()
        return 1

    executor = SingleThreadedExecutor()
    executor.add_node(ros)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    app = QApplication(remove_ros_args(sys.argv))
    window = CommandWindow(ros)
    window.show()

    # Ctrl+C z terminala / launcha: zamknij okno (closeEvent zatrzymuje koła).
    # Timery Qt oddają sterowanie Pythonowi, więc sygnał jest obsłużony od razu.
    def close_window(*_):
        window.close()

    signal.signal(signal.SIGINT, close_window)
    signal.signal(signal.SIGTERM, close_window)

    code = app.exec_()
    executor.shutdown()
    ros.destroy_node()
    rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
