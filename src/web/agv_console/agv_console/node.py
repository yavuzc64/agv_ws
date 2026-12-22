# Copyright 2026 agv
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Robot izleme ve kontrol arayuzu dugumu: ROS konularini toplar, HTTP ile tarayiciya sunar.

Yalniz gelistiriciler icindir (operator ayrimi yok). Robotta tek is parcacigi HTTP sunar; durum
tarayiciya 2 Hz'de ozetlenmis olarak akar, lidar taramasina abone olunmaz. Komutlar manager'in
mevcut servislerine ve /initialpose, /goal_pose konularina gider; bu dugum karar vermez.
"""

import math
import os
from pathlib import Path
import signal
import threading
import time
from typing import List, Optional

from agv_console.core.building_view import building_view
from agv_console.core.map_list import list_maps
from agv_console.core.state_view import (
    downsample, pose_uncertainty, quaternion_from_yaw, TaskHistory, yaw_from_quaternion)
from agv_console.core.system_stats import SystemStats
from agv_console.http_server import make_server
from agv_nav_msgs.msg import (
    AddressList, Decision, FieldMode, ManagerState, RecoveryHistory)
from agv_nav_msgs.msg import MotionHealth
from agv_nav_msgs.srv import ElevatorCommand, GoToAddress, RunRecovery, SetMap, SetMission
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path as PathMsg
from navigation.core.map_bundle import BundleError, load_bundle, read_pgm
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, qos_profile_sensor_data, QoSProfile)
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
import yaml

SERVICE_TIMEOUT_S = 3.0
MAP_FILE_NAMES = {'map': 'map.pgm', 'keepout': 'keepout.pgm', 'speed': 'speed.pgm'}
MODE_NAMES = {value: name[len('MODE_'):] for name, value in vars(ManagerState).items()
              if name.startswith('MODE_') and isinstance(value, int)}
TASK_NAMES = {value: name[len('TASK_'):] for name, value in vars(ManagerState).items()
              if name.startswith('TASK_') and isinstance(value, int)}
GROUP_NAMES = {value: name[len('GROUP_'):] for name, value in vars(ManagerState).items()
               if name.startswith('GROUP_') and isinstance(value, int)}
FIELD_NAMES = {value: name[len('MODE_'):] for name, value in vars(FieldMode).items()
               if name.startswith('MODE_') and isinstance(value, int)}


def elevator_view(elevator) -> dict:
    """Asansor noktalarini arayuz sozlugune cevirir.

    Args:
        elevator: navigation.core.map_bundle.Elevator.

    Returns:
        {'id', 'name', 'has_room', 'points': [{'role', 'x', 'y', 'yaw'}, ...]} sirali.
    """
    named = [('door_out', elevator.door_out), ('door_in', elevator.door_in),
             *[('route', pose) for pose in elevator.route],
             ('front', elevator.front), ('cabin', elevator.cabin)]
    return {'id': elevator.elevator_id, 'name': elevator.name,
            'has_room': elevator.door_out is not None,
            'points': [{'role': role, 'x': pose[0], 'y': pose[1], 'yaw': pose[2]}
                       for role, pose in named if pose is not None]}


def finite(value: float) -> Optional[float]:
    """Sonlu olmayan sayiyi JSON icin None yapar.

    Args:
        value: Sayi.

    Returns:
        Sayi ya da None.
    """
    return value if math.isfinite(value) else None


HEALTH_STALE_S = 1.0   # bundan eski motion_health gosterilmez
MANAGER_STALE_S = 3.0  # manager her dongude yayinlar; bu kadar susarsa kapali sayilir


class ConsoleNode(Node):
    """ROS'tan durum toplayan, komutlari manager'a ileten ve HTTP sunan dugum."""

    def __init__(self) -> None:
        """Parametreleri okur, abonelikleri ve HTTP sunucusunu kurar."""
        super().__init__('agv_console')
        self._declare()
        self.lock = threading.Lock()
        self.stats = SystemStats()
        self.history = TaskHistory()
        self.manager: Optional[ManagerState] = None
        self.manager_stamp_s = float('-inf')
        self.field: Optional[FieldMode] = None
        self.health = None
        self.health_alarm = None
        self.plc_state = ''
        self.amcl: Optional[PoseWithCovarianceStamped] = None
        self.amcl_stamp_s = float('-inf')
        self.speed = (0.0, 0.0)
        self.wheel_odom_s = float('-inf')
        self.path: List[List[float]] = []
        self.decisions: List[dict] = []
        self.recoveries: List[dict] = []
        self.addresses: List[dict] = []
        self.joystick = (0.0, 0.0)
        self.joystick_stamp_s = float('-inf')
        self.joystick_active = False
        self._create_interfaces()
        web_root = self.get_parameter('web_root').value or os.path.join(
            get_package_share_directory('agv_console'), 'web')
        self.server = make_server(
            self, Path(web_root), self.get_parameter('bind_address').value,
            self.get_parameter('port').value, self.get_parameter('events_period_s').value)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(
            f'arayuz: http://<robot-ip>:{self.server.server_address[1]}/ '
            f'(harita paketleri: {self.get_parameter("maps_root").value})')

    def _declare(self) -> None:
        """Parametreleri aciklamalariyla tanimlar."""
        for name, default, description in (
                ('bind_address', '0.0.0.0', 'Dinlenecek adres; 0.0.0.0 agdaki her makineye acar'),
                ('port', 8090, 'HTTP portu (0 = bos port)'),
                ('web_root', '', 'Statik dosya klasoru; bos ise kurulu paketin web klasoru'),
                ('maps_root', '~/agv_ws/maps/nav', 'Yayinlanmis harita paketlerinin koku'),
                ('map_id', 'deneme_4_temiz', 'Manager durumu gelmeden kullanilan harita kimligi'),
                ('events_period_s', 0.5, 'Durum akis periyodu [s]'),
                ('path_max_points', 300, 'Tarayiciya giden yolun en cok nokta sayisi'),
                ('motor_silent_s', 1.5, '/wheel_odom bu kadar susarsa motor gucu kesik [s]'),
                ('initial_pose_xy_std', 0.25, 'Ilk poz konum belirsizligi [m]'),
                ('initial_pose_yaw_std', 0.07, 'Ilk poz yon belirsizligi [rad]'),
                ('joystick_topic', '/cmd_vel_teleop', 'Kumanda konusu; twist_mux kol girdisi'),
                ('joystick_max_linear_mps', 0.30, 'Kumanda tam itis ileri hizi [m/s]'),
                ('joystick_max_angular_rad_s', 0.60, 'Kumanda tam itis donme hizi [rad/s]'),
                ('joystick_timeout_s', 0.30, 'Komut bu kadar gelmezse kumanda durur [s]')):
            self.declare_parameter(name, default, ParameterDescriptor(description=description))

    def _create_interfaces(self) -> None:
        """Abonelikleri, yayincilari ve servis istemcilerini olusturur."""
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        queue = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for message_type, topic, callback, qos in (
                (ManagerState, '/agv_manager/state', self.on_manager, latched),
                (FieldMode, '/agv_manager/field_mode', self.on_field, latched),
                (String, '/plc/field_mode_state', self.on_plc, latched),
                (PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, latched),
                (PathMsg, '/agv_manager/active_path', self.on_path, latched),
                (Decision, '/agv_manager/decisions', self.on_decision, queue),
                (RecoveryHistory, '/agv_manager/recovery_history', self.on_recoveries, latched),
                (AddressList, '/agv_manager/addresses', self.on_addresses, latched),
                (Odometry, '/odometry/filtered', self.on_odom, 10),
                (Odometry, '/wheel_odom', self.on_wheel, qos_profile_sensor_data),
                (MotionHealth, '/motion_health', self.on_health, 10)):
            self.create_subscription(message_type, topic, callback, qos)
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.joystick_pub = self.create_publisher(
            Twist, self.get_parameter('joystick_topic').value, 10)
        self.create_timer(0.05, self._on_joystick_timer)
        self.service_clients = {
            'cancel': self.create_client(Trigger, '/agv_manager/cancel'),
            'acknowledge': self.create_client(Trigger, '/agv_manager/acknowledge'),
            'reload_map': self.create_client(Trigger, '/agv_manager/reload_map'),
            'go_to_address': self.create_client(GoToAddress, '/agv_manager/go_to_address'),
            'recovery': self.create_client(RunRecovery, '/agv_manager/run_recovery'),
            'hold': self.create_client(SetBool, '/agv_manager/hold'),
            'test_mode': self.create_client(SetBool, '/agv_manager/recovery_test_mode'),
            'elevator': self.create_client(ElevatorCommand, '/agv_manager/elevator'),
            'set_map': self.create_client(SetMap, '/agv_manager/set_map'),
            'mission': self.create_client(SetMission, '/agv_manager/mission')}

    # ------------------------------------------------------------------ abonelikler

    def on_manager(self, message: ManagerState) -> None:
        """Durum mesajini saklar ve gorev gecmisini gunceller.

        Args:
            message: Manager durumu.
        """
        goal = message.goal.pose.position
        with self.lock:
            if self.manager and self.manager.map_id != message.map_id:
                # Eski haritadaki poz ve yol yeni haritanin ustunde gosterilmesin.
                self.amcl, self.path = None, []
            self.manager, self.manager_stamp_s = message, time.monotonic()
            self.history.update(time.monotonic(), message.task_state, (goal.x, goal.y))

    def on_field(self, message: FieldMode) -> None:
        """Alan modunu saklar.

        Args:
            message: Alan modu.
        """
        with self.lock:
            self.field = message

    def on_plc(self, message: String) -> None:
        """PLC alan modu durumunu saklar.

        Args:
            message: normal, wide, pivot, switching ya da fault:<neden>.
        """
        with self.lock:
            self.plc_state = message.data

    def on_amcl(self, message: PoseWithCovarianceStamped) -> None:
        """AMCL pozunu saklar.

        Args:
            message: AMCL pozu.
        """
        with self.lock:
            self.amcl, self.amcl_stamp_s = message, time.monotonic()

    def on_path(self, message: PathMsg) -> None:
        """Izlenen yolu seyreltip saklar.

        Args:
            message: Izlenen yol.
        """
        points = [(pose.pose.position.x, pose.pose.position.y) for pose in message.poses]
        with self.lock:
            self.path = downsample(points, self.get_parameter('path_max_points').value)

    def on_decision(self, message: Decision) -> None:
        """Karari akan listeye ekler (son 50).

        Args:
            message: Manager karari.
        """
        stamp = message.stamp.sec + message.stamp.nanosec * 1e-9
        with self.lock:
            self.decisions.append(
                {'t': stamp, 'category': message.category, 'text': message.text})
            del self.decisions[:-50]

    def on_recoveries(self, message: RecoveryHistory) -> None:
        """Son kurtarmalari saklar.

        Args:
            message: Kurtarma gecmisi.
        """
        records = [{
            't': item.stamp.sec + item.stamp.nanosec * 1e-9, 'reason': item.reason,
            'source': item.source, 'map_id': item.map_id, 'floor': item.floor,
            'x': finite(item.x), 'y': finite(item.y), 'yaw': finite(item.yaw)}
            for item in message.records]
        with self.lock:
            self.recoveries = records

    def on_health(self, message: MotionHealth) -> None:
        """Hareket sagligini ve son alarmi saklar.

        Args:
            message: motion_health cikisi.
        """
        now_s = time.monotonic()
        with self.lock:
            self.health = (message, now_s)
            if message.classification:
                self.health_alarm = {'class': message.classification, 't': time.time()}

    def _health_view(self, now_s: float) -> Optional[dict]:
        """Hareket sagliginin JSON gorunumu (kilit altinda cagrilir).

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Sozluk; veri yoksa ya da bayatsa None.
        """
        if self.health is None or now_s - self.health[1] > HEALTH_STALE_S:
            return None
        message = self.health[0]
        return {'class': message.classification, 'r_stall': finite(message.r_stall),
                'r_yaw': finite(message.r_yaw), 'r_slip': finite(message.r_slip),
                'ref_valid': message.v_ref_valid, 'alarm': self.health_alarm}

    def on_addresses(self, message: AddressList) -> None:
        """Adres tablosunu saklar.

        Args:
            message: Adres listesi.
        """
        items = [{'id': item.id, 'name': item.name, 'room': item.room,
                  'x': item.pose.pose.position.x, 'y': item.pose.pose.position.y}
                 for item in message.addresses]
        with self.lock:
            self.addresses = items

    def on_odom(self, message: Odometry) -> None:
        """Filtrelenmis odometriden anlik hizi saklar.

        Args:
            message: Odometri.
        """
        with self.lock:
            self.speed = (message.twist.twist.linear.x, message.twist.twist.angular.z)

    def on_wheel(self, _: Odometry) -> None:
        """Teker verisinin tazeligini isaretler (motor gucu gostergesi)."""
        with self.lock:
            self.wheel_odom_s = time.monotonic()

    # ------------------------------------------------------------------ HTTP koprusu

    def snapshot(self) -> dict:
        """Tarayiciya giden anlik durumu uretir.

        Returns:
            JSON'a cevrilebilir sozluk.
        """
        now_s = time.monotonic()
        with self.lock:
            # Kapanan manager'in son durumu, alan modu, PLC durumu ve yolu gecerli sayilmaz.
            is_alive = now_s - self.manager_stamp_s < MANAGER_STALE_S
            snapshot = {
                'manager': self._manager_view() if is_alive else None,
                'field_mode': self._field_view() if is_alive else None,
                'pose': self._pose_view(now_s),
                'speed': {'linear': round(self.speed[0], 3), 'angular': round(self.speed[1], 3)},
                'motor_power': (now_s - self.wheel_odom_s
                                < self.get_parameter('motor_silent_s').value),
                'plc': self._plc_view() if is_alive else {'state': 'durum yok', 'ok': False},
                'health': self._health_view(now_s),
                'path': self.path if is_alive else [],
                'decisions': list(self.decisions),
                'recoveries': list(self.recoveries),
                'tasks': self.history.entries(),
            }
        snapshot['system'] = self.stats.read()
        return snapshot

    def _manager_view(self) -> Optional[dict]:
        """Durumun JSON gorunumunu dondurur (kilit altinda cagrilir).

        Returns:
            Sozluk; manager durumu henuz gelmediyse None.
        """
        state = self.manager
        if state is None:
            return None
        goal = state.goal.pose
        return {
            'mode': MODE_NAMES.get(state.mode, str(state.mode)),
            'task': TASK_NAMES.get(state.task_state, str(state.task_state)),
            'message': state.message, 'map_id': state.map_id, 'floor': state.floor,
            'reason': state.last_transition_reason, 'controller': state.controller_id,
            'retries': state.retry_count,
            'elevator': {'id': state.elevator_id, 'stage': state.elevator_stage,
                         'step': state.elevator_step, 'waiting_for': state.elevator_waiting_for,
                         'clearance_m': finite(state.elevator_clearance_m)},
            'mission': {'stops': list(state.mission_stops), 'index': state.mission_index,
                        'waiting_confirm': state.mission_waiting_confirm},
            'held': state.task_held, 'test_mode': state.recovery_test_mode,
            'goal': [goal.position.x, goal.position.y,
                     yaw_from_quaternion(goal.orientation.z, goal.orientation.w)],
            'groups': [{'name': name, 'state': GROUP_NAMES.get(group_state, str(group_state)),
                        'restarts': restarts}
                       for name, group_state, restarts in zip(
                           state.group_names, state.group_states, state.group_restarts)]}

    def _field_view(self) -> Optional[dict]:
        """Alan modunun JSON gorunumu (kilit altinda cagrilir).

        Returns:
            Sozluk; mesaj henuz gelmediyse None.
        """
        field = self.field
        if field is None:
            return None
        return {'requested': FIELD_NAMES.get(field.requested, str(field.requested)),
                'confirmed': FIELD_NAMES.get(field.confirmed, str(field.confirmed)),
                'cap': round(field.linear_cap, 3), 'reason': field.reason}

    def _pose_view(self, now_s: float) -> Optional[dict]:
        """AMCL pozunun ve belirsizliginin JSON gorunumu (kilit altinda cagrilir).

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Sozluk; poz henuz gelmediyse None.
        """
        if self.amcl is None:
            return None
        pose = self.amcl.pose.pose
        xy_std, yaw_std = pose_uncertainty(self.amcl.pose.covariance)
        return {'x': pose.position.x, 'y': pose.position.y,
                'yaw': yaw_from_quaternion(pose.orientation.z, pose.orientation.w),
                'xy_std': round(xy_std, 3), 'yaw_std': round(yaw_std, 3),
                'age_s': round(now_s - self.amcl_stamp_s, 1)}

    def _plc_view(self) -> dict:
        """PLC baglantisinin ve alan modunun JSON gorunumu (kilit altinda cagrilir).

        Returns:
            Sozluk.
        """
        is_fault = self.plc_state.startswith('fault') or not self.plc_state
        return {'state': self.plc_state or 'durum yok', 'ok': not is_fault}

    def static_info(self) -> dict:
        """Etkin harita paketinin meta verisini, bolgelerini ve adreslerini uretir.

        Returns:
            Sozluk; paket yuklenemezse {'error': ...}.
        """
        try:
            bundle = self._load_bundle()
        except BundleError as error:
            return {'error': str(error)}
        meta = yaml.safe_load(Path(bundle.map_yaml).read_text())
        width, height, _ = read_pgm(Path(bundle.directory) / MAP_FILE_NAMES['map'])
        return {
            'map_id': bundle.map_id, 'floor': bundle.floor, 'bundle_sha': bundle.bundle_sha[:12],
            'resolution': meta['resolution'], 'origin': meta['origin'],
            'width': width, 'height': height,
            'layers': {'keepout': bool(bundle.keepout_yaml), 'speed': bool(bundle.speed_yaml)},
            'fast_zones': [{'id': zone.zone_id, 'name': zone.name, 'polygon': zone.polygon}
                           for zone in bundle.fast_zones],
            'gates': [{'id': gate.gate_id, 'name': gate.name, 'polygon': gate.polygon,
                       'a': list(gate.end_a), 'b': list(gate.end_b), 'width_m': gate.width_m}
                      for gate in bundle.gates],
            'addresses': [{'id': item.address_id, 'name': item.name, 'room': item.room,
                           'x': item.x_m, 'y': item.y_m, 'yaw': item.yaw_rad}
                          for item in bundle.addresses],
            'elevators': [elevator_view(item) for item in bundle.elevators],
            'building': building_view(self.get_parameter('maps_root').value)}

    def _load_bundle(self):
        """Manager'in bildirdigi (yoksa parametredeki) harita paketini yukler.

        Returns:
            Yuklenmis paket.
        """
        with self.lock:
            map_id = (self.manager.map_id if self.manager and self.manager.map_id
                      else self.get_parameter('map_id').value)
        return load_bundle(self.get_parameter('maps_root').value, map_id)

    def map_list(self) -> dict:
        """Secilebilir harita paketlerini listeler.

        Returns:
            {'maps': [...]}.
        """
        return {'maps': list_maps(self.get_parameter('maps_root').value)}

    def map_file(self, name: str) -> Optional[bytes]:
        """Harita ya da maske PGM dosyasinin baytlarini dondurur.

        Args:
            name: map, keepout ya da speed.

        Returns:
            Dosya icerigi; paket ya da dosya yoksa None.
        """
        try:
            path = Path(self._load_bundle().directory) / MAP_FILE_NAMES[name]
            return path.read_bytes()
        except (BundleError, OSError):
            return None

    def command(self, name: str, payload: dict) -> dict:
        """Tarayicidan gelen komutu uygular.

        Args:
            name: api.COMMANDS ogelerinden biri.
            payload: Komut verisi.

        Returns:
            {'ok': bool, 'message': str}.
        """
        try:
            if name in ('initial_pose', 'goal'):
                return self._publish_pose(name, payload)
            if name == 'joystick':
                return self._set_joystick(payload)
            if name == 'elevator':
                response = self._call('elevator', ElevatorCommand.Request(
                    command=str(payload['command']),
                    elevator_id=str(payload.get('elevator_id', '')),
                    target_floor=str(payload.get('target_floor', ''))))
                return self._result(response, response and response.accepted)
            if name == 'mission':
                response = self._call('mission', SetMission.Request(
                    command=str(payload['command']),
                    stops=[str(item) for item in payload.get('stops', [])]))
                return self._result(response, response and response.accepted)
            if name == 'set_map':
                response = self._call('set_map', SetMap.Request(map_id=str(payload['map_id'])))
                return self._result(response, response and response.success)
            if name == 'go_to_address':
                response = self._call('go_to_address', GoToAddress.Request(
                    address=str(payload['address'])))
                return self._result(response, response and response.accepted)
            if name == 'recovery':
                response = self._call('recovery', RunRecovery.Request(
                    action=str(payload['action']),
                    timeout_s=float(payload.get('timeout_s', 0.0))))
                return self._result(response, response and response.accepted)
            if name in ('hold', 'test_mode'):
                if not isinstance(payload['enable'], bool):
                    raise ValueError('enable true ya da false olmali')
                response = self._call(name, SetBool.Request(data=payload['enable']))
            else:
                response = self._call(name, Trigger.Request())
            return self._result(response, response and response.success)
        except (KeyError, TypeError, ValueError) as error:
            return {'ok': False, 'message': f'gecersiz komut verisi: {error}'}

    def _set_joystick(self, payload: dict) -> dict:
        """Kumanda komutunu saklar ve hemen yayinlar; tarayici ~20 Hz tekrarlar.

        Args:
            payload: linear ve angular, her biri -1..1 (tam itisin orani).

        Returns:
            {'ok': True, 'message': ''}.
        """
        linear = max(-1.0, min(1.0, float(payload['linear'])))
        angular = max(-1.0, min(1.0, float(payload['angular'])))
        with self.lock:
            self.joystick = (linear, angular)
            self.joystick_stamp_s = time.monotonic()
        self._publish_joystick(linear, angular)
        return {'ok': True, 'message': ''}

    def _publish_joystick(self, linear: float, angular: float) -> None:
        """Oranlari parametre tavanlariyla carpip Twist olarak yayinlar.

        Args:
            linear: -1..1, ileri pozitif.
            angular: -1..1, sola pozitif.
        """
        message = Twist()
        message.linear.x = linear * self.get_parameter('joystick_max_linear_mps').value
        message.angular.z = angular * self.get_parameter('joystick_max_angular_rad_s').value
        self.joystick_pub.publish(message)

    def _on_joystick_timer(self) -> None:
        """Komut taze ise yayini surdurur; bayatlayinca bir kez sifir yayinlayip susar."""
        with self.lock:
            linear, angular = self.joystick
            age_s = time.monotonic() - self.joystick_stamp_s
        if age_s < self.get_parameter('joystick_timeout_s').value:
            self.joystick_active = True
            self._publish_joystick(linear, angular)
        elif self.joystick_active:
            self.joystick_active = False
            self._publish_joystick(0.0, 0.0)

    def _publish_pose(self, name: str, payload: dict) -> dict:
        """Ilk poz ya da serbest hedefi yayinlar.

        Args:
            name: initial_pose ya da goal.
            payload: x, y [m], yaw [rad] (map cercevesi).

        Returns:
            {'ok': True, 'message': ...}.
        """
        x_m, y_m, yaw = (float(payload[key]) for key in ('x', 'y', 'yaw'))
        if not all(math.isfinite(value) for value in (x_m, y_m, yaw)):
            raise ValueError('x, y ve yaw sonlu olmali')
        z, w = quaternion_from_yaw(yaw)
        if name == 'goal':
            message = PoseStamped()
            message.header.frame_id, pose = 'map', message.pose
        else:
            message = PoseWithCovarianceStamped()
            message.header.frame_id, pose = 'map', message.pose.pose
            xy_var = self.get_parameter('initial_pose_xy_std').value ** 2
            message.pose.covariance[0] = message.pose.covariance[7] = xy_var
            message.pose.covariance[35] = self.get_parameter('initial_pose_yaw_std').value ** 2
        message.header.stamp = self.get_clock().now().to_msg()
        pose.position.x, pose.position.y = x_m, y_m
        pose.orientation.z, pose.orientation.w = z, w
        (self.goal_pub if name == 'goal' else self.initial_pose_pub).publish(message)
        return {'ok': True, 'message': f'{name} yayinlandi'}

    def _call(self, name: str, request):
        """Servisi cagirir ve cevabini en fazla SERVICE_TIMEOUT_S bekler.

        Args:
            name: Istemci adi.
            request: Servis istegi.

        Returns:
            Cevap; servis hazir degilse ya da sure dolarsa None.
        """
        client = self.service_clients[name]
        if not client.service_is_ready():
            return None
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        return future.result() if done.wait(SERVICE_TIMEOUT_S) else None

    @staticmethod
    def _result(response, accepted) -> dict:
        """Servis cevabini komut sonucuna cevirir.

        Args:
            response: Servis cevabi ya da None.
            accepted: Cevabin kabul bayragi.

        Returns:
            {'ok': bool, 'message': str}.
        """
        if response is None:
            return {'ok': False, 'message': 'manager servisi yanit vermedi'}
        return {'ok': bool(accepted), 'message': response.message}


def main(args: Optional[List[str]] = None) -> None:
    """Dugumu baslatir.

    Args:
        args: Komut satiri argumanlari; None ise sys.argv.
    """
    rclpy.init(args=args)
    node = ConsoleNode()
    # Arka planda baslatilinca kabuk SIGINT'i yok sayar ve rclpy'nin isleyicisi devreye girmez;
    # sunucu hep kapanabilsin diye iki sinyal de acikca baglanir.
    for signal_number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signal_number, lambda *_: rclpy.try_shutdown())
    try:
        # spin() konu gelmedikce C katmaninda bekler ve Python sinyal isleyicisi calismaz; kisa
        # zaman asimli donguyle sinyal en gec yarim saniyede islenir.
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.5)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.server.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
