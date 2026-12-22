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

"""Kurtarma oncesi hazirlik, sonrasi dogrulama ve hedefe varis konum denetimi.

ManagerNode'u buyutmemek icin ayri tutulur (OperatorApi gibi dugumu referans alir). Her denetim
robot dururken yeni bir tarama bekler ve aramayi arka planda yapar. Ayni anda tek denetim surer.
Hesaplar ROS'suz core/recovery_check.py'dedir.
"""

import math
import os
import time
from typing import Callable, Optional

from agv_manager.core.background import BackgroundJob
from agv_manager.core.keepout_exit import (
    ExitRules, find_exit, is_near_keepout, straight_points)
from agv_manager.core.recovery_check import (
    find_anchor, freer_side, front_keepout_m, heading_to_path, is_rear_clear, PoseBuffer,
    verify_escape)
from agv_manager.core.scan_match import (
    OccupancyMatcher, scan_points_in_base, search_best_pose, SearchWindow)
from agv_nav_msgs.action import Recover
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Empty
import yaml

REVERSING_PRIMITIVES = (255, Recover.Result.PRIMITIVE_R2_BACKTRACK,
                        Recover.Result.PRIMITIVE_R4_ROCK)
"""Geri gidebilen istekler: 255 merdivenin tamami."""


class RecoveryFlow:
    """Kurtarma ve varis denetimlerini adim adim yurutur.

    Attributes:
        is_warning: Geri gidis oncesi uyari suresi isliyor (buzzer calmali).
        poses: Normal suruste saklanan son pozlar.
    """

    def __init__(self, node) -> None:
        """Parametreleri, govde olcusunu ve yasak bolge aboneligini kurar.

        Args:
            node: ManagerNode.
        """
        self.node = node
        self.is_warning = False
        self.poses = PoseBuffer(
            node._value('pose_buffer_period_s'), node._value('pose_buffer_size'))
        self.anchor: Optional[tuple] = None
        self._job = BackgroundJob()
        self._wait: Optional[tuple] = None     # (baslangic [s], is fonksiyonu, sonuc isleyicisi)
        self._on_result: Optional[Callable] = None
        self._warn: Optional[tuple] = None     # (bitis [s], devam fonksiyonu)
        self._keepout: Optional[OccupancyMatcher] = None
        robot_file = os.path.join(
            get_package_share_directory('description'), 'config', 'robot.yaml')
        with open(robot_file) as handle:
            geometry = yaml.safe_load(handle)['geometry']
        self._body = (float(geometry['body_length']), float(geometry['body_width']))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(
            OccupancyGrid, node._value('keepout_mask_topic'), self._on_keepout, latched)

    @property
    def needs_scan(self) -> bool:
        """Bir denetim tarama bekliyor mu."""
        return self._wait is not None

    def cancel(self) -> None:
        """Suren denetimi ve uyariyi birakir; geri cagirimlar calismaz."""
        self._wait, self._warn, self._on_result = None, None, None
        self._job.cancel()
        self.is_warning = False

    def reset_map(self) -> None:
        """Onceki haritaya ait pozlari, takilma noktasini ve yasak bolge maskesini unutur."""
        self.cancel()
        self.poses = PoseBuffer(
            self.node._value('pose_buffer_period_s'), self.node._value('pose_buffer_size'))
        self.anchor = None
        self._keepout = None

    def prepare(self, goal: Recover.Goal, send: Callable[[Recover.Goal], None]) -> None:
        """Kurtarma istegini hazirlar: takilma noktasi, arka bosluk, yol yonu ve uyari.

        Args:
            goal: Gonderilecek Recover hedefi (yerinde degistirilir).
            send: Hazir hedefi gonderen fonksiyon.
        """
        self.cancel()
        self.anchor = None
        poses = self.poses.newest_first()
        current = self._current_pose()
        if current is not None:
            poses.insert(0, current)
        window = SearchWindow(
            xy_range_m=self.node._value('anchor_xy_range_m'),
            yaw_range_rad=math.radians(self.node._value('anchor_yaw_range_deg')))

        def job(matcher, points, estimate):
            anchor = find_anchor(matcher, points, poses or [estimate], window)
            return anchor, matcher.match_ratio(points, *estimate)

        self._measure(job, lambda found: self._on_anchor(found, goal, send))

    def verify(self, report: Callable[[bool], None]) -> None:
        """Manevra sonrasi takilma noktasindan uzaklasildigini haritada dogrular.

        Args:
            report: Sonucu (kurtuldu mu) alan fonksiyon.
        """
        self.cancel()
        anchor = self.anchor
        if anchor is None:
            self._say('kurtulma dogrulanamadi: takilma noktasi bilinmiyor', warn=True)
            report(False)
            return
        value = self.node._value
        yaw_rad = math.radians(value('verify_yaw_range_deg'))
        window = SearchWindow(xy_range_m=value('verify_xy_range_m'), xy_step_m=0.1,
                              yaw_range_rad=yaw_rad)
        fine = SearchWindow(xy_range_m=0.1, xy_step_m=0.025,
                            yaw_range_rad=math.radians(3.0), yaw_step_rad=math.radians(1.0))
        min_match, min_distance_m = value('verify_min_match'), value('escape_min_distance_m')

        def job(matcher, points, estimate):
            return verify_escape(matcher, points, [estimate, anchor], anchor, window, fine,
                                 min_match, min_distance_m)

        self._measure(job, lambda check: self._on_verified(check, report))

    def check_arrival(self, report: Callable[[Optional[float], float], None]) -> None:
        """Hedefe varista uyumu olcer; yetersizse yakinda arar ve daha iyi pozu AMCL'ye verir.

        Args:
            report: (uyum ya da olculemediyse None, pozun kaydigi uzaklik [m]) alan fonksiyon.
        """
        self.cancel()
        wanted = self.node._value('arrival_min_match')
        window = self.node.search_window

        def job(matcher, points, estimate):
            ratio = matcher.match_ratio(points, *estimate)
            if ratio >= wanted:
                return ratio, None, ratio
            return ratio, search_best_pose(matcher, points, *estimate, window), ratio

        self._measure(job, lambda found: self._on_arrival(found, report))

    def front_limit_m(self, pose: Optional[tuple] = None) -> float:
        """Onde yasak bolgeye kalan mesafe [m]; yoksa ya da bilinmiyorsa -1."""
        pose = pose or self._current_pose()
        if pose is None or self._keepout is None:
            return -1.0
        return front_keepout_m(self._keepout, pose, *self._body)

    def goal_in_keepout(self, x_m: float, y_m: float, radius_m: float) -> bool:
        """Hedef cevresindeki dairede yasak hucre var mi."""
        if self._keepout is None:
            return False
        angles = [math.tau * index / 16 for index in range(16)]
        xs = [x_m] + [x_m + radius_m * math.cos(a) for a in angles]
        ys = [y_m] + [y_m + radius_m * math.sin(a) for a in angles]
        return bool(self._keepout.is_occupied(np.array(xs), np.array(ys)).any())

    def freer_side(self) -> int:
        """Haritada ve yasak maskede daha bos taraf: +1 sol, -1 sag, 0 bilinmiyor."""
        pose = self._current_pose()
        if pose is None or self.node.matcher is None:
            return 0
        return freer_side(self.node.matcher, pose, self._keepout)

    def keepout_exit(self, goal: PoseStamped) -> list:
        """Robot yasak bolgede ya da dibindeyse duz cikis parcasini uretir.

        Args:
            goal: Plan hedefi.

        Returns:
            Guncel konumdan cikis noktasina pozlar; gerekmiyorsa ya da bulunamazsa bos.
        """
        value = self.node._value
        pose = self._current_pose()
        if (not value('keepout_exit_enabled') or pose is None or self._keepout is None
                or self.node.matcher is None):
            return []
        rules = ExitRules(
            value('keepout_exit_trigger_m'), value('keepout_exit_clearance_m'),
            value('keepout_exit_wall_m'), value('keepout_exit_corridor_m'),
            value('keepout_exit_max_m'))
        start = pose[:2]
        if not is_near_keepout(self._keepout, start, rules.trigger_m):
            return []
        target = (goal.pose.position.x, goal.pose.position.y)
        end = find_exit(self._keepout, self.node.matcher, start, target, rules)
        if end is None:
            self._say('yasak bolgedeyim: duvara girmeyen duz cikis bulunamadi', warn=True)
            return []
        yaw_rad = math.atan2(end[1] - start[1], end[0] - start[0])
        self._say(f'yasak bolgede ya da dibindeyim: once {math.dist(start, end):.2f} m duz cikis '
                  f'(x={end[0]:.2f} y={end[1]:.2f}), plan oradan baslayacak', warn=True)
        prefix = []
        for x_m, y_m in straight_points(start, end, 0.05):
            item = PoseStamped()
            item.header.frame_id = goal.header.frame_id
            item.header.stamp = self.node.get_clock().now().to_msg()
            item.pose.position.x, item.pose.position.y = x_m, y_m
            item.pose.orientation.z = math.sin(yaw_rad / 2.0)
            item.pose.orientation.w = math.cos(yaw_rad / 2.0)
            prefix.append(item)
        return prefix

    def step(self, now_s: float) -> None:
        """Bekleyen tarama, arka plan isi ve uyari suresini ilerletir.

        Args:
            now_s: Tekduze saat [s].
        """
        if self._warn is not None and now_s >= self._warn[0]:
            proceed = self._warn[1]
            self._warn, self.is_warning = None, False
            proceed()
            return
        if self._job.is_pending:
            done = self._job.take()
            if done is not None:
                found, error, _ = done
                handler, self._on_result = self._on_result, None
                if error is not None:
                    self.node.get_logger().error(f'kurtarma denetimi basarisiz: {error}')
                handler(found)
            return
        if self._wait is not None:
            self._start_when_still(now_s)

    def _measure(self, job: Callable, handler: Callable) -> None:
        """Yeni tarama beklemeye baslar; AMCL'den hareketsiz guncelleme ister.

        Args:
            job: (matcher, noktalar, poz) alan arka plan hesabi.
            handler: Sonucu (olculemediyse None) alan fonksiyon.
        """
        self._wait = (time.monotonic(), job, handler)
        if self.node.nomotion_client.service_is_ready():
            self.node.nomotion_client.call_async(Empty.Request())

    def _start_when_still(self, now_s: float) -> None:
        """Robot durmus ve tarama yeniyse hesabi baslatir; sure dolarsa olculemedi bildirir.

        Args:
            now_s: Tekduze saat [s].
        """
        node = self.node
        started_s, job, handler = self._wait
        linear, angular = node.wheel_twist
        is_still = (abs(linear) < node._value('loc_stationary_linear')
                    and abs(angular) < node._value('loc_stationary_angular'))
        # AMCL'nin hareketsiz guncellemesi islensin diye kisa bir sure beklenir.
        is_settled = now_s - started_s >= node._value('check_settle_s')
        estimate = self._current_pose()
        if (is_still and is_settled and node.last_scan_s > started_s
                and node.matcher is not None and estimate is not None):
            scan = node.last_scan
            points = scan_points_in_base(
                scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                scan.range_max, node.lidar_mount)
            matcher = node.matcher
            self._wait, self._on_result = None, handler
            self._job.start(lambda: job(matcher, points, estimate), None)
        elif now_s - started_s >= node._value('loc_check_timeout_s'):
            self._wait = None
            handler(None)

    def _on_anchor(self, found: Optional[tuple], goal: Recover.Goal,
                   send: Callable[[Recover.Goal], None]) -> None:
        """Takilma noktasini kaydeder, arka boslugu ve yol yonunu hedefe yazar.

        Args:
            found: (takilma noktasi, guncel pozun uyumu) ya da olculemediyse None.
            goal: Recover hedefi.
            send: Hedefi gonderen fonksiyon.
        """
        value = self.node._value
        pose = self._current_pose()
        if found is not None:
            match, current_ratio = found
            pose = (match.x_m, match.y_m, match.yaw_rad)
            self.anchor = pose
            self._say(f'takilma noktasi: x={match.x_m:.2f} y={match.y_m:.2f} '
                      f'(uyum %{match.ratio * 100:.0f}, guncel poz %{current_ratio * 100:.0f})')
            if (match.ratio >= value('verify_min_match')
                    and match.ratio >= current_ratio + value('anchor_min_gain')
                    and value('recovery_apply_pose')):
                self._apply_pose(match)
        else:
            self._say('takilma noktasi olculemedi', warn=True)
        # Harita ya da poz yoksa arka bosluk kanitlanamaz: geri gidilmez.
        goal.allow_reverse = (
            found is not None and self.node.matcher is not None and is_rear_clear(
                self.node.matcher, pose, *self._body, value('reverse_clearance_m'),
                self._keepout))
        if pose is not None and self.node.path is not None:
            path = [(item.pose.position.x, item.pose.position.y) for item in self.node.path.poses]
            goal.heading_offset = float(heading_to_path(
                path, pose, value('rock_lookahead_m'), value('rock_max_heading_offset')))
        goal.front_limit_m = float(self.front_limit_m(pose))
        if not goal.allow_reverse:
            self._say('arkada haritaya gore yer yok: geri gidilmeyecek', warn=True)
        is_reversing = (goal.allow_reverse and (
            (goal.reason == Recover.Goal.REASON_STUCK
             and goal.primitive in REVERSING_PRIMITIVES) or goal.gate_reverse))
        if not is_reversing:
            send(goal)
            return
        # Geri gidisten once cevredekiler uyarilir; manevra uyari bitince baslar.
        self.is_warning = True
        seconds = value('reverse_warning_s')
        self._say(f'geri gidis var: buzzer {seconds:.0f} s calacak, sonra manevra')
        self._warn = (time.monotonic() + value('reverse_warning_s'), lambda: send(goal))

    def _on_verified(self, check, report: Callable[[bool], None]) -> None:
        """Dogrulama sonucunu gunluge yazar, iyi pozu AMCL'ye verir ve bildirir.

        Args:
            check: EscapeCheck ya da olculemediyse None.
            report: Sonucu alan fonksiyon.
        """
        if check is None:
            self._say('kurtulma dogrulanamadi: olcum yapilamadi', warn=True)
            report(False)
            return
        if check.is_localized and self.node._value('recovery_apply_pose'):
            self._apply_pose(check.pose)
        verdict = 'kurtuldu' if check.is_escaped else 'kurtulamadi'
        self._say(f'dogrulama: {verdict}; takilma noktasindan {check.distance_m:.2f} m, uyum '
                  f'%{check.pose.ratio * 100:.0f}', warn=not check.is_escaped)
        report(check.is_escaped)

    def _on_arrival(self, found: Optional[tuple],
                    report: Callable[[Optional[float], float], None]) -> None:
        """Varis olcumunu degerlendirir; daha iyi poz bulunduysa uygular.

        Args:
            found: (guncel uyum, bulunan poz ya da None, guncel uyum) ya da None.
            report: Sonucu alan fonksiyon.
        """
        pose = self._current_pose()
        if found is None:
            report(None, 0.0)
            return
        ratio, best, _ = found
        shift_m = 0.0
        # Uzaga atlama yalniz yeterli uyumla kabul edilir; kucuk duzeltme kazanc saglamalidir.
        if best is not None and best.ratio >= ratio + self.node._value('anchor_min_gain'):
            distance_m = math.hypot(best.x_m - pose[0], best.y_m - pose[1])
            if (distance_m <= self.node._value('relocalize_jump_m')
                    or best.ratio >= self.node._value('arrival_min_match')):
                self._apply_pose(best)
                ratio, shift_m = best.ratio, distance_m
        self._say(f'hedefte konum: uyum %{ratio * 100:.0f}, kayma {shift_m:.2f} m')
        report(ratio, shift_m)

    def _current_pose(self) -> Optional[tuple]:
        """Son AMCL pozunu (x, y, yaw) olarak dondurur; yoksa None."""
        message = self.node.last_amcl_message
        if message is None:
            return None
        pose = message.pose.pose
        yaw_rad = 2.0 * math.atan2(pose.orientation.z, pose.orientation.w)
        return pose.position.x, pose.position.y, yaw_rad

    def _apply_pose(self, match) -> None:
        """Bulunan pozu AMCL'ye verir.

        Args:
            match: PoseMatch.
        """
        self.node._publish_initial_pose(
            match.x_m, match.y_m, match.yaw_rad, self.node._value('relocalize_xy_std'),
            self.node._value('relocalize_yaw_std'))

    def _say(self, text: str, warn: bool = False) -> None:
        """Metni gunluge ve karar kaydina yazar.

        Args:
            text: Aciklama.
            warn: Uyari duzeyinde yazilsin mi.
        """
        # rclpy ayni cagri satirinda duzey degisimini hata sayar: iki ayri cagri.
        if warn:
            self.node.get_logger().warning(text)
        else:
            self.node.get_logger().info(text)
        self.node.operator.decide('recovery', text)

    def _on_keepout(self, message: OccupancyGrid) -> None:
        """Yasak bolge maskesini saklar.

        Args:
            message: Maske.
        """
        info = message.info
        self._keepout = OccupancyMatcher(
            message.data, info.width, info.height, info.resolution, info.origin.position.x,
            info.origin.position.y, 0.0, 0.0)
