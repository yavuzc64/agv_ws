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

"""Operator arayuzu icin manager yardimcisi: karar gunlugu, kurtarma gecmisi, kurtarma tetikleme.

ManagerNode'u buyutmemek icin ayri tutulur (DetourClient gibi dugumu referans alir). Karar gunlugu
ve gecmis ROS'suz core/event_log.py'dedir. Tetiklenen kurtarma eylemleri gorev makinesinin
disindadir: gorev yokken ya da bekletilirken, mod IDLE ya da motor gucu varken HELP iken kabul
edilir (kurtarmaya en cok basarisiz ya da takilan bir gorevde gerek duyulur); ayni anda tek eylem
calisir ve zaman asimiyla biter. Robotu hareket ettiren her eylemin olcumu (core/recovery_trial.py)
karar gunlugune ve recovery_trial_file dosyasina yazilir; yontemler boyle karsilastirilir.
"""

import json
import math
import os
import time

from agv_manager.core.event_log import DecisionLog, RecoveryEntry, RecoveryHistory
from agv_manager.core.recovery_report import reason_text
from agv_manager.core.recovery_trial import describe, RecoveryTrial
from agv_manager.core.system_fsm import Mode
from agv_nav_msgs.action import Recover
from agv_nav_msgs.msg import (
    Decision, MonitorState, RecoveryHistory as RecoveryHistoryMsg, RecoveryRecord)
from agv_nav_msgs.srv import RunRecovery, SetMonitorProfile
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Empty

# agv_recovery hedefi olarak calisan eylemler: ad -> (neden, manevra). Manevra 255 = merdiven yok;
# 2, 4, 6 operatorun tek manevrasi (R2 izden geri, R4 sallama, R6 tek teker testi).
LADDER_PRIMITIVE = 255
ACTION_GOALS = {
    'turn_around': (Recover.Goal.REASON_BOXED_IN, LADDER_PRIMITIVE),
    'relocalize_turn': (Recover.Goal.REASON_RELOCALIZE, LADDER_PRIMITIVE),
    'r2_backtrack': (Recover.Goal.REASON_STUCK, 2),
    'r4_rock': (Recover.Goal.REASON_STUCK, 4),
    'r6_wheel_test': (Recover.Goal.REASON_STUCK, 6),
}
HELP_ACTION = 'r7_help'
GATE_EXIT_ACTION = 'gate_exit'
ACTIONS = tuple(ACTION_GOALS) + (
    GATE_EXIT_ACTION, 'nomotion_update', 'clear_costmaps', HELP_ACTION)
REASON_NAMES = {Recover.Goal.REASON_STUCK: 'STUCK', Recover.Goal.REASON_BOXED_IN: 'BOXED_IN',
                Recover.Goal.REASON_RELOCALIZE: 'RELOCALIZE',
                Recover.Goal.REASON_GATE_EXIT: 'GATE_EXIT',
                Recover.Goal.REASON_STRAIGHT_STRIKE: 'STRIKE_EXIT'}
DECISION_QUEUE_DEPTH = 50


def yaw_of_quaternion(z: float, w: float) -> float:
    """Yalniz z etrafindaki kuaterniyondan yonu [rad] cikarir.

    Args:
        z: Kuaterniyon z bileseni.
        w: Kuaterniyon w bileseni.

    Returns:
        Yon [rad].
    """
    return 2.0 * math.atan2(z, w)


class OperatorApi:
    """Karar gunlugu, kurtarma gecmisi ve run_recovery servisi."""

    def __init__(self, node) -> None:
        """Yayinlari, servisi ve kalici gecmisi hazirlar.

        Args:
            node: ManagerNode (parametreler, istemciler ve durum buradan okunur).
        """
        self.node = node
        self.log = DecisionLog()
        self.history = RecoveryHistory(
            os.path.expanduser(node._value('recovery_history_file')))
        self.last_reason = ''
        self.is_busy = False
        self.action_name = ''
        self._timer = None
        self._poll = None
        self._handle = None
        self._amcl_before = None
        self._trial = None
        self._trial_sub = None
        latched = QoSProfile(depth=DECISION_QUEUE_DEPTH,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.decision_pub = node.create_publisher(Decision, '~/decisions', latched)
        self.history_pub = node.create_publisher(
            RecoveryHistoryMsg, '~/recovery_history',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_service(RunRecovery, '~/run_recovery', self.on_run_recovery)
        self.clear_clients = [
            node.create_client(ClearEntireCostmap, name) for name in (
                '/global_costmap/clear_entirely_global_costmap',
                '/local_costmap/clear_entirely_local_costmap')]
        self.publish_history()

    def decide(self, category: str, text: str) -> None:
        """Karari gunluge yazar, yayinlar ve son gecis nedeni olarak saklar.

        Args:
            category: mode, task, group, field_mode, recovery, map.
            text: Neden dahil aciklama.
        """
        entry = self.log.add(time.time(), category, text)
        message = Decision(category=category, text=text)
        message.stamp = self.node.get_clock().now().to_msg()
        self.decision_pub.publish(message)
        if category in ('mode', 'task'):
            self.last_reason = f'{entry.category}: {text}'

    def record_recovery(self, reason: str, source: str, detail: str = '') -> None:
        """Kurtarmayi neden, saat ve konumla gecmise ekler.

        Args:
            reason: Kurtarma nedeni.
            source: task ya da operator.
            detail: Karar gunlugu metni; bos ise nedenden uretilir.
        """
        bundle = self.node.bundle
        entry = RecoveryEntry(
            time.time(), reason, source, bundle.map_id if bundle else '',
            bundle.floor if bundle else '')
        amcl = self.node.last_amcl_message
        if amcl is not None:
            pose = amcl.pose.pose
            entry.x_m, entry.y_m = pose.position.x, pose.position.y
            entry.yaw_rad = yaw_of_quaternion(pose.orientation.z, pose.orientation.w)
        try:
            self.history.add(entry)
        except OSError as error:
            self.node.get_logger().warning(f'kurtarma gecmisi yazilamadi: {error}')
        self.decide('recovery', f'{detail or reason_text(reason)} ({source})')
        self.publish_history()

    def publish_history(self) -> None:
        """Son kurtarmalari yayinlar."""
        nan = float('nan')
        records = []
        for entry in self.history.entries():
            record = RecoveryRecord(
                reason=entry.reason, source=entry.source, map_id=entry.map_id, floor=entry.floor,
                x=nan if entry.x_m is None else float(entry.x_m),
                y=nan if entry.y_m is None else float(entry.y_m),
                yaw=nan if entry.yaw_rad is None else float(entry.yaw_rad))
            seconds = int(entry.stamp_s)
            record.stamp.sec = seconds
            record.stamp.nanosec = int((entry.stamp_s - seconds) * 1e9)
            records.append(record)
        self.history_pub.publish(RecoveryHistoryMsg(records=records))

    def on_run_recovery(self, request: RunRecovery.Request,
                        response: RunRecovery.Response) -> RunRecovery.Response:
        """Istenen kurtarma eylemini baslatir; kosullar uygun degilse reddeder.

        Args:
            request: Eylem adi ve zaman asimi.
            response: Doldurulacak cevap.

        Returns:
            Cevap.
        """
        node = self.node
        if request.action not in ACTIONS:
            valid = ', '.join(ACTIONS)
            response.message = f'bilinmeyen eylem: {request.action} (gecerli: {valid})'
        elif self.is_busy:
            response.message = f'baska eylem suruyor: {self.action_name}'
        elif (node.system.mode not in (Mode.IDLE, Mode.HELP) or node.motor.is_lost
                or (node.task.is_active and not node.task.is_held)):
            response.message = ('eylem yalniz IDLE ya da HELP modunda, motor gucu varken ve '
                                f'gorev yokken ya da bekletilirken: mod {node.system.mode.name}')
        else:
            timeout_s = request.timeout_s if request.timeout_s > 0.0 else float(
                node._value('manual_recovery_timeout_s'))
            response.accepted = self._start(request.action, timeout_s)
            response.message = ('eylem baslatildi' if response.accepted
                                else 'eylem baslatilamadi (sunucu hazir degil)')
        return response

    def _start(self, action: str, timeout_s: float) -> bool:
        """Eylemi baslatir ve zaman asimi sayacini kurar.

        Args:
            action: ACTIONS ogelerinden biri.
            timeout_s: Zaman asimi [s].

        Returns:
            Baslatildiysa True.
        """
        if action == HELP_ACTION:
            self.node.system.request_help('operator istegi (r7_help)')
            self.record_recovery(action, 'operator')
            return True
        if action in ACTION_GOALS:
            reason, primitive = ACTION_GOALS[action]
            started = self._start_turn(Recover.Goal(reason=reason, primitive=primitive))
        elif action == GATE_EXIT_ACTION:
            goal = self.node.gate_exit_goal()
            started = goal is not None and self._start_turn(goal)
        elif action == 'nomotion_update':
            started = self._start_nomotion()
        else:
            started = self._start_clear()
        if not started:
            return False
        self.is_busy, self.action_name = True, action
        self.node.post_check_due_s = None
        self.record_recovery(action, 'operator')
        if action in ACTION_GOALS or action == GATE_EXIT_ACTION:
            self._start_trial(action)
        self._timer = self.node.create_timer(timeout_s, self._on_timeout)
        return True

    def _start_trial(self, action: str) -> None:
        """Denemenin olcumunu baslatir; odometri aboneligi yalniz eylem suresince acik kalir.

        Args:
            action: Eylem adi.
        """
        self._trial = RecoveryTrial(action, time.monotonic())
        self._trial_sub = self.node.create_subscription(
            Odometry, self.node._value('trial_odom_topic'), self._on_trial_odom, 20)

    def _on_trial_odom(self, message: Odometry) -> None:
        """Olcume bir ornek ekler.

        Args:
            message: Odometri.
        """
        if self._trial is None:
            return
        pose = message.pose.pose
        self._trial.add(
            time.monotonic(), pose.position.x, pose.position.y,
            yaw_of_quaternion(pose.orientation.z, pose.orientation.w),
            self.node.wheel_twist[0], self.node.monitor_state == MonitorState.STATE_STOPPED)

    def _finish_trial(self, message: str) -> str:
        """Olcumu kapatir, dosyaya ekler.

        Args:
            message: Eylemin sonuc metni.

        Returns:
            Gunluk satirina eklenecek ozet; olcum yoksa bos.
        """
        if self._trial is None:
            return ''
        summary = self._trial.summary(time.monotonic())
        self._trial = None
        self.node.destroy_subscription(self._trial_sub)
        self._trial_sub = None
        record = dict(summary, time=time.strftime('%Y-%m-%d %H:%M:%S'), result=message)
        amcl = self.node.last_amcl_message
        if amcl is not None:
            position = amcl.pose.pose.position
            record.update(x=round(position.x, 2), y=round(position.y, 2))
        path = os.path.expanduser(self.node._value('recovery_trial_file'))
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'a') as file:
                file.write(json.dumps(record) + '\n')
        except OSError as error:
            self.node.get_logger().warning(f'deneme kaydi yazilamadi: {error}')
        return f' | {describe(summary)}'

    def _start_turn(self, goal: Recover.Goal) -> bool:
        """agv_recovery'den manevra ister; monitor kurtarma profiline alinir.

        Args:
            goal: Hazir Recover hedefi.

        Returns:
            Istek gonderildiyse True.
        """
        node = self.node
        if not node.recover_client.server_is_ready():
            return False
        node.set_profile(SetMonitorProfile.Request.PROFILE_RECOVERY)
        is_manoeuvre = (goal.reason == Recover.Goal.REASON_STUCK or goal.gate_reverse)
        if is_manoeuvre:
            # Geri gidebilen eylemlerde arka bosluk denetimi ve buzzer uyarisi gorevle aynidir.
            node.recovery_flow.prepare(goal, self._send_turn)
        else:
            self._send_turn(goal)
        return True

    def _send_turn(self, goal: Recover.Goal) -> None:
        """Hazir hedefi gonderir; arkada yer yoksa geri cikisi reddeder.

        Args:
            goal: Recover hedefi.
        """
        if goal.gate_reverse and not goal.allow_reverse:
            self._finish('arkada yer yok: gecit cikisi calistirilmadi')
            return
        self.node.send_recover_goal(goal).add_done_callback(self._on_turn_accepted)

    def _on_turn_accepted(self, future) -> None:
        """Donus hedefi kabul edildiyse sonucunu bekler.

        Args:
            future: Hedef kabul cevabi.
        """
        handle = future.result()
        if not handle.accepted:
            self._finish('donus reddedildi')
            return
        if not self.is_busy:
            handle.cancel_goal_async()
            return
        self._handle = handle
        handle.get_result_async().add_done_callback(self._on_turn_result)

    def _on_turn_result(self, future) -> None:
        """Manevra sonucunu gunluge yazar; basarisizsa monitor durumunu da ekler.

        Args:
            future: Action sonucu.
        """
        result = future.result().result
        detail = '' if result.freed else f'; {self.node.describe_monitor()}'
        self._finish(f'bitti: {result.message}{detail}')

    def _start_nomotion(self) -> bool:
        """AMCL ile hareketsiz guncelleme ister; yeni poz gelince biter.

        Returns:
            Istek gonderildiyse True.
        """
        node = self.node
        if not node.nomotion_client.service_is_ready():
            return False
        self._amcl_before = node.last_amcl_message
        node.nomotion_client.call_async(Empty.Request())
        self._poll = node.create_timer(0.2, self._poll_amcl)
        return True

    def _poll_amcl(self) -> None:
        """Yeni AMCL pozu gelince nomotion eylemini bitirir."""
        if self.node.last_amcl_message is not self._amcl_before:
            self._finish('AMCL yeni poz yayinladi')

    def _start_clear(self) -> bool:
        """Global ve local costmap'i temizler.

        Returns:
            En az bir temizleme servisi hazirsa True.
        """
        ready = [client for client in self.clear_clients if client.service_is_ready()]
        for client in ready:
            client.call_async(ClearEntireCostmap.Request())
        if ready:
            self._poll = self.node.create_timer(0.5, self._finish_clear_once)
        return bool(ready)

    def _finish_clear_once(self) -> None:
        """Temizleme istekleri gonderildikten kisa sure sonra eylemi bitirir."""
        self._finish('costmap temizleme istekleri gonderildi')

    def _on_timeout(self) -> None:
        """Eylem zaman asimina ugradiysa iptal eder."""
        self._finish('zaman asimi, eylem iptal edildi')

    def _finish(self, message: str) -> None:
        """Eylemi bitirir: sayaclari kapatir, hedefi iptal eder, profili geri alir.

        Args:
            message: Sonuc aciklamasi (karar gunlugune yazilir).
        """
        if not self.is_busy:
            return
        node = self.node
        for name in ('_timer', '_poll'):
            timer = getattr(self, name, None)
            if timer is not None:
                node.destroy_timer(timer)
                setattr(self, name, None)
        if self._handle is not None:
            self._handle.cancel_goal_async()
            self._handle = None
        if self.action_name in ACTION_GOALS or self.action_name == GATE_EXIT_ACTION:
            node.recovery_flow.cancel()
            node.set_profile(SetMonitorProfile.Request.PROFILE_NAV)
            node.schedule_post_recovery_check()
        measured = self._finish_trial(message)
        self.decide('recovery', f'{self.action_name}: {message}{measured}')
        self.node.get_logger().info(f'{self.action_name}: {message}{measured}')
        self.is_busy, self.action_name = False, ''
