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

"""Dolasma planlayicisinin (navigation/detour.launch.py) istemcisi.

Planlayici normalde kapalidir; istek gelince yapilandirilir (ilk seferde), costmap'i temizlenir,
etkinlestirilir, taramalarin islenmesi icin settle_s beklenir, yol istenir ve yeniden devre disi
birakilir. Devre disiyken engel katmani /scan'e abone degildir. Akis zaman uyumsuzdur; manager
her adimda step() cagirir ve sonucu take_result() ile alir.
"""

import time
from typing import Optional

from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.node import Node


class DetourClient:
    """Dolasma planlayicisini acip kapatarak tek bir yol ister."""

    def __init__(self, node: Node, planner_node: str, clear_service: str, action_name: str,
                 planner_id: str, settle_s: float, timeout_s: float) -> None:
        """Servis ve action istemcilerini kurar.

        Args:
            node: Manager dugumu.
            planner_node: Planlayici dugumunun tam adi (/detour/detour_planner).
            clear_service: Costmap temizleme servisi.
            action_name: ComputePathToPose action adi.
            planner_id: Planlayici eklentisi.
            settle_s: Etkinlestirmeden sonra taramalarin islenmesi icin bekleme [s].
            timeout_s: Bir istegin en uzun suresi [s].
        """
        self._node = node
        self._get_state = node.create_client(GetState, f'{planner_node}/get_state')
        self._change_state = node.create_client(ChangeState, f'{planner_node}/change_state')
        self._clear = node.create_client(ClearEntireCostmap, clear_service)
        self._plan = ActionClient(node, ComputePathToPose, action_name)
        self._planner_id = planner_id
        self._settle_s = settle_s
        self._timeout_s = timeout_s
        self._request = 0
        self._goal = None
        self._started_s = 0.0
        self._plan_at_s: Optional[float] = None
        self._is_active = False
        self._result = None
        self.is_busy = False

    @property
    def is_available(self) -> bool:
        """Planlayici dugumu ayakta mi (lifecycle servisi hazir)."""
        return self._get_state.service_is_ready()

    def reset(self) -> None:
        """Devre disi planlayiciyi temizler; sonraki istek onu yeni haritayla kurar."""
        if self.is_busy or not self.is_available:
            return

        def on_state(future) -> None:
            if (future.result() is not None
                    and future.result().current_state.id == State.PRIMARY_STATE_INACTIVE):
                self._change_state.call_async(ChangeState.Request(
                    transition=Transition(id=Transition.TRANSITION_CLEANUP)))
        self._get_state.call_async(GetState.Request()).add_done_callback(on_state)

    def request(self, goal, now_s: float) -> bool:
        """Hedefe dolasma yolu istegini baslatir.

        Args:
            goal: Hedef (PoseStamped, map).
            now_s: Tekduze saat [s].

        Returns:
            Baslatildiysa True; mesgulse ya da planlayici yoksa False.
        """
        if self.is_busy or not self.is_available:
            return False
        self._request += 1
        self._goal, self._started_s, self._plan_at_s = goal, now_s, None
        self._result, self.is_busy = None, True
        request = self._request
        self._get_state.call_async(GetState.Request()).add_done_callback(
            lambda future: self._on_state(future, request))
        return True

    def step(self, now_s: float) -> None:
        """Bekleme dolunca yol ister; sure asilirsa istegi birakir.

        Args:
            now_s: Tekduze saat [s].
        """
        if not self.is_busy:
            return
        if now_s - self._started_s > self._timeout_s:
            self._node.get_logger().warning('dolasma planlayicisi sure asimi')
            self._finish(False)
        elif self._plan_at_s is not None and now_s >= self._plan_at_s:
            self._plan_at_s = None
            self._send_plan(self._request)

    def take_result(self):
        """Biten istegin sonucunu bir kez dondurur.

        Returns:
            None: istek suruyor ya da sonuc alindi. False: yol yok. Path: dolasma yolu.
        """
        if self.is_busy or self._result is None:
            return None
        result, self._result = self._result, None
        return result

    def _is_current(self, request: int) -> bool:
        """Geri cagirma hala suren istege mi ait."""
        return self.is_busy and request == self._request

    def _on_state(self, future, request: int) -> None:
        """Lifecycle durumuna gore yapilandirir ya da dogrudan temizleyip etkinlestirir."""
        if not self._is_current(request):
            return
        state = future.result().current_state.id if future.result() else None
        if state == State.PRIMARY_STATE_UNCONFIGURED:
            self._transition(Transition.TRANSITION_CONFIGURE, request,
                             lambda: self._clear_then_activate(request))
        elif state in (State.PRIMARY_STATE_INACTIVE, State.PRIMARY_STATE_ACTIVE):
            self._is_active = state == State.PRIMARY_STATE_ACTIVE
            self._clear_then_activate(request)
        else:
            self._finish(False)

    def _clear_then_activate(self, request: int) -> None:
        """Eski engel isaretlerini siler, sonra etkinlestirir."""
        def on_cleared(_) -> None:
            if not self._is_current(request):
                return
            if self._is_active:
                self._start_settle()
            else:
                self._transition(Transition.TRANSITION_ACTIVATE, request, self._on_activated)
        self._clear.call_async(ClearEntireCostmap.Request()).add_done_callback(on_cleared)

    def _on_activated(self) -> None:
        """Etkinlesti: taramalarin islenmesini bekler."""
        self._is_active = True
        self._start_settle()

    def _start_settle(self) -> None:
        """Yol istegini settle_s sonraya kurar (step ile ayni tekduze saat)."""
        self._plan_at_s = time.monotonic() + self._settle_s

    def _transition(self, transition_id: int, request: int, on_success) -> None:
        """Lifecycle gecisi ister; basarisizsa istegi bitirir."""
        def on_done(future) -> None:
            if not self._is_current(request):
                return
            if future.result() is not None and future.result().success:
                on_success()
            else:
                self._finish(False)
        self._change_state.call_async(ChangeState.Request(
            transition=Transition(id=transition_id))).add_done_callback(on_done)

    def _send_plan(self, request: int) -> None:
        """Dolasma planlayicisindan yol ister."""
        if not self._plan.server_is_ready():
            self._finish(False)
            return
        goal = ComputePathToPose.Goal(goal=self._goal, planner_id=self._planner_id,
                                      use_start=False)

        def on_accepted(future) -> None:
            if not self._is_current(request):
                return
            handle = future.result()
            if handle is None or not handle.accepted:
                self._finish(False)
                return
            handle.get_result_async().add_done_callback(on_result)

        def on_result(future) -> None:
            if not self._is_current(request):
                return
            wrapped = future.result()
            path = wrapped.result.path if wrapped is not None else None
            self._finish(path if path is not None and path.poses else False)
        self._plan.send_goal_async(goal).add_done_callback(on_accepted)

    def _finish(self, result) -> None:
        """Istegi bitirir ve planlayiciyi devre disi birakir (engel katmani aboneligi kalkar)."""
        self._result = result
        self.is_busy = False
        self._plan_at_s = None
        if self._is_active:
            self._is_active = False
            self._change_state.call_async(ChangeState.Request(
                transition=Transition(id=Transition.TRANSITION_DEACTIVATE)))
