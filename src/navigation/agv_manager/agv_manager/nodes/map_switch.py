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

"""Harita degisimi: sureclere dokunmadan Nav2'yi sifirlar ve yeni haritayla yeniden kurar.

Sira: navigasyon, filtre ve lokalizasyon lifecycle yoneticileri RESET (etkinse), harita ve iki
maske sunucusunun yaml_filename parametresi yeni paketten yazilir, lokalizasyon ve filtreler
STARTUP. Navigasyonu ilk pozdan sonra manager'in mevcut acilis akisi baslatir. Sifirlama
suresince sunuculara bagli grubun sagligi denetlenmez (rearm) ve AMCL pozlari yok sayilir.
Herhangi bir adim basarisiz olursa ya da zaman asimina ugrarsa navigasyon gruplari eskisi gibi
surecleriyle yeniden baslatilir. Olcumler ve gerekce: docs/CokKat/PLAN.md (B1).
"""

import time
from typing import Callable, List, Optional, Tuple

from agv_manager.core.supervisor import GroupState
from nav2_msgs.srv import ManageLifecycleNodes
from navigation.core.map_bundle import MapBundle
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter

FILTERS_MANAGER = 'lifecycle_manager_filters'
MAP_SERVERS = (('map_server', 'map_yaml'), ('keepout_filter_mask_server', 'keepout_yaml'),
               ('speed_filter_mask_server', 'speed_yaml'))
STEP_TIMEOUT_S = 30.0   # TAHMIN: olculen en uzun adim birkac saniye


class MapSwitch:
    """Harita degisimini adim adim yurutur.

    Attributes:
        is_busy: Sifirlama suruyor; AMCL pozlari yok sayilir ve hedef kabul edilmez.
        message: Arayuzde gosterilecek aciklama; is yoksa bos.
    """

    def __init__(self, node) -> None:
        """Istemcileri kurar.

        Args:
            node: ManagerNode.
        """
        self.node = node
        self.is_busy = False
        self.message = ''
        self._manage = {}
        self._set_parameters = {
            name: node.create_client(SetParameters, f'/{name}/set_parameters')
            for name, _ in MAP_SERVERS}
        self._steps: List[Tuple[str, Callable[[], object]]] = []
        self._deadline_s = 0.0
        self._started_s = 0.0
        self._sequence = 0
        self._bundle: Optional[MapBundle] = None

    def _manage_client(self, manager: str):
        """Lifecycle yoneticisinin manage_nodes istemcisini verir (ilk kullanimda kurulur)."""
        if manager not in self._manage:
            self._manage[manager] = self.node.create_client(
                ManageLifecycleNodes, f'/{manager}/manage_nodes')
        return self._manage[manager]

    def can_switch(self, previous: Optional[MapBundle], bundle: MapBundle) -> bool:
        """Sureclere dokunmadan gecilebilir mi: mod reset, sunucular acik, iki pakette maske var.

        Maskesiz paketle acilan yiginda filtre sunuculari yoktur; o durumda yeniden baslatilir.

        Args:
            previous: Su an yuklu paket.
            bundle: Yeni paket.

        Returns:
            Reset ile gecilebiliyorsa True.
        """
        node = self.node
        group = node._value('navigation_group')
        managers = (node._value('navigation_lifecycle_manager'), FILTERS_MANAGER,
                    node._value('localization_lifecycle_manager'))
        return (node._value('map_switch_mode') == 'reset' and previous is not None
                and group in node.group_rules
                and node.supervisor.state(group) in (GroupState.STARTING, GroupState.RUNNING)
                and all(item.keepout_yaml and item.speed_yaml for item in (previous, bundle))
                and all(self._manage_client(name).service_is_ready() for name in managers)
                and all(client.service_is_ready() for client in self._set_parameters.values()))

    def cancel(self) -> None:
        """Suren degisimi birakir (yeni degisim ya da yeniden baslatma yolu)."""
        self._sequence += 1
        self._steps = []
        self.is_busy = False
        self.message = ''

    def start(self, bundle: MapBundle) -> None:
        """Sifirlama dizisini baslatir.

        Args:
            bundle: Yeni paket; can_switch True olmali.
        """
        node = self.node
        self.cancel()
        now_s = time.monotonic()
        self.is_busy, self._bundle, self._started_s = True, bundle, now_s
        self.message = 'harita degisiyor: navigasyon sifirlaniyor'
        navigation = node._value('navigation_lifecycle_manager')
        localization = node._value('localization_lifecycle_manager')
        # RESET yalnizca su an etkin olan yoneticilere gider; karar onbellek silinmeden verilir.
        active = {name: node._is_manager_active(name, now_s)
                  for name in (navigation, localization)}
        node.supervisor.rearm(node._value('navigation_group'), now_s)
        for name in active:
            # Eski 'aktif' cevabi grubu yanlislikla RUNNING yapip sonra bozuk saydirmasin.
            node.manager_active.pop(name, None)
        if node.detour is not None:
            node.detour.reset()
        reset, startup = ManageLifecycleNodes.Request.RESET, ManageLifecycleNodes.Request.STARTUP
        self._steps = [
            # Filtre yoneticisi yoklanmaz; sunuculari acilista hep etkinlesir, atlama yok.
            *[(f'{name} RESET', self._manage_call(name, reset, skip=skip))
              for name, skip in ((navigation, not active[navigation]), (FILTERS_MANAGER, False),
                                 (localization, not active[localization]))],
            *[(f'{name} yaml_filename', self._parameter_call(name, getattr(bundle, field)))
              for name, field in MAP_SERVERS],
            (f'{localization} STARTUP', self._manage_call(localization, startup)),
            (f'{FILTERS_MANAGER} STARTUP', self._manage_call(FILTERS_MANAGER, startup))]
        self._next(self._sequence)

    def _manage_call(self, manager: str, command: int, skip: bool = False):
        """Yonetici komutunu gonderen adim; skip ise atlanir (yonetici zaten etkin degil)."""
        def call():
            if skip:
                return None
            return self._manage_client(manager).call_async(
                ManageLifecycleNodes.Request(command=command))
        return call

    def _parameter_call(self, server: str, yaml_path: str):
        """Sunucunun yaml_filename parametresini yazan adim."""
        def call():
            value = Parameter('yaml_filename', value=yaml_path).to_parameter_msg()
            return self._set_parameters[server].call_async(
                SetParameters.Request(parameters=[value]))
        return call

    def _next(self, sequence: int) -> None:
        """Siradaki adimi gonderir; adim kalmadiysa degisimi bitirir."""
        while self._steps:
            label, call = self._steps[0]
            future = call()
            if future is None:
                self._steps.pop(0)
                continue
            self._deadline_s = time.monotonic() + STEP_TIMEOUT_S
            future.add_done_callback(lambda done, text=label: self._on_done(done, text, sequence))
            return
        self._finish()

    def _on_done(self, future, label: str, sequence: int) -> None:
        """Adim cevabini denetler; basarisizsa yeniden baslatmaya duser."""
        if sequence != self._sequence or not self._steps:
            return
        result = future.result()
        ok = result is not None and (
            all(item.successful for item in result.results)
            if hasattr(result, 'results') else result.success)
        if not ok:
            self._fall_back(f'{label} basarisiz')
            return
        self._steps.pop(0)
        self._next(sequence)

    def _finish(self) -> None:
        """Sifirlama bitti; navigasyonu ilk poz geldikten sonra mevcut acilis akisi baslatir."""
        seconds = time.monotonic() - self._started_s
        self.node.get_logger().info(f'harita degisimi tamam ({seconds:.1f} s)')
        self.node.operator.decide('map', f'harita sifirlamayla degisti ({seconds:.1f} s)')
        self.is_busy = False
        self.message = ''

    def _fall_back(self, reason: str) -> None:
        """Navigasyon gruplarini surecleriyle yeniden baslatir; ilk poz acilis akisinda verilir."""
        self.node.get_logger().error(f'{reason}; navigasyon yeniden aciliyor')
        self.cancel()
        self.node._restart_navigation_groups()

    def tick(self, now_s: float) -> None:
        """Adim zaman asimini denetler.

        Args:
            now_s: Tekduze saat [s].
        """
        if self.is_busy and self._steps and now_s > self._deadline_s:
            self._fall_back(f'{self._steps[0][0]} zaman asimi')
