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

"""Navigasyon lifecycle acilisinin sirasi (ROS'suz): once poz, sonra planlayici ve costmap'ler.

Costmap'ler etkinlesirken map -> base_link bekler; bu donusum AMCL bir baslangic pozu alana kadar
yoktur. lifecycle_manager_navigation kendiliginden acilirsa (autostart) bekleme suresi dolar ve
acilis yarida kalir. Bu yuzden navigasyon yoneticisi autostart:=false ile acilir ve manager onu
yalniz su kosullar saglaninca baslatir:

1. Lokalizasyon hazir: lifecycle_manager_localization aktif ve EKF grubu calisiyor.
2. AMCL pozu yayinladi (operator 2D Pose Estimate verdi ya da kaydedilen poz geri yuklendi).

Ilk deneme STARTUP'tir. Yarida kalan bir acilista dugumler yapilandirilmis ama etkin olmayabilir;
sonraki denemeler RESUME ile yalniz etkinlestirir (sahada elle yapilan adim).
"""

from dataclasses import dataclass
from enum import Enum


class StartupAction(Enum):
    """Manager'in uygulayacagi eylem."""

    NONE = 0
    PUBLISH_POSE = 1   # kaydedilen pozu /initialpose'a yayinla
    STARTUP = 2        # manage_nodes STARTUP
    RESUME = 3         # manage_nodes RESUME


@dataclass
class StartupConfig:
    """Acilis sirasinin ayarlari.

    Attributes:
        retry_s: Basarisiz bir manage_nodes cagrisindan sonra bekleme [s].
        pose_publish_period_s: Kaydedilen pozun yeniden yayinlanma araligi [s].
        max_pose_publishes: Kaydedilen poz en fazla kac kez yayinlanir; AMCL hala poz vermezse
            operator beklenir.
    """

    retry_s: float = 5.0
    pose_publish_period_s: float = 3.0
    max_pose_publishes: int = 3


@dataclass
class StartupInputs:
    """Bir adimdaki girdiler.

    Attributes:
        localization_ready: Lokalizasyon lifecycle yoneticisi aktif ve EKF grubu calisiyor.
        pose_seen: Navigasyon grubu son acildigindan beri AMCL pozu geldi.
        saved_pose_available: Geri yuklenebilecek kayitli poz var.
        navigation_active: lifecycle_manager_navigation aktif.
        pose_note: Kayitli poz neden kullanilamiyor (operatore gosterilir); bos olabilir.
    """

    localization_ready: bool
    pose_seen: bool
    saved_pose_available: bool
    navigation_active: bool
    pose_note: str = ''


class NavStartup:
    """Navigasyon yoneticisini dogru anda baslatan kucuk durum makinesi."""

    def __init__(self, config: StartupConfig) -> None:
        """Bos durumla kurar.

        Args:
            config: Ayarlar.
        """
        self.config = config
        self.reset()

    def reset(self) -> None:
        """Navigasyon grubu (yeniden) acildiginda sirayi bastan baslatir."""
        self.attempts = 0
        self.pose_publishes = 0
        self.last_pose_publish_s = float('-inf')
        self.next_call_s = float('-inf')
        self.call_pending = False
        self.message = 'navigasyon acilisi bekleniyor'

    def step(self, now_s: float, inputs: StartupInputs) -> StartupAction:
        """Bir adim ilerler ve uygulanacak eylemi dondurur.

        Args:
            now_s: Tekduze saat [s].
            inputs: Girdiler.

        Returns:
            Eylem; NONE ise beklenir.
        """
        if inputs.navigation_active:
            self.message = ''
            return StartupAction.NONE
        if not inputs.localization_ready:
            self.message = 'lokalizasyon bekleniyor'
            return StartupAction.NONE
        if not inputs.pose_seen:
            return self._wait_pose(now_s, inputs.saved_pose_available, inputs.pose_note)
        if self.call_pending or now_s < self.next_call_s:
            return StartupAction.NONE
        self.call_pending = True
        self.attempts += 1
        self.message = f'navigasyon baslatiliyor (deneme {self.attempts})'
        return StartupAction.STARTUP if self.attempts == 1 else StartupAction.RESUME

    def on_call_result(self, now_s: float, success: bool) -> None:
        """manage_nodes cevabini isler.

        Args:
            now_s: Tekduze saat [s].
            success: Cagri basarili mi.
        """
        self.call_pending = False
        if not success:
            self.next_call_s = now_s + self.config.retry_s
            self.message = (f'navigasyon acilisi basarisiz (deneme {self.attempts}), '
                            'tekrar denenecek')

    def _wait_pose(self, now_s: float, saved_pose_available: bool,
                   note: str) -> StartupAction:
        """AMCL pozu yokken kaydedilen pozu yayinlar ya da operatoru bekler.

        Args:
            now_s: Tekduze saat [s].
            saved_pose_available: Geri yuklenebilecek kayitli poz var mi.
            note: Kayitli poz kullanilamiyorsa nedeni.

        Returns:
            PUBLISH_POSE ya da NONE.
        """
        can_publish = (saved_pose_available
                       and self.pose_publishes < self.config.max_pose_publishes)
        if can_publish and now_s - self.last_pose_publish_s >= self.config.pose_publish_period_s:
            self.pose_publishes += 1
            self.last_pose_publish_s = now_s
            self.message = "kaydedilen poz geri yuklendi; RViz'de dogrulayin"
            return StartupAction.PUBLISH_POSE
        if not can_publish:
            self.message = 'baslangic pozu bekleniyor (RViz 2D Pose Estimate)' + (
                f': {note}' if note else '')
        return StartupAction.NONE
