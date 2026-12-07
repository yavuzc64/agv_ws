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

"""Hokuyo alan modu karari: pivot, normal, genis (ROS'suz).

Manager tek karar noktasidir. Mod su kurallarla secilir:
  - Pivot istegi (monitor yerinde donus komutu gordu) ve dogrusal hiz ~0 ise PIVOT.
  - Genis mod yalniz hizli VE duz giderken secilir: gorev FollowPath ile ilerliyor, robot hizli
    bolgede, dogrusal hiz esigin ustunde ve donus hizi kucuk (histerezisli, giriste kisa bekleme).
    Yavasken, donerken ya da bolge disinda NORMAL.
  - PLC'ye ulasilamiyor ya da geri okuma tutmuyorsa (FAULT) en kisitlayici davranis: mod NORMAL
    istenir, genis mod ve yuksek hiz kullanilmaz.
Siralama kurallari: hizlanmadan once genis moda gecilir (tavan onaydan sonra yukselir); alan
kuculmeden once hiz dusurulur (tavan hemen duser, mod hiz inince yazilir); pivot modu yalniz
dogrusal hiz ~0 iken acilir ve dogrusal harekete gecmeden once kapanir (monitor bunu zorlar).
Kaynak: docs/CustomNav/PLAN.md Faz 19.
"""

from dataclasses import dataclass
from enum import IntEnum
from typing import List, Optional, Sequence, Tuple

PLC_STATE_FAULT_PREFIX = 'fault'
PLC_STATE_SWITCHING = 'switching'


class FieldMode(IntEnum):
    """Alan modu; agv_nav_msgs/FieldMode sabitleriyle ayni sira."""

    NORMAL = 0
    WIDE = 1
    PIVOT = 2
    FAULT = 3


PLC_STATE_NAMES = {'normal': FieldMode.NORMAL, 'wide': FieldMode.WIDE, 'pivot': FieldMode.PIVOT}
PLC_COMMAND_NAMES = {FieldMode.NORMAL: 'normal', FieldMode.WIDE: 'wide', FieldMode.PIVOT: 'pivot'}


@dataclass
class FieldModeConfig:
    """Alan modu karar ayarlari.

    Attributes:
        normal_speed_mps: Normal mod dogrusal hiz tavani [m/s].
        wide_speed_mps: Genis mod dogrusal hiz tavani [m/s].
        wide_enabled: false ise genis mod hic istenmez.
        pivot_linear_max_mps: Pivot modu bu dogrusal hizin altinda acilir [m/s].
        pivot_release_s: Son pivot isteginden sonra pivot modu bu sure daha korunur [s].
        pivot_max_s: Pivot modunun en uzun suresi; dolarsa normale donulur [s].
        speed_tolerance_mps: Alan kuculmeden once hizin normal tavanin ne kadar ustunde
            olabilecegi [m/s].
        wide_enter_speed_mps: Genis moda girmek icin en az dogrusal hiz [m/s]; normal modda
            gecerli tavandan kucuk olmali, yoksa genis mod hic acilmaz.
        wide_exit_speed_mps: Genis moddan cikilan dogrusal hiz [m/s].
        wide_enter_omega_rad_s: Genis moda girerken en buyuk donus hizi [rad/s].
        wide_exit_omega_rad_s: Genis moddan cikilan donus hizi [rad/s].
        wide_enter_delay_s: Giris kosullari bu kadar kesintisiz saglanmali [s].
        wide_approach_speed_mps: Hizli bolgede duz giderken normal alandaki tavan [m/s];
            0 = normal tavan.
    """

    normal_speed_mps: float = 0.40
    wide_speed_mps: float = 0.60
    wide_enabled: bool = True
    pivot_linear_max_mps: float = 0.05
    pivot_release_s: float = 1.0
    pivot_max_s: float = 30.0
    speed_tolerance_mps: float = 0.03
    wide_enter_speed_mps: float = 0.30
    wide_exit_speed_mps: float = 0.25
    wide_enter_omega_rad_s: float = 0.10
    wide_exit_omega_rad_s: float = 0.20
    wide_enter_delay_s: float = 1.0
    wide_approach_speed_mps: float = 0.0


@dataclass
class FieldInputs:
    """Bir karar adiminin girdileri.

    Attributes:
        plc_state: plc_driver durumu: normal, wide, pivot, switching, fault:<neden>; bos = yok.
        pivot_requested: Monitor yerinde donus komutu goruyor.
        wants_wide: Gorev hizli bolgede FollowPath ile ilerliyor (hiz kosulu ayrica bakilir).
        linear_speed_mps: Olculen dogrusal hiz buyuklugu [m/s].
        is_navigating: Sistem modu NAVIGATING ya da RECOVERING (aksi halde yalniz NORMAL).
        angular_speed_rad_s: Olculen donus hizi [rad/s].
        force_pivot: Asansor asamasi suruyor: pivot modu hizdan ve zaman asimindan bagimsiz
            istenir (kullanici karari 2026-12-02: gecitte PLC alani kapali).
    """

    plc_state: str
    pivot_requested: bool
    wants_wide: bool
    linear_speed_mps: float
    is_navigating: bool
    angular_speed_rad_s: float = 0.0
    force_pivot: bool = False


@dataclass
class FieldDecision:
    """Karar adiminin sonucu.

    Attributes:
        requested: PLC'ye yazilmasi istenen mod (NORMAL, WIDE ya da PIVOT).
        confirmed: PLC'nin onayladigi mod; gecis suruyorken onceki onayli mod, durum yoksa FAULT.
        linear_cap_mps: Gecerli dogrusal hiz tavani [m/s]; pivot modunda 0.
        reason: Son karar nedeni (arayuz icin).
    """

    requested: FieldMode
    confirmed: FieldMode
    linear_cap_mps: float
    reason: str


class FieldModeController:
    """Alan modu durum makinesi; her adimda girdilerden istenen modu ve hiz tavanini cikarir."""

    def __init__(self, config: FieldModeConfig) -> None:
        """Baslangicta NORMAL istenir, onayli mod bilinmiyor (FAULT) sayilir.

        Args:
            config: Karar ayarlari.
        """
        self.config = config
        self.requested = FieldMode.NORMAL
        self.confirmed = FieldMode.FAULT
        self.reason = 'baslangic'
        self._last_pivot_request_s = float('-inf')
        self._pivot_started_s = float('-inf')
        self._pivot_locked = False
        self._wide_wanted = False
        self._is_approaching = False
        self._fast_since_s: Optional[float] = None

    def step(self, now_s: float, inputs: FieldInputs) -> FieldDecision:
        """Girdilerden istenen modu, onayli modu ve hiz tavanini hesaplar.

        Args:
            now_s: Tekduze saat [s].
            inputs: Bu adimin girdileri.

        Returns:
            Karar.
        """
        self._update_confirmed(inputs.plc_state)
        if inputs.pivot_requested:
            self._last_pivot_request_s = now_s
        else:
            self._pivot_locked = False
        desired, reason = self._choose(now_s, inputs)
        self._wide_wanted = desired is FieldMode.WIDE
        desired, reason = self._apply_ordering(desired, reason, inputs)
        if desired is FieldMode.PIVOT and self.requested is not FieldMode.PIVOT:
            self._pivot_started_s = now_s
        if desired is not self.requested or reason != self.reason:
            self.reason = reason
        self.requested = desired
        self._is_approaching = self._can_approach(inputs)
        return FieldDecision(self.requested, self.confirmed, self._linear_cap(), self.reason)

    def _can_approach(self, inputs: FieldInputs) -> bool:
        """Hizli bolgede duz surus: normal alanda genis moda giris hizina cikilabilir mi.

        PLC gecisi surerken de True kalir; yoksa tavan duser ve genis mod geri kapanir.

        Args:
            inputs: Bu adimin girdileri.

        Returns:
            Yaklasma tavani gecerliyse True.
        """
        config = self.config
        is_wide_coming = self.requested is FieldMode.WIDE and self._wide_wanted
        max_omega = (config.wide_exit_omega_rad_s if is_wide_coming
                     else config.wide_enter_omega_rad_s)
        return (config.wide_enabled and inputs.wants_wide
                and (is_wide_coming or self.requested is FieldMode.NORMAL)
                and abs(inputs.angular_speed_rad_s) <= max_omega)

    def _update_confirmed(self, plc_state: str) -> None:
        """PLC durumundan onayli modu gunceller; gecis suruyorken eski deger korunur.

        Args:
            plc_state: plc_driver durum metni.
        """
        if plc_state in PLC_STATE_NAMES:
            self.confirmed = PLC_STATE_NAMES[plc_state]
        elif plc_state.startswith(PLC_STATE_FAULT_PREFIX) or not plc_state:
            self.confirmed = FieldMode.FAULT

    def _choose(self, now_s: float, inputs: FieldInputs) -> Tuple[FieldMode, str]:
        """Girdilere gore istenen modu ve nedenini secer (siralama kurallari ayrica uygulanir).

        Args:
            now_s: Tekduze saat [s].
            inputs: Bu adimin girdileri.

        Returns:
            (istenen mod, neden).
        """
        if self.confirmed is FieldMode.FAULT:
            return FieldMode.NORMAL, 'PLC durumu dogrulanamiyor: en kisitlayici mod'
        if inputs.force_pivot:
            return FieldMode.PIVOT, 'asansor asamasi'
        if not inputs.is_navigating:
            return FieldMode.NORMAL, 'otonom surus yok'
        if self._is_pivot_timed_out(now_s):
            self._pivot_locked = True
            return FieldMode.NORMAL, 'pivot modu zaman asimi'
        if self._wants_pivot_mode(now_s, inputs):
            return FieldMode.PIVOT, 'yerinde donus'
        if self._is_fast_and_straight(now_s, inputs):
            return FieldMode.WIDE, 'hizli bolgede duz ve hizli surus'
        return FieldMode.NORMAL, 'normal surus'

    def _is_fast_and_straight(self, now_s: float, inputs: FieldInputs) -> bool:
        """Genis mod kosulu: hizli bolgede, yeterince hizli ve duz surus.

        Genis modda iken cikis esikleri (daha gevsek) kullanilir; girerken kosullar
        wide_enter_delay_s boyunca saglanmalidir, boylece her viraj ve kalkis alani degistirmez.

        Args:
            now_s: Tekduze saat [s].
            inputs: Bu adimin girdileri.

        Returns:
            Genis mod isteniyorsa True.
        """
        config = self.config
        is_wide = self.requested is FieldMode.WIDE
        min_speed = config.wide_exit_speed_mps if is_wide else config.wide_enter_speed_mps
        max_omega = config.wide_exit_omega_rad_s if is_wide else config.wide_enter_omega_rad_s
        is_met = (config.wide_enabled and inputs.wants_wide
                  and inputs.linear_speed_mps >= min_speed
                  and abs(inputs.angular_speed_rad_s) <= max_omega)
        if not is_met:
            self._fast_since_s = None
            return False
        if is_wide:
            return True
        if self._fast_since_s is None:
            self._fast_since_s = now_s
        return now_s - self._fast_since_s >= config.wide_enter_delay_s

    def _is_pivot_timed_out(self, now_s: float) -> bool:
        """Pivot modu pivot_max_s'den uzun surdu mu.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Zaman asimi doldu ve pivot hala isteniyorsa True.
        """
        return (self.requested is FieldMode.PIVOT
                and now_s - self._pivot_started_s > self.config.pivot_max_s)

    def _wants_pivot_mode(self, now_s: float, inputs: FieldInputs) -> bool:
        """Pivot modu istenmeli mi: istek var ve dogrusal hiz ~0, ya da pivot yeni bitti.

        Args:
            now_s: Tekduze saat [s].
            inputs: Bu adimin girdileri.

        Returns:
            Pivot modu isteniyorsa True.
        """
        if self._pivot_locked:
            return False
        if inputs.pivot_requested:
            return (inputs.linear_speed_mps <= self.config.pivot_linear_max_mps
                    or self.requested is FieldMode.PIVOT)
        return (self.requested is FieldMode.PIVOT
                and now_s - self._last_pivot_request_s < self.config.pivot_release_s)

    def _apply_ordering(self, desired: FieldMode, reason: str,
                        inputs: FieldInputs) -> Tuple[FieldMode, str]:
        """Genisten kucuk alana gecisi hiz inene kadar geciktirir.

        Alan kuculmeden once hiz dusurulur: tavan hemen duser (hiz tavani hesabi), PLC'ye yazim
        ise robot normal tavan (+ tolerans) altina inince yapilir.

        Args:
            desired: Secilen mod.
            reason: Secim nedeni.
            inputs: Bu adimin girdileri.

        Returns:
            (yazilacak mod, neden).
        """
        if self.requested is not FieldMode.WIDE or desired is FieldMode.WIDE:
            return desired, reason
        limit = self.config.normal_speed_mps
        if self.config.wide_approach_speed_mps > 0.0:
            # Normal alanda bu hiza kadar zaten cikiliyor: cikis esiginde normale donulur.
            limit = max(limit, self.config.wide_exit_speed_mps)
        limit += self.config.speed_tolerance_mps
        if inputs.linear_speed_mps > limit:
            return FieldMode.WIDE, 'alan kuculmeden once yavaslama bekleniyor'
        return desired, reason

    def _linear_cap(self) -> float:
        """Gecerli dogrusal hiz tavanini dondurur.

        Genis tavan yalniz genis mod isteniyor ve PLC onayliyorsa gecerlidir; gecis suruyorken,
        genis modun istegi kalktiginda (alan hiz inene kadar acik kalsa bile) ve her belirsizlikte
        normal tavan kullanilir. Pivot onayliyken dogrusal hiz yoktur.

        Returns:
            Tavan [m/s].
        """
        if self.confirmed is FieldMode.PIVOT:
            return 0.0
        if (self.confirmed is FieldMode.WIDE and self._wide_wanted
                and self.requested is FieldMode.WIDE and self.config.wide_enabled):
            return self.config.wide_speed_mps
        if self.confirmed is FieldMode.NORMAL and self._is_approaching:
            return max(self.config.normal_speed_mps, self.config.wide_approach_speed_mps)
        return self.config.normal_speed_mps


def is_point_in_polygon(x_m: float, y_m: float, polygon: Sequence[Sequence[float]]) -> bool:
    """Noktanin cokgenin icinde olup olmadigini isin atma yontemiyle soyler.

    Args:
        x_m: Nokta x [m].
        y_m: Nokta y [m].
        polygon: Kose listesi [[x, y], ...]; en az 3 kose.

    Returns:
        Icindeyse True.
    """
    inside = False
    count = len(polygon)
    for index in range(count):
        x1, y1 = polygon[index]
        x2, y2 = polygon[(index + 1) % count]
        if (y1 > y_m) != (y2 > y_m) and x_m < (x2 - x1) * (y_m - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


def is_in_any_polygon(x_m: float, y_m: float, polygons: List[Sequence[Sequence[float]]]) -> bool:
    """Noktanin cokgenlerden herhangi birinin icinde olup olmadigini soyler.

    Args:
        x_m: Nokta x [m].
        y_m: Nokta y [m].
        polygons: Cokgen listesi.

    Returns:
        Herhangi birinin icindeyse True.
    """
    return any(is_point_in_polygon(x_m, y_m, polygon) for polygon in polygons)
