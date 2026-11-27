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

"""motion_health olcumlerinden iki karar (ROS'suz): gorev kesilsin mi, teker hizi tutulsun mu.

Gorevi kesme karari lidarla olculen ilerlemeye dayanir (saha 2026-11-25): teker ve jiroskop farki
tek teker esige cikinca da buyur. r_slip = teker hizi - taramadan olculen hizdir; teker hizina
orani robotun ne kadarinin ilerlemedigini gosterir. CUSUM alarmi fark bittikten sonra bir sure
daha kalabildigi icin anlik artiga bakilir.
"""

from collections import deque
from dataclasses import dataclass

CLASS_STALL = 1       # agv_nav_msgs/MotionHealth CLASS_* ile ayni
CLASS_SLIP_ONE = 2
CLASS_SLIP_BOTH = 4
CLASS_PATH_BLOCKED = 16  # controller yol bulamiyor; motion_health uretmez, agv_manager bildirir
MAX_STEP_S = 0.2      # iki ornek arasinda alarma sayilan en uzun sure


@dataclass
class HealthSample:
    """Bir motion_health mesajinin ve teker hizinin kararda kullanilan alanlari.

    Attributes:
        classification: Sinif bit maskesi.
        r_stall: Komut - teker hizi farki [m/s].
        r_yaw: Teker - jiroskop donme hizi farki [rad/s].
        r_slip: Teker - cevre hizi farki [m/s].
        ref_valid: Tarama olcumu (r_slip) gecerli mi.
        wheel_mps: Teker odometrisinin ileri hizi [m/s].
    """

    classification: int = 0
    r_stall: float = 0.0
    r_yaw: float = 0.0
    r_slip: float = 0.0
    ref_valid: bool = False
    wheel_mps: float = 0.0


def is_wheel_untrusted(sample: HealthSample, linear_min: float, yaw_min: float) -> bool:
    """Su anki olcum teker odometrisinin gercek hareketi anlatmadigini mi gosteriyor.

    Args:
        sample: Son olcum.
        linear_min: Anlamli sayilan dogrusal artik [m/s].
        yaw_min: Anlamli sayilan donme artigi [rad/s].

    Returns:
        Teker ileri hizina guvenilmemeliyse True.
    """
    cls = sample.classification
    return bool((cls & CLASS_STALL and sample.r_stall > linear_min)
                or (cls & CLASS_SLIP_ONE and abs(sample.r_yaw) > yaw_min)
                or (cls & CLASS_SLIP_BOTH and sample.r_slip > linear_min))


@dataclass(frozen=True)
class StuckRules:
    """Takilma onayinin esikleri.

    Attributes:
        classes: Gorevi kesebilen siniflar: 1 takilma, 4 lidarla olculen kosullar.
        stall_linear_min: Takilmada anlamli komut - teker farki [m/s].
        stall_confirm_s: Takilmanin pencerede toplanmasi gereken suresi [s].
        stall_window_s: Takilma penceresi [s].
        slip_ratio: Iki teker patinaji: r_slip / teker hizi en az.
        slip_yaw_max: Iki teker sayilan en buyuk donme farki [rad/s]; ustu tek teker imzasi.
        slip_confirm_s: Patinajin pencerede toplanmasi gereken suresi [s].
        slip_window_s: Patinaj penceresi [s].
        noprogress_ratio: Ilerleme yok: r_slip / teker hizi en az (donme farkina bakilmaz).
        noprogress_confirm_s: Ilerlemesizligin pencerede toplanmasi gereken suresi [s].
        noprogress_window_s: Ilerlemesizlik penceresi [s].
        min_wheel_mps: Lidar kosullari icin en dusuk teker hizi [m/s].
    """

    classes: int = CLASS_STALL | CLASS_SLIP_BOTH
    stall_linear_min: float = 0.08
    stall_confirm_s: float = 0.6
    stall_window_s: float = 1.5
    slip_ratio: float = 0.6
    slip_yaw_max: float = 0.2
    slip_confirm_s: float = 1.0
    slip_window_s: float = 2.0
    noprogress_ratio: float = 0.8
    noprogress_confirm_s: float = 2.5
    noprogress_window_s: float = 4.0
    min_wheel_mps: float = 0.15


class _Evidence:
    """Bir kosulun kayan pencerede toplanan suresi; kesintisizlik aranmaz."""

    def __init__(self, confirm_s: float, window_s: float) -> None:
        """Bos kanit penceresi kurar.

        Args:
            confirm_s: Onay icin toplanmasi gereken sure [s].
            window_s: Kayan pencere [s].
        """
        self.confirm_s = confirm_s
        self.window_s = max(window_s, confirm_s)
        self.spans = deque()

    def add(self, now_s: float, span_s: float, is_met: bool, is_flagged: bool = False) -> bool:
        """Yeni adimi isler.

        Args:
            now_s: Tekduze saat [s].
            span_s: Bu adimin suresi [s].
            is_met: Kosul su an saglaniyor mu.
            is_flagged: Adim ek isaretli mi (tek teker imzasi).

        Returns:
            Toplanan sure onay esigine ulastiysa True.
        """
        while self.spans and self.spans[0][0] <= now_s - self.window_s:
            self.spans.popleft()
        if not is_met:
            return False
        self.spans.append((now_s, span_s, is_flagged))
        return sum(span for _, span, _ in self.spans) >= self.confirm_s - 1e-6

    def is_mostly_flagged(self) -> bool:
        """Toplanan surenin yarisindan fazlasi isaretli mi."""
        total = sum(span for _, span, _ in self.spans)
        return sum(span for _, span, flag in self.spans if flag) > total / 2.0


class StuckConfirmer:
    """Uc kosuldan biri onaylaninca takilma sinifini bir kez dondurur.

    Takilma: teker komutu izlemiyor. Iki teker patinaji: tekerler esit donuyor ama tarama
    ilerleme gormuyor. Ilerleme yok: donme farki ne olursa olsun daha uzun sure ilerleme yok;
    cogunlukla donme farkliysa tek teker sinifi verilir.
    """

    def __init__(self, rules: StuckRules) -> None:
        """Onaylayiciyi kurar.

        Args:
            rules: Esikler.
        """
        self.rules = rules
        self._stall = _Evidence(rules.stall_confirm_s, rules.stall_window_s)
        self._slip = _Evidence(rules.slip_confirm_s, rules.slip_window_s)
        self._noprogress = _Evidence(rules.noprogress_confirm_s, rules.noprogress_window_s)
        self._last_s = None
        self.evidence = ''   # son onayin saglanan kosulu (karar gunlugu icin)

    def step(self, now_s: float, sample: HealthSample) -> int:
        """Yeni olcumu isler.

        Args:
            now_s: Tekduze saat [s].
            sample: Son olcum (bayatsa bos olcum verilir).

        Returns:
            Takilma bu adimda onaylandiysa sinifi (1, 2 ya da 4), yoksa 0; onaydan sonra
            sayaclar sifirlanir.
        """
        previous_s, self._last_s = self._last_s, now_s
        span_s = 0.0 if previous_s is None else min(now_s - previous_s, MAX_STEP_S)
        rules = self.rules
        is_stall = bool(rules.classes & sample.classification & CLASS_STALL
                        and sample.r_stall > rules.stall_linear_min)
        is_measured = bool(rules.classes & CLASS_SLIP_BOTH and sample.ref_valid
                           and sample.wheel_mps > rules.min_wheel_mps)
        is_one_wheel = abs(sample.r_yaw) >= rules.slip_yaw_max
        is_slip = (is_measured and not is_one_wheel
                   and sample.r_slip >= rules.slip_ratio * sample.wheel_mps)
        is_still = is_measured and sample.r_slip >= rules.noprogress_ratio * sample.wheel_mps
        stalled = self._stall.add(now_s, span_s, is_stall)
        slipping = self._slip.add(now_s, span_s, is_slip)
        still = self._noprogress.add(now_s, span_s, is_still, is_one_wheel)
        if stalled:
            confirmed = CLASS_STALL
            self.evidence = (
                f'komut-teker farki > {rules.stall_linear_min:.2f} m/s, '
                f'{rules.stall_window_s:.1f} s icinde {rules.stall_confirm_s:.1f} s')
        elif slipping:
            confirmed = CLASS_SLIP_BOTH
            self.evidence = (
                f'lidar teker hizinin %{rules.slip_ratio * 100:.0f} ve fazlasini gormuyor, '
                f'{rules.slip_window_s:.1f} s icinde {rules.slip_confirm_s:.1f} s')
        elif still:
            is_single = self._noprogress.is_mostly_flagged()
            confirmed = CLASS_SLIP_ONE if is_single else CLASS_SLIP_BOTH
            turn = (f'cogunda donus farki >= {rules.slip_yaw_max:.2f} rad/s' if is_single
                    else 'donus farki kucuk')
            self.evidence = (
                f'lidar teker hizinin %{rules.noprogress_ratio * 100:.0f} ve fazlasini gormuyor, '
                f'{rules.noprogress_window_s:.1f} s icinde {rules.noprogress_confirm_s:.1f} s; '
                f'{turn}')
        else:
            return 0
        self.reset()
        return confirmed

    def reset(self) -> None:
        """Surus durdugunda toplanan sureleri sifirlar."""
        for evidence in (self._stall, self._slip, self._noprogress):
            evidence.spans.clear()
        self._last_s = None
