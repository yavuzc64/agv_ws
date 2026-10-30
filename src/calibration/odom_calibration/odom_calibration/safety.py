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

"""Bir kosunun durdurma kosullari (saf mantik, ROS yok)."""

from dataclasses import dataclass
import math
from typing import Optional, Tuple


@dataclass
class Snapshot:
    """Izleyicinin her kontrol adiminda bir kez ornekledigi tum degerler.

    Attributes:
        elapsed: Kosu basindan beri gecen sure [s].
        have_odom: En az bir /wheel_odom mesaji geldi mi.
        odom_age: Son /wheel_odom mesajindan beri gecen sure [s].
        have_diag: En az bir /diagnostics mesaji geldi mi.
        diag_age: Son /diagnostics mesajindan beri gecen sure [s].
        diag_level: DiagnosticStatus seviyesi: 0 OK, 1 WARN, 2 ERROR.
        diag_message: Diagnostics mesaji.
        link: Denetleyici baglanti durumu ('Running' vb.).
        fault_flags: 'none' ya da virgulle ayrilmis hata bayraklari.
        motor_flags: (kanal 1, kanal 2) bayrak dizgileri.
        dist_from_start: Baslangic pozuna uzaklik [m].
        cmd_v: Komut dogrusal hiz [m/s].
        cmd_w: Komut acisal hiz [rad/s].
        odom_v: Odometri dogrusal hiz [m/s].
        odom_w: Odometri acisal hiz [rad/s].
        motor_amps: (kanal 1, kanal 2) motor akimi [A].
    """

    elapsed: float
    have_odom: bool
    odom_age: float
    have_diag: bool
    diag_age: float
    diag_level: int
    diag_message: str
    link: str
    fault_flags: str
    motor_flags: tuple
    dist_from_start: float
    cmd_v: float
    cmd_w: float
    odom_v: float
    odom_w: float
    motor_amps: tuple = (float('nan'), float('nan'))


@dataclass
class SafetyConfig:
    """Durdurma esikleri.

    Attributes:
        max_distance: Baslangic pozundan en fazla uzaklik [m].
        time_limit: Tum kosu icin sure siniri [s].
        odom_timeout: /wheel_odom icin en uzun sessizlik [s].
        diag_timeout: /diagnostics icin en uzun sessizlik [s].
        abort_motor_flags: Kosuyu durduran motor bayraklari.
        no_motion_time: Komut var ama olculen hareket yoksa beklenen en uzun sure [s].
    """

    max_distance: float = 4.5
    time_limit: float = 120.0
    odom_timeout: float = 0.5
    diag_timeout: float = 3.0
    abort_motor_flags: Tuple[str, ...] = ('LoopError', 'Stall')
    no_motion_time: float = 3.0


class SafetyMonitor:
    """Her adimda durdurma nedenini (str) ya da None dondurur.

    Yalnizca hareketsizlik sayaci durumludur.
    """

    def __init__(self, cfg: Optional[SafetyConfig] = None) -> None:
        """Esikleri alir; verilmezse varsayilanlari kullanir.

        Args:
            cfg: Durdurma esikleri.
        """
        self.cfg = cfg or SafetyConfig()
        self._still_since = None

    def check(self, s: Snapshot, tolerant: bool = False) -> Optional[str]:
        """Kosunun durdurulmasi gerekip gerekmedigini denetler.

        Args:
            s: O adimin ornegi.
            tolerant: True ise hata, baglanti ve /wheel_odom kontrolleri atlanir; uzaklik ve
                sure sinirlari yine gecerlidir.

        Returns:
            Durdurma nedeni ya da sorun yoksa None.
        """
        c = self.cfg
        if s.elapsed > c.time_limit:
            return f'run time limit {c.time_limit:.0f} s exceeded'
        if s.dist_from_start > c.max_distance:
            return f'{s.dist_from_start:.2f} m from the start (limit {c.max_distance:.2f} m)'
        if not tolerant and (not s.have_odom or s.odom_age > c.odom_timeout):
            return f'no /wheel_odom for {s.odom_age:.2f} s (limit {c.odom_timeout} s)'
        if not tolerant:
            if not s.have_diag or s.diag_age > c.diag_timeout:
                return f'no /diagnostics for {s.diag_age:.1f} s (limit {c.diag_timeout} s)'
            if s.link != 'Running':
                return f"controller link is '{s.link}', not Running"
        if not tolerant and s.have_diag:
            if s.diag_level >= 2:
                return f'diagnostics ERROR: {s.diag_message}'
            if s.fault_flags not in ('none', ''):
                return f'controller fault flags: {s.fault_flags}'
            for ch, flags in enumerate(s.motor_flags, start=1):
                for name in flags.split(','):
                    if name in c.abort_motor_flags:
                        return f'motor ch{ch} flag {name}'
        if not tolerant and not self._moving_as_commanded(s):
            return (f'commanded (v={s.cmd_v:.2f}, w={s.cmd_w:.2f}) but no motion measured '
                    f'for {c.no_motion_time:.0f} s')
        return None

    def _moving_as_commanded(self, s: Snapshot) -> bool:
        """Komut varken arac hareketsiz kalma suresi esigi asmadiysa True doner."""
        wants = abs(s.cmd_v) > 0.05 or abs(s.cmd_w) > 0.1
        moves = abs(s.odom_v) > 0.01 or abs(s.odom_w) > 0.02
        if not wants or moves or math.isnan(s.odom_v):
            self._still_since = None
            return True
        if self._still_since is None:
            self._still_since = s.elapsed
        return s.elapsed - self._still_since < self.cfg.no_motion_time
