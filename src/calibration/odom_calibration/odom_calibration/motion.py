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

"""Odometri geri beslemeli hareket parcalari (saf mantik, ROS yok).

Bir parca sabit (v, w) komutu verir ve mesafe, yaw ya da sureyle biter. Mesafe ve yaw
parcalari odometriyle durdurulur: sifir komut, v^2/(2*decel) + v*latency kadar frenleme payi
erken verilir; boylece tekrarlanan kosular ayni yerde biter. Sifir komuttan sonra arac
olculebilir sekilde durana kadar beklenir (frenleme evresi).
"""

from dataclasses import dataclass, field
import math
from typing import Mapping, Optional

from .calib_math import unwrap_step

FAST_LINEAR = 0.45
"""Bu hizin ustu icin operator --allow-fast vermelidir [m/s]."""


@dataclass
class Limits:
    """Surucunun bir komutla gercekte yapacagi sinirlar (surucu komutu sessizce kirpar).

    Attributes:
        max_linear: Dogrusal hiz siniri [m/s].
        max_angular: Acisal hiz siniri [rad/s].
        max_wheel_speed: Tek tekerlek hizi siniri, max_motor_rpm'den [m/s].
        wheel_radius: Tekerlek yaricapi [m].
        track_width: Iz genisligi [m].
        gear_ratio: Motor devri / tekerlek devri.
        linear_decel: Dogrusal yavaslama siniri [m/s^2].
        angular_decel: Acisal yavaslama siniri [rad/s^2].
        source: Degerlerin kaynagi ('driver' ya da 'defaults').
    """

    max_linear: float = 0.42
    max_angular: float = 1.0
    max_wheel_speed: float = 0.42
    wheel_radius: float = 0.10
    track_width: float = 0.535
    gear_ratio: float = 15.0
    linear_decel: float = 1.0
    angular_decel: float = 2.0
    source: str = 'defaults'

    @classmethod
    def from_params(cls, p: Mapping[str, float], source: str = 'driver') -> 'Limits':
        """Surucu parametre sozlugunden (adlar API.md'deki gibi) sinirlari kurar.

        Args:
            p: Surucu parametreleri; eksik olanlar varsayilanda kalir.
            source: Kaynak etiketi.

        Returns:
            Sinirlar.
        """
        d = cls()
        for name in ('wheel_radius', 'track_width', 'gear_ratio', 'linear_decel', 'angular_decel'):
            if name in p and p[name] is not None:
                setattr(d, name, float(p[name]))
        rpm = float(p.get('max_motor_rpm', 600.0))
        d.max_wheel_speed = rpm / d.gear_ratio * 2.0 * math.pi / 60.0 * d.wheel_radius
        d.max_linear = min(float(p.get('max_linear_vel', 0.5)), d.max_wheel_speed)
        d.max_angular = min(float(p.get('max_angular_vel', 1.0)),
                            d.max_wheel_speed / (d.track_width / 2.0))
        d.source = source
        return d


def check_command(v: float, w: float, limits: Limits, allow_fast: bool = False) -> Optional[str]:
    """(v, w) komutu calistirilmamaliysa hata metnini, aksi halde None dondurur.

    Args:
        v: Dogrusal hiz [m/s].
        w: Acisal hiz [rad/s].
        limits: Surucu sinirlari.
        allow_fast: True ise FAST_LINEAR ustu hiza izin verilir.

    Returns:
        Hata metni ya da None.
    """
    if abs(v) > FAST_LINEAR and not allow_fast:
        return f'speed {abs(v):.2f} m/s is above {FAST_LINEAR} m/s: pass --allow-fast'
    if abs(v) > limits.max_linear + 1e-9:
        return f'speed {abs(v):.2f} m/s is above the driver limit {limits.max_linear:.3f} m/s'
    if abs(w) > limits.max_angular + 1e-9:
        return (f'turn rate {abs(w):.2f} rad/s is above the driver limit '
                f'{limits.max_angular:.3f} rad/s')
    wheel = abs(v) + abs(w) * limits.track_width / 2.0
    if wheel > limits.max_wheel_speed + 1e-9:
        return (f'wheel speed {wheel:.2f} m/s for (v={v}, w={w}) is above the driver limit '
                f'{limits.max_wheel_speed:.3f} m/s')
    return None


@dataclass
class Segment:
    """Bir kosunun sabit komutlu tek parcasi.

    Attributes:
        name: Parca adi.
        v: Komut dogrusal hiz [m/s].
        w: Komut acisal hiz [rad/s].
        stop_on: 'distance' (baslangic yonunde hedef metre), 'yaw' (hedef |rad|) ya da
            'time' (sure, s).
        target: Mesafe [m] ya da yaw [rad] hedefi.
        duration: Sure [s].
        silent: True ise `duration` boyunca hicbir sey yayinlanmaz (cmd_vel zaman asimi testi).
        action: Parcanin basinda bir kez yapilan servis cagrisi: 'estop' ya da 'clear_faults'.
        tolerant: Guvenlik izleyicisi hata, baglanti kaybi ve eksik /wheel_odom'u yok sayar
            (mesafe ve sure sinirlari acik kalir); tam bunlari tetikleyen testler icin.
        brake: Parcadan sonra duruncaya kadar beklenir.
        max_time: Parca icin durdurma siniri [s]; None ise hedeften turetilir.
    """

    name: str
    v: float = 0.0
    w: float = 0.0
    stop_on: str = 'time'
    target: float = 0.0
    duration: float = 0.0
    silent: bool = False
    action: Optional[str] = None
    tolerant: bool = False
    brake: bool = True
    max_time: Optional[float] = None

    def time_limit(self) -> float:
        """Parca icin izin verilen en uzun sureyi [s] verir."""
        if self.max_time is not None:
            return self.max_time
        if self.stop_on == 'distance' and abs(self.v) > 1e-6:
            return self.target / abs(self.v) * 2.0 + 10.0
        if self.stop_on == 'yaw' and abs(self.w) > 1e-6:
            return self.target / abs(self.w) * 2.0 + 10.0
        return self.duration + 10.0


@dataclass
class Pose:
    """Duzlemsel poz; yaw acilmistir (sarilmamis).

    Attributes:
        x: Konum x [m].
        y: Konum y [m].
        yaw: Acilmis yaw [rad].
    """

    x: float
    y: float
    yaw: float


@dataclass
class Command:
    """Bir kontrol adiminin sonucu.

    Attributes:
        v: Yayinlanacak dogrusal hiz [m/s].
        w: Yayinlanacak acisal hiz [rad/s].
        publish: False ise bu adimda cmd_vel yayinlanmaz.
        done: True ise parca bitti.
    """

    v: float
    w: float
    publish: bool = True
    done: bool = False


@dataclass
class SegmentController:
    """Tek bir parcayi odometri geri beslemesiyle yurutur: hareket evresi, sonra frenleme evresi.

    Attributes:
        seg: Yurutulen parca.
        linear_decel: Dogrusal yavaslama [m/s^2], frenleme payi icin.
        angular_decel: Acisal yavaslama [rad/s^2], frenleme payi icin.
        latency: Komut gecikmesi [s], frenleme payina eklenir.
        settle_time: Durmus sayilmak icin hareketsiz kalinacak sure [s].
        max_brake_time: Frenleme evresi icin en uzun sure [s].
        phase: 'new', 'move', 'brake' ya da 'done'.
        progress: Hedefe dogru ilerleme (m, rad ya da s).
    """

    seg: Segment
    linear_decel: float = 1.0
    angular_decel: float = 2.0
    latency: float = 0.1
    settle_time: float = 0.6
    max_brake_time: float = 6.0
    phase: str = field(default='new', init=False)
    _t0: float = field(default=0.0, init=False)
    _start: Optional[Pose] = field(default=None, init=False)
    _t_brake: float = field(default=0.0, init=False)
    _t_rest: Optional[float] = field(default=None, init=False)
    progress: float = field(default=0.0, init=False)

    def start(self, pose: Pose, t: float) -> None:
        """Parcayi verilen pozda ve zamanda baslatir.

        Args:
            pose: Baslangic pozu.
            t: Baslangic zamani [s].
        """
        self._start = Pose(pose.x, pose.y, pose.yaw)
        self._t0 = t
        self.phase = 'move'

    def margin(self) -> float:
        """Sifir komutun hedeften ne kadar erken verilecegini (m ya da rad) hesaplar."""
        s = self.seg
        # Frenleme yolu v^2/(2*decel); gecikme suresince arac hizla gitmeye devam eder.
        if s.stop_on == 'distance':
            return s.v * s.v / (2.0 * self.linear_decel) + abs(s.v) * self.latency
        if s.stop_on == 'yaw':
            return s.w * s.w / (2.0 * self.angular_decel) + abs(s.w) * self.latency
        return 0.0

    def _progress(self, pose: Pose, t: float) -> float:
        """Parca hedefine dogru ilerlemeyi (m, rad ya da s) hesaplar."""
        s = self.seg
        if s.stop_on == 'distance':
            hx, hy = math.cos(self._start.yaw), math.sin(self._start.yaw)
            along = (pose.x - self._start.x) * hx + (pose.y - self._start.y) * hy
            return along if s.v >= 0 else -along
        if s.stop_on == 'yaw':
            dyaw = pose.yaw - self._start.yaw
            return dyaw if s.w >= 0 else -dyaw
        return t - self._t0

    def update(self, pose: Pose, odom_v: float, odom_w: float, t: float) -> Command:
        """Bir kontrol adimi ilerletir.

        Args:
            pose: Guncel poz (yaw acilmis).
            odom_v: Odometri dogrusal hiz [m/s].
            odom_w: Odometri acisal hiz [rad/s].
            t: Guncel zaman [s].

        Returns:
            Yayinlanacak komut.
        """
        s = self.seg
        if self.phase == 'new':
            self.start(pose, t)
        self.progress = self._progress(pose, t)

        if self.phase == 'move':
            if s.silent:
                if t - self._t0 >= s.duration:
                    return self._finish()
                return Command(0.0, 0.0, publish=False)
            if s.stop_on == 'time':
                reached = (t - self._t0) >= s.duration
            else:
                reached = self.progress + self.margin() >= s.target
            if not reached:
                return Command(s.v, s.w)
            if not s.brake:
                return self._finish()
            self.phase = 'brake'
            self._t_brake = t
            self._t_rest = None

        if self.phase == 'brake':
            at_rest = abs(odom_v) < 0.01 and abs(odom_w) < 0.02
            if at_rest and self._t_rest is None:
                self._t_rest = t
            elif not at_rest:
                self._t_rest = None
            settled = self._t_rest is not None and t - self._t_rest >= self.settle_time
            if settled or t - self._t_brake >= self.max_brake_time:
                return self._finish()
            return Command(0.0, 0.0)
        return Command(0.0, 0.0, done=True)

    def _finish(self) -> Command:
        """Parcayi bitirir ve bitti isaretli sifir komut dondurur."""
        self.phase = 'done'
        return Command(0.0, 0.0, done=True)


def unwrap_pose(prev: Optional[Pose], x: float, y: float, yaw_wrapped: float) -> Pose:
    """Yaw'i onceki acilmis pozdan surdurerek poz kurar.

    Args:
        prev: Onceki acilmis poz; ilk orneklemede None.
        x: Konum x [m].
        y: Konum y [m].
        yaw_wrapped: Sarili yaw [rad].

    Returns:
        Yaw'i acilmis poz.
    """
    if prev is None:
        return Pose(x, y, yaw_wrapped)
    return Pose(x, y, unwrap_step(prev.yaw, yaw_wrapped))
