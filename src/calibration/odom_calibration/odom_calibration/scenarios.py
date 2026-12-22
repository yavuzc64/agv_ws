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

"""T1..T8 zemin testi senaryolari, kosu listeleri olarak (saf mantik, ROS yok).

Her fonksiyon RunSpec listesi dondurur; CLI bunlari araya operator onayi koyarak sirayla
yurutur. Kodlar docs/GROUND_TESTS.md ile aynidir.
"""

from dataclasses import dataclass, field
import math
from typing import List, Sequence

from .motion import Segment

TAU = 2.0 * math.pi


@dataclass
class RunSpec:
    """Tek bir kosunun tanimi.

    Attributes:
        test: Test kodu ('T3' gibi).
        label: Operatore gosterilen aciklama.
        segments: Sirayla yurutulecek Segment listesi.
        measure: Fiziksel olcum formunun anahtari (prompts.FORMS).
        meta: Kosu bilgileri (yon, hiz vb.).
        extent: Baslangictan beklenen en uzak mesafe [m]; on kontrol icin.
    """

    test: str
    label: str
    segments: list
    measure: str = 'none'
    meta: dict = field(default_factory=dict)
    extent: float = 0.0


def _alternate(n: int, first: str, second: str) -> List[str]:
    """Birinci ve ikinciyi sirayla, her birinden n tane dizer."""
    out = []
    for _ in range(n):
        out += [first, second]
    return out


def _dirs(which: str, n: int, first: str, second: str) -> List[str]:
    """'both' ise yonleri donusumlu, degilse secilen yonu n kez dondurur."""
    if which == 'both':
        return _alternate(n, first, second)
    return [which] * n


def t1(duration: float = 60.0) -> List[RunSpec]:
    """T1: arac dururken gurultu ve surunme kaydi [s]."""
    seg = Segment('stationary', duration=duration, brake=False)
    return [RunSpec('T1', f'stationary {duration:.0f} s', [seg], 'none',
                    {'duration_s': duration})]


def t2(speeds: Sequence[float] = (0.10, 0.20, 0.30, 0.40), repeat: int = 2,
       hold: float = 6.0) -> List[RunSpec]:
    """T2: hiz basamaklari; her hiz ileri ve geri donusumlu tutulur."""
    runs = []
    for v in speeds:
        for i in range(repeat):
            sign = 1 if i % 2 == 0 else -1
            seg = Segment(f'hold {sign * v:+.2f} m/s', v=sign * v, stop_on='time', duration=hold)
            runs.append(RunSpec('T2', f'speed step {sign * v:+.2f} m/s for {hold:.0f} s', [seg],
                                'none', {'speed': sign * v, 'hold_s': hold},
                                extent=v * hold + v * v / 2.0 + 0.2))
    return runs


def _line_runs(test: str, speeds: Sequence[float], distance: float, repeat: int,
               which: str) -> List[RunSpec]:
    """T3 ve T6 icin ortak duz mesafe kosularini uretir."""
    runs = []
    for v in speeds:
        for d in _dirs(which, repeat, 'forward', 'backward'):
            sign = 1 if d == 'forward' else -1
            seg = Segment(f'{d} {distance:.2f} m', v=sign * v, stop_on='distance', target=distance)
            runs.append(RunSpec(test, f'{d} {distance:.2f} m at {v:.2f} m/s', [seg], 'straight',
                                {'direction': d, 'speed': v, 'distance_m': distance},
                                extent=distance + 0.15))
    return runs


def t3(distance: float = 4.0, speed: float = 0.20, repeat: int = 3,
       which: str = 'both') -> List[RunSpec]:
    """T3: duz mesafe; tekerlek yaricapi ve sol/sag farki icin."""
    return _line_runs('T3', [speed], distance, repeat, which)


def t4(rotations: float = 2.0, rate: float = 0.5, repeat: int = 3,
       which: str = 'both') -> List[RunSpec]:
    """T4: yerinde donus; iz genisligi icin."""
    runs = []
    for d in _dirs(which, repeat, 'ccw', 'cw'):
        sign = 1 if d == 'ccw' else -1
        seg = Segment(f'spin {d}', w=sign * rate, stop_on='yaw', target=rotations * TAU)
        label = f'spin in place {d.upper()}, {rotations:g} turns at {rate:g} rad/s'
        runs.append(RunSpec('T4', label,
                            [seg], 'spin', {'direction': d, 'rate': rate, 'rotations': rotations},
                            extent=0.3))
    return runs


def t5(side: float = 3.0, laps: int = 1, speed: float = 0.20, rate: float = 0.5,
       repeat: int = 5, which: str = 'both') -> List[RunSpec]:
    """T5: kare yol (UMBmark verisi); bitis iki kalemin lidar okumasiyla olculur.

    Hesap `umbmark` komutundadir.
    """
    runs = []
    for d in _dirs(which, repeat, 'ccw', 'cw'):
        sign = 1 if d == 'ccw' else -1
        segs = []
        for lap in range(laps):
            for corner in range(4):
                segs.append(Segment(f'lap{lap + 1} side{corner + 1}', v=speed,
                                    stop_on='distance', target=side))
                segs.append(Segment(f'lap{lap + 1} corner{corner + 1}', w=sign * rate,
                                    stop_on='yaw', target=math.pi / 2.0))
        runs.append(RunSpec('T5', f'{side:g} m square {d.upper()}, {laps} lap(s)', segs, 'pens',
                            {'direction': d, 'side_m': side, 'laps': laps, 'speed': speed,
                             'rate': rate},
                            extent=side * math.sqrt(2.0) + 0.1))
    return runs


def t6(speeds: Sequence[float] = (0.10, 0.30, 0.40), distance: float = 4.0,
       repeat: int = 2) -> List[RunSpec]:
    """T6: farkli hizlarda duz mesafe; hiz bagimliligi icin."""
    return _line_runs('T6', list(speeds), distance, repeat, 'both')


def t7(speed: float = 0.20, rate: float = 0.30, turns: float = 2.0, repeat: int = 1,
       which: str = 'both') -> List[RunSpec]:
    """T7: sabit yaricapli daire."""
    runs = []
    for d in _dirs(which, repeat, 'ccw', 'cw'):
        sign = 1 if d == 'ccw' else -1
        seg = Segment(f'circle {d}', v=speed, w=sign * rate, stop_on='yaw', target=turns * TAU)
        radius = speed / rate
        runs.append(RunSpec('T7', f'circle R={radius:.2f} m {d.upper()}, {turns:g} turns', [seg],
                            'circle', {'direction': d, 'speed': speed, 'rate': rate,
                                       'turns': turns, 'radius_m': radius},
                            extent=2.0 * radius + 0.2))
    return runs


def t8(case: str = 'cut', speeds: Sequence[float] = (0.20, 0.40), repeat: int = 1,
       drive_time: float = 3.0, wait: float = 3.0) -> List[RunSpec]:
    """T8: durma testleri; case: cut (komut kesme), estop (servis) ya da manual (elle)."""
    runs = []
    for v in speeds:
        for _ in range(repeat):
            drive = Segment(f'drive {v:.2f} m/s', v=v, stop_on='time', duration=drive_time,
                            brake=False)
            extent = v * drive_time + 0.5
            if case == 'cut':
                segs = [drive, Segment('cmd_vel cut', silent=True, duration=wait, brake=False)]
                label = f'command cut at {v:.2f} m/s'
            elif case == 'estop':
                segs = [drive,
                        Segment('emergency_stop service', silent=True, action='estop',
                                duration=wait, tolerant=True, brake=False),
                        Segment('clear_faults service', silent=True, action='clear_faults',
                                duration=wait, tolerant=True, brake=False)]
                label = f'emergency_stop service at {v:.2f} m/s'
            elif case == 'manual':
                # Olayi operator tetikler (donanim e-stop dugmesi, surucuyu Ctrl+C, kablo
                # cekme); kosucu yalnizca surer, kaydeder ve mesafe/sure sinirlarini korur.
                segs = [Segment(f'drive {v:.2f} m/s, provoke the event', v=v, stop_on='time',
                                duration=drive_time * 3.0, tolerant=True, brake=False)]
                label = f'manual event at {v:.2f} m/s'
                extent = v * drive_time * 3.0 + 0.5
            else:
                raise ValueError(f'unknown T8 case {case!r}')
            runs.append(RunSpec('T8', label, segs, 'stop',
                                {'case': case, 'speed': v}, extent=extent))
    return runs


def estimate_duration(spec: RunSpec) -> float:
    """Kosu suresini [s] kabaca tahmin eder (rampa ve frenleme comertce eklenir)."""
    total = 3.0
    for seg in spec.segments:
        if seg.stop_on == 'distance' and abs(seg.v) > 1e-6:
            total += seg.target / abs(seg.v) + 3.0
        elif seg.stop_on == 'yaw' and abs(seg.w) > 1e-6:
            total += seg.target / abs(seg.w) + 3.0
        else:
            total += seg.duration + (3.0 if seg.brake else 0.0)
    return total
