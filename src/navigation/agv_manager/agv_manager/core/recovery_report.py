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

"""Karar gunlugunun kurtarma metinleri (ROS'suz): sorun, olcum, saglik ve yurutulen aksiyon."""

from typing import List, Optional

from agv_manager.core.health_gate import HealthSample

# agv_nav_msgs/MotionHealth CLASS_* bitleri.
CLASS_TEXT = ((1, 'teker komutu izlemiyor'), (2, 'tek teker patinaji'),
              (4, 'iki teker patinaji'), (8, 'egim'), (16, 'yol tikali'))

# agv_nav_msgs/action/Recover PRIMITIVE_*: (kisa ad, ne yapar).
PRIMITIVES = {
    0: ('R0 dur', 'motorlar bosaltiliyor'),
    2: ('R2 izden geri', 'geldigi yoldan kisa geri gidiyor'),
    4: ('R4 sallama', 'geri, ileri, bekle, ileri, ileri'),
    6: ('R6 tek teker testi', 'sol ve sag tekere darbe, tutunan tekerle cikis'),
    7: ('R7 yardim', 'operator cagriliyor'),
    8: ('R8 yerinde donus', 'donuyor, sonra yer varsa duz cikiyor'),
    9: ('R9 konum donusu', 'lidar yeni duvar gorsun diye donuyor'),
    10: ('R10 gecit gecisi', 'iki engelin ortasindan duz geciyor'),
    11: ('R11 gecit cikisi', 'eksen boyunca cikiyor'),
}

REASON_TEXT = {
    'STRIKE_EXIT': 'sert donus: konum onaylandi, duz hamle',
    'STUCK': 'takilma kurtarmasi: takilma noktasi olculuyor, sonra manevra',
    'BOXED_IN': ('kose kilidi (yerel planlayici iki engel arasinda donus salinimi bildirdi): '
                 'yerinde donus, sonra yer varsa duz cikis'),
    'RELOCALIZE': 'konum kayip: lidar yeni duvarlar gorsun diye donus adimi',
    'GATE_EXIT': 'gecit icinde sorun: eksen boyunca cikis',
    'turn_around': 'elle istek: yerinde donus',
    'relocalize_turn': 'elle istek: konum donusu',
    'r2_backtrack': 'elle istek: R2 izden geri',
    'r4_rock': 'elle istek: R4 sallama',
    'r6_wheel_test': 'elle istek: R6 tek teker testi',
    'gate_exit': 'elle istek: gecit cikisi',
}


def reason_text(reason: str, is_path_blocked: bool = False,
                is_last_chance: bool = False) -> str:
    """Kurtarma nedenini ne yapilacagiyla birlikte anlatir.

    Args:
        reason: Gorev nedeni ya da operator eylem adi.
        is_path_blocked: Takilma nedeni controller tikanmasi mi.
        is_last_chance: Dogrulanamayan merdivenden sonraki son R4 mu.

    Returns:
        Metin; bilinmeyen neden oldugu gibi doner.
    """
    if reason == 'STUCK' and is_last_chance:
        return 'son sans: kurtulma dogrulanamadi, R4 bir kez daha, ardindan hedef yenilenecek'
    if reason == 'STUCK' and is_path_blocked:
        return 'yol tikali (controller yine ilerleyemiyor): kisa geri cekilme'
    return REASON_TEXT.get(reason, reason)


def class_text(classification: int) -> str:
    """Saglik sinifinin bit maskesini sozle yazar.

    Args:
        classification: MotionHealth.classification.

    Returns:
        Metin.
    """
    names = [name for bit, name in CLASS_TEXT if classification & bit]
    return ' + '.join(names) if names else 'saglikli'


def measurement_text(sample: HealthSample) -> str:
    """Olcumleri yazar; lidar hizi yalniz tarama olcumu gecerliyse verilir.

    Args:
        sample: Olcum.

    Returns:
        Metin.
    """
    lidar = (f'{sample.wheel_mps - sample.r_slip:.2f} m/s' if sample.ref_valid else 'yok')
    return (f'teker {sample.wheel_mps:.2f} m/s, lidar ilerlemesi {lidar}, '
            f'komut-teker farki {sample.r_stall:.2f} m/s, '
            f'teker-gyro donus farki {sample.r_yaw:.2f} rad/s')


def health_text(sample: Optional[HealthSample]) -> str:
    """Anlik saglik durumunu olcumleriyle yazar.

    Args:
        sample: Taze olcum; yoksa None.

    Returns:
        Metin.
    """
    if sample is None:
        return 'saglik: veri yok'
    return (f'saglik: {class_text(sample.classification)} '
            f'(sinif {sample.classification}; {measurement_text(sample)})')


def stuck_text(confirmed: int, sample: HealthSample, evidence: str) -> str:
    """Onaylanan takilmayi sorun, olcum ve kosuluyla yazar.

    Args:
        confirmed: Onaylanan sinif.
        sample: Onay anindaki olcum.
        evidence: Saglanan kosul.

    Returns:
        Metin.
    """
    return (f'takilma: {class_text(confirmed)} (sinif {confirmed}) | olcum: '
            f'{measurement_text(sample)} | kosul: {evidence}')


def primitive_name(primitive: int) -> str:
    """Manevranin kisa adi.

    Args:
        primitive: PRIMITIVE_* degeri.

    Returns:
        Ad.
    """
    return PRIMITIVES.get(primitive, (f'manevra {primitive}', ''))[0]


class RecoveryNarrator:
    """Geri bildirim akisindan her yeni basamak icin bir kez metin uretir."""

    def __init__(self) -> None:
        """Bos durum kurar."""
        self._primitive: Optional[int] = None

    def reset(self) -> None:
        """Yeni hedeften once cagrilir."""
        self._primitive = None

    def step(self, primitive: int, ladder: List[int], last_lidar_m: float) -> str:
        """Basamak degistiyse anlatim metnini dondurur.

        Args:
            primitive: Suren manevra.
            ladder: Merdivenin basamak sirasi; merdiven degilse bos.
            last_lidar_m: Biten basamagin lidar olcumu [m]; negatif ise yok.

        Returns:
            Metin; basamak ayni ise bos.
        """
        if primitive == self._primitive:
            return ''
        previous, self._primitive = self._primitive, primitive
        name, action = PRIMITIVES.get(primitive, (f'manevra {primitive}', ''))
        parts = []
        if previous is None and ladder:
            parts.append('plan: ' + ' > '.join(primitive_name(item) for item in ladder))
        elif previous is not None and previous != 0:
            measured = (f'lidar {last_lidar_m * 100.0:.0f} cm' if last_lidar_m >= 0.0
                        else 'lidar olcemedi')
            parts.append(f'{primitive_name(previous)} yetmedi ({measured})')
        position = (f'{ladder.index(primitive) + 1}/{len(ladder)} ' if primitive in ladder
                    else '')
        parts.append(f'simdi {position}{name}: {action}')
        return ' | '.join(parts)
