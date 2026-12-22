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

"""Kalem okumali kosularin oturum durumu: lidar montaji ve zincirleme baslangic okumasi.

Kalemler oturum boyunca oynamaz. Bir kosunun bitis okumasi, arac elle oynatilmadikca bir
sonraki kosunun baslangic okumasidir (T4'teki sira gibi); bu yuzden arac her kosudan once
baslangic isaretlerine geri konmaz. Zincir oturum klasorundeki PEN_STATE_FILE'da durur; kosu
durdurulursa ya da olcum sorulmazsa zincir kopar ve yeni baslangic okumasi istenir.
"""

import datetime
import math
import os
from typing import Callable, Optional, Sequence

from . import pens, prompts, runlog

PEN_STATE_FILE = 'pens.json'
"""Oturum klasorunde son gecerli kalem okumasini tutan dosya."""

Say = Callable[[str], None]
Ask = Callable[[str], str]


def lidar_mount_from_robot_yaml() -> Optional[pens.LidarMount]:
    """Lidar montajini description paketinin robot.yaml'indan okur; okunamazsa None."""
    try:
        from ament_index_python.packages import get_package_share_directory
        import yaml
    except ImportError:
        return None
    try:
        share = get_package_share_directory('description')
        with open(os.path.join(share, 'config', 'robot.yaml')) as f:
            lidar = yaml.safe_load(f)['lidar']
        return pens.LidarMount(float(lidar['x']), float(lidar['y']), float(lidar['yaw']))
    except (LookupError, OSError, TypeError, ValueError, yaml.YAMLError):
        # PackageNotFoundError bir KeyError'dir; paket ya da anahtar yoksa operatore sorulur.
        return None


def resolve_lidar_mount(override: Optional[Sequence[float]], input_fn: Ask,
                        say: Say) -> pens.LidarMount:
    """Lidar montajini --lidar-pose'dan, yoksa robot.yaml'dan, o da yoksa operatordan alir.

    Args:
        override: (x [m], y [m], yaw [derece]) ya da None.
        input_fn: Girdi okuyucu.
        say: Mesaj yazan fonksiyon.

    Returns:
        Lidarin base_link'e gore konumu.
    """
    if override:
        mount, source = pens.LidarMount(override[0], override[1],
                                        math.radians(override[2])), 'elle (--lidar-pose)'
    else:
        mount, source = lidar_mount_from_robot_yaml(), 'robot.yaml'
    if mount is None:
        say('  robot.yaml okunamadi; lidar montajini gir (tahmin etme, olc).')
        mount = pens.LidarMount(
            prompts.ask_required('Lidar x (m; base_link onune)', input_fn, say),
            prompts.ask_required('Lidar y (m; sola +)', input_fn, say),
            math.radians(prompts.ask_required('Lidar yaw (derece; sola +)', input_fn, say)))
        source = 'operator'
    say(f'Lidar montaji ({source}): x={mount.x_m:.3f} m, y={mount.y_m:.3f} m, '
        f'yaw={math.degrees(mount.yaw_rad):.2f} derece. Sonuc bu degerlere cok az duyarlidir.')
    return mount


def read_chain(directory: str) -> Optional[pens.PenPair]:
    """Oturumun son gecerli kalem okumasini verir; yoksa ya da zincir koptuysa None."""
    path = os.path.join(directory, PEN_STATE_FILE)
    if not os.path.exists(path):
        return None
    readings = runlog.read_json(path).get('readings')
    if not readings:
        return None
    return (tuple(readings[0]), tuple(readings[1]))


def write_chain(directory: str, pair: Optional[pens.PenPair], source: str) -> None:
    """Son gecerli okumayi (None = zincir koptu) ve nereden geldigini kaydeder."""
    runlog.write_json(os.path.join(directory, PEN_STATE_FILE), {
        'readings': None if pair is None else [list(r) for r in pair], 'source': source,
        'written': datetime.datetime.now().isoformat(timespec='seconds')})


def warn_clearance(meta: dict, pair: pens.PenPair, mount: pens.LidarMount, say: Say) -> None:
    """Kalemlerden biri planlanan kare yoluna yakinsa operatoru uyarir."""
    if not meta.get('side_m') or meta.get('direction') not in ('ccw', 'cw'):
        return
    corners = pens.square_corners(float(meta['side_m']), meta['direction'])
    for name, reading in zip(('K1', 'K2'), pair):
        clearance = pens.path_clearance_m(pens.pen_in_base(reading, mount), corners)
        if clearance < pens.MIN_PATH_CLEARANCE_M:
            say(f'  DIKKAT: {name} kare yoluna {clearance:.2f} m uzakta (sinir '
                f'{pens.MIN_PATH_CLEARANCE_M:.1f} m); arac kaleme carpabilir ya da kalemi '
                'kapatabilir. Kalemi tasimak zinciri bozar: q ile cik, kalemleri yoldan uzaga '
                'koy, yeni baslangic okumasiyla basla.')


def prepare_start(directory: str, chain: Optional[pens.PenPair], meta: dict,
                  mount: pens.LidarMount, input_fn: Ask, say: Say) -> pens.PenPair:
    """Kosu oncesi baslangic okumasini hazirlar: zincirdeki son okuma ya da yeni okuma.

    Args:
        directory: Oturum klasoru.
        chain: Son gecerli okuma ya da None.
        meta: Kosu bilgisi (kare kenari ve yonu, yol uyarisi icin).
        mount: Lidarin base_link'e gore konumu.
        input_fn: Girdi okuyucu.
        say: Mesaj yazan fonksiyon.

    Returns:
        Bu kosunun baslangic okumasi.
    """
    if chain is not None:
        say('  Son kalem okumasi bu kosunun baslangici sayilacak.')
        moved = input_fn('  Arac o okumadan beri elle oynatildi mi? '
                         '(bos = hayir, e = evet, yeniden oku): ')
        if not moved.strip().lower().startswith('e'):
            warn_clearance(meta, chain, mount, say)
            return chain
    pair = prompts.ask_pen_pair(
        '  Baslangic okumasi: arac bu kosunun baslangicinda duruyor. Kalemler bundan sonra '
        'oynamamali.', mount, input_fn, say)
    write_chain(directory, pair, 'baslangic okumasi')
    warn_clearance(meta, pair, mount, say)
    return pair


def _pair_from(physical: Optional[dict], key: str) -> Optional[pens.PenPair]:
    """Kayittaki okuma listesini (K1, K2) demetine cevirir; yoksa None."""
    readings = (physical or {}).get(key)
    if not readings or len(readings) != 2:
        return None
    return (tuple(readings[0]), tuple(readings[1]))


def chain_end(physical: Optional[dict]) -> Optional[pens.PenPair]:
    """Kosunun bitis okumasini (zincirin yeni halkasi) verir; olculmediyse None."""
    return _pair_from(physical, 'pens_end')


def measure_later(physical: Optional[dict], override: Optional[Sequence[float]],
                  input_fn: Ask, say: Say) -> dict:
    """Bitmis bir T5 kosusuna kalem olcumunu sonradan girer (measure komutu).

    Kayitta baslangic okumasi ve lidar montaji varsa onlar kullanilir; yoksa sorulur.

    Args:
        physical: Kosu kaydindaki onceki olcum ya da None.
        override: --lidar-pose degeri ya da None.
        input_fn: Girdi okuyucu.
        say: Mesaj yazan fonksiyon.

    Returns:
        prompts.ask_pens cevaplari.
    """
    recorded = (physical or {}).get('lidar_mount')
    if recorded and not override:
        mount = pens.LidarMount(recorded['x_m'], recorded['y_m'], recorded['yaw_rad'])
        say(f'Lidar montaji (kayittan): x={mount.x_m:.3f} m, y={mount.y_m:.3f} m')
    else:
        mount = resolve_lidar_mount(override, input_fn, say)
    start = _pair_from(physical, 'pens_start')
    if start is None:
        say('  Bu kosunun baslangic okumasi kayitta yok. Kosudan ONCE alinan okumayi gir; '
            'arac kosudan sonra oynatildiysa bitis okumasi da gecersizdir.')
        start = prompts.ask_pen_pair('  Baslangic okumasi (kosudan once):', mount, input_fn,
                                     say)
    else:
        say('  Baslangic okumasi kayittan alindi.')
    return prompts.ask_pens(start, mount, input_fn, say)
