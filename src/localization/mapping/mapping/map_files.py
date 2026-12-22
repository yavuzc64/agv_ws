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

"""Doluluk izgarasini nav2 map_saver ile ayni bicimde .pgm/.yaml dosyasina yazan saf islevler."""

from datetime import datetime
import glob
import hashlib
import math
import os
from typing import Optional, Sequence, Tuple

UNKNOWN_PIXEL = 205
"""Bilinmeyen ve belirsiz hucre gri degeri (map_saver trinary)."""
FREE_PIXEL = 254
OCCUPIED_PIXEL = 0
OCCUPIED_THRESHOLD = 0.65
"""Bu oran ve ustu dolu sayilir (map_saver varsayilani)."""
FREE_THRESHOLD = 0.25
"""Bu oran ve alti bos sayilir (map_saver varsayilani)."""


def grid_to_pgm(width: int, height: int, data: Sequence[int]) -> bytes:
    """Doluluk izgarasini ikili PGM (P5) dosya icerigine cevirir.

    ROS izgarasi alttan uste dizilir, PGM ustten alta; satirlar bu yuzden ters sirayla yazilir.

    Args:
        width: Izgara genisligi [hucre].
        height: Izgara yuksekligi [hucre].
        data: Satir sirali doluluk, -1 bilinmiyor, 0-100 yuzde.

    Returns:
        PGM dosyasinin baytlari.
    """
    lookup = {-1: UNKNOWN_PIXEL}
    for value in range(101):
        occupancy = value / 100.0
        if occupancy >= OCCUPIED_THRESHOLD:
            lookup[value] = OCCUPIED_PIXEL
        elif occupancy <= FREE_THRESHOLD:
            lookup[value] = FREE_PIXEL
        else:
            lookup[value] = UNKNOWN_PIXEL
    rows = []
    for row in range(height - 1, -1, -1):
        line = data[row * width:(row + 1) * width]
        rows.append(bytes(lookup.get(v, UNKNOWN_PIXEL) for v in line))
    return b'P5\n%d %d\n255\n' % (width, height) + b''.join(rows)


def map_yaml_text(image_name: str, resolution_m: float, origin_xy: Tuple[float, float]) -> str:
    """nav2 map_server'in okuyacagi harita YAML metnini uretir.

    Args:
        image_name: PGM dosya adi (yola gore degil, YAML ile ayni klasorde).
        resolution_m: Hucre boyu [m].
        origin_xy: Sol alt hucrenin map cercevesindeki (x, y) konumu [m].

    Returns:
        YAML metni.
    """
    return (
        f'image: {image_name}\n'
        'mode: trinary\n'
        f'resolution: {round(resolution_m, 6)}\n'
        f'origin: [{origin_xy[0]}, {origin_xy[1]}, 0.0]\n'
        'negate: 0\n'
        f'occupied_thresh: {OCCUPIED_THRESHOLD}\n'
        f'free_thresh: {FREE_THRESHOLD}\n')


def grid_digest(width: int, height: int, data: Sequence[int]) -> str:
    """Izgaranin degisip degismedigini anlamak icin ozet degeri verir.

    Args:
        width: Izgara genisligi [hucre].
        height: Izgara yuksekligi [hucre].
        data: Satir sirali doluluk.

    Returns:
        Boyut ve icerikten uretilmis ozet.
    """
    digest = hashlib.md5(f'{width}x{height}'.encode())
    digest.update(bytes(v & 0xFF for v in data))
    return digest.hexdigest()


def session_directory(root: str, now: datetime) -> str:
    """Bugunun tarihli oturum klasorunun yolunu verir; klasoru olusturmaz.

    Args:
        root: Haritalarin ana klasoru.
        now: Su an.

    Returns:
        root/YYYY-MM-DD.
    """
    return os.path.join(os.path.expanduser(root), now.strftime('%Y-%m-%d'))


def map_base_name(now: datetime) -> str:
    """Kayit dosyalarinin uzantisiz adini verir.

    Args:
        now: Su an.

    Returns:
        map_HHMMSS (saat, dakika, saniye).
    """
    return now.strftime('map_%H%M%S')


def write_map(directory: str, base_name: str, width: int, height: int, data: Sequence[int],
              resolution_m: float, origin_xy: Tuple[float, float]) -> str:
    """Haritayi klasore .pgm ve .yaml olarak yazar; klasor yoksa olusturur.

    Args:
        directory: Hedef klasor.
        base_name: Uzantisiz dosya adi.
        width: Izgara genisligi [hucre].
        height: Izgara yuksekligi [hucre].
        data: Satir sirali doluluk.
        resolution_m: Hucre boyu [m].
        origin_xy: Sol alt hucrenin (x, y) konumu [m].

    Returns:
        Yazilan YAML dosyasinin yolu.
    """
    os.makedirs(directory, exist_ok=True)
    with open(os.path.join(directory, base_name + '.pgm'), 'wb') as image:
        image.write(grid_to_pgm(width, height, data))
    yaml_path = os.path.join(directory, base_name + '.yaml')
    with open(yaml_path, 'w') as meta:
        meta.write(map_yaml_text(base_name + '.pgm', resolution_m, origin_xy))
    return yaml_path


def find_latest_posegraph(root: str) -> Optional[str]:
    """Tarihli klasorlerdeki en yeni, .data cifti de olan pose graph'i bulur.

    Args:
        root: Haritalarin ana klasoru.

    Returns:
        Uzantisiz yol (slam_toolbox'in bekledigi bicim); yoksa None.
    """
    pattern = os.path.join(os.path.expanduser(root), '*', 'map_*.posegraph')
    complete = [p for p in glob.glob(pattern) if os.path.exists(p[:-len('.posegraph')] + '.data')]
    if not complete:
        return None
    return max(complete, key=os.path.getmtime)[:-len('.posegraph')]


def yaw_from_quaternion(z: float, w: float) -> float:
    """Yalniz z ekseni etrafinda donmus bir quaternion'dan yaw'i verir.

    Args:
        z: Quaternion z bileseni.
        w: Quaternion w bileseni.

    Returns:
        Yaw [rad].
    """
    return 2.0 * math.atan2(z, w)


def pgm_to_grid(pgm: bytes) -> Tuple[int, int, list]:
    """grid_to_pgm'in urettigi ikili PGM'yi doluluk izgarasina geri cevirir.

    Args:
        pgm: P5 dosya baytlari (genislik, yukseklik, 255, ardindan piksel verisi).

    Returns:
        (genislik, yukseklik, satir sirali doluluk); 0 bos, 100 dolu, -1 bilinmiyor.
    """
    fields = pgm.split(None, 4)
    width, height = int(fields[1]), int(fields[2])
    pixels = fields[4][-width * height:]
    to_occupancy = {OCCUPIED_PIXEL: 100, FREE_PIXEL: 0}
    data = []
    for row in range(height - 1, -1, -1):
        line = pixels[row * width:(row + 1) * width]
        data.extend(to_occupancy.get(pixel, -1) for pixel in line)
    return width, height, data
