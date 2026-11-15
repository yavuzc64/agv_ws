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

"""map_server bicimindeki harita YAML + PGM ciftini okuma ve yazma.

Editor tum haritalari negate 0 ile tutar: piksel 0 dolu, 254 bos, 205 bilinmeyen
(map_saver'in trinary degerleri). negate 1 olan kaynak haritalar ice aktarilirken
pikselleri ters cevrilir; boylece arayuz tek bir anlamla calisir.
"""

from dataclasses import dataclass, field
import os
from pathlib import Path
import tempfile

from map_editor.core.pgm import encode_pgm, GrayImage, read_pgm
import yaml

OCCUPIED_VALUE = 0
FREE_VALUE = 254
UNKNOWN_VALUE = 205
MAP_IMAGE_NAME = 'map.pgm'
MAP_YAML_NAME = 'map.yaml'
DEFAULT_OCCUPIED_THRESH = 0.65
DEFAULT_FREE_THRESH = 0.196


class MapFileError(ValueError):
    """Harita YAML'i veya goruntusu okunamadiginda atilir."""


@dataclass
class MapMeta:
    """map_server YAML alanlari (goruntu yolu haric).

    Attributes:
        resolution_m: Hucre kenari [m/hucre].
        origin: Sol alt hucrenin map cercevesindeki pozu [x m, y m, yaw rad].
        mode: map_server yorumlama kipi (trinary, scale, raw).
        occupied_thresh: Bu olasiligin ustu dolu sayilir.
        free_thresh: Bu olasiligin alti bos sayilir.
    """

    resolution_m: float
    origin: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    mode: str = 'trinary'
    occupied_thresh: float = DEFAULT_OCCUPIED_THRESH
    free_thresh: float = DEFAULT_FREE_THRESH

    def to_dict(self) -> dict:
        """JSON ve YAML icin sozluge cevirir.

        Returns:
            Alan adlari map_server YAML anahtarlariyla ayni olan sozluk.
        """
        return {
            'resolution': self.resolution_m,
            'origin': list(self.origin),
            'mode': self.mode,
            'occupied_thresh': self.occupied_thresh,
            'free_thresh': self.free_thresh,
        }


LABEL_OCCUPIED = 0
LABEL_FREE = 1
LABEL_UNKNOWN = 2


def trinary_labels(pixels: bytes, meta: MapMeta) -> bytes:
    """Pikselleri map_server trinary mantigiyla dolu (0), bos (1) veya bilinmeyen (2) yapar.

    Editor negate 0 ile calisir: p = (255 - v) / 255; p > occupied_thresh dolu,
    p < free_thresh bos.
    Tarayicidaki web/js/filters/labels.mjs ile ayni olmalidir. Jazzy nav2_map_server ile
    256 degerin tamami karsilastirildi (2026-11-15), fark yok.

    Args:
        pixels: negate 0 bicimindeki piksel degerleri.
        meta: Harita esikleri.

    Returns:
        Piksel basina bir etiket baytli dizi.
    """
    table = bytearray(256)
    for value in range(256):
        probability = (255 - value) / 255
        if probability > meta.occupied_thresh:
            table[value] = LABEL_OCCUPIED
        elif probability < meta.free_thresh:
            table[value] = LABEL_FREE
        else:
            table[value] = LABEL_UNKNOWN
    return pixels.translate(bytes(table))


def write_atomic(path: Path, content: bytes) -> None:
    """Dosyayi once gecici adla yazip sonra yerine tasir.

    Yarida kesilen bir yazma eski dosyayi bozmasin diye kullanilir.

    Args:
        path: Hedef dosya.
        content: Yazilacak icerik.
    """
    path = Path(path)
    descriptor, temp_name = tempfile.mkstemp(dir=path.parent, prefix='.tmp-')
    try:
        with os.fdopen(descriptor, 'wb') as handle:
            handle.write(content)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temp_name, path)
    except BaseException:
        Path(temp_name).unlink(missing_ok=True)
        raise


def write_yaml_atomic(path: Path, data: dict) -> None:
    """Sozlugu YAML olarak atomik yazar.

    Args:
        path: Hedef dosya.
        data: Yazilacak veri.
    """
    text = yaml.safe_dump(data, sort_keys=False, allow_unicode=True)
    write_atomic(path, text.encode('utf-8'))


def _parse_meta(raw: dict) -> MapMeta:
    """YAML sozlugunden MapMeta uretir ve alanlari denetler.

    Args:
        raw: map_server YAML icerigi.

    Returns:
        Dogrulanmis metadata.
    """
    try:
        resolution_m = float(raw['resolution'])
        origin = [float(value) for value in raw.get('origin', [0.0, 0.0, 0.0])]
    except (KeyError, TypeError, ValueError) as error:
        raise MapFileError('resolution veya origin okunamadi') from error
    if resolution_m <= 0.0 or len(origin) != 3:
        raise MapFileError('resolution pozitif, origin uc elemanli olmali')
    return MapMeta(
        resolution_m=resolution_m,
        origin=origin,
        mode=str(raw.get('mode', 'trinary')),
        occupied_thresh=float(raw.get('occupied_thresh', DEFAULT_OCCUPIED_THRESH)),
        free_thresh=float(raw.get('free_thresh', DEFAULT_FREE_THRESH)),
    )


def load_map(yaml_path: Path) -> tuple[MapMeta, GrayImage]:
    """map_server YAML'ini ve isaret ettigi PGM'i okur.

    Args:
        yaml_path: Harita YAML dosyasi; goruntu yolu buna gore cozulur.

    Returns:
        Metadata ve negate 0 bicimine getirilmis goruntu.

    Raises:
        MapFileError: YAML veya goruntu okunamazsa.
    """
    yaml_path = Path(yaml_path)
    try:
        raw = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError) as error:
        raise MapFileError('YAML okunamadi: %s' % yaml_path) from error
    if not isinstance(raw, dict) or 'image' not in raw:
        raise MapFileError('YAML image alani yok: %s' % yaml_path)
    meta = _parse_meta(raw)
    image_path = yaml_path.parent / str(raw['image'])
    if image_path.suffix.lower() != '.pgm':
        raise MapFileError('yalnizca PGM goruntu destekleniyor: %s' % image_path.name)
    try:
        image = read_pgm(image_path)
    except (OSError, ValueError) as error:
        raise MapFileError('goruntu okunamadi: %s' % image_path) from error
    if int(raw.get('negate', 0)):
        image = GrayImage(image.width, image.height, bytes(255 - v for v in image.pixels))
    return meta, image


def save_map(directory: Path, meta: MapMeta, image: GrayImage, stem: str = 'map') -> Path:
    """Haritayi klasore <stem>.pgm + <stem>.yaml olarak atomik yazar.

    Args:
        directory: Var olan hedef klasor.
        meta: Harita metadatasi.
        image: negate 0 bicimindeki goruntu.
        stem: Dosya adi koku; bolge maskeleri katman kimligini kullanir.

    Returns:
        Yazilan YAML dosyasinin yolu.
    """
    directory = Path(directory)
    image_name = stem + '.pgm'
    write_atomic(directory / image_name, encode_pgm(image))
    yaml_data = {'image': image_name, **meta.to_dict(), 'negate': 0}
    yaml_path = directory / (stem + '.yaml')
    write_yaml_atomic(yaml_path, yaml_data)
    return yaml_path
