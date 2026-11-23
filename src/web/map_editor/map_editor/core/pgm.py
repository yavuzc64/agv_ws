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

"""PGM (P5 ikili, P2 metin) gri tonlu goruntu okuma ve yazma.

map_server ve slam_toolbox haritayi 8 bit PGM olarak kaydeder; bu modul yalnizca
bu bicimi destekler, bu sayede sunucu tarafinda goruntu kutuphanesi gerekmez.
"""

from dataclasses import dataclass
from pathlib import Path

MAX_SUPPORTED_MAXVAL = 255


class PgmError(ValueError):
    """PGM dosyasi okunamadiginda veya desteklenmediginde atilir."""


@dataclass
class GrayImage:
    """Satir satir, ust satirdan baslayan 8 bit gri tonlu goruntu.

    Attributes:
        width: Sutun sayisi [hucre].
        height: Satir sayisi [hucre].
        pixels: width * height uzunlugunda piksel degerleri (0-255).
    """

    width: int
    height: int
    pixels: bytes

    def __post_init__(self) -> None:
        """Boyut ile piksel sayisinin tutarliligini denetler."""
        if self.width <= 0 or self.height <= 0:
            raise PgmError('goruntu boyutu pozitif olmali')
        if len(self.pixels) != self.width * self.height:
            raise PgmError('piksel sayisi boyutla uyusmuyor')


def _read_header_tokens(data: bytes, count: int) -> tuple[list[bytes], int]:
    """Baslik alanindan yorumlari atlayarak istenen sayida belirteci okur.

    Args:
        data: Dosyanin tamami.
        count: Okunacak belirtec sayisi (sihirli sayi dahil).

    Returns:
        Belirtecler ve son belirtecten sonraki tek bosluk karakterinin ardindaki konum.
    """
    tokens: list[bytes] = []
    position = 0
    while len(tokens) < count:
        if position >= len(data):
            raise PgmError('baslik eksik')
        char = data[position:position + 1]
        if char == b'#':
            end = data.find(b'\n', position)
            position = len(data) if end < 0 else end + 1
        elif char.isspace():
            position += 1
        else:
            start = position
            while position < len(data) and not data[position:position + 1].isspace():
                position += 1
            tokens.append(data[start:position])
    # Standarda gore son baslik belirtecinden sonra tam olarak bir bosluk gelir.
    return tokens, position + 1


def parse_pgm(data: bytes) -> GrayImage:
    """Bellekteki PGM verisini cozer.

    Args:
        data: P5 veya P2 PGM dosya icerigi.

    Returns:
        Cozulmus goruntu.

    Raises:
        PgmError: Bicim taninmazsa veya 8 bitten derin ise.
    """
    tokens, body_start = _read_header_tokens(data, 4)
    magic = tokens[0]
    if magic not in (b'P5', b'P2'):
        raise PgmError('yalnizca P5 ve P2 PGM destekleniyor')
    try:
        width, height, maxval = (int(token) for token in tokens[1:4])
    except ValueError as error:
        raise PgmError('baslik sayilari okunamadi') from error
    if maxval <= 0 or maxval > MAX_SUPPORTED_MAXVAL:
        raise PgmError('yalnizca 8 bit PGM destekleniyor')
    count = width * height
    if magic == b'P5':
        pixels = data[body_start:body_start + count]
    else:
        pixels = bytes(int(value) for value in data[body_start - 1:].split()[:count])
    if len(pixels) != count:
        raise PgmError('piksel verisi eksik')
    if maxval != MAX_SUPPORTED_MAXVAL:
        pixels = bytes(value * MAX_SUPPORTED_MAXVAL // maxval for value in pixels)
    return GrayImage(width, height, pixels)


def read_pgm(path: Path) -> GrayImage:
    """PGM dosyasini okur.

    Args:
        path: Dosya yolu.

    Returns:
        Cozulmus goruntu.
    """
    return parse_pgm(Path(path).read_bytes())


def encode_pgm(image: GrayImage) -> bytes:
    """Goruntuyu map_server'in okudugu P5 PGM bicimine cevirir.

    Args:
        image: Yazilacak goruntu.

    Returns:
        Dosya icerigi.
    """
    header = b'P5\n%d %d\n%d\n' % (image.width, image.height, MAX_SUPPORTED_MAXVAL)
    return header + image.pixels
