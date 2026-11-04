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

"""Minimal Modbus TCP istemcisi: yalnizca Write Single Coil (islev kodu 5).

pymodbus kurulu olmadigi icin ve tek ihtiyac bobin yazmak oldugu icin kendi istemcimiz var;
cerceve bicimi Modbus Application Protocol 1.1b3 Bolum 6.5'tendir.
"""

import socket
import struct
from typing import Optional

PROTOCOL_ID = 0
WRITE_SINGLE_COIL = 0x05
EXCEPTION_FLAG = 0x80
COIL_ON = 0xFF00
COIL_OFF = 0x0000
MBAP_SIZE = 7
LENGTH_FIELD_OFFSET = 4
MAX_PDU_SIZE = 253
REQUEST_FORMAT = '>HHHBBHH'
REQUEST_LENGTH_FIELD = 6
MAX_TRANSACTION_ID = 0xFFFF


class ModbusError(OSError):
    """PLC'den gelen hata ya da bozuk cevap; baglanti hatalariyla ayni sekilde ele alinir."""


def build_write_coil_request(transaction_id: int, unit_id: int, address: int,
                             value: bool) -> bytes:
    """Write Single Coil istek cercevesini kurar.

    Args:
        transaction_id: Cevapla eslesme icin islem numarasi (0..65535).
        unit_id: Modbus birim (slave) numarasi.
        address: Bobin adresi (0 tabanli).
        value: Yazilacak durum.

    Returns:
        MBAP basligi ve PDU'dan olusan 12 baytlik cerceve.
    """
    return struct.pack(REQUEST_FORMAT, transaction_id, PROTOCOL_ID, REQUEST_LENGTH_FIELD,
                       unit_id, WRITE_SINGLE_COIL, address, COIL_ON if value else COIL_OFF)


def check_write_coil_response(request: bytes, response: bytes) -> None:
    """Cevabin istegin aynen yansimasi olup olmadigini denetler.

    Args:
        request: Gonderilen cerceve.
        response: Gelen cerceve.

    Raises:
        ModbusError: PLC istisna dondurduyse ya da cevap istekle ayni degilse.
    """
    if len(response) > MBAP_SIZE and response[MBAP_SIZE] == WRITE_SINGLE_COIL | EXCEPTION_FLAG:
        code = response[MBAP_SIZE + 1] if len(response) > MBAP_SIZE + 1 else -1
        raise ModbusError(f'PLC istisna kodu {code} dondurdu')
    if response != request:
        raise ModbusError(f'beklenmeyen cevap: {response.hex()}')


def receive_exactly(sock: socket.socket, size: int) -> bytes:
    """Soketten tam olarak istenen sayida bayt okur.

    Args:
        sock: Acik soket.
        size: Okunacak bayt sayisi.

    Returns:
        Okunan baytlar.

    Raises:
        ModbusError: Karsi taraf baglantiyi kapattiysa.
    """
    data = b''
    while len(data) < size:
        chunk = sock.recv(size - len(data))
        if not chunk:
            raise ModbusError('PLC baglantiyi kapatti')
        data += chunk
    return data


def receive_frame(sock: socket.socket) -> bytes:
    """MBAP basligindaki uzunluga gore bir cevap cercevesinin tamamini okur.

    Args:
        sock: Acik soket.

    Returns:
        Baslik ve PDU'nun birlesimi.

    Raises:
        ModbusError: Uzunluk alani gecersizse ya da baglanti kapandiysa.
    """
    header = receive_exactly(sock, MBAP_SIZE)
    (length,) = struct.unpack_from('>H', header, LENGTH_FIELD_OFFSET)
    pdu_size = length - 1
    if not 1 <= pdu_size <= MAX_PDU_SIZE:
        raise ModbusError(f'gecersiz uzunluk alani: {length}')
    return header + receive_exactly(sock, pdu_size)


class ModbusTcpClient:
    """Tek baglantili, eszamanli olmayan Modbus TCP istemcisi.

    Hata durumunda baglantiyi kendisi kapatir; yeniden baglanmak cagiranin isidir.
    """

    def __init__(self, host: str, port: int, unit_id: int, timeout_s: float) -> None:
        """Istemciyi hazirlar; baglanti connect() ile kurulur.

        Args:
            host: PLC adresi.
            port: TCP portu.
            unit_id: Modbus birim numarasi.
            timeout_s: Baglanti ve cevap bekleme suresi [s].
        """
        self.host = host
        self.port = port
        self.unit_id = unit_id
        self.timeout_s = timeout_s
        self.sock: Optional[socket.socket] = None
        self.transaction_id = 0

    @property
    def is_connected(self) -> bool:
        """Baglanti acik mi."""
        return self.sock is not None

    def connect(self) -> None:
        """Baglantiyi PLC'ye kurar.

        Raises:
            OSError: Baglanti kurulamazsa.
        """
        sock = socket.create_connection((self.host, self.port), timeout=self.timeout_s)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock = sock

    def close(self) -> None:
        """Baglantiyi kapatir; kapali ise bir sey yapmaz."""
        if self.sock is not None:
            self.sock.close()
            self.sock = None

    def write_coil(self, address: int, value: bool) -> None:
        """Tek bobin yazar ve PLC'nin yansitmasini dogrular.

        Args:
            address: Bobin adresi (0 tabanli).
            value: Yazilacak durum.

        Raises:
            ModbusError: Baglanti yoksa ya da cevap gecersizse.
            OSError: Soket hatasi veya zaman asimi olursa.
        """
        if self.sock is None:
            raise ModbusError('PLC baglantisi yok')
        self.transaction_id = (self.transaction_id + 1) % (MAX_TRANSACTION_ID + 1)
        request = build_write_coil_request(self.transaction_id, self.unit_id, address, value)
        try:
            self.sock.sendall(request)
            check_write_coil_response(request, receive_frame(self.sock))
        except OSError:
            self.close()
            raise
