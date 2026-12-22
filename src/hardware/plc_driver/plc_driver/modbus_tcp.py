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

"""Minimal Modbus TCP istemcisi: bobin yazma (5), register yazma (6) ve okuma (3).

pymodbus kurulu olmadigi icin ve ihtiyac yalniz bobin ile tek register yazmak ve okumak oldugu
icin kendi istemcimiz var; cerceve bicimi Modbus Application Protocol 1.1b3 Bolum 6.3, 6.5 ve
6.6'dandir.
"""

import socket
import struct
from typing import Optional

PROTOCOL_ID = 0
WRITE_SINGLE_COIL = 0x05
READ_HOLDING_REGISTERS = 0x03
WRITE_SINGLE_REGISTER = 0x06
EXCEPTION_FLAG = 0x80
COIL_ON = 0xFF00
COIL_OFF = 0x0000
MBAP_SIZE = 7
LENGTH_FIELD_OFFSET = 4
MAX_PDU_SIZE = 253
REQUEST_FORMAT = '>HHHBBHH'
MAX_REGISTER_VALUE = 0xFFFF
READ_RESPONSE_BYTE_COUNT = 2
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


def _raise_if_exception(function_code: int, response: bytes) -> None:
    """Cevap bir Modbus istisnasiysa ModbusError atar.

    Args:
        function_code: Gonderilen islev kodu.
        response: Gelen cerceve.

    Raises:
        ModbusError: Cevabin islev kodu istisna bayragini tasiyorsa.
    """
    if len(response) > MBAP_SIZE and response[MBAP_SIZE] == function_code | EXCEPTION_FLAG:
        code = response[MBAP_SIZE + 1] if len(response) > MBAP_SIZE + 1 else -1
        raise ModbusError(f'PLC istisna kodu {code} dondurdu')


def check_write_coil_response(request: bytes, response: bytes) -> None:
    """Cevabin istegin aynen yansimasi olup olmadigini denetler.

    Args:
        request: Gonderilen cerceve.
        response: Gelen cerceve.

    Raises:
        ModbusError: PLC istisna dondurduyse ya da cevap istekle ayni degilse.
    """
    _raise_if_exception(WRITE_SINGLE_COIL, response)
    if response != request:
        raise ModbusError(f'beklenmeyen cevap: {response.hex()}')


def build_write_register_request(transaction_id: int, unit_id: int, address: int,
                                 value: int) -> bytes:
    """Write Single Register istek cercevesini kurar.

    Args:
        transaction_id: Cevapla eslesme icin islem numarasi (0..65535).
        unit_id: Modbus birim (slave) numarasi.
        address: Register adresi (0 tabanli).
        value: Yazilacak 16 bit deger (0..65535).

    Returns:
        12 baytlik cerceve.

    Raises:
        ValueError: Deger 16 bite sigmiyorsa.
    """
    if not 0 <= value <= MAX_REGISTER_VALUE:
        raise ValueError(f'register degeri 0..65535 olmali: {value}')
    return struct.pack(REQUEST_FORMAT, transaction_id, PROTOCOL_ID, REQUEST_LENGTH_FIELD,
                       unit_id, WRITE_SINGLE_REGISTER, address, value)


def check_write_register_response(request: bytes, response: bytes) -> None:
    """Write Single Register cevabinin istegin yansimasi olup olmadigini denetler.

    Args:
        request: Gonderilen cerceve.
        response: Gelen cerceve.

    Raises:
        ModbusError: PLC istisna dondurduyse ya da cevap istekle ayni degilse.
    """
    _raise_if_exception(WRITE_SINGLE_REGISTER, response)
    if response != request:
        raise ModbusError(f'beklenmeyen cevap: {response.hex()}')


def build_read_register_request(transaction_id: int, unit_id: int, address: int) -> bytes:
    """Tek register okuyan Read Holding Registers istek cercevesini kurar.

    Args:
        transaction_id: Cevapla eslesme icin islem numarasi (0..65535).
        unit_id: Modbus birim (slave) numarasi.
        address: Register adresi (0 tabanli).

    Returns:
        12 baytlik cerceve.
    """
    return struct.pack(REQUEST_FORMAT, transaction_id, PROTOCOL_ID, REQUEST_LENGTH_FIELD,
                       unit_id, READ_HOLDING_REGISTERS, address, 1)


def parse_read_register_response(request: bytes, response: bytes) -> int:
    """Read Holding Registers cevabindan tek register degerini cikarir.

    Args:
        request: Gonderilen cerceve.
        response: Gelen cerceve.

    Returns:
        Register degeri.

    Raises:
        ModbusError: PLC istisna dondurduysa, islem numarasi uymuyorsa ya da cevap bozuksa.
    """
    _raise_if_exception(READ_HOLDING_REGISTERS, response)
    expected_length = MBAP_SIZE + 2 + READ_RESPONSE_BYTE_COUNT
    if (len(response) != expected_length or response[:2] != request[:2]
            or response[MBAP_SIZE] != READ_HOLDING_REGISTERS
            or response[MBAP_SIZE + 1] != READ_RESPONSE_BYTE_COUNT):
        raise ModbusError(f'beklenmeyen cevap: {response.hex()}')
    return struct.unpack_from('>H', response, MBAP_SIZE + 2)[0]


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
        request = build_write_coil_request(self._next_transaction(), self.unit_id, address, value)
        self._exchange(request, check_write_coil_response)

    def write_register(self, address: int, value: int) -> None:
        """Tek holding register yazar ve PLC'nin yansitmasini dogrular.

        Args:
            address: Register adresi (0 tabanli).
            value: Yazilacak 16 bit deger.

        Raises:
            ModbusError: Baglanti yoksa ya da cevap gecersizse.
            OSError: Soket hatasi veya zaman asimi olursa.
            ValueError: Deger 16 bite sigmiyorsa.
        """
        request = build_write_register_request(
            self._next_transaction(), self.unit_id, address, value)
        self._exchange(request, check_write_register_response)

    def read_holding_register(self, address: int) -> int:
        """Tek holding register okur.

        Args:
            address: Register adresi (0 tabanli).

        Returns:
            Register degeri.

        Raises:
            ModbusError: Baglanti yoksa ya da cevap gecersizse.
            OSError: Soket hatasi veya zaman asimi olursa.
        """
        request = build_read_register_request(self._next_transaction(), self.unit_id, address)
        return self._exchange(request, parse_read_register_response)

    def _next_transaction(self) -> int:
        """Bir sonraki islem numarasini uretir.

        Returns:
            0..65535 arasi islem numarasi.
        """
        self.transaction_id = (self.transaction_id + 1) % (MAX_TRANSACTION_ID + 1)
        return self.transaction_id

    def _exchange(self, request: bytes, handle_response):
        """Istegi gonderir, cevabi okur ve cevap islemcisine verir; hata olursa baglantiyi kapatir.

        Args:
            request: Gonderilecek cerceve.
            handle_response: (istek, cevap) alip sonucu donduren ve gecersiz cevapta
                ModbusError atan islev.

        Returns:
            handle_response'un dondurdugu deger.

        Raises:
            ModbusError: Baglanti yoksa ya da cevap gecersizse.
            OSError: Soket hatasi veya zaman asimi olursa.
        """
        if self.sock is None:
            raise ModbusError('PLC baglantisi yok')
        try:
            self.sock.sendall(request)
            return handle_response(request, receive_frame(self.sock))
        except OSError:
            self.close()
            raise
