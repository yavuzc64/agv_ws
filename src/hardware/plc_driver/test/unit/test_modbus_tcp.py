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

"""modbus_tcp birim testleri; yerel bir sahte Modbus sunucusu kullanir."""

import socket
import threading
from typing import Dict, Iterator, List, Tuple

from plc_driver.modbus_tcp import (
    build_write_coil_request, check_write_coil_response, ModbusError, ModbusTcpClient,
    receive_exactly)
import pytest

REQUEST_SIZE = 12


class FakePlc:
    """Bobin yazimlarini kaydeden ve istege gore hata donduren tek istemcilik sunucu."""

    def __init__(self, exception_code: int = 0, drop_after_request: bool = False) -> None:
        """Dinlemeyi baslatir.

        Args:
            exception_code: 0'dan buyukse her istege bu istisna koduyla cevap verir.
            drop_after_request: True ise cevap vermeden baglantiyi kapatir.
        """
        self.exception_code = exception_code
        self.drop_after_request = drop_after_request
        self.coils: Dict[int, bool] = {}
        self.units: List[int] = []
        self.server = socket.socket()
        self.server.bind(('127.0.0.1', 0))
        self.server.listen(1)
        self.port = self.server.getsockname()[1]
        self.thread = threading.Thread(target=self.serve, daemon=True)
        self.thread.start()

    def serve(self) -> None:
        """Gelen istekleri kapanana kadar cevaplar."""
        connection, _ = self.server.accept()
        with connection:
            while True:
                try:
                    request = receive_exactly(connection, REQUEST_SIZE)
                except OSError:
                    return
                if self.drop_after_request:
                    return
                self.units.append(request[6])
                address = int.from_bytes(request[8:10], 'big')
                self.coils[address] = request[10] == 0xFF
                if self.exception_code:
                    connection.sendall(request[:4] + b'\x00\x03' + request[6:7]
                                       + bytes([0x85, self.exception_code]))
                else:
                    connection.sendall(request)

    def close(self) -> None:
        """Sunucu soketini kapatir."""
        self.server.close()


@pytest.fixture
def plc() -> Iterator[FakePlc]:
    """Sahte PLC baslatir ve test sonunda kapatir."""
    fake = FakePlc()
    yield fake
    fake.close()


def make_client(plc: FakePlc) -> ModbusTcpClient:
    """Sahte PLC'ye bagli istemci olusturur.

    Args:
        plc: Sahte sunucu.

    Returns:
        Baglanmis istemci.
    """
    client = ModbusTcpClient('127.0.0.1', plc.port, unit_id=7, timeout_s=1.0)
    client.connect()
    return client


def test_build_request_matches_modbus_spec() -> None:
    """Bobin 4'u acan istek, belgedeki 12 baytlik cerceveyle birebir aynidir."""
    frame = build_write_coil_request(1, 1, 4, True)
    assert frame == bytes.fromhex('000100000006' '01' '05' '0004' 'ff00')
    assert build_write_coil_request(258, 1, 4, False)[:2] == b'\x01\x02'
    assert build_write_coil_request(1, 1, 4, False)[-2:] == b'\x00\x00'


def test_check_response_rejects_exception_and_mismatch() -> None:
    """Istisna cevabi ve farkli yansima ModbusError verir."""
    request = build_write_coil_request(1, 1, 0, True)
    check_write_coil_response(request, request)
    with pytest.raises(ModbusError, match='istisna kodu 2'):
        check_write_coil_response(request, request[:7] + bytes([0x85, 2]))
    with pytest.raises(ModbusError):
        check_write_coil_response(request, build_write_coil_request(1, 1, 0, False))


def test_write_coil_reaches_server(plc: FakePlc) -> None:
    """Yazilan bobinler sunucuda dogru adres, deger ve birim numarasiyla gorunur."""
    client = make_client(plc)
    client.write_coil(0, True)
    client.write_coil(1, False)
    client.write_coil(4, True)
    client.close()
    assert plc.coils == {0: True, 1: False, 4: True}
    assert set(plc.units) == {7}


def test_exception_response_raises_and_closes() -> None:
    """PLC istisna dondururse ModbusError atilir ve baglanti kapanir."""
    plc = FakePlc(exception_code=2)
    client = make_client(plc)
    with pytest.raises(ModbusError):
        client.write_coil(0, True)
    assert not client.is_connected
    plc.close()


def test_dropped_connection_raises_and_closes() -> None:
    """Cevapsiz kapanan baglanti OSError verir ve istemci bagli gorunmez."""
    plc = FakePlc(drop_after_request=True)
    client = make_client(plc)
    with pytest.raises(OSError):
        client.write_coil(0, True)
    assert not client.is_connected
    plc.close()


def test_write_without_connection_raises() -> None:
    """Baglanmadan yazmak ModbusError verir."""
    client = ModbusTcpClient('127.0.0.1', 1, unit_id=1, timeout_s=0.1)
    with pytest.raises(ModbusError):
        client.write_coil(0, True)


def test_connect_refused_raises_oserror() -> None:
    """Dinlenmeyen porta baglanmak OSError verir."""
    probe = socket.socket()
    probe.bind(('127.0.0.1', 0))
    port: Tuple[str, int] = probe.getsockname()[1]
    probe.close()
    client = ModbusTcpClient('127.0.0.1', port, unit_id=1, timeout_s=0.2)
    with pytest.raises(OSError):
        client.connect()
