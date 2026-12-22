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

"""Alan modu esleme mantigini sahte istemciyle denetler (ROS dugumu acilir, ag kullanilmaz)."""

import os
from typing import Iterator, List, Tuple

from plc_driver.modbus_tcp import ModbusError
from plc_driver.plc_node import PlcNode
import pytest
import rclpy
from std_msgs.msg import String


class FakeClient:
    """Register yazimlarini kaydeden, istege gore hata veren ya da yanlis okuyan istemci."""

    def __init__(self) -> None:
        """Bagli ve bos bir istemci olusturur."""
        self.is_connected = True
        self.register = 0
        self.writes: List[int] = []
        self.fail = False
        self.read_offset = 0

    def write_register(self, address: int, value: int) -> None:
        """Degeri kaydeder; fail ise ModbusError atar."""
        if self.fail:
            raise ModbusError('istisna')
        self.writes.append(value)
        self.register = value

    def read_holding_register(self, address: int) -> int:
        """Kayitli degeri (read_offset ile bozulmus olabilir) dondurur."""
        return self.register + self.read_offset


@pytest.fixture
def node() -> Iterator[Tuple[PlcNode, FakeClient]]:
    """Sahte istemcili dugum; gecis suresi 0, localhost ve ayri domain."""
    os.environ['ROS_DOMAIN_ID'] = '94'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init()
    plc = PlcNode()
    plc.field_switch_s = 0.0
    fake = FakeClient()
    plc.client = fake
    yield plc, fake
    plc.destroy_node()
    rclpy.shutdown()


def request(plc: PlcNode, mode: str) -> None:
    """Moda gecis istegi gonderir."""
    plc.on_field_mode(String(data=mode))


def test_mode_is_written_once_and_confirmed(node: Tuple[PlcNode, FakeClient]) -> None:
    """Istenen mod yalniz degisince yazilir; geri okuma tutunca onayli durum olur."""
    plc, fake = node
    plc._sync_field_mode()
    assert fake.writes == [0] and plc.field_state == 'normal'
    plc._sync_field_mode()
    assert fake.writes == [0]
    request(plc, 'wide')
    plc._sync_field_mode()
    assert fake.writes == [0, 1] and plc.field_state == 'wide'


def test_readback_mismatch_is_fault(node: Tuple[PlcNode, FakeClient]) -> None:
    """Geri okuma yazilandan farkliysa durum fault olur, uyumlanirsa duzelir."""
    plc, fake = node
    request(plc, 'pivot')
    fake.read_offset = 5
    plc._sync_field_mode()
    assert plc.field_state.startswith('fault:geri okuma')
    fake.read_offset = 0
    plc._sync_field_mode()
    assert plc.field_state == 'pivot'


def test_write_failure_is_fault_and_retried(node: Tuple[PlcNode, FakeClient]) -> None:
    """Yazim hatasi fault verir; hata gidince mod yeniden yazilir."""
    plc, fake = node
    fake.fail = True
    plc._sync_field_mode()
    assert plc.field_state.startswith('fault:')
    fake.fail = False
    plc._sync_field_mode()
    assert plc.field_state == 'normal' and fake.writes == [0]


def test_unknown_mode_is_ignored(node: Tuple[PlcNode, FakeClient]) -> None:
    """Taninmayan mod istegi eski istegi bozmaz."""
    plc, _ = node
    request(plc, 'turbo')
    assert plc.field_requested == 'normal'


def test_pivot_without_refresh_returns_to_normal(node: Tuple[PlcNode, FakeClient]) -> None:
    """Yenilenmeyen pivot istegi zaman asiminda normale doner; yenilenen donmez."""
    plc, _ = node
    request(plc, 'pivot')
    plc._watch_pivot_refresh()
    assert plc.field_requested == 'pivot'
    plc.last_pivot_request_s -= plc.pivot_timeout_s + 1.0
    plc._watch_pivot_refresh()
    assert plc.field_requested == 'normal'
