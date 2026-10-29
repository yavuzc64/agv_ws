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

"""Kol aygiti yardimcilarinin testleri: LED klasoru bulma (sahte sysfs ile)."""

import os
from pathlib import Path

from gamepad_udp_sender.gamepad_device import find_led_dir, has_unreadable_input_devices


def make_fake_sysfs(tmp_path: Path, led_names: list) -> str:
    """event8 -> HID aygiti -> leds/ yapisini sahte sysfs olarak kurar."""
    hid_dir = tmp_path / 'devices' / '0005:054C:09CC.0002'
    input_dir = hid_dir / 'input' / 'input10'
    (input_dir / 'event8').mkdir(parents=True)
    for name in led_names:
        (hid_dir / 'leds' / name).mkdir(parents=True)
    sys_dir = tmp_path / 'class_input'
    (sys_dir / 'event8').mkdir(parents=True)
    (sys_dir / 'event8' / 'device').symlink_to(input_dir)
    (input_dir / 'device').symlink_to(hid_dir)
    return str(sys_dir)


def test_led_dir_found_next_to_hid_device(tmp_path: Path) -> None:
    """Kirmizi, yesil ve mavi LED'i olan HID aygitinin leds klasoru bulunur."""
    sys_dir = make_fake_sysfs(
        tmp_path, ['input10:red', 'input10:green', 'input10:blue', 'input10:global'])
    led_dir = find_led_dir('/dev/input/event8', sys_dir)
    assert led_dir is not None
    assert led_dir.endswith('0005:054C:09CC.0002/leds')


def test_led_dir_missing_without_full_rgb(tmp_path: Path) -> None:
    """Uc renk kanalindan biri eksikse ya da aygit yoksa None doner."""
    sys_dir = make_fake_sysfs(tmp_path, ['input10:red', 'input10:green'])
    assert find_led_dir('/dev/input/event8', sys_dir) is None
    assert find_led_dir('/dev/input/event99', sys_dir) is None


def test_unreadable_input_device_is_reported(tmp_path: Path) -> None:
    """Okunamayan event aygiti fark edilir; okunabilenler sorun sayilmaz."""
    (tmp_path / 'event0').write_bytes(b'')
    assert not has_unreadable_input_devices(str(tmp_path))
    locked = tmp_path / 'event1'
    locked.write_bytes(b'')
    os.chmod(locked, 0)
    assert has_unreadable_input_devices(str(tmp_path)) == (os.geteuid() != 0)
