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

"""Robota bagli kolun evdev uzerinden okunmasi, isik cubugu ve titresim.

Kol cekirdekte uc aygit olarak gorunur: tuslar/cubuklar, hareket sensoru ve dokunmatik yuzey.
Hareket sensoru kol dururken de surekli veri gonderir (olculen: yaklasik 760 cerceve/s, en uzun
bosluk 8 ms); bu akisin kesilmesi Bluetooth kopmasini cekirdekten cok daha once gosterir.
"""

from dataclasses import dataclass
import glob
import os
from typing import Dict, List, Optional, Sequence, Tuple

import evdev
from evdev import ecodes, ff

LED_CHANNELS = ('red', 'green', 'blue')
RUMBLE_MAGNITUDE = 0xC000


@dataclass
class GamepadPaths:
    """Ayni kola ait aygit yollari.

    Attributes:
        pad: Tus ve cubuk aygiti, ornek /dev/input/event8.
        motion: Hareket sensoru aygiti; kolda yoksa None.
        led_dir: Isik cubugu LED'lerinin sysfs klasoru; yoksa None.
    """

    pad: str
    motion: Optional[str]
    led_dir: Optional[str]


def find_led_dir(pad_path: str, sys_dir: str = '/sys/class/input') -> Optional[str]:
    """Kolun HID aygitindaki LED klasorunu bulur.

    Args:
        pad_path: Tus ve cubuk aygitinin yolu.
        sys_dir: Giris aygitlarinin sysfs klasoru.

    Returns:
        Kirmizi, yesil ve mavi LED'lerin bulundugu klasor; yoksa None.
    """
    event_name = os.path.basename(pad_path)
    led_dir = os.path.join(os.path.realpath(os.path.join(sys_dir, event_name, 'device', 'device')),
                           'leds')
    try:
        names = os.listdir(led_dir)
    except OSError:
        return None
    has_rgb = all(any(name.endswith(':' + channel) for name in names)
                  for channel in LED_CHANNELS)
    return led_dir if has_rgb else None


def find_gamepad(device_name: str) -> Optional[GamepadPaths]:
    """Adi device_name olan kolu ve ona ait hareket sensorunu bulur.

    Aygit numarasi (event8) baglanma sirasina gore degistigi icin secim ada gore, hareket
    sensoru ise ayni Bluetooth adresine (uniq) gore yapilir. USB'de cekirdek adin onune uretici
    ekler ("Sony Interactive Entertainment Wireless Controller"), bu yuzden "<bosluk>device_name"
    ile biten ad da kabul edilir; "... Motion Sensors" ve "... Touchpad" bu sonla bitmez.

    Args:
        device_name: Kolun Bluetooth'taki cekirdek adi.

    Returns:
        Aygit yollari; kol bagli degilse None.
    """
    devices = [evdev.InputDevice(path) for path in evdev.list_devices()]
    try:
        pad = next((device for device in devices
                    if device.name == device_name or device.name.endswith(' ' + device_name)),
                   None)
        if pad is None:
            return None
        motion = next((device for device in devices
                       if device is not pad and pad.uniq and device.uniq == pad.uniq
                       and ecodes.INPUT_PROP_ACCELEROMETER in device.input_props()), None)
        return GamepadPaths(pad=pad.path, motion=motion.path if motion else None,
                            led_dir=find_led_dir(pad.path))
    finally:
        for device in devices:
            device.close()


def has_unreadable_input_devices(input_dir: str = '/dev/input') -> bool:
    """Bu surecin okuyamadigi bir giris aygiti varsa True doner.

    evdev okunamayan aygitlari listelemez; kol bagliyken bile bulunamamasinin en sik sebebi,
    sureci baslatan oturumun input grubuna eklenmeden once acilmis olmasidir.

    Args:
        input_dir: Aygit dugumlerinin klasoru.

    Returns:
        Okunamayan event aygiti var mi.
    """
    return any(not os.access(path, os.R_OK)
               for path in glob.glob(os.path.join(input_dir, 'event*')))


def normalize_axis(value: int, minimum: int, maximum: int) -> float:
    """Ham eksen degerini -1..1 araligina cevirir; orta nokta 0 olur.

    Args:
        value: Ham deger.
        minimum: Eksenin en kucuk degeri.
        maximum: Eksenin en buyuk degeri.

    Returns:
        Kirpilmis oran.
    """
    half_range = (maximum - minimum) / 2.0
    center = minimum + half_range
    return max(-1.0, min(1.0, (value - center) / half_range))


class Gamepad:
    """Acik bir kolun son tus ve eksen degerlerini, son olay zamanini ve ciktilarini tutar.

    Attributes:
        paths: Aygit yollari.
        buttons: evdev tus kodu ile 0 (birakili) veya 1 (basili).
        axes: evdev eksen kodu ile -1..1 oran; tetik birakiliyken -1 okur.
        last_event_s: Herhangi bir aygittan gelen son olayin zamani (monotonic) [s].
    """

    def __init__(self, paths: GamepadPaths, now_s: float) -> None:
        """Aygitlari acar ve baslangic eksen degerlerini okur.

        Args:
            paths: Aygit yollari.
            now_s: Su anki zaman (monotonic) [s].

        Raises:
            OSError: Aygit acilamazsa.
        """
        self.paths = paths
        self.buttons: Dict[int, int] = {}
        self.axes: Dict[int, float] = {}
        self.last_event_s = now_s
        self._color: Optional[Tuple[int, int, int]] = None
        self._rumble_ids: Dict[int, int] = {}
        self._pad = evdev.InputDevice(paths.pad)
        self._motion = evdev.InputDevice(paths.motion) if paths.motion else None
        self._ranges = {code: (info.min, info.max)
                        for code, info in self._pad.capabilities().get(ecodes.EV_ABS, [])}
        for code, (minimum, maximum) in self._ranges.items():
            self.axes[code] = normalize_axis(self._pad.absinfo(code).value, minimum, maximum)
        for code in self._pad.active_keys():
            self.buttons[code] = 1

    def poll(self, now_s: float) -> None:
        """Bekleyen tum olaylari okur, tus ve eksen degerlerini gunceller.

        Args:
            now_s: Su anki zaman (monotonic) [s].

        Raises:
            OSError: Aygit koptuysa (ornek ENODEV).
        """
        for device in (self._pad, self._motion):
            if device is None:
                continue
            events = self._read_pending(device)
            if events:
                self.last_event_s = now_s
            if device is self._pad:
                self._apply_pad_events(events)

    @staticmethod
    def _read_pending(device: evdev.InputDevice) -> List[evdev.InputEvent]:
        """Aygitta bekleyen olaylari bloklamadan okur.

        Args:
            device: Okunacak aygit.

        Returns:
            Okunan olaylar; bekleyen yoksa bos liste.
        """
        try:
            return list(device.read())
        except BlockingIOError:
            return []

    def _apply_pad_events(self, events: Sequence[evdev.InputEvent]) -> None:
        """Tus ve eksen olaylarini degerlere uygular.

        Args:
            events: Tus ve cubuk aygitindan okunan olaylar.
        """
        for event in events:
            if event.type == ecodes.EV_KEY:
                self.buttons[event.code] = 1 if event.value else 0
            elif event.type == ecodes.EV_ABS and event.code in self._ranges:
                self.axes[event.code] = normalize_axis(event.value, *self._ranges[event.code])

    def is_silent(self, now_s: float, link_timeout_s: float) -> bool:
        """Kol link_timeout_s suresince hic olay gondermediyse True doner.

        Args:
            now_s: Su anki zaman (monotonic) [s].
            link_timeout_s: Izin verilen en uzun sessizlik [s].

        Returns:
            Baglantinin koptugu varsayilmali mi.
        """
        return now_s - self.last_event_s > link_timeout_s

    def has_heartbeat(self) -> bool:
        """Surekli veri gonderen hareket sensoru bulunduysa True doner."""
        return self._motion is not None

    def set_color(self, color: Tuple[int, int, int]) -> None:
        """Isik cubugunu verilen renge ayarlar; ayni renk tekrar yazilmaz.

        Args:
            color: Kirmizi, yesil, mavi parlakliklari, 0..255.

        Raises:
            OSError: LED dosyasina yazilamazsa (ornek udev kurali yuklu degilse).
        """
        if self.paths.led_dir is None or color == self._color:
            return
        names = os.listdir(self.paths.led_dir)
        for channel, value in zip(LED_CHANNELS, color):
            name = next(name for name in names if name.endswith(':' + channel))
            with open(os.path.join(self.paths.led_dir, name, 'brightness'), 'w') as led_file:
                led_file.write(str(int(value)))
        self._color = color

    def rumble(self, duration_ms: int) -> None:
        """Kolu kisa sure titretir.

        Args:
            duration_ms: Titresim suresi [ms].

        Raises:
            OSError: Titresim gonderilemezse.
        """
        if duration_ms <= 0:
            return
        # Etki suresi yuklemede sabitlenir; her sure icin ayri etki bir kez yuklenir.
        if duration_ms not in self._rumble_ids:
            effect = ff.Effect(
                ecodes.FF_RUMBLE, -1, 0, ff.Trigger(0, 0), ff.Replay(duration_ms, 0),
                ff.EffectType(ff_rumble_effect=ff.Rumble(strong_magnitude=0,
                                                         weak_magnitude=RUMBLE_MAGNITUDE)))
            self._rumble_ids[duration_ms] = self._pad.upload_effect(effect)
        self._pad.write(ecodes.EV_FF, self._rumble_ids[duration_ms], 1)

    def close(self) -> None:
        """Aygitlari kapatir."""
        for device in (self._pad, self._motion):
            if device is not None:
                try:
                    device.close()
                except OSError:
                    pass
