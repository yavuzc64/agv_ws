#!/usr/bin/env python3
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

r"""Hokuyo alan modu adim adim saha testi: PLC register'i, lidarin alani, sizin gozleminiz.

Her adimda register PLC'ye yazilir, lidarin durumu okunur ve arac SIZIN saha sonucunuzu bekler.

Kosullar: agv_manager (autonomy) ve urg_node KAPALI olmali; lidar surucu acikken durum sorusuna
yanit vermiyor. Motor gucu icin manual_drive.launch.py acik kalabilir. Arac motor komutu gondermez.

    source ~/agv_ws/install/setup.bash
    python3 ~/agv_ws/scripts/hokuyo_field_check.py
    python3 ~/agv_ws/scripts/hokuyo_field_check.py --adimlar 2,0,1,0

Her adimda yazilacak sonuc: kesme mesafesi [cm, govdenin on kenarindan], kesmediyse "yok", baska
bir not da olabilir. Ham lidar yanitlari ~/.ros/hokuyo_field_check_<zaman>.jsonl dosyasina yazilir.

Lidar sorulari: AR00 (guncel durum) ve DL00 (durdurma kaydi); ikisi de yalniz okur. Alan hanesinin
konumu (AREA_FIELD) cozum belgesinden degil gozlemden tahmindir; testte dogrulanir.
"""

import argparse
import json
from pathlib import Path
import socket
import sys
import time

from plc_driver.modbus_tcp import ModbusTcpClient
import yaml

WORKSPACE = Path(__file__).resolve().parent.parent
LABELS = {'pivot': 'KAPALI', 'normal': 'NORMAL', 'wide': 'GENIS'}
DEFAULT_STEPS = '0,1,2,0,1,0'           # normale hem genisten hem pivottan donus denenir
BLOCKING = ('manager_node', 'urg_node_driver')
SWITCH_WAIT_S = 1.5                     # Hokuyo gecisi 1 s (kullanici)
LIDAR_TIMEOUT_S = 3.0
STX, ETX = b'\x02', b'\x03'
AR00_FRAME = '000EAR00A012'             # cerceveler urg_node kutuphanesindekiyle ayni
DL00_FRAME = '000EDL005BCB'
AREA_FIELD = slice(11, 13)              # AR00 yanitinda alan oldugu tahmin edilen iki hane
HEADER_LENGTH = 38                      # bundan sonrasi zaman damgasi ve olcum verisi


def load_config() -> tuple:
    """PLC ve lidar ayarlarini calisma alanindaki yapilandirmadan okur.

    Returns:
        (plc_driver parametreleri, urg_node parametreleri).
    """
    plc = yaml.safe_load((WORKSPACE / 'src/bringup/config/plc.yaml').read_text())
    lidar = yaml.safe_load(
        (WORKSPACE / 'src/hardware/hokuyo_bringup/config/hokuyo.yaml').read_text())
    return plc['plc_driver']['ros__parameters'], lidar['urg_node']['ros__parameters']


def running_blockers() -> list:
    """Calisan surecler icinde teste engel olanlari listeler."""
    found = set()
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            words = path.read_bytes().split(b'\0')[:2]
        except OSError:
            continue
        names = {Path(word.decode(errors='replace')).name for word in words}
        found.update(names.intersection(BLOCKING))
    return sorted(found)


def query_lidar(host: str, port: int, frame: str) -> str:
    """Lidara bir durum sorusu gonderir.

    Args:
        host: Lidar adresi.
        port: Lidar portu.
        frame: STX/ETX disindaki komut cercevesi.

    Returns:
        Yanit metni; baglanti ya da yanit hatasinda bos metin.
    """
    try:
        with socket.create_connection((host, port), timeout=LIDAR_TIMEOUT_S) as connection:
            connection.sendall(STX + frame.encode() + ETX)
            data = b''
            while not data.endswith(ETX):
                part = connection.recv(4096)
                if not part:
                    return ''
                data += part
    except OSError as error:
        print(f'  lidar okunamadi: {error}')
        return ''
    return data.decode('ascii', 'replace').strip('\x02\x03')


def changed_positions(before: str, after: str) -> str:
    """Iki AR00 yanitinin basliginda degisen haneleri yazar."""
    if not before or not after:
        return '-'
    changes = [f'{i}:{before[i]}>{after[i]}'
               for i in range(min(HEADER_LENGTH, len(before), len(after)))
               if before[i] != after[i]]
    return ' '.join(changes) if changes else 'yok'


class FieldTest:
    """Adimlari yurutur, sonuclari kaydeder."""

    def __init__(self, plc: dict, lidar_address: tuple, client: ModbusTcpClient) -> None:
        """Kayit dosyasini hazirlar.

        Args:
            plc: plc_driver parametreleri.
            lidar_address: (adres, port).
            client: Modbus istemcisi.
        """
        self.client = client
        self.lidar_address = lidar_address
        self.register_address = plc['field_mode_register']
        self.safe_value = plc['field_mode_value_wide']      # cikista bilinen, kesen alan
        self.labels = {plc[f'field_mode_value_{name}']: text for name, text in LABELS.items()}
        self.records = []
        self.previous_status = ''
        self.has_written = False
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.log_path = Path.home() / '.ros' / f'hokuyo_field_check_{stamp}.jsonl'
        self.log_path.parent.mkdir(exist_ok=True)

    def read_register(self) -> int:
        """Register'i okur; her seferinde yeni baglanti acar (bekleme sirasinda kopabilir)."""
        self.client.close()
        self.client.connect()
        return self.client.read_holding_register(self.register_address)

    def write_register(self, value: int) -> int:
        """Register'a yazar ve geri okunan degeri dondurur."""
        self.client.close()
        self.client.connect()
        self.has_written = True
        self.client.write_register(self.register_address, value)
        return self.client.read_holding_register(self.register_address)

    def step(self, number: int, count: int, value: int) -> bool:
        """Bir adimi yurutur: yaz, oku, operatorun sonucunu bekle, tekrar oku.

        Args:
            number: Adim sirasi (1'den).
            count: Toplam adim.
            value: Yazilacak register degeri.

        Returns:
            Operator testi bitirmek istediyse False.
        """
        label = self.labels.get(value, 'BILINMEYEN')
        print(f'\n=== Adim {number}/{count}: register {value} ({label}) ===')
        if label in (LABELS['pivot'], 'BILINMEYEN'):
            print('DIKKAT: bu modda PLC guvenlik alani olmayabilir. Robotu surmeyin, engeli '
                  'yavas yaklastirin, e-stop elinizde olsun.')
        answer = input('Enter: PLC ye yaz, a: atla, q: bitir > ').strip().lower()
        if answer == 'q':
            return False
        if answer == 'a':
            return True
        try:
            readback = self.write_register(value)
        except OSError as error:
            print(f'PLC yazilamadi: {error}. Adim atlandi.')
            return True
        time.sleep(SWITCH_WAIT_S)
        status = query_lidar(*self.lidar_address, AR00_FRAME)
        area = status[AREA_FIELD] or '-'
        print(f'PLC geri okuma={readback} | lidar alan hanesi={area}')
        print(f'baslikta degisen haneler (konum:eski>yeni): '
              f'{changed_positions(self.previous_status, status)}')
        self.previous_status = status or self.previous_status
        print('Simdi sahada deneyin. Arac sonucu yazmanizi bekliyor.')
        result = input('Kesme mesafesi [cm], "yok" ya da not (bos: denenmedi) > ').strip()
        try:
            register_after = self.read_register()
        except OSError:
            register_after = None
        status_after = query_lidar(*self.lidar_address, AR00_FRAME)
        area_after = status_after[AREA_FIELD] or '-'
        if register_after != readback or area_after != area:
            print(f'Test sirasinda degisti: register {readback}>{register_after}, '
                  f'alan {area}>{area_after}')
        self.save({
            'step': number, 'value': value, 'label': label, 'readback': readback,
            'area': area, 'result': result or 'denenmedi', 'register_after': register_after,
            'area_after': area_after, 'ar00': status[:HEADER_LENGTH],
            'ar00_after': status_after[:HEADER_LENGTH],
            'dl00_after': query_lidar(*self.lidar_address, DL00_FRAME),
            'time': time.strftime('%H:%M:%S'),
        })
        return True

    def save(self, record: dict) -> None:
        """Kaydi hemen dosyaya ekler; arac yarida kesilse de sonuc kalir."""
        self.records.append(record)
        with self.log_path.open('a') as log:
            log.write(json.dumps(record) + '\n')

    def finish(self) -> None:
        """Yazildiysa genis (kesen) alana doner ve ozet tabloyu yazar."""
        if self.has_written:
            try:
                value = self.write_register(self.safe_value)
                print(f'\nPLC genis alana donduruldu: register={value}')
            except OSError as error:
                print(f'\nUYARI: genis alana donulemedi ({error}); register elle '
                      f'{self.safe_value} yapilmali.')
        self.client.close()
        if not self.records:
            print('kayit yok')
            return
        print('\nadim register etiket  alan  sonuc')
        for item in self.records:
            print(f'{item["step"]:>4} {item["value"]:>8} {item["label"]:<7} '
                  f'{item["area"]:>4}  {item["result"]}')
        print(f'Kayit dosyasi: {self.log_path}')


def parse_arguments() -> argparse.Namespace:
    """Komut satirini okur."""
    parser = argparse.ArgumentParser(description='Hokuyo alan modu adim adim saha testi')
    parser.add_argument('--adimlar', default=DEFAULT_STEPS,
                        help=f'sirayla yazilacak register degerleri (varsayilan {DEFAULT_STEPS})')
    parser.add_argument('--host', help='PLC adresi (varsayilan plc.yaml)')
    parser.add_argument('--port', type=int, help='PLC portu (varsayilan plc.yaml)')
    parser.add_argument('--lidar-host', help='lidar adresi (varsayilan hokuyo.yaml)')
    parser.add_argument('--lidar-port', type=int, help='lidar portu (varsayilan hokuyo.yaml)')
    return parser.parse_args()


def main() -> None:
    """Adimlari sirayla calistirir; her cikista genis alana donmeyi dener."""
    arguments = parse_arguments()
    plc, lidar = load_config()
    client = ModbusTcpClient(arguments.host or plc['host'], arguments.port or plc['port'],
                             plc['unit_id'], plc['timeout'])
    address = (arguments.lidar_host or lidar['ip_address'],
               arguments.lidar_port or lidar['ip_port'])
    test = FieldTest(plc, address, client)
    steps = [int(item) for item in arguments.adimlar.split(',')]
    unknown = sorted(set(steps) - set(test.labels))
    if unknown:
        print(f'DIKKAT: {unknown} degerlerinin PLC deki anlami bilinmiyor.')
    blockers = running_blockers()
    if blockers:
        sys.exit(f'once kapatin: {", ".join(blockers)}')
    try:
        print(f'PLC register su an: {test.read_register()}')
    except OSError as error:
        sys.exit(f'PLC okunamadi: {error}')
    print(f'Adimlar: {steps}. PLC alan modu degisecek. Arac motor komutu gondermez.')
    try:
        if input('Robot duruyor ve e-stop hazirsa "evet" yazin: ').strip().lower() != 'evet':
            return
        for number, value in enumerate(steps, start=1):
            if not test.step(number, len(steps), value):
                break
    except (KeyboardInterrupt, EOFError):
        print('\nyarida kesildi')
    finally:
        test.finish()


if __name__ == '__main__':
    main()
