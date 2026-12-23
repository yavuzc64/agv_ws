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

"""Asansor gorevinin sirasi (ROS'suz): Nav2 segmenti, yurutucu asamalari ve operator onaylari.

Bu makine NavTaskFsm'in ustunde calisir ve ona dokunmaz. Nav2 yalniz ilk segmentte (oda kapisinin
disina ya da odasiz katta asansor onune) kullanilir; sonraki asamalari yurutucu (ElevatorRide)
surer. Makine olay alir ve dugumun uygulayacagi komutlari dondurur; dugum Nav2'den yurutucuye
devri (durgunluk, monitor profili, PLC pivot) kendisi yapar.

Program (oda varsa): NAV, TO_FRONT, WAIT door_open, ENTER_CABIN, WAIT floor_ready, EXIT_CABIN,
TO_DOOR. Odasiz katta NAV asansor onune gider ve TO_FRONT ile TO_DOOR yoktur.
Kat degisiminde floor_ready onayindan sonra SWITCH_MAP (harita ve ilk poz), en sonda LOC_CHECK
(konum denetimi) adimlari eklenir; oda varligi inilen kattan gelir.
Kesinti (kol, e-stop, yardim cagrisi) ya da asama hatasi aciklama ile 'resume' beklemesine
dusurur; operator onayinda ayni asama kalinan segmentten yeniden baslar. Kabinde ya da odada
kendiliginden devam yoktur.
"""

from dataclasses import dataclass
from enum import Enum
from typing import List, Optional, Tuple

from agv_manager.core.elevator_route import (
    STAGE_ENTER_CABIN, STAGE_EXIT_CABIN, STAGE_TO_DOOR, STAGE_TO_FRONT)

NAV_DOOR_OUT = 'door_out'
NAV_FRONT = 'front'
WAIT_DOOR_OPEN = 'door_open'
WAIT_FLOOR_READY = 'floor_ready'
WAIT_RESUME = 'resume'
STAGE_NAMES = {STAGE_TO_FRONT: 'TO_FRONT', STAGE_ENTER_CABIN: 'ENTER_CABIN',
               STAGE_EXIT_CABIN: 'EXIT_CABIN', STAGE_TO_DOOR: 'TO_DOOR'}


class ItemKind(Enum):
    """Program ogesinin turu."""

    NAV = 'nav'
    STAGE = 'stage'
    WAIT = 'wait'
    SWITCH_MAP = 'switch_map'
    LOC_CHECK = 'loc_check'


@dataclass(frozen=True)
class Item:
    """Programin bir adimi.

    Attributes:
        kind: Adim turu.
        nav_target: NAV icin hedef nokta (door_out ya da front).
        stage: STAGE icin ElevatorRide asamasi.
        wait: WAIT icin beklenen onay (door_open ya da floor_ready).
    """

    kind: ItemKind
    nav_target: str = ''
    stage: int = 0
    wait: str = ''


class Event(Enum):
    """Gorev makinesine gelen olaylar."""

    CONFIRM = 'confirm'
    CANCEL = 'cancel'
    NAV_OK = 'nav_ok'
    NAV_FAILED = 'nav_failed'
    STAGE_OK = 'stage_ok'
    STAGE_FAILED = 'stage_failed'
    INTERRUPTED = 'interrupted'
    MAP_OK = 'map_ok'
    MAP_FAILED = 'map_failed'
    LOC_OK = 'loc_ok'
    LOC_FAILED = 'loc_failed'


class Action(Enum):
    """Dugumun uygulayacagi komutlar."""

    SEND_NAV = 'send_nav'
    CANCEL_NAV = 'cancel_nav'
    SEND_STAGE = 'send_stage'
    CANCEL_STAGE = 'cancel_stage'
    FINISH = 'finish'
    SWITCH_MAP = 'switch_map'
    LOC_CHECK = 'loc_check'


@dataclass
class Command:
    """Bir komut ve parametreleri.

    Attributes:
        action: Komut.
        nav_target: SEND_NAV icin hedef nokta.
        stage: SEND_STAGE icin asama.
        start_segment: SEND_STAGE icin baslanacak segment.
        success: FINISH icin gorev basarili mi.
    """

    action: Action
    nav_target: str = ''
    stage: int = 0
    start_segment: int = 0
    success: bool = False


class Phase(Enum):
    """Gorevin evresi."""

    IDLE = 'idle'
    RUNNING = 'running'
    INTERRUPTING = 'interrupting'
    WAITING = 'waiting'


def build_program(has_room: bool, exit_has_room: Optional[bool] = None,
                  change_floor: bool = False) -> List[Item]:
    """Asansor gorevinin adimlarini kurar.

    Args:
        has_room: Binilen kattaki kapida oda noktalari (door_out, door_in) var mi.
        exit_has_room: Inilen kapida oda var mi; None ise has_room.
        change_floor: Baska kata mi gidiliyor.

    Returns:
        Adim listesi.
    """
    exit_has_room = has_room if exit_has_room is None else exit_has_room
    program = [Item(ItemKind.NAV, nav_target=NAV_DOOR_OUT if has_room else NAV_FRONT)]
    if has_room:
        program.append(Item(ItemKind.STAGE, stage=STAGE_TO_FRONT))
    program += [Item(ItemKind.WAIT, wait=WAIT_DOOR_OPEN),
                Item(ItemKind.STAGE, stage=STAGE_ENTER_CABIN),
                Item(ItemKind.WAIT, wait=WAIT_FLOOR_READY)]
    if change_floor:
        program.append(Item(ItemKind.SWITCH_MAP))
    # Kabinde AMCL bozulur (kabin haritada yok): cikar cikmaz poz yeniden verilir, sonraki surus
    # (odadan cikis, Nav2) o pozla yapilir.
    program += [Item(ItemKind.STAGE, stage=STAGE_EXIT_CABIN), Item(ItemKind.LOC_CHECK)]
    if exit_has_room:
        program.append(Item(ItemKind.STAGE, stage=STAGE_TO_DOOR))
    return program


class ElevatorTask:
    """Asansor gorevinin sirasini yurutur; Nav2 ve yurutucu islerini komut olarak ister.

    Attributes:
        phase: Gorevin evresi.
        message: Son gecisin kisa aciklamasi.
        last_success: Son bitis basarili miydi; hic bitmediyse None.
        waiting_for: Operator onayi beklenen sey (door_open, floor_ready, resume) ya da bos.
    """

    def __init__(self) -> None:
        """Makineyi bos evrede kurar."""
        self.phase = Phase.IDLE
        self.message = ''
        self.last_success: Optional[bool] = None
        self.waiting_for = ''
        self.elevator_id = ''
        self._program: List[Item] = []
        self._index = 0
        self._resume_segment = 0
        self._is_locating = False    # devam onayindan sonra, asamadan once konum araniyor

    @property
    def is_active(self) -> bool:
        """Gorev suruyor mu (Nav2 segmenti, asama ya da onay beklemesi)."""
        return self.phase is not Phase.IDLE

    @property
    def item(self) -> Optional[Item]:
        """Gecerli program adimi; gorev yoksa None."""
        if not self.is_active:
            return None
        return self._program[self._index]

    @property
    def is_nav_running(self) -> bool:
        """Nav2 segmenti suruyor mu."""
        item = self.item
        return (self.phase is Phase.RUNNING and item is not None
                and item.kind is ItemKind.NAV)

    @property
    def is_stage_running(self) -> bool:
        """Yurutucu asamasi suruyor ya da iptal ediliyor mu."""
        item = self.item
        return (self.phase in (Phase.RUNNING, Phase.INTERRUPTING) and item is not None
                and item.kind is ItemKind.STAGE)

    @property
    def is_locating_for_resume(self) -> bool:
        """Kesilen odadan cikis surdurulmeden once konum araniyor mu."""
        return self._is_locating

    @property
    def is_elevator_mode(self) -> bool:
        """Sistem modu ELEVATOR gosterilmeli mi: asama suruyor ya da onay bekleniyor."""
        return self.is_stage_running or self.phase is Phase.WAITING

    @property
    def is_in_elevator_area(self) -> bool:
        """Robot on oda ya da kabin surecinde mi: kapi onune Nav2 surusu disindaki her adim.

        Onay bekleyisleri ve konum yenileme dahildir; PLC bu surece pivot modunda kalir.
        """
        item = self.item
        return item is not None and item.kind is not ItemKind.NAV

    @property
    def is_door_decision(self) -> bool:
        """Operator kapi karari bekleniyor mu: kapi onayi ya da kabine giris asamasinin durmasi.

        Kabine giris durup devam onayi beklerken (kapi kapali, yol tikali) ayni asansorde
        tekrar denenebilir ya da baska asansore gecilebilir; kabin ici asamalarda gecilemez.
        """
        if self.waiting_for == WAIT_DOOR_OPEN:
            return True
        item = self.item
        return (self.waiting_for == WAIT_RESUME and item is not None
                and item.kind is ItemKind.STAGE and item.stage == STAGE_ENTER_CABIN)

    @property
    def current_stage(self) -> int:
        """Gecerli ya da siradaki asama; asama adimi degilse 0."""
        item = self.item
        return item.stage if item is not None and item.kind is ItemKind.STAGE else 0

    @property
    def step_name(self) -> str:
        """Gecerli adimin kisa adi (arayuz icin)."""
        item = self.item
        if item is None:
            return ''
        if self.waiting_for == WAIT_RESUME:
            name = STAGE_NAMES[item.stage] if item.kind is ItemKind.STAGE else item.kind.name
            return f'RESUME_{name}'
        if item.kind is ItemKind.NAV:
            return f'NAV_{item.nav_target.upper()}'
        if item.kind is ItemKind.STAGE:
            return STAGE_NAMES[item.stage]
        if item.kind is ItemKind.WAIT:
            return f'WAIT_{item.wait.upper()}'
        return item.kind.name

    @property
    def resume_segment(self) -> int:
        """Devam onayinda asamanin baslayacagi segment."""
        return self._resume_segment

    def start(self, elevator_id: str, has_room: bool, exit_has_room: Optional[bool] = None,
              change_floor: bool = False) -> List[Command]:
        """Gorevi baslatir; zaten suruyorsa hicbir sey yapmaz.

        Args:
            elevator_id: Asansor kimligi.
            has_room: Binilen kapida oda noktalari var mi.
            exit_has_room: Inilen kapida oda var mi; None ise has_room.
            change_floor: Baska kata mi gidiliyor.

        Returns:
            Nav2 segmentini baslatan komut; gorev suruyorsa bos.
        """
        return self.start_program(
            elevator_id, build_program(has_room, exit_has_room, change_floor))

    def start_program(self, elevator_id: str, program: List[Item]) -> List[Command]:
        """Verilen programla gorevi baslatir; zaten suruyorsa hicbir sey yapmaz.

        Args:
            elevator_id: Asansor kimligi.
            program: build_program sonucu.

        Returns:
            Ilk adimin komutu; gorev suruyorsa bos.
        """
        if self.is_active:
            return []
        self.elevator_id = elevator_id
        self._program = program
        self._index = 0
        self._resume_segment = 0
        self._is_locating = False
        self.last_success = None
        self.waiting_for = ''
        return self._enter_item(f'asansor gorevi basladi: {elevator_id}')

    def start_exit(self, elevator_id: str, stages: List[Tuple[int, int]]) -> List[Command]:
        """Kesilen gorevden sonra robotu asansor bolgesinden cikaran asamalari baslatir.

        Args:
            elevator_id: Asansor kimligi.
            stages: (asama, ilk asamanin baslangic segmenti) listesi; elevator_zone.exit_stages.

        Returns:
            Ilk asamayi baslatan komut; gorev suruyorsa ya da liste bossa bos.
        """
        if self.is_active or not stages:
            return []
        self.elevator_id = elevator_id
        self._program = [Item(ItemKind.STAGE, stage=stage) for stage, _ in stages]
        self._index = 0
        self._resume_segment = stages[0][1]
        self.last_success = None
        self.waiting_for = ''
        return self._enter_item(f'asansor bolgesinden cikis basladi: {elevator_id}')

    def handle(self, event: Event, reason: str = '', segment: int = 0) -> List[Command]:
        """Bir olayi isler ve uygulanacak komutlari dondurur.

        Args:
            event: Gelen olay.
            reason: STAGE_FAILED icin yurutucunun nedeni.
            segment: STAGE_FAILED icin devam edilecek segment.

        Returns:
            Sirayla uygulanacak komutlar (bos olabilir).
        """
        if not self.is_active:
            return []
        if event is Event.CANCEL:
            return self._cancel()
        if self.phase is Phase.WAITING:
            return self._in_waiting(event)
        if self.phase is Phase.INTERRUPTING:
            return self._in_interrupting(event, reason, segment)
        item = self._program[self._index]
        if item.kind is ItemKind.NAV:
            return self._in_nav(event)
        if item.kind is ItemKind.SWITCH_MAP:
            return self._in_step(event, Event.MAP_OK, Event.MAP_FAILED,
                                 'harita degisti', f'harita degistirilemedi ({reason})')
        if item.kind is ItemKind.LOC_CHECK:
            return self._in_step(event, Event.LOC_OK, Event.LOC_FAILED,
                                 'konum dogrulandi', f'konum dogrulanamadi ({reason})')
        return self._in_stage(event, reason, segment)

    def _enter_item(self, message: str) -> List[Command]:
        """Gecerli program adimina girer ve gereken komutu dondurur.

        Args:
            message: Gecis aciklamasi.

        Returns:
            Komutlar.
        """
        item = self._program[self._index]
        self.message = message
        self.waiting_for = ''
        if item.kind is ItemKind.WAIT:
            self.phase = Phase.WAITING
            self.waiting_for = item.wait
            return []
        self.phase = Phase.RUNNING
        if item.kind is ItemKind.NAV:
            return [Command(Action.SEND_NAV, nav_target=item.nav_target)]
        if item.kind is ItemKind.SWITCH_MAP:
            return [Command(Action.SWITCH_MAP)]
        if item.kind is ItemKind.LOC_CHECK:
            return [Command(Action.LOC_CHECK)]
        return [Command(Action.SEND_STAGE, stage=item.stage,
                        start_segment=self._resume_segment)]

    def _advance(self, message: str) -> List[Command]:
        """Sonraki adima gecer; program bittiyse gorevi basariyla bitirir.

        Args:
            message: Gecis aciklamasi.

        Returns:
            Komutlar.
        """
        self._index += 1
        self._resume_segment = 0
        if self._index >= len(self._program):
            return self._finish(True, 'asansor gorevi bitti')
        return self._enter_item(message)

    def _finish(self, success: bool, message: str) -> List[Command]:
        """Gorevi bitirir.

        Args:
            success: Basarili mi.
            message: Aciklama.

        Returns:
            FINISH komutu.
        """
        self.phase = Phase.IDLE
        self.waiting_for = ''
        self.last_success = success
        self.message = message
        return [Command(Action.FINISH, success=success)]

    def _cancel(self) -> List[Command]:
        """Operator iptali: suren isi keser ve gorevi bitirir.

        Returns:
            Iptal ve FINISH komutlari.
        """
        commands: List[Command] = []
        if self.is_nav_running:
            commands.append(Command(Action.CANCEL_NAV))
        elif self.is_stage_running:
            commands.append(Command(Action.CANCEL_STAGE))
        return commands + self._finish(False, 'asansor gorevi iptal edildi')

    def _in_nav(self, event: Event) -> List[Command]:
        """Nav2 segmentinde olaylari isler.

        Args:
            event: Gelen olay.

        Returns:
            Komutlar.
        """
        if event is Event.NAV_OK:
            return self._advance('asansore varildi, yurutucuye devir')
        if event is Event.NAV_FAILED:
            return self._finish(False, 'asansor onune ya da oda kapisina gidilemedi')
        return []

    def _in_step(self, event: Event, ok: Event, failed: Event, done_message: str,
                 failed_message: str) -> List[Command]:
        """Surus icermeyen adimda (harita degisimi, konum denetimi) olaylari isler.

        Args:
            event: Gelen olay.
            ok: Adimi bitiren olay.
            failed: Adimi durduran olay.
            done_message: Basari aciklamasi.
            failed_message: Hata aciklamasi.

        Returns:
            Komutlar.
        """
        if event is ok:
            return self._advance(done_message)
        if event is failed:
            return self._wait_resume(f'{failed_message}; devam icin onay bekleniyor', 0)
        return []

    def _in_stage(self, event: Event, reason: str, segment: int) -> List[Command]:
        """Yurutucu asamasinda olaylari isler.

        Args:
            event: Gelen olay.
            reason: Yurutucunun hata nedeni.
            segment: Devam edilecek segment.

        Returns:
            Komutlar.
        """
        if self._is_locating and event in (Event.LOC_OK, Event.LOC_FAILED):
            self._is_locating = False
            if event is Event.LOC_FAILED:
                return self._wait_resume(
                    f'konum dogrulanamadi ({reason}); robotu asansor onune alip onaylayin',
                    self._resume_segment)
            return [self._restart_stage()]
        if event is Event.STAGE_OK:
            return self._advance('asama tamam')
        if event is Event.STAGE_FAILED:
            return self._wait_resume(
                f'asama durdu ({reason}); devam icin onay bekleniyor', segment)
        if event is Event.INTERRUPTED:
            self.phase = Phase.INTERRUPTING
            self.message = 'asama kesildi (kol, e-stop ya da yardim cagrisi)'
            return [Command(Action.CANCEL_STAGE)]
        return []

    def _in_interrupting(self, event: Event, reason: str, segment: int) -> List[Command]:
        """Kesilen asamanin sonucunu bekler.

        Args:
            event: Gelen olay.
            reason: Yurutucunun hata nedeni.
            segment: Devam edilecek segment.

        Returns:
            Komutlar.
        """
        if event is Event.STAGE_OK:
            return self._advance('asama kesilirken tamamlandi')
        if event is Event.STAGE_FAILED:
            return self._wait_resume('asama kesildi; devam icin onay bekleniyor', segment)
        return []

    def _wait_resume(self, message: str, segment: int) -> List[Command]:
        """Asamayi durdurup operator devam onayini bekler.

        Args:
            message: Aciklama.
            segment: Devam edilecek segment.

        Returns:
            Bos liste.
        """
        self.phase = Phase.WAITING
        self._is_locating = False
        self.waiting_for = WAIT_RESUME
        self._resume_segment = segment
        self.message = message
        return []

    def _in_waiting(self, event: Event) -> List[Command]:
        """Operator onayi beklerken olaylari isler.

        Args:
            event: Gelen olay.

        Returns:
            Komutlar.
        """
        if event is not Event.CONFIRM:
            return []
        if self.waiting_for == WAIT_RESUME:
            item = self._program[self._index]
            if item.kind is not ItemKind.STAGE:
                return self._enter_item('adim yeniden deneniyor')
            self.phase = Phase.RUNNING
            self.waiting_for = ''
            if item.stage == STAGE_TO_DOOR:
                # Bu asama harita konumuyla doner ve surer; kesinti sirasinda konum bozulmus ya da
                # robot elle tasinmis olabilir (saha 2026-12-22: 99 derece hatayla duvara surdu).
                self._is_locating = True
                self.message = 'devam etmeden once konum yeniden araniyor'
                return [Command(Action.LOC_CHECK)]
            return [self._restart_stage()]
        return self._advance('onay verildi')

    def _restart_stage(self) -> Command:
        """Duran asamayi kaldigi segmentten baslatan komutu verir."""
        self.message = 'asama kalinan segmentten yeniden basliyor'
        return Command(Action.SEND_STAGE, stage=self._program[self._index].stage,
                       start_segment=self._resume_segment)
