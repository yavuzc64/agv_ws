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

"""Navigasyon gorevinin durum makinesi (ROS'suz); BT yerine gecer (tasarim 3.5).

Makine olay alir ve yapilacak eylemlerin listesini dondurur; eylemleri dugum uygular. Boylece
her gecis ROS olmadan denenebilir.
"""

from dataclasses import dataclass
from enum import Enum, IntEnum
import math
from typing import List, Optional


class TaskState(IntEnum):
    """Gorev durumlari; degerler agv_nav_msgs/ManagerState TASK_* ile aynidir."""

    NONE = 0
    PLAN = 1
    FOLLOW = 2
    BLOCKED = 3
    RETRY = 4
    STUCK = 5
    RECOVER = 6
    SETTLE = 7
    DONE = 8
    FAILED = 9
    SUSPENDED = 10
    RELOCALIZE = 11
    GATE = 12


class Event(Enum):
    """Gorev makinesine gelen olaylar."""

    GOAL = 'goal'
    PLAN_OK = 'plan_ok'
    PLAN_FAILED = 'plan_failed'
    FOLLOW_DONE = 'follow_done'
    FOLLOW_FAILED = 'follow_failed'
    MONITOR_STOPPED = 'monitor_stopped'
    MONITOR_CLEAR = 'monitor_clear'
    STUCK_DETECTED = 'stuck_detected'
    PIVOT_SLIP = 'pivot_slip'        # yerinde donuste teker donuyor, jiroskop donmuyor
    PATH_BLOCKED = 'path_blocked'    # controller ilerleyemedigi icin hata verdi (sagliksiz durum)
    BOXED_IN = 'boxed_in'
    RECOVER_OK = 'recover_ok'
    RECOVER_FAILED = 'recover_failed'
    LOCALIZED = 'localized'
    TICK = 'tick'
    CANCEL = 'cancel'
    SUSPEND = 'suspend'
    HOLD = 'hold'                               # operator gorevi bekletir
    RELEASE = 'release'                         # bekletme kalkar
    RESUME = 'resume'
    RESUME_CHECK = 'resume_check'    # kol sonrasi devam: once konum kontrolu
    LOC_LOST = 'loc_lost'      # durgun konum kontrolu: tarama haritaya oturmuyor
    LOC_OK = 'loc_ok'          # durgun konum kontrolu: oturuyor (ya da olculemedi)
    DETOUR_OK = 'detour_ok'          # dolasma yolu bulundu ve kabul edildi (dugum yolu sakladi)
    DETOUR_FAILED = 'detour_failed'  # yol yok, cok uzun ya da dolasma yapilamaz
    VIA = 'via'                      # ayni bolgede kalindi: once ara noktaya
    GATE_START = 'gate_start'        # robot zaten gecit girisinde: planlamadan gecit manevrasi
    GATE_OK = 'gate_ok'              # gecit manevrasi B'ye vardi (hedef asil hedefe cevrildi)
    GATE_FAILED = 'gate_failed'      # gecit manevrasi basarisiz ya da iptal
    GATE_EXIT_NEEDED = 'gate_exit_needed'  # robot gecit bolgesinde: plandan once cikis
    ARRIVAL_OK = 'arrival_ok'        # hedefte konum yeterince dogru (ya da olculemedi)
    ARRIVAL_MOVED = 'arrival_moved'  # hedefte poz duzeltildi ve kaydi: yeniden hedefe sur
    ARRIVAL_LOW = 'arrival_low'      # hedefte uyum yetersiz


class Action(Enum):
    """Dugumun uygulayacagi eylemler."""

    REQUEST_PLAN = 'request_plan'
    START_FOLLOW = 'start_follow'
    CANCEL_FOLLOW = 'cancel_follow'
    START_RECOVERY = 'start_recovery'
    CANCEL_RECOVERY = 'cancel_recovery'
    SET_PROFILE_NAV = 'set_profile_nav'
    SET_PROFILE_RECOVERY = 'set_profile_recovery'
    CALL_HELP = 'call_help'
    REFINE_LOCALIZATION = 'refine_localization'  # manevra sonrasi: iyi uyumda da daha iyisi aranir
    CHECK_LOCALIZATION = 'check_localization'   # robot durunca bir kez olc
    RELOCALIZE_SEARCH = 'relocalize_search'     # olc; oturmuyorsa yerel ara, bulunursa yeniden olc
    REQUEST_DETOUR = 'request_detour'           # dolasma planlayicisindan yol iste
    START_GATE = 'start_gate'                   # agv_recovery'den gecit manevrasi iste
    CANCEL_GATE = 'cancel_gate'                 # suren gecit manevrasini iptal et
    CHECK_ARRIVAL = 'check_arrival'             # hedefte konum dogrulugunu olc ve duzelt


class RecoverReason(IntEnum):
    """Kurtarmanin nedeni; degerler agv_nav_msgs/action/Recover REASON_* ile aynidir."""

    STUCK = 0
    BOXED_IN = 1
    RELOCALIZE = 2
    GATE_EXIT = 4    # gecit icinde sorun: eksen boyunca kontrollu cikis (agv_recovery)
    STRIKE_EXIT = 5  # sert donusten sonra konum onayiyla duz hamle


ACTIVE_STATES = (TaskState.PLAN, TaskState.FOLLOW, TaskState.BLOCKED, TaskState.RETRY,
                 TaskState.STUCK, TaskState.RECOVER, TaskState.SETTLE, TaskState.SUSPENDED,
                 TaskState.RELOCALIZE, TaskState.GATE)
"""Gorevin surdugu durumlar; DONE, FAILED ve NONE disindakiler. Askidaki gorev de suruyor
sayilir: hedef ve navigate_to_pose istemcisi korunur."""

FOLLOWING_STATES = (TaskState.FOLLOW, TaskState.BLOCKED)
"""FollowPath action'inin acik oldugu durumlar."""


@dataclass
class TaskConfig:
    """Gorev makinesinin ayarlari.

    Attributes:
        blocked_timeout_s: Monitor durdururken beklenecek en uzun sure [s]; dolunca yeniden plan.
        max_retries: Yeniden plan sayisi; asilirsa gorev basarisiz olur.
        retry_delay_s: Yeniden planlamadan once bekleme [s].
        settle_timeout_s: Kurtarmadan sonra lokalizasyonun oturmasi icin en uzun sure [s].
        recovery_available: agv_recovery sunucusu var mi; yoksa takilmada dogrudan yardim cagrilir.
        max_turnarounds: Bir hedef icin en fazla donus kurtarmasi; asilirsa yardim cagrilir.
        suspend_max_s: Askidaki gorevin en uzun bekleme suresi [s]; dolunca gorev iptal edilir.
        check_localization: Yeniden plandan once robot dururken konum kontrol edilsin mi.
        max_relocalizations: Bir hedef icin en fazla yeniden konumlanma; asilirsa yardim cagrilir.
        max_relocalize_turns: Bir yeniden konumlanmada en fazla donus adimi (agv_recovery).
        relocalize_timeout_s: Yeniden konumlanmanin en uzun suresi [s]; dolunca yardim cagrilir.
        dodge_after_s: Engel bu kadar kalkmazsa dolasma yolu istenir [s]; 0 ise dolasma kapali.
        max_detours: Bir hedef icin en fazla dolasma.
        max_gate_exits: Bir hedef icin en fazla gecit cikis kurtarmasi; asilirsa yardim cagrilir.
        post_recovery_check_s: Kurtarmadan sonra bu kadar surede yeni kurtarma gerekmezse konum
            kontrol edilir [s]; 0 ise kontrol yok.
        stuck_window_s: Controller yol tikanmasi bu sure icinde yinelenirse kisa geri cekilme
            baslar [s]; ilkinde yalniz yeniden planlanir.
        max_stuck_recoveries: Bir hedef icin en fazla takilma kurtarmasi; asilirsa yardim.
        hold_on_stuck: Kurtarma testi: takilma ya da kose kilidinde manevra yerine beklet.
        check_arrival: Hedefe varista konum dogrulugu denetlensin mi.
        max_arrival_checks: Bir hedefte en fazla varis denetimi; asilirsa hedef uyariyla biter.
    """

    blocked_timeout_s: float = 30.0
    max_retries: int = 3
    retry_delay_s: float = 2.0
    settle_timeout_s: float = 20.0
    recovery_available: bool = False
    max_via: int = 2                 # bir hedefte en fazla ara nokta; sonra yardim
    recovery_reset_distance_m: float = 0.0  # ilerleyince sayac sifirlama; 0 = kapali
    turn_strike: bool = False      # sert sallanarak donus: konum onayli iki adim, olmazsa R4
    max_turnarounds: int = 2
    suspend_max_s: float = 600.0
    check_localization: bool = False
    max_relocalizations: int = 3
    max_relocalize_turns: int = 4
    relocalize_timeout_s: float = 120.0
    dodge_after_s: float = 0.0
    max_detours: int = 3
    max_gate_exits: int = 2
    post_recovery_check_s: float = 0.0
    stuck_window_s: float = 30.0
    max_stuck_recoveries: int = 2
    hold_on_stuck: bool = False
    check_arrival: bool = False
    max_arrival_checks: int = 3


class NavTaskFsm:
    """Hedefe gitme gorevini yurutur: planla, izle, bekle, yeniden planla, kurtar.

    Attributes:
        config: Ayarlar; recovery_available calisirken degistirilebilir.
        state: Gecerli durum.
        retry_count: Bu hedef icin yapilan yeniden plan sayisi.
        turnaround_count: Bu hedef icin yapilan donus kurtarmasi sayisi.
        recover_reason: Suren ya da son kurtarmanin nedeni.
        message: Son gecisin kisa aciklamasi.
        is_held: Gorev bekletiliyor; RELEASE gelene kadar surmez ve zaman asimina ugramaz.
    """

    def __init__(self, config: TaskConfig) -> None:
        """Makineyi bos durumda kurar.

        Args:
            config: Ayarlar.
        """
        self.config = config
        self.state = TaskState.NONE
        self.retry_count = 0
        self.turnaround_count = 0
        self.recover_reason = RecoverReason.STUCK
        self.relocalize_count = 0
        self.relocalize_turns = 0
        self.is_relocalize_turning = False
        self.is_localization_checked = False
        self.detour_count = 0
        self.is_detour_requested = False
        self.gate_pending = False
        self.in_gate_zone = False      # robot bir gecit bolgesinde (dugum her konumda yazar)
        self.gate_exit_count = 0
        self.stuck_recovery_count = 0
        self.backtrack_used = False    # bu hedefte R2 calisti mi (bir kez; dugum yazar)
        self.is_path_blocked = False   # suren takilma kurtarmasinin nedeni controller tikanmasi
        self._last_blocked_s = float('-inf')
        self.is_check_pending = False  # basarili kurtarmadan sonra bekleyen konum kontrolu
        self._normal_since_s: Optional[float] = None
        self.is_arrival_check = False
        self.arrival_checks = 0
        self.is_last_chance = False    # basarisiz merdivenden sonraki ek R4 suruyor
        self.is_strike_check = False   # sert donus adimi sonrasi siki konum kontrolu
        self.is_strike_exit_due = False  # kontrol gecince duz hamle istenecek
        self._counted: tuple = ()      # son gorulen kurtarma sayaclari
        self.is_via = False            # suren surus ara noktaya
        self.via_count = 0
        self._counted_at: tuple = (0.0, 0.0)  # sayaclar son degistiginde konum
        self.message = ''
        self.is_held = False
        self._entered_s = 0.0

    @property
    def is_active(self) -> bool:
        """Gorev suruyor mu."""
        return self.state in ACTIVE_STATES

    def handle(self, event: Event, now_s: float) -> List[Action]:
        """Bir olayi isler ve uygulanacak eylemleri dondurur.

        Args:
            event: Gelen olay.
            now_s: Tekduze saat [s].

        Returns:
            Sirayla uygulanacak eylemler (bos olabilir).
        """
        if event is Event.GOAL:
            return self._on_goal(now_s)
        if event is Event.GATE_START:
            return self._on_gate_start(now_s)
        if event is Event.VIA:
            return self._on_via(now_s)
        if event is Event.CANCEL:
            return self._on_cancel(now_s)
        if event is Event.SUSPEND:
            return self._on_suspend(now_s)
        if event is Event.HOLD:
            return self._on_hold(now_s, 'operator istegi')
        if event is Event.RELEASE:
            return self._on_release(now_s)
        handler = {
            TaskState.PLAN: self._in_plan,
            TaskState.FOLLOW: self._in_follow,
            TaskState.BLOCKED: self._in_blocked,
            TaskState.RETRY: self._in_retry,
            TaskState.RECOVER: self._in_recover,
            TaskState.SETTLE: self._in_settle,
            TaskState.SUSPENDED: self._in_suspended,
            TaskState.RELOCALIZE: self._in_relocalize,
            TaskState.GATE: self._in_gate,
        }.get(self.state)
        return handler(event, now_s) if handler else []

    def _enter(self, state: TaskState, now_s: float, message: str) -> None:
        """Yeni duruma gecer ve giris anini saklar.

        Args:
            state: Yeni durum.
            now_s: Tekduze saat [s].
            message: Gecisin aciklamasi.
        """
        self.state = state
        self.is_arrival_check = False
        self._entered_s = now_s
        self.message = message
        # Kurtarma sonrasi kontrol suresi normal surus basladiginda islemeye baslar; yeni bir
        # kurtarma ya da basarisizlik bekleyen kontrolu dusurur.
        if state in (TaskState.RECOVER, TaskState.FAILED):
            self.is_check_pending = False
        if state is TaskState.FOLLOW:
            if self._normal_since_s is None:
                self._normal_since_s = now_s
        elif state is not TaskState.BLOCKED:
            self._normal_since_s = None

    def _stop_actions(self) -> List[Action]:
        """Gecerli durumda acik olan action'lari kapatan eylemleri dondurur.

        Returns:
            Iptal ve profil eylemleri.
        """
        if self.state in FOLLOWING_STATES:
            return [Action.CANCEL_FOLLOW]
        if self.state is TaskState.GATE:
            return [Action.CANCEL_GATE, Action.SET_PROFILE_NAV]
        is_turning = self.state is TaskState.RELOCALIZE and self.is_relocalize_turning
        if self.state is TaskState.RECOVER or is_turning:
            return [Action.CANCEL_RECOVERY, Action.SET_PROFILE_NAV]
        return []

    def _on_goal(self, now_s: float) -> List[Action]:
        """Yeni hedefi kabul eder; suren gorev varsa once onu keser.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Eylemler; sonuncusu plan istegidir.
        """
        actions = self._stop_actions()
        self._reset_counters()
        self.is_held = False
        self.gate_pending = False
        self._enter(TaskState.PLAN, now_s, 'yeni hedef')
        return actions + [Action.REQUEST_PLAN]

    def note_position(self, x_m: float, y_m: float) -> None:
        """Son kurtarmadan beri yeterince ilerlendiyse kurtarma sayaclarini sifirlar.

        Args:
            x_m: Robot x [m] (map).
            y_m: Robot y [m] (map).
        """
        if self.config.recovery_reset_distance_m <= 0.0:
            return
        counters = (self.turnaround_count, self.stuck_recovery_count, self.relocalize_count,
                    self.detour_count, self.gate_exit_count)
        if counters != self._counted:
            self._counted, self._counted_at = counters, (x_m, y_m)
            return
        moved_m = math.dist(self._counted_at, (x_m, y_m))
        if any(counters) and moved_m >= self.config.recovery_reset_distance_m:
            self.turnaround_count = self.stuck_recovery_count = self.relocalize_count = 0
            self.detour_count = self.gate_exit_count = 0

    def _on_via(self, now_s: float) -> List[Action]:
        """Ayni bolgede kalindi: suren surusu birakip ara noktaya planlar.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Eylemler; manevra ya da varis denetimi surerken bos.
        """
        drivable = (TaskState.FOLLOW, TaskState.BLOCKED, TaskState.RETRY)
        if self.state not in drivable or self.is_arrival_check or self.is_held:
            return []
        if self.via_count >= self.config.max_via:
            return [Action.CANCEL_FOLLOW] + self._fail(
                now_s, 'ayni bolgede kalindi: ara nokta siniri asildi', needs_help=True)
        self.via_count += 1
        self.is_via = True
        self.gate_pending = False
        self._enter(TaskState.PLAN, now_s, f'ayni bolgede kalindi: ara nokta {self.via_count}')
        return [Action.CANCEL_FOLLOW, Action.REQUEST_PLAN]

    def _reset_counters(self) -> None:
        """Yeni hedef icin sayaclari sifirlar."""
        self.is_via = False
        self.via_count = 0
        self.retry_count = 0
        self.turnaround_count = 0
        self.relocalize_count = 0
        self.detour_count = 0
        self.gate_exit_count = 0
        self.stuck_recovery_count = 0
        self.backtrack_used = False
        self.arrival_checks = 0
        self._last_blocked_s = float('-inf')

    def _on_gate_start(self, now_s: float) -> List[Action]:
        """Robot gecit girisindeyken planlamadan dogrudan gecit manevrasini baslatir.

        Sayaclar sifirlanmaz: yeni hedefte GOAL zaten sifirlamistir, cikis kurtarmasindan sonraki
        yeniden planda ise gecit cikis sayaci korunmalidir (sonsuz deneme olmasin).

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Eylemler; sonuncusu gecit manevrasi istegidir.
        """
        actions = self._stop_actions()
        self.gate_pending = False
        self._enter(TaskState.GATE, now_s, 'gecit manevrasi')
        return actions + [Action.SET_PROFILE_RECOVERY, Action.START_GATE]

    def _on_follow_done(self, now_s: float) -> List[Action]:
        """Hedefe (ya da gecit girisine) ulasilinca gorevi bitirir ya da gecit manevrasina gecer.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        if self.is_via:
            self.is_via = False
            self._enter(TaskState.PLAN, now_s, 'ara noktaya ulasildi, hedefe plan')
            return [Action.REQUEST_PLAN]
        if self.gate_pending:
            self.gate_pending = False
            self._enter(TaskState.GATE, now_s, 'gecit girisine ulasildi, gecit manevrasi')
            return [Action.SET_PROFILE_RECOVERY, Action.START_GATE]
        if self.config.check_arrival and self.arrival_checks < self.config.max_arrival_checks:
            self.is_check_pending = False
            self._enter(TaskState.RETRY, now_s, 'hedefte konum dogrulaniyor')
            self.is_arrival_check = True
            self.arrival_checks += 1
            return [Action.CHECK_ARRIVAL]
        self._enter(TaskState.DONE, now_s, 'hedefe ulasildi')
        if self.is_check_pending:
            self.is_check_pending = False
            return [Action.RELOCALIZE_SEARCH]
        return []

    def _in_gate(self, event: Event, now_s: float) -> List[Action]:
        """GATE durumu: manevra bitince asil hedefe planlar, basarisizsa yardim ister.

        Args:
            event: Gelen olay.
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        if event is Event.GATE_OK:
            self._enter(TaskState.PLAN, now_s, 'gecit gecildi, hedefe plan')
            return [Action.SET_PROFILE_NAV, Action.REQUEST_PLAN]
        if event is Event.GATE_FAILED:
            exit_actions = self._start_gate_exit(now_s, 'gecit manevrasi basarisiz')
            if exit_actions is not None:
                return exit_actions
            return [Action.SET_PROFILE_NAV] + self._fail(
                now_s, 'gecit manevrasi basarisiz', needs_help=True)
        return []

    def _start_gate_exit(self, now_s: float, message: str) -> Optional[List[Action]]:
        """Robot gecit bolgesindeyse normal kurtarma yerine kontrollu cikis kurtarmasini baslatir.

        Gecit icinde yerinde donus tehlikelidir; robot eksen boyunca ileri ya da geri yakin uca
        cikar, sonra yeniden planlanir. Hedef basina en fazla max_gate_exits kez denenir.

        Args:
            now_s: Tekduze saat [s].
            message: Cikisin nedeni.

        Returns:
            Eylemler; kosullar uygun degilse (bolgede degil, sinir asildi, kurtarma yok) None.
        """
        if (not self.in_gate_zone or not self.config.recovery_available
                or self.gate_exit_count >= self.config.max_gate_exits):
            return None
        self.gate_exit_count += 1
        self.recover_reason = RecoverReason.GATE_EXIT
        self._enter(TaskState.RECOVER, now_s,
                    f'{message}: gecit cikis kurtarmasi {self.gate_exit_count}')
        return [Action.SET_PROFILE_RECOVERY, Action.START_RECOVERY]

    def _on_cancel(self, now_s: float) -> List[Action]:
        """Suren gorevi iptal eder (kol devraldi, ariza ya da operator).

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Acik action'lari kapatan eylemler.
        """
        if not self.is_active:
            return []
        actions = self._stop_actions()
        self.is_held = False
        self._enter(TaskState.NONE, now_s, 'gorev iptal edildi')
        return actions

    def _on_suspend(self, now_s: float) -> List[Action]:
        """Suren gorevi askiya alir (kol devraldi ya da surec grubu ariza verdi).

        Hedef ve sayaclar korunur; acik action'lar kapatilir. Zaten askidaysa bir sey yapilmaz.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Acik action'lari kapatan eylemler.
        """
        if not self.is_active or self.state is TaskState.SUSPENDED:
            return []
        actions = self._stop_actions()
        self._enter(TaskState.SUSPENDED, now_s, 'gorev askiya alindi')
        return actions

    def _on_hold(self, now_s: float, reason: str) -> List[Action]:
        """Gorevi bekletir: askiya alir ve RELEASE gelene kadar surdurmez.

        Args:
            now_s: Tekduze saat [s].
            reason: Bekletme nedeni.

        Returns:
            Acik action'lari kapatan eylemler; suren gorev yoksa bos.
        """
        if not self.is_active:
            return []
        actions = self._on_suspend(now_s)
        self.is_held = True
        self.message = f'bekletiliyor: {reason}'
        return actions

    def _on_release(self, now_s: float) -> List[Action]:
        """Bekletmeyi kaldirir; gorev, dugumun verecegi devam olayiyla surer.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Bos liste.
        """
        if self.is_held:
            self.is_held = False
            self._entered_s = now_s
            self.message = 'bekletme kalkti'
        return []

    def hold_suspension(self, now_s: float) -> None:
        """Askidaki gorevin bekleme sayacini sifirlar; motor gucu kesikken zaman asimi islemez.

        Args:
            now_s: Tekduze saat [s].
        """
        if self.state is TaskState.SUSPENDED:
            self._entered_s = now_s

    def _in_suspended(self, event: Event, now_s: float) -> List[Action]:
        """SUSPENDED durumu: devam olayinda mevcut pozdan yeniden plan, sure dolarsa iptal.

        Args:
            event: Gelen olay.
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        if self.is_held:
            if event is Event.TICK:
                self._entered_s = now_s
            return []
        if event is Event.RESUME_CHECK and self.config.check_localization:
            return self._pause_for_check(
                now_s, 'gorev surduruluyor: once konum kontrolu', Action.REFINE_LOCALIZATION)
        if event in (Event.RESUME, Event.RESUME_CHECK):
            self._enter(TaskState.PLAN, now_s, 'gorev surduruluyor, yeniden plan')
            return [Action.REQUEST_PLAN]
        if event is Event.TICK and now_s - self._entered_s > self.config.suspend_max_s:
            self._enter(TaskState.NONE, now_s, 'askidaki gorev zaman asimiyla iptal edildi')
        return []

    def _fail(self, now_s: float, message: str, needs_help: bool) -> List[Action]:
        """Gorevi basarisiz bitirir.

        Args:
            now_s: Tekduze saat [s].
            message: Basarisizlik nedeni.
            needs_help: Operator yardimi gerekiyor mu.

        Returns:
            Yardim gerekiyorsa CALL_HELP.
        """
        self._enter(TaskState.FAILED, now_s, message)
        return [Action.CALL_HELP] if needs_help else []

    def _retry(self, now_s: float, message: str, needs_help: bool = False) -> List[Action]:
        """Yeniden plan sayacini artirir; sinir asildiysa gorevi bitirir.

        Args:
            now_s: Tekduze saat [s].
            message: Yeniden planin nedeni.
            needs_help: Sinir asilinca operator yardimi istenir.

        Returns:
            Eylemler: konum kontrolu acik ise CHECK_LOCALIZATION; plan istegi bekleme dolunca
            verilir.
        """
        self.retry_count += 1
        if self.retry_count > self.config.max_retries:
            return self._fail(now_s, f'{message}; yeniden plan siniri asildi', needs_help)
        self._enter(TaskState.RETRY, now_s, message)
        self.is_strike_check = False
        self.is_localization_checked = not self.config.check_localization
        if not self.is_localization_checked:
            self.is_check_pending = False
        return [] if self.is_localization_checked else [Action.CHECK_LOCALIZATION]

    def _pause_for_check(self, now_s: float, message: str,
                         action: Action = Action.CHECK_LOCALIZATION) -> List[Action]:
        """Robotu durdurup konumu kontrol eder, sonra yeniden planlar; deneme sayilmaz.

        Args:
            now_s: Tekduze saat [s].
            message: Duraklamanin nedeni.
            action: Istenen kontrol turu.

        Returns:
            Konum kontrolu istegi.
        """
        self.is_check_pending = False
        self.is_strike_check = False
        self._enter(TaskState.RETRY, now_s, message)
        self.is_localization_checked = False
        return [action]

    def _is_post_check_due(self, now_s: float) -> bool:
        """Kurtarmadan sonra normal surus yeterince surdu mu.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Konum kontrolu zamani geldiyse True.
        """
        return (self.is_check_pending and self._normal_since_s is not None
                and now_s - self._normal_since_s >= self.config.post_recovery_check_s)

    def _in_plan(self, event: Event, now_s: float) -> List[Action]:
        """PLAN durumu: yol geldiyse izlemeye gecer.

        Args:
            event: Gelen olay.
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        if event is Event.PLAN_OK:
            self._enter(TaskState.FOLLOW, now_s, 'yol izleniyor')
            return [Action.START_FOLLOW]
        if event is Event.PLAN_FAILED:
            # Konum duvara kaymissa planlayici yol bulamaz; RETRY konumu kontrol eder.
            return self._retry(now_s, 'yol planlanamadi')
        if event is Event.GATE_EXIT_NEEDED:
            exit_actions = self._start_gate_exit(now_s, 'gecit bolgesinde')
            if exit_actions is not None:
                return exit_actions
            return self._fail(now_s, 'gecitte kalindi: cikis siniri asildi', needs_help=True)
        return []

    def _in_follow(self, event: Event, now_s: float) -> List[Action]:
        """FOLLOW durumu: bitis, controller hatasi, monitor durdurmasi ve takilma.

        Args:
            event: Gelen olay.
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        if event is Event.FOLLOW_DONE:
            return self._on_follow_done(now_s)
        if event is Event.FOLLOW_FAILED:
            return self._retry(now_s, 'controller hata verdi')
        if event is Event.PATH_BLOCKED:
            return self._on_path_blocked(now_s)
        if event is Event.MONITOR_STOPPED:
            self.is_detour_requested = False
            self._enter(TaskState.BLOCKED, now_s, 'engel: monitor durdurdu')
            return []
        if (event is Event.PIVOT_SLIP and self.config.turn_strike
                and self.turnaround_count < self.config.max_turnarounds):
            return self._on_boxed_in(now_s)
        if event in (Event.STUCK_DETECTED, Event.PIVOT_SLIP):
            return self._on_stuck(now_s)
        if event is Event.BOXED_IN:
            return self._on_boxed_in(now_s)
        if event is Event.TICK and self._is_post_check_due(now_s):
            return [Action.CANCEL_FOLLOW] + self._pause_for_check(
                now_s, 'kurtarma sonrasi konum kontrolu')
        return []

    def _on_loc_lost(self, now_s: float) -> List[Action]:
        """Durgun kontrolde tarama haritaya oturmadi: yerel arama ister.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        if self.relocalize_count >= self.config.max_relocalizations:
            return self._fail(
                now_s, 'lokalizasyon kayboldu: yeniden konumlanma siniri asildi', needs_help=True)
        self.relocalize_count += 1
        self.relocalize_turns = 0
        self.is_relocalize_turning = False
        self._enter(TaskState.RELOCALIZE, now_s,
                    f'lokalizasyon kayboldu: yerel arama {self.relocalize_count}')
        return [Action.RELOCALIZE_SEARCH]

    def _in_relocalize(self, event: Event, now_s: float) -> List[Action]:
        """RELOCALIZE: ara; olmazsa adim adim don, her adimdan sonra dururken yeniden ara.

        Args:
            event: Gelen olay.
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        if event is Event.LOC_OK:
            actions = self._stop_actions()
            self._enter(TaskState.PLAN, now_s, 'lokalizasyon duzeldi, yeniden plan')
            return actions + [Action.REQUEST_PLAN]
        if event is Event.LOC_LOST and not self.is_relocalize_turning:
            return self._start_relocalize_turn(now_s)
        if event is Event.RECOVER_OK and self.is_relocalize_turning:
            self.is_relocalize_turning = False
            return [Action.SET_PROFILE_NAV, Action.RELOCALIZE_SEARCH]
        if event is Event.RECOVER_FAILED and self.is_relocalize_turning:
            self.is_relocalize_turning = False
            return [Action.SET_PROFILE_NAV] + self._fail(
                now_s, 'yeniden konumlanma donusu basarisiz', needs_help=True)
        if event is Event.TICK and now_s - self._entered_s > self.config.relocalize_timeout_s:
            return self._stop_actions() + self._fail(
                now_s, 'yeniden konumlanma sure asimi', needs_help=True)
        return []

    def _start_relocalize_turn(self, now_s: float) -> List[Action]:
        """Arama yetmedi: lidar yeni duvarlar gorsun diye bir donus adimi baslatir.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Eylemler; adim siniri asildiysa ya da kurtarma dugumu yoksa yardim.
        """
        if not self.config.recovery_available:
            return self._fail(now_s, 'lokalizasyon kayboldu: kurtarma dugumu yok', needs_help=True)
        if self.relocalize_turns >= self.config.max_relocalize_turns:
            return self._fail(now_s, 'lokalizasyon donuslerle de duzelmedi', needs_help=True)
        self.relocalize_turns += 1
        self.is_relocalize_turning = True
        self.recover_reason = RecoverReason.RELOCALIZE
        self.message = f'lokalizasyon kayboldu: donus adimi {self.relocalize_turns}'
        return [Action.SET_PROFILE_RECOVERY, Action.START_RECOVERY]

    def _on_stuck(self, now_s: float) -> List[Action]:
        """Takilma: beklemeden kurtarma baslatir.

        Durup yeniden denemek tekerleri ayni engelde dondurur ve konumu metrelerce kaydirir
        (saha 2026-11-27).

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        if self.config.hold_on_stuck:
            return self._on_hold(now_s, 'takilma (kurtarma testi)')
        if not self.config.recovery_available:
            return [Action.CANCEL_FOLLOW] + self._fail(
                now_s, 'takilma: kurtarma dugumu yok', needs_help=True)
        exit_actions = self._start_gate_exit(now_s, 'takilma')
        if exit_actions is not None:
            return [Action.CANCEL_FOLLOW] + exit_actions
        if self.stuck_recovery_count >= self.config.max_stuck_recoveries:
            return [Action.CANCEL_FOLLOW] + self._fail(
                now_s, 'takilma: kurtarma siniri asildi', needs_help=True)
        self.stuck_recovery_count += 1
        self.recover_reason = RecoverReason.STUCK
        self.is_path_blocked = False
        self.is_last_chance = False
        self._enter(TaskState.RECOVER, now_s, 'takilma: kurtarma manevrasi')
        return [Action.CANCEL_FOLLOW, Action.SET_PROFILE_RECOVERY, Action.START_RECOVERY]

    def _on_path_blocked(self, now_s: float) -> List[Action]:
        """Yol tikanmasini isler: once yeniden plan, yinelenirse kisa geri cekilme.

        Controller geri gitmez; geri hareket yalniz kurtarmadadir ve hedef basina bir kezdir. Her
        dal bir sayaci tuketir ya da gorevi yardim cagrisiyla bitirir: sessiz kilit kalmaz.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        if self.config.hold_on_stuck:
            return self._on_hold(now_s, 'yol tikali (kurtarma testi)')
        is_repeated = now_s - self._last_blocked_s <= self.config.stuck_window_s
        self._last_blocked_s = now_s
        if not is_repeated:
            return self._retry(now_s, 'yol tikali: yeniden plan', needs_help=True)
        if not self.config.recovery_available:
            return self._fail(now_s, 'yol tikali: kurtarma dugumu yok', needs_help=True)
        exit_actions = self._start_gate_exit(now_s, 'yol tikali')
        if exit_actions is not None:
            return exit_actions
        if self.backtrack_used or self.stuck_recovery_count >= self.config.max_stuck_recoveries:
            return self._fail(
                now_s, 'yol tikali: geri cekilme hakki kalmadi', needs_help=True)
        self.stuck_recovery_count += 1
        self.recover_reason = RecoverReason.STUCK
        self.is_path_blocked = True
        # Manevradan sonraki ilk tikanma yeniden planla karsilanir.
        self._last_blocked_s = float('-inf')
        self._enter(TaskState.RECOVER, now_s, 'yol tikali: kisa geri cekilme')
        return [Action.SET_PROFILE_RECOVERY, Action.START_RECOVERY]

    def _on_boxed_in(self, now_s: float) -> List[Action]:
        """Kose kilidi: yerel planlayici iki engel arasinda pivot salinimi bildirdi.

        Monitor kurtarma profiline (sekizgen govde) alinir ve agv_recovery yerinde donus yapar;
        donus siniri asilirsa ya da kurtarma dugumu yoksa yardim cagrilir.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        if self.config.hold_on_stuck:
            return self._on_hold(now_s, 'kose kilidi (kurtarma testi)')
        if not self.config.recovery_available:
            return [Action.CANCEL_FOLLOW] + self._fail(
                now_s, 'kose kilidi: kurtarma dugumu yok', needs_help=True)
        exit_actions = self._start_gate_exit(now_s, 'kose kilidi')
        if exit_actions is not None:
            return [Action.CANCEL_FOLLOW] + exit_actions
        if self.turnaround_count >= self.config.max_turnarounds:
            return [Action.CANCEL_FOLLOW] + self._fail(
                now_s, 'kose kilidi: donus kurtarmasi siniri asildi', needs_help=True)
        self.turnaround_count += 1
        self.recover_reason = RecoverReason.BOXED_IN
        self._enter(TaskState.RECOVER, now_s,
                    f'kose kilidi: donus kurtarmasi {self.turnaround_count}')
        return [Action.CANCEL_FOLLOW, Action.SET_PROFILE_RECOVERY, Action.START_RECOVERY]

    def _in_blocked(self, event: Event, now_s: float) -> List[Action]:
        """BLOCKED: engel kalkarsa devam; dodge_after_s'de dolasma, sure dolarsa yeniden plan.

        Args:
            event: Gelen olay.
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        if event is Event.MONITOR_CLEAR:
            self._enter(TaskState.FOLLOW, now_s, 'engel kalkti, devam')
            return []
        if event is Event.FOLLOW_DONE:
            return self._on_follow_done(now_s)
        if event is Event.FOLLOW_FAILED:
            return self._retry(now_s, 'controller hata verdi')
        if event is Event.PATH_BLOCKED:
            return self._on_path_blocked(now_s)
        if event is Event.BOXED_IN:
            return self._on_boxed_in(now_s)
        if event is Event.DETOUR_OK:
            self.detour_count += 1
            self._enter(TaskState.FOLLOW, now_s, f'engelden dolasiliyor ({self.detour_count})')
            return [Action.CANCEL_FOLLOW, Action.START_FOLLOW]
        if event is Event.TICK and self._is_dodge_due(now_s):
            self.is_detour_requested = True
            return [Action.REQUEST_DETOUR]
        if event is Event.TICK and now_s - self._entered_s > self.config.blocked_timeout_s:
            return [Action.CANCEL_FOLLOW] + self._retry(now_s, 'engel kalkmadi')
        return []

    def _is_dodge_due(self, now_s: float) -> bool:
        """Engel dodge_after_s boyunca kalkmadi ve bu bekleyiste dolasma henuz istenmedi mi.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Dolasma istenecekse True.
        """
        return (self.config.dodge_after_s > 0.0 and not self.is_detour_requested
                and self.detour_count < self.config.max_detours
                and now_s - self._entered_s >= self.config.dodge_after_s)

    def _in_retry(self, event: Event, now_s: float) -> List[Action]:
        """RETRY durumu: robot durur; konum kontrolu ve bekleme bitince yeniden plan.

        Args:
            event: Gelen olay.
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        if self.is_arrival_check:
            return self._on_arrival(event, now_s)
        if event is Event.LOC_OK:
            self.is_localization_checked = True
            if self.is_strike_check and self.is_strike_exit_due:
                return self._start_strike_exit(now_s)
        if event is Event.LOC_LOST:
            if self.is_strike_check:
                return self._fail(now_s, 'sert donus sonrasi konum dogrulanamadi', needs_help=True)
            return self._on_loc_lost(now_s)
        is_delay_over = now_s - self._entered_s >= self.config.retry_delay_s
        if event is Event.TICK and is_delay_over and self.is_localization_checked:
            self._enter(TaskState.PLAN, now_s, f'yeniden plan {self.retry_count}')
            return [Action.REQUEST_PLAN]
        return []

    def _on_arrival(self, event: Event, now_s: float) -> List[Action]:
        """Varis denetimi: dogruysa biter, poz kaydiysa yeniden surer, yetersizse yineler.

        Deneme hakki bitince hedef uyariyla tamamlanir: haritada olmayan esyalar uyumu surekli
        dusuk tutabilir ve gorev sonsuza dek bekleyemez.

        Args:
            event: Gelen olay.
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        has_retry = self.arrival_checks < self.config.max_arrival_checks
        if event is Event.ARRIVAL_MOVED and has_retry:
            self._enter(TaskState.PLAN, now_s, 'hedefte konum duzeltildi, yeniden plan')
            return [Action.REQUEST_PLAN]
        if event is Event.ARRIVAL_LOW and has_retry:
            self.arrival_checks += 1
            return [Action.CHECK_ARRIVAL]
        if event is Event.ARRIVAL_LOW:
            self._enter(TaskState.DONE, now_s, 'hedefe ulasildi; konum dogrulugu dusuk')
        elif event in (Event.ARRIVAL_OK, Event.ARRIVAL_MOVED):
            self._enter(TaskState.DONE, now_s, 'hedefe ulasildi')
        return []

    def _in_recover(self, event: Event, now_s: float) -> List[Action]:
        """RECOVER durumu: manevra bitince konum duzeltilir, sonra yeniden planlanir.

        Args:
            event: Gelen olay.
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        if self.config.turn_strike:
            actions = self._in_strike(event, now_s)
            if actions is not None:
                return actions
        if event is Event.PIVOT_SLIP and self.recover_reason is RecoverReason.BOXED_IN:
            # Donus kurtarmasi teker patinajinda: birak, takilma kurtarmasina gec.
            return [Action.CANCEL_RECOVERY] + self._on_stuck(now_s)
        is_wheel_recovery = (self.recover_reason is RecoverReason.STUCK
                             and not self.is_path_blocked)
        if is_wheel_recovery and event in (Event.RECOVER_OK, Event.RECOVER_FAILED):
            if self.is_last_chance:
                return self._renew_goal(now_s)
            if event is Event.RECOVER_FAILED:
                self.is_last_chance = True
                self._enter(TaskState.RECOVER, now_s, 'kurtulma dogrulanamadi: son bir R4')
                return [Action.START_RECOVERY]
        if event is Event.RECOVER_OK and self.config.check_localization:
            actions = self._pause_for_check(
                now_s, 'manevra bitti: konum duzeltiliyor', Action.REFINE_LOCALIZATION)
            self.is_check_pending = self.config.post_recovery_check_s > 0.0
            return [Action.SET_PROFILE_NAV] + actions
        if event is Event.RECOVER_OK and self.recover_reason is RecoverReason.GATE_EXIT:
            self._enter(TaskState.PLAN, now_s, 'gecitten cikildi, yeniden plan')
            return [Action.SET_PROFILE_NAV, Action.REQUEST_PLAN]
        if event is Event.RECOVER_OK and self.recover_reason is RecoverReason.BOXED_IN:
            # Yerinde donuste teker kaymaz; lokalizasyon bozulmaz, hemen yeniden planlanir.
            self._enter(TaskState.PLAN, now_s, 'donus tamam, yeniden plan')
            return [Action.SET_PROFILE_NAV, Action.REQUEST_PLAN]
        if event is Event.RECOVER_OK:
            self._enter(TaskState.SETTLE, now_s, 'kurtuldu, lokalizasyon bekleniyor')
            return [Action.SET_PROFILE_NAV]
        if event is Event.RECOVER_FAILED:
            return [Action.SET_PROFILE_NAV] + self._fail(
                now_s, 'kurtarma basarisiz', needs_help=True)
        return []

    def _in_strike(self, event: Event, now_s: float) -> Optional[List[Action]]:
        """Sert donus adimlari: donus, konum onayi, duz hamle, konum onayi, yeniden plan.

        Args:
            event: Gelen olay.
            now_s: Tekduze saat [s].

        Returns:
            Eylemler; olay sert donusle ilgili degilse None.
        """
        is_turn = self.recover_reason is RecoverReason.BOXED_IN
        is_exit = self.recover_reason is RecoverReason.STRIKE_EXIT
        if is_turn and event is Event.PIVOT_SLIP:
            return []  # vuruslarda patinaj beklenir; manevra kendi sonucunu verir
        if is_turn and event is Event.RECOVER_FAILED:
            return [Action.SET_PROFILE_NAV] + self._on_stuck(now_s)
        if not ((is_turn and event is Event.RECOVER_OK)
                or (is_exit and event in (Event.RECOVER_OK, Event.RECOVER_FAILED))):
            return None
        if not self.config.check_localization:
            if is_turn:
                return self._start_strike_exit(now_s)
            self._enter(TaskState.PLAN, now_s, 'sert donus tamam, yeniden plan')
            return [Action.SET_PROFILE_NAV, Action.REQUEST_PLAN]
        actions = self._pause_for_check(
            now_s, 'sert donus: konum onaylaniyor', Action.REFINE_LOCALIZATION)
        self.is_strike_check = True
        self.is_strike_exit_due = is_turn
        self.is_check_pending = is_exit and self.config.post_recovery_check_s > 0.0
        return [Action.SET_PROFILE_NAV] + actions

    def _start_strike_exit(self, now_s: float) -> List[Action]:
        """Konum onaylandi: sert duz hamleyi ister.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        self.is_strike_check = False
        self.is_strike_exit_due = False
        self.recover_reason = RecoverReason.STRIKE_EXIT
        self._enter(TaskState.RECOVER, now_s, 'sert donus: duz hamle')
        return [Action.SET_PROFILE_RECOVERY, Action.START_RECOVERY]

    def _renew_goal(self, now_s: float) -> List[Action]:
        """Son R4'ten sonra sonucu ne olursa olsun hedefe yeniden planlar.

        Kurtulma bazen dogrulanamaz; hedefi yenilemek robotun kendisinin gorebilmesini saglar.
        Gercekten takiliysa yeni takilma gelir ve hedef basina kurtarma siniri yardim cagirir.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        self.is_last_chance = False
        if self.config.check_localization:
            actions = self._pause_for_check(
                now_s, 'son R4 bitti: hedef yenileniyor', Action.REFINE_LOCALIZATION)
            return [Action.SET_PROFILE_NAV] + actions
        self._enter(TaskState.PLAN, now_s, 'son R4 bitti: hedef yenileniyor')
        return [Action.SET_PROFILE_NAV, Action.REQUEST_PLAN]

    def _in_settle(self, event: Event, now_s: float) -> List[Action]:
        """SETTLE durumu: patinajdan sonra odometri yanlistir; poz oturmadan plan istenmez.

        Args:
            event: Gelen olay.
            now_s: Tekduze saat [s].

        Returns:
            Eylemler.
        """
        if event is Event.LOCALIZED:
            self._enter(TaskState.PLAN, now_s, 'lokalizasyon oturdu, yeniden plan')
            return [Action.REQUEST_PLAN]
        if event is Event.TICK and now_s - self._entered_s > self.config.settle_timeout_s:
            return self._fail(now_s, 'lokalizasyon oturmadi', needs_help=True)
        return []
