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

"""ElevatorTask sirasini, kesinti ve devam kurallarini denetler (ROS gerekmez)."""

from agv_manager.core import elevator_route as route
from agv_manager.core.elevator_task import (
    Action, build_program, Command, ElevatorTask, Event, ItemKind, Phase, WAIT_DOOR_OPEN,
    WAIT_FLOOR_READY, WAIT_RESUME)
import pytest


def actions(commands):
    """Komutlarin eylem adlarini verir."""
    return [command.action for command in commands]


def run_to_stage(task: ElevatorTask, stage: int) -> None:
    """Gorevi ilk NAV'dan baslayip verilen asamanin calistigi ana getirir (onaylar verilir)."""
    task.start('a1', True)
    task.handle(Event.NAV_OK)
    while not (task.is_stage_running and task.current_stage == stage):
        if task.is_stage_running:
            task.handle(Event.STAGE_OK)
        elif task.waiting_for:
            task.handle(Event.CONFIRM)
        else:
            task.handle(Event.LOC_OK)


def test_program_with_room_has_eight_items_in_order() -> None:
    """Oda varsa program NAV, TO_FRONT, onay, ENTER, onay, EXIT, konum, TO_DOOR sirasindadir."""
    program = build_program(True)
    assert [item.kind for item in program] == [
        ItemKind.NAV, ItemKind.STAGE, ItemKind.WAIT, ItemKind.STAGE, ItemKind.WAIT,
        ItemKind.STAGE, ItemKind.LOC_CHECK, ItemKind.STAGE]
    assert [item.stage for item in program if item.kind is ItemKind.STAGE] == [
        route.STAGE_TO_FRONT, route.STAGE_ENTER_CABIN, route.STAGE_EXIT_CABIN,
        route.STAGE_TO_DOOR]
    assert program[0].nav_target == 'door_out'


def test_program_without_room_goes_to_front_and_skips_door_stages() -> None:
    """Odasiz katta NAV asansor onune gider; TO_FRONT ve TO_DOOR yoktur."""
    program = build_program(False)
    assert program[0].nav_target == 'front'
    stages = [item.stage for item in program if item.kind is ItemKind.STAGE]
    assert stages == [route.STAGE_ENTER_CABIN, route.STAGE_EXIT_CABIN]


def test_happy_path_walks_every_step_and_finishes() -> None:
    """Tam akis: komutlar sirayla gelir, iki onay istenir, sonda basarili FINISH."""
    task = ElevatorTask()
    assert task.start('a1', True) == [Command(Action.SEND_NAV, nav_target='door_out')]
    assert task.is_nav_running and not task.is_elevator_mode
    assert task.handle(Event.NAV_OK) == [
        Command(Action.SEND_STAGE, stage=route.STAGE_TO_FRONT)]
    assert task.is_stage_running and task.is_elevator_mode
    assert task.handle(Event.STAGE_OK) == []
    assert task.waiting_for == WAIT_DOOR_OPEN and task.phase is Phase.WAITING
    assert task.handle(Event.CONFIRM) == [
        Command(Action.SEND_STAGE, stage=route.STAGE_ENTER_CABIN)]
    assert task.handle(Event.STAGE_OK) == []
    assert task.waiting_for == WAIT_FLOOR_READY
    assert task.handle(Event.CONFIRM) == [
        Command(Action.SEND_STAGE, stage=route.STAGE_EXIT_CABIN)]
    assert task.handle(Event.STAGE_OK) == [Command(Action.LOC_CHECK)]
    assert task.step_name == 'LOC_CHECK'
    assert task.handle(Event.LOC_OK) == [
        Command(Action.SEND_STAGE, stage=route.STAGE_TO_DOOR)]
    assert task.handle(Event.STAGE_OK) == [Command(Action.FINISH, success=True)]
    assert not task.is_active and task.last_success is True


def test_start_while_active_is_ignored() -> None:
    """Suren gorev varken ikinci start komut uretmez ve durumu bozmaz."""
    task = ElevatorTask()
    task.start('a1', True)
    assert task.start('a2', True) == []
    assert task.elevator_id == 'a1'


def test_nav_failure_finishes_without_resume() -> None:
    """Nav2 segmenti basarisizsa gorev biter; yurutucuye devir olmaz."""
    task = ElevatorTask()
    task.start('a1', True)
    assert actions(task.handle(Event.NAV_FAILED)) == [Action.FINISH]
    assert task.last_success is False and not task.is_active


def test_confirm_is_ignored_unless_waiting() -> None:
    """Onay yalniz beklerken etkilidir; asama ya da Nav2 suruyorken yok sayilir."""
    task = ElevatorTask()
    task.start('a1', True)
    assert task.handle(Event.CONFIRM) == []
    task.handle(Event.NAV_OK)
    assert task.handle(Event.CONFIRM) == []
    assert task.is_stage_running


def test_stage_failure_waits_for_resume_and_restarts_from_segment() -> None:
    """Asama hatasi 'resume' bekletir; onayda ayni asama kalinan segmentten yeniden gider."""
    task = ElevatorTask()
    task.start('a1', True)
    task.handle(Event.NAV_OK)
    assert task.handle(Event.STAGE_FAILED, reason='gate_failed', segment=2) == []
    assert task.waiting_for == WAIT_RESUME and task.resume_segment == 2
    assert task.is_elevator_mode and not task.is_stage_running
    assert task.step_name == 'RESUME_TO_FRONT'
    assert task.handle(Event.CONFIRM) == [
        Command(Action.SEND_STAGE, stage=route.STAGE_TO_FRONT, start_segment=2)]
    assert task.is_stage_running
    task.handle(Event.STAGE_OK)
    assert task.waiting_for == WAIT_DOOR_OPEN and task.resume_segment == 0


def test_room_exit_resume_locates_before_driving() -> None:
    """Odadan cikis onayla surdurulurken once konum aranir; bulunamazsa robot surmez."""
    task = ElevatorTask()
    run_to_stage(task, route.STAGE_TO_DOOR)
    task.handle(Event.STAGE_FAILED, reason='gate_failed', segment=1)
    assert task.handle(Event.CONFIRM) == [Command(Action.LOC_CHECK)]
    assert task.is_locating_for_resume
    assert task.handle(Event.LOC_FAILED, reason='uyum %59') == []
    assert task.waiting_for == WAIT_RESUME and task.resume_segment == 1
    assert not task.is_locating_for_resume
    assert task.handle(Event.CONFIRM) == [Command(Action.LOC_CHECK)]
    assert task.handle(Event.LOC_OK) == [
        Command(Action.SEND_STAGE, stage=route.STAGE_TO_DOOR, start_segment=1)]
    assert task.is_stage_running and not task.is_locating_for_resume


def test_cancel_while_locating_finishes() -> None:
    """Konum aranirken iptal gorevi bitirir; gec gelen sonuc surus baslatmaz."""
    task = ElevatorTask()
    run_to_stage(task, route.STAGE_TO_DOOR)
    task.handle(Event.STAGE_FAILED, reason='x', segment=1)
    task.handle(Event.CONFIRM)
    assert Action.FINISH in actions(task.handle(Event.CANCEL))
    assert task.handle(Event.LOC_OK) == []


def test_door_decision_covers_door_wait_and_stalled_cabin_entry_only() -> None:
    """Tekrar dene ve baska asansor yalniz kapi onayinda ve durmus kabine girisinde gecerlidir."""
    task = ElevatorTask()
    task.start('a1', True)
    assert not task.is_door_decision
    task.handle(Event.NAV_OK)
    task.handle(Event.STAGE_FAILED, reason='gate_failed', segment=1)
    assert task.waiting_for == WAIT_RESUME and not task.is_door_decision
    task.handle(Event.CONFIRM)
    task.handle(Event.STAGE_OK)
    assert task.waiting_for == WAIT_DOOR_OPEN and task.is_door_decision
    task.handle(Event.CONFIRM)
    assert not task.is_door_decision
    task.handle(Event.STAGE_FAILED, reason='timeout', segment=3)
    assert task.waiting_for == WAIT_RESUME and task.is_door_decision
    task.handle(Event.CONFIRM)
    task.handle(Event.STAGE_OK)
    assert task.waiting_for == 'floor_ready' and not task.is_door_decision


def test_interrupt_cancels_stage_then_waits_for_resume() -> None:
    """Kesinti asamayi iptal ettirir; sonuc gelince devam onayi beklenir."""
    task = ElevatorTask()
    run_to_stage(task, route.STAGE_ENTER_CABIN)
    assert task.handle(Event.INTERRUPTED) == [Command(Action.CANCEL_STAGE)]
    assert task.phase is Phase.INTERRUPTING and task.is_stage_running
    assert task.handle(Event.INTERRUPTED) == []
    assert task.handle(Event.STAGE_FAILED, reason='canceled', segment=0) == []
    assert task.waiting_for == WAIT_RESUME
    assert task.handle(Event.CONFIRM)[0].stage == route.STAGE_ENTER_CABIN


def test_stage_finishing_during_interrupt_advances() -> None:
    """Kesinti sirasinda asama tamamlanirsa gorev sonraki adima gecer."""
    task = ElevatorTask()
    run_to_stage(task, route.STAGE_ENTER_CABIN)
    task.handle(Event.INTERRUPTED)
    assert task.handle(Event.STAGE_OK) == []
    assert task.waiting_for == WAIT_FLOOR_READY


def test_interrupt_is_ignored_during_nav_and_waiting() -> None:
    """Kesinti Nav2 segmentinde (NavTaskFsm kendisi askiya alir) ve beklerken etkisizdir."""
    task = ElevatorTask()
    task.start('a1', True)
    assert task.handle(Event.INTERRUPTED) == []
    assert task.is_nav_running
    task.handle(Event.NAV_OK)
    task.handle(Event.STAGE_OK)
    assert task.handle(Event.INTERRUPTED) == []
    assert task.waiting_for == WAIT_DOOR_OPEN


@pytest.mark.parametrize('stage', [route.STAGE_TO_FRONT, route.STAGE_ENTER_CABIN,
                                   route.STAGE_EXIT_CABIN, route.STAGE_TO_DOOR])
def test_cancel_during_each_stage_cancels_and_finishes(stage: int) -> None:
    """Iptal, calisan asamayi iptal ettirir ve gorevi basarisiz bitirir."""
    task = ElevatorTask()
    run_to_stage(task, stage)
    assert actions(task.handle(Event.CANCEL)) == [Action.CANCEL_STAGE, Action.FINISH]
    assert not task.is_active and task.last_success is False


def test_cancel_during_nav_waiting_and_resume() -> None:
    """Iptal Nav2 segmentinde, onay beklerken ve resume beklerken de calisir."""
    task = ElevatorTask()
    task.start('a1', True)
    assert actions(task.handle(Event.CANCEL)) == [Action.CANCEL_NAV, Action.FINISH]
    task.start('a1', True)
    task.handle(Event.NAV_OK)
    task.handle(Event.STAGE_OK)
    assert actions(task.handle(Event.CANCEL)) == [Action.FINISH]
    task.start('a1', True)
    task.handle(Event.NAV_OK)
    task.handle(Event.STAGE_FAILED, reason='x', segment=1)
    assert actions(task.handle(Event.CANCEL)) == [Action.FINISH]


def test_idle_task_ignores_everything() -> None:
    """Gorev yokken olaylar komut uretmez."""
    task = ElevatorTask()
    for event in Event:
        assert task.handle(event) == []
    assert task.item is None and task.step_name == '' and task.current_stage == 0


def test_start_exit_runs_given_stages_from_given_segment() -> None:
    """Cikis programi verilen asamalari sirayla calistirip basariyla biter."""
    task = ElevatorTask()
    commands = task.start_exit('a1', [(route.STAGE_EXIT_CABIN, 0), (route.STAGE_TO_DOOR, 0)])
    assert actions(commands) == [Action.SEND_STAGE]
    assert task.is_stage_running and task.current_stage == route.STAGE_EXIT_CABIN
    commands = task.handle(Event.STAGE_OK)
    assert commands[0].stage == route.STAGE_TO_DOOR
    assert actions(task.handle(Event.STAGE_OK)) == [Action.FINISH]
    assert task.last_success is True


def test_start_exit_resumes_mid_route_and_ignores_empty_list() -> None:
    """Ilk asama kalinan segmentten baslar; bos liste gorev baslatmaz."""
    task = ElevatorTask()
    assert task.start_exit('a1', []) == []
    commands = task.start_exit('a1', [(route.STAGE_TO_DOOR, 2)])
    assert commands[0].start_segment == 2
    assert actions(task.handle(Event.STAGE_OK)) == [Action.FINISH]
    # Sonraki asama (varsa) segment 0'dan baslar.
    assert task.start_exit('a1', [(route.STAGE_EXIT_CABIN, 1), (route.STAGE_TO_DOOR, 3)])
    assert task.handle(Event.STAGE_OK)[0].start_segment == 0


def test_elevator_area_covers_room_and_cabin_including_waits() -> None:
    """On oda ve kabin sureci (onay ve konum adimlari dahil) alan sayilir; Nav2 ve bos degil."""
    task = ElevatorTask()
    assert not task.is_in_elevator_area
    task.start('a1', True)
    assert not task.is_in_elevator_area
    task.handle(Event.NAV_OK)
    while task.is_active:
        assert task.is_in_elevator_area
        if task.is_stage_running:
            task.handle(Event.STAGE_OK)
        elif task.waiting_for:
            task.handle(Event.CONFIRM)
        else:
            task.handle(Event.LOC_OK)
    assert not task.is_in_elevator_area
