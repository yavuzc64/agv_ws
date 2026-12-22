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

"""Navigasyon gorev makinesinin gecislerini denetler (ROS gerekmez)."""

from agv_manager.core.nav_task_fsm import (
    Action, Event, NavTaskFsm, RecoverReason, TaskConfig, TaskState)


def _following(config: TaskConfig = None) -> NavTaskFsm:
    """FOLLOW durumuna getirilmis bir makine dondurur."""
    fsm = NavTaskFsm(config or TaskConfig())
    fsm.handle(Event.GOAL, 0.0)
    fsm.handle(Event.PLAN_OK, 0.0)
    return fsm


def test_goal_plans_then_follows_then_done() -> None:
    """Hedef -> plan -> izleme -> bitti sirasi dogru eylemleri uretir."""
    fsm = NavTaskFsm(TaskConfig())
    assert fsm.handle(Event.GOAL, 0.0) == [Action.REQUEST_PLAN]
    assert fsm.state is TaskState.PLAN
    assert fsm.handle(Event.PLAN_OK, 1.0) == [Action.START_FOLLOW]
    assert fsm.handle(Event.FOLLOW_DONE, 5.0) == []
    assert fsm.state is TaskState.DONE and not fsm.is_active


def test_plan_failure_retries_then_fails() -> None:
    """Yol bulunamazsa yeniden denenir; sinir asilinca gorev basarisiz biter, yardim cagrilmaz."""
    fsm = NavTaskFsm(TaskConfig(max_retries=1, retry_delay_s=1.0))
    fsm.handle(Event.GOAL, 0.0)
    assert fsm.handle(Event.PLAN_FAILED, 1.0) == []
    assert fsm.state is TaskState.RETRY
    fsm.handle(Event.TICK, 2.5)
    assert fsm.handle(Event.PLAN_FAILED, 3.0) == []
    assert fsm.state is TaskState.FAILED


def test_blocked_resumes_without_replanning() -> None:
    """Engel kalkinca izleme kesintisiz surer."""
    fsm = _following()
    fsm.handle(Event.MONITOR_STOPPED, 1.0)
    assert fsm.state is TaskState.BLOCKED
    assert fsm.handle(Event.TICK, 10.0) == []
    assert fsm.handle(Event.MONITOR_CLEAR, 11.0) == []
    assert fsm.state is TaskState.FOLLOW and fsm.retry_count == 0


def test_blocked_timeout_replans_after_delay() -> None:
    """Engel kalkmazsa izleme iptal edilir, bekleme sonrasi yeniden planlanir."""
    fsm = _following(TaskConfig(blocked_timeout_s=30.0, retry_delay_s=2.0))
    fsm.handle(Event.MONITOR_STOPPED, 0.0)
    assert fsm.handle(Event.TICK, 31.0) == [Action.CANCEL_FOLLOW]
    assert fsm.state is TaskState.RETRY and fsm.retry_count == 1
    assert fsm.handle(Event.TICK, 32.0) == []
    assert fsm.handle(Event.TICK, 33.5) == [Action.REQUEST_PLAN]
    assert fsm.state is TaskState.PLAN


def test_retry_limit_fails_the_task() -> None:
    """Yeniden plan siniri asilinca gorev basarisiz olur."""
    fsm = _following(TaskConfig(max_retries=1, retry_delay_s=0.0))
    fsm.handle(Event.FOLLOW_FAILED, 1.0)
    fsm.handle(Event.TICK, 1.1)
    fsm.handle(Event.PLAN_OK, 1.2)
    fsm.handle(Event.FOLLOW_FAILED, 2.0)
    assert fsm.state is TaskState.FAILED


def test_stuck_runs_recovery_then_waits_for_localization() -> None:
    """Takilma: izleme kesilir, profil degisir, kurtarma ve oturma sonrasi yeniden plan."""
    fsm = _following(TaskConfig(recovery_available=True))
    assert fsm.handle(Event.STUCK_DETECTED, 1.0) == [
        Action.CANCEL_FOLLOW, Action.SET_PROFILE_RECOVERY, Action.START_RECOVERY]
    assert fsm.state is TaskState.RECOVER
    assert fsm.handle(Event.RECOVER_OK, 5.0) == [Action.SET_PROFILE_NAV]
    assert fsm.state is TaskState.SETTLE
    assert fsm.handle(Event.TICK, 6.0) == []
    assert fsm.handle(Event.LOCALIZED, 7.0) == [Action.REQUEST_PLAN]


def test_stuck_without_recovery_node_calls_help() -> None:
    """Kurtarma dugumu yoksa takilma dogrudan yardim cagirir."""
    fsm = _following(TaskConfig(recovery_available=False))
    assert fsm.handle(Event.STUCK_DETECTED, 1.0) == [Action.CANCEL_FOLLOW, Action.CALL_HELP]
    assert fsm.state is TaskState.FAILED


def test_failed_recovery_and_settle_timeout_call_help() -> None:
    """Kurtarma basarisizligi ve oturmayan lokalizasyon yardim cagirir."""
    fsm = _following(TaskConfig(recovery_available=True, settle_timeout_s=20.0))
    fsm.handle(Event.BOXED_IN, 0.0)
    assert fsm.handle(Event.RECOVER_FAILED, 1.0) == [Action.SET_PROFILE_NAV, Action.CALL_HELP]
    fsm = _following(TaskConfig(recovery_available=True, settle_timeout_s=20.0))
    fsm.handle(Event.STUCK_DETECTED, 0.0)
    fsm.handle(Event.RECOVER_OK, 1.0)
    assert fsm.handle(Event.TICK, 22.0) == [Action.CALL_HELP]
    assert fsm.state is TaskState.FAILED


def test_cancel_stops_open_actions() -> None:
    """Iptal, acik action'i kapatir; bos durumda hicbir sey yapmaz."""
    fsm = _following()
    assert fsm.handle(Event.CANCEL, 1.0) == [Action.CANCEL_FOLLOW]
    assert fsm.state is TaskState.NONE
    assert fsm.handle(Event.CANCEL, 2.0) == []
    fsm = _following(TaskConfig(recovery_available=True))
    fsm.handle(Event.STUCK_DETECTED, 0.0)
    assert fsm.handle(Event.CANCEL, 1.0) == [Action.CANCEL_RECOVERY, Action.SET_PROFILE_NAV]


def test_new_goal_preempts_running_task() -> None:
    """Suren gorev varken gelen hedef once izlemeyi keser, sayaci sifirlar."""
    fsm = _following()
    fsm.retry_count = 2
    assert fsm.handle(Event.GOAL, 3.0) == [Action.CANCEL_FOLLOW, Action.REQUEST_PLAN]
    assert fsm.retry_count == 0


def test_events_outside_their_state_are_ignored() -> None:
    """Durumla ilgisiz olaylar gecis yapmaz."""
    fsm = NavTaskFsm(TaskConfig())
    assert fsm.handle(Event.FOLLOW_DONE, 0.0) == []
    assert fsm.handle(Event.TICK, 1.0) == []
    assert fsm.state is TaskState.NONE


def test_boxed_in_turns_around_then_replans_without_settle() -> None:
    """Kose kilidi: profil degisir, donus kurtarmasi, sonra dogrudan yeniden plan."""
    fsm = _following(TaskConfig(recovery_available=True))
    fsm.handle(Event.MONITOR_STOPPED, 0.5)
    assert fsm.handle(Event.BOXED_IN, 1.0) == [
        Action.CANCEL_FOLLOW, Action.SET_PROFILE_RECOVERY, Action.START_RECOVERY]
    assert fsm.state is TaskState.RECOVER and fsm.recover_reason is RecoverReason.BOXED_IN
    assert fsm.handle(Event.RECOVER_OK, 9.0) == [Action.SET_PROFILE_NAV, Action.REQUEST_PLAN]
    assert fsm.state is TaskState.PLAN


def test_boxed_in_limit_calls_help() -> None:
    """Donus kurtarmasi siniri asilinca ya da kurtarma dugumu yoksa yardim cagrilir."""
    fsm = _following(TaskConfig(recovery_available=True, max_turnarounds=1))
    fsm.handle(Event.BOXED_IN, 1.0)
    fsm.handle(Event.RECOVER_OK, 2.0)
    fsm.handle(Event.PLAN_OK, 2.1)
    assert fsm.handle(Event.BOXED_IN, 3.0) == [Action.CANCEL_FOLLOW, Action.CALL_HELP]
    assert fsm.state is TaskState.FAILED
    fsm = _following(TaskConfig(recovery_available=False))
    assert Action.CALL_HELP in fsm.handle(Event.BOXED_IN, 1.0)


def test_new_goal_resets_turnaround_count() -> None:
    """Yeni hedef donus kurtarmasi sayacini sifirlar."""
    fsm = _following(TaskConfig(recovery_available=True))
    fsm.handle(Event.BOXED_IN, 1.0)
    fsm.handle(Event.GOAL, 2.0)
    assert fsm.turnaround_count == 0


def test_suspend_cancels_follow_and_resume_replans() -> None:
    """Askiya alma izlemeyi keser, sayaclari korur; devam mevcut pozdan yeniden plan ister."""
    fsm = _following()
    fsm.handle(Event.FOLLOW_FAILED, 1.0)
    fsm.handle(Event.TICK, 5.0)
    fsm.handle(Event.PLAN_OK, 5.0)
    assert fsm.handle(Event.SUSPEND, 6.0) == [Action.CANCEL_FOLLOW]
    assert fsm.state is TaskState.SUSPENDED and fsm.is_active
    assert fsm.handle(Event.SUSPEND, 7.0) == []
    assert fsm.handle(Event.FOLLOW_DONE, 7.0) == []
    assert fsm.handle(Event.RESUME, 20.0) == [Action.REQUEST_PLAN]
    assert fsm.state is TaskState.PLAN and fsm.retry_count == 1


def test_suspend_during_recovery_restores_nav_profile() -> None:
    """Kurtarma sirasinda askiya alma manevrayi keser ve monitoru nav profiline dondurur."""
    fsm = _following(TaskConfig(recovery_available=True))
    fsm.handle(Event.BOXED_IN, 1.0)
    assert fsm.handle(Event.SUSPEND, 2.0) == [Action.CANCEL_RECOVERY, Action.SET_PROFILE_NAV]
    assert fsm.state is TaskState.SUSPENDED


def test_suspend_times_out_to_none() -> None:
    """Askidaki gorev suspend_max_s dolunca iptal edilir."""
    fsm = _following(TaskConfig(suspend_max_s=60.0))
    fsm.handle(Event.SUSPEND, 0.0)
    fsm.handle(Event.TICK, 59.0)
    assert fsm.state is TaskState.SUSPENDED
    fsm.handle(Event.TICK, 61.0)
    assert fsm.state is TaskState.NONE and not fsm.is_active


def test_new_goal_or_cancel_while_suspended() -> None:
    """Askidayken yeni hedef sayaclari sifirlayip planlar; iptal gorevi birakir."""
    fsm = _following()
    fsm.handle(Event.FOLLOW_FAILED, 1.0)
    fsm.handle(Event.SUSPEND, 2.0)
    assert fsm.handle(Event.GOAL, 3.0) == [Action.REQUEST_PLAN]
    assert fsm.retry_count == 0
    fsm.handle(Event.SUSPEND, 4.0)
    assert fsm.handle(Event.CANCEL, 5.0) == []
    assert fsm.state is TaskState.NONE


def test_suspend_ignored_without_task() -> None:
    """Gorev yokken askiya alma bir sey yapmaz."""
    fsm = NavTaskFsm(TaskConfig())
    assert fsm.handle(Event.SUSPEND, 0.0) == []
    assert fsm.state is TaskState.NONE


def test_hold_suspension_prevents_timeout() -> None:
    """Motor gucu kesikken sayac sifirlanir; askidaki gorev zaman asimina dusmez."""
    fsm = _following(TaskConfig(suspend_max_s=60.0))
    fsm.handle(Event.SUSPEND, 0.0)
    fsm.hold_suspension(50.0)
    fsm.handle(Event.TICK, 100.0)
    assert fsm.state is TaskState.SUSPENDED
    fsm.handle(Event.TICK, 111.0)
    assert fsm.state is TaskState.NONE


def _retrying_with_check() -> NavTaskFsm:
    """Konum kontrolu acik, controller hatasiyla RETRY'ye dusmus bir makine dondurur."""
    fsm = _following(TaskConfig(recovery_available=True, check_localization=True))
    assert fsm.handle(Event.FOLLOW_FAILED, 1.0) == [Action.CHECK_LOCALIZATION]
    return fsm


def test_retry_waits_for_localization_check() -> None:
    """RETRY konum kontrolu sonuclanmadan plan istemez; dogruysa bekleme sonrasi planlar."""
    fsm = _retrying_with_check()
    assert fsm.handle(Event.TICK, 5.0) == []
    fsm.handle(Event.LOC_OK, 5.5)
    assert fsm.handle(Event.TICK, 5.6) == [Action.REQUEST_PLAN]


def test_lost_searches_then_turns_in_steps_then_replans() -> None:
    """Kayip: arama; olmazsa donus adimi, adimdan sonra yeniden arama; duzelince plan."""
    fsm = _retrying_with_check()
    assert fsm.handle(Event.LOC_LOST, 2.0) == [Action.RELOCALIZE_SEARCH]
    assert fsm.state is TaskState.RELOCALIZE
    assert fsm.handle(Event.LOC_LOST, 3.0) == [Action.SET_PROFILE_RECOVERY, Action.START_RECOVERY]
    assert fsm.recover_reason is RecoverReason.RELOCALIZE and fsm.relocalize_turns == 1
    assert fsm.handle(Event.RECOVER_OK, 10.0) == [Action.SET_PROFILE_NAV, Action.RELOCALIZE_SEARCH]
    assert fsm.handle(Event.LOC_OK, 12.0) == [Action.REQUEST_PLAN]
    assert fsm.state is TaskState.PLAN


def test_turn_steps_limit_calls_help() -> None:
    """Donus adimlari bitip konum duzelmezse yardim cagrilir."""
    fsm = NavTaskFsm(TaskConfig(recovery_available=True, check_localization=True,
                                max_relocalize_turns=1))
    fsm.handle(Event.GOAL, 0.0)
    fsm.handle(Event.PLAN_FAILED, 0.5)
    fsm.handle(Event.LOC_LOST, 1.0)
    fsm.handle(Event.LOC_LOST, 2.0)
    fsm.handle(Event.RECOVER_OK, 9.0)
    assert fsm.handle(Event.LOC_LOST, 10.0) == [Action.CALL_HELP]
    assert fsm.state is TaskState.FAILED


def test_check_disabled_keeps_old_retry() -> None:
    """Kontrol kapaliyken RETRY eski gibi yalniz bekler."""
    fsm = _following()
    assert fsm.handle(Event.FOLLOW_FAILED, 1.0) == []
    assert fsm.handle(Event.TICK, 3.5) == [Action.REQUEST_PLAN]


def test_suspend_during_relocalize_turn() -> None:
    """Donus adimi sirasinda askiya alma donusu keser."""
    fsm = _retrying_with_check()
    fsm.handle(Event.LOC_LOST, 2.0)
    fsm.handle(Event.LOC_LOST, 3.0)
    assert fsm.handle(Event.SUSPEND, 4.0) == [Action.CANCEL_RECOVERY, Action.SET_PROFILE_NAV]


def _blocked_with_dodge(**overrides) -> NavTaskFsm:
    """Dolasma acik (8 s), monitor durdurmus bir makine dondurur."""
    fsm = _following(TaskConfig(dodge_after_s=8.0, **overrides))
    fsm.handle(Event.MONITOR_STOPPED, 0.0)
    return fsm


def test_dodge_requests_once_then_follows_detour() -> None:
    """Engel 8 s kalkmazsa bir kez yol istenir; kabul edilen yol izlenir."""
    fsm = _blocked_with_dodge()
    assert fsm.handle(Event.TICK, 7.0) == []
    assert fsm.handle(Event.TICK, 8.0) == [Action.REQUEST_DETOUR]
    assert fsm.handle(Event.TICK, 9.0) == []
    assert fsm.handle(Event.DETOUR_OK, 10.0) == [Action.CANCEL_FOLLOW, Action.START_FOLLOW]
    assert fsm.state is TaskState.FOLLOW and fsm.detour_count == 1


def test_failed_detour_keeps_waiting_until_blocked_timeout() -> None:
    """Yol yoksa beklenir; blocked_timeout_s dolunca eskisi gibi yeniden plan."""
    fsm = _blocked_with_dodge(blocked_timeout_s=30.0)
    fsm.handle(Event.TICK, 8.0)
    assert fsm.handle(Event.DETOUR_FAILED, 9.0) == []
    assert fsm.state is TaskState.BLOCKED
    assert fsm.handle(Event.TICK, 31.0) == [Action.CANCEL_FOLLOW]
    assert fsm.state is TaskState.RETRY


def test_dodge_disabled_and_limit() -> None:
    """dodge_after_s 0 ise istenmez; hedef basina sinir asilinca istenmez."""
    fsm = _following()
    fsm.handle(Event.MONITOR_STOPPED, 0.0)
    assert fsm.handle(Event.TICK, 20.0) == []
    fsm = _blocked_with_dodge(max_detours=1)
    fsm.handle(Event.TICK, 8.0)
    fsm.handle(Event.DETOUR_OK, 9.0)
    fsm.handle(Event.MONITOR_STOPPED, 10.0)
    assert fsm.handle(Event.TICK, 20.0) == []


def test_gate_pending_follow_done_starts_gate_pass() -> None:
    """Giris ucuna ulasilinca (gate_pending) gorev DONE olmaz, GATE'e gecer ve manevra ister."""
    fsm = NavTaskFsm(TaskConfig())
    fsm.handle(Event.GOAL, 0.0)
    fsm.gate_pending = True
    fsm.handle(Event.PLAN_OK, 1.0)
    actions = fsm.handle(Event.FOLLOW_DONE, 2.0)
    assert fsm.state is TaskState.GATE and fsm.is_active
    assert actions == [Action.SET_PROFILE_RECOVERY, Action.START_GATE]
    assert fsm.gate_pending is False


def test_gate_ok_plans_to_final_goal_and_gate_failed_calls_help() -> None:
    """Gecit basarisinda hedefe plan istenir; basarisizlikta yardim cagrilir."""
    fsm = NavTaskFsm(TaskConfig())
    fsm.handle(Event.GATE_START, 0.0)
    assert fsm.state is TaskState.GATE
    assert fsm.handle(Event.GATE_OK, 1.0) == [Action.SET_PROFILE_NAV, Action.REQUEST_PLAN]
    assert fsm.state is TaskState.PLAN
    fsm.handle(Event.GATE_START, 2.0)
    actions = fsm.handle(Event.GATE_FAILED, 3.0)
    assert fsm.state is TaskState.FAILED
    assert actions == [Action.SET_PROFILE_NAV, Action.CALL_HELP]


def test_cancel_during_gate_cancels_maneuver() -> None:
    """Gecit sirasinda iptal manevrayi iptal eder ve monitor profilini NAV'a dondurur."""
    fsm = NavTaskFsm(TaskConfig())
    fsm.handle(Event.GATE_START, 0.0)
    actions = fsm.handle(Event.CANCEL, 1.0)
    assert actions == [Action.CANCEL_GATE, Action.SET_PROFILE_NAV]
    assert fsm.state is TaskState.NONE


def test_new_goal_clears_pending_gate() -> None:
    """Yeni hedef bekleyen gecit isaretini temizler."""
    fsm = NavTaskFsm(TaskConfig())
    fsm.gate_pending = True
    fsm.handle(Event.GOAL, 0.0)
    assert fsm.gate_pending is False


def gate_fsm(max_exits: int = 2) -> NavTaskFsm:
    """Gecit bolgesinde ve kurtarma dugumu olan gorev makinesi uretir."""
    fsm = NavTaskFsm(TaskConfig(recovery_available=True, max_gate_exits=max_exits))
    fsm.in_gate_zone = True
    return fsm


def test_gate_failure_inside_zone_starts_gate_exit_then_replans() -> None:
    """Gecit basarisizsa ve robot bolgedeyse once cikis kurtarmasi, sonra plan istenir."""
    fsm = gate_fsm()
    fsm.handle(Event.GATE_START, 0.0)
    actions = fsm.handle(Event.GATE_FAILED, 1.0)
    assert fsm.state is TaskState.RECOVER and fsm.recover_reason is RecoverReason.GATE_EXIT
    assert actions == [Action.SET_PROFILE_RECOVERY, Action.START_RECOVERY]
    actions = fsm.handle(Event.RECOVER_OK, 2.0)
    assert fsm.state is TaskState.PLAN
    assert actions == [Action.SET_PROFILE_NAV, Action.REQUEST_PLAN]


def test_gate_exit_limit_ends_with_help() -> None:
    """Cikis siniri asilinca yardim cagrilir."""
    fsm = gate_fsm(max_exits=1)
    fsm.handle(Event.GATE_START, 0.0)
    fsm.handle(Event.GATE_FAILED, 1.0)
    fsm.handle(Event.RECOVER_OK, 2.0)
    fsm.handle(Event.GATE_START, 3.0)
    actions = fsm.handle(Event.GATE_FAILED, 4.0)
    assert fsm.state is TaskState.FAILED and Action.CALL_HELP in actions


def test_stuck_and_boxed_in_inside_zone_use_gate_exit_not_turn() -> None:
    """Gecit bolgesinde takilma ve kose kilidi yerinde donus yerine gecit cikisi yapar."""
    for event in (Event.STUCK_DETECTED, Event.BOXED_IN):
        fsm = gate_fsm()
        fsm.handle(Event.GOAL, 0.0)
        fsm.handle(Event.PLAN_OK, 1.0)
        actions = fsm.handle(event, 2.0)
        assert fsm.recover_reason is RecoverReason.GATE_EXIT
        assert actions[0] is Action.CANCEL_FOLLOW and Action.START_RECOVERY in actions


def test_stuck_outside_zone_keeps_normal_recovery() -> None:
    """Bolge disinda takilma eski merdivenle (STUCK) kurtarilir."""
    fsm = gate_fsm()
    fsm.in_gate_zone = False
    fsm.handle(Event.GOAL, 0.0)
    fsm.handle(Event.PLAN_OK, 1.0)
    fsm.handle(Event.STUCK_DETECTED, 2.0)
    assert fsm.recover_reason is RecoverReason.STUCK


def test_plan_inside_zone_requests_exit_first() -> None:
    """Gecit bolgesindeyken plan istenirse (devam, gamepad sonrasi) once cikis yapilir."""
    fsm = gate_fsm()
    fsm.handle(Event.GOAL, 0.0)
    actions = fsm.handle(Event.GATE_EXIT_NEEDED, 0.1)
    assert fsm.state is TaskState.RECOVER and Action.START_RECOVERY in actions
    exhausted = gate_fsm(max_exits=0)
    exhausted.handle(Event.GOAL, 0.0)
    exhausted.handle(Event.GATE_EXIT_NEEDED, 0.1)
    assert exhausted.state is TaskState.FAILED


def _checking(**overrides) -> NavTaskFsm:
    """Konum kontrolu ve kurtarma sonrasi kontrol acik, FOLLOW durumunda makine."""
    options = {'recovery_available': True, 'check_localization': True,
               'post_recovery_check_s': 5.0, 'stuck_window_s': 30.0, 'retry_delay_s': 0.0}
    options.update(overrides)
    return _following(TaskConfig(**options))


def _recovered(fsm: NavTaskFsm, now_s: float) -> None:
    """Kose kilidi kurtarmasini basariyla bitirip izlemeye doner."""
    fsm.handle(Event.BOXED_IN, now_s)
    fsm.handle(Event.RECOVER_OK, now_s + 1.0)
    fsm.handle(Event.LOC_OK, now_s + 1.1)
    fsm.handle(Event.TICK, now_s + 1.2)
    fsm.handle(Event.PLAN_OK, now_s + 2.0)


def test_check_runs_once_after_recovery_stays_normal() -> None:
    """Normal surus gecikme kadar surunce bir kez durup kontrol edilir."""
    fsm = _checking()
    _recovered(fsm, 10.0)
    assert fsm.handle(Event.TICK, 16.0) == []
    assert fsm.handle(Event.TICK, 17.1) == [Action.CANCEL_FOLLOW, Action.CHECK_LOCALIZATION]
    assert fsm.state is TaskState.RETRY
    assert fsm.retry_count == 0
    fsm.handle(Event.LOC_OK, 18.0)
    assert fsm.handle(Event.TICK, 20.0) == [Action.REQUEST_PLAN]
    fsm.handle(Event.PLAN_OK, 20.1)
    assert fsm.handle(Event.TICK, 60.0) == []


def test_new_recovery_within_window_restarts_the_delay() -> None:
    """Sure dolmadan yeni kurtarma gecikmeyi bastan baslatir."""
    fsm = _checking(max_turnarounds=5)
    _recovered(fsm, 10.0)
    _recovered(fsm, 14.0)
    assert fsm.handle(Event.TICK, 20.0) == []
    assert Action.CHECK_LOCALIZATION in fsm.handle(Event.TICK, 21.1)


def test_failed_recovery_gets_no_check() -> None:
    """Basarisiz kurtarmadan sonra kontrol bekletilmez."""
    fsm = _checking()
    fsm.handle(Event.BOXED_IN, 1.0)
    fsm.handle(Event.RECOVER_FAILED, 2.0)
    assert fsm.state is TaskState.FAILED
    assert not fsm.is_check_pending


def test_goal_reached_before_delay_checks_at_goal() -> None:
    """Hedefe once varilirsa kontrol varista yapilir."""
    fsm = _checking()
    _recovered(fsm, 10.0)
    assert fsm.handle(Event.FOLLOW_DONE, 13.0) == [Action.RELOCALIZE_SEARCH]
    assert fsm.state is TaskState.DONE


def test_first_stuck_runs_ladder_without_replanning() -> None:
    """Ilk takilma durup yeniden denemez, dogrudan merdiveni baslatir."""
    fsm = _checking()
    assert Action.START_RECOVERY in fsm.handle(Event.STUCK_DETECTED, 10.0)
    assert fsm.recover_reason is RecoverReason.STUCK


def test_stuck_recovery_limit_calls_help() -> None:
    """Takilma kurtarma siniri asilinca yardim istenir."""
    fsm = _checking(max_stuck_recoveries=0)
    assert fsm.handle(Event.STUCK_DETECTED, 10.0) == [Action.CANCEL_FOLLOW, Action.CALL_HELP]


def _arriving(**overrides) -> NavTaskFsm:
    """Varis denetimi acik, hedefe yeni varmis makine."""
    fsm = _checking(check_arrival=True, **overrides)
    assert fsm.handle(Event.FOLLOW_DONE, 10.0) == [Action.CHECK_ARRIVAL]
    return fsm


def test_arrival_finishes_only_after_localization_check() -> None:
    """Hedef, konum dogrulaninca biter."""
    fsm = _arriving()
    assert fsm.state is TaskState.RETRY
    assert fsm.handle(Event.TICK, 60.0) == []
    assert fsm.handle(Event.ARRIVAL_OK, 61.0) == []
    assert fsm.state is TaskState.DONE


def test_arrival_with_moved_pose_drives_again() -> None:
    """Poz kaydiysa hedefe yeniden surulur ve varista yine denetlenir."""
    fsm = _arriving()
    assert fsm.handle(Event.ARRIVAL_MOVED, 11.0) == [Action.REQUEST_PLAN]
    fsm.handle(Event.PLAN_OK, 12.0)
    assert fsm.handle(Event.FOLLOW_DONE, 13.0) == [Action.CHECK_ARRIVAL]


def test_low_arrival_match_is_retried_then_ends_with_warning() -> None:
    """Dusuk uyum sinirli kez yinelenir; sonra hedef uyariyla biter."""
    fsm = _arriving(max_arrival_checks=2)
    assert fsm.handle(Event.ARRIVAL_LOW, 11.0) == [Action.CHECK_ARRIVAL]
    assert fsm.handle(Event.ARRIVAL_LOW, 12.0) == []
    assert fsm.state is TaskState.DONE and 'dusuk' in fsm.message


def test_failed_ladder_runs_one_more_rock_then_renews_the_goal() -> None:
    """Basarisiz merdivenden sonra bir R4 daha, sonra sonuc ne olursa olsun yeni plan."""
    for last_event in (Event.RECOVER_OK, Event.RECOVER_FAILED):
        fsm = _following(TaskConfig(recovery_available=True))
        fsm.handle(Event.STUCK_DETECTED, 1.0)
        assert fsm.handle(Event.RECOVER_FAILED, 10.0) == [Action.START_RECOVERY]
        assert fsm.is_last_chance and fsm.state is TaskState.RECOVER
        assert fsm.handle(last_event, 20.0) == [Action.SET_PROFILE_NAV, Action.REQUEST_PLAN]
        assert fsm.state is TaskState.PLAN and not fsm.is_last_chance


def test_help_after_recovery_limit_even_with_goal_renewal() -> None:
    """Hedef yenileme sonsuz dongu olmaz: sinirdan sonraki takilma yardim cagirir."""
    fsm = _following(TaskConfig(recovery_available=True, max_stuck_recoveries=2))
    for attempt in range(2):
        fsm.handle(Event.STUCK_DETECTED, 10.0 * attempt)
        fsm.handle(Event.RECOVER_FAILED, 10.0 * attempt + 1)
        fsm.handle(Event.RECOVER_FAILED, 10.0 * attempt + 2)
        fsm.handle(Event.PLAN_OK, 10.0 * attempt + 3)
    assert fsm.handle(Event.STUCK_DETECTED, 50.0) == [Action.CANCEL_FOLLOW, Action.CALL_HELP]


def test_resume_after_manual_checks_before_planning() -> None:
    """Kol sonrasi devam konum kontroluyle baslar."""
    fsm = _checking()
    fsm.handle(Event.SUSPEND, 5.0)
    assert fsm.handle(Event.RESUME_CHECK, 9.0) == [Action.REFINE_LOCALIZATION]
    assert fsm.state is TaskState.RETRY


def test_hold_keeps_goal_until_release() -> None:
    """Bekletilen gorev devam olaylarini ve zaman asimini yok sayar; birakilinca surer."""
    fsm = _following(TaskConfig(suspend_max_s=10.0, check_localization=False))
    assert fsm.handle(Event.HOLD, 1.0) == [Action.CANCEL_FOLLOW]
    assert fsm.state is TaskState.SUSPENDED and fsm.is_held
    assert fsm.handle(Event.RESUME, 2.0) == []
    fsm.handle(Event.TICK, 500.0)
    assert fsm.state is TaskState.SUSPENDED
    fsm.handle(Event.RELEASE, 501.0)
    assert fsm.handle(Event.RESUME, 502.0) == [Action.REQUEST_PLAN]


def test_test_mode_holds_instead_of_recovering() -> None:
    """Kurtarma testinde takilma ve kose kilidi manevra baslatmaz, gorevi bekletir."""
    for event in (Event.STUCK_DETECTED, Event.BOXED_IN):
        fsm = _following(TaskConfig(hold_on_stuck=True, recovery_available=True))
        assert fsm.handle(event, 1.0) == [Action.CANCEL_FOLLOW]
        assert fsm.state is TaskState.SUSPENDED and fsm.is_held


def test_new_goal_and_cancel_drop_hold() -> None:
    """Yeni hedef ve iptal bekletmeyi kaldirir; gorev yokken bekletme etkisizdir."""
    fsm = _following()
    fsm.handle(Event.HOLD, 1.0)
    fsm.handle(Event.GOAL, 2.0)
    assert not fsm.is_held and fsm.state is TaskState.PLAN
    fsm.handle(Event.HOLD, 3.0)
    fsm.handle(Event.CANCEL, 4.0)
    assert not fsm.is_held
    assert fsm.handle(Event.HOLD, 5.0) == [] and not fsm.is_held


def test_every_successful_maneuver_refines_localization_first() -> None:
    """Basarili manevradan sonra nedeni ne olursa olsun once konum duzeltilir."""
    for event in (Event.STUCK_DETECTED, Event.BOXED_IN):
        fsm = _following(TaskConfig(recovery_available=True, check_localization=True,
                                    stuck_window_s=30.0, retry_delay_s=0.0))
        if event is Event.STUCK_DETECTED:
            fsm.handle(event, 1.0)
            fsm.handle(Event.LOC_OK, 1.1)
            fsm.handle(Event.TICK, 1.2)
            fsm.handle(Event.PLAN_OK, 1.3)
        fsm.handle(event, 2.0)
        assert fsm.state is TaskState.RECOVER
        assert fsm.handle(Event.RECOVER_OK, 5.0) == [
            Action.SET_PROFILE_NAV, Action.REFINE_LOCALIZATION]
        assert fsm.handle(Event.TICK, 6.0) == []
        fsm.handle(Event.LOC_OK, 6.5)
        assert fsm.handle(Event.TICK, 7.0) == [Action.REQUEST_PLAN]


def test_new_goal_restores_backtrack_right() -> None:
    """Geri gitme hakki hedef basina birdir; yeni hedefte yenilenir, askida korunur."""
    fsm = _following()
    assert not fsm.backtrack_used
    fsm.backtrack_used = True
    fsm.handle(Event.SUSPEND, 1.0)
    fsm.handle(Event.RESUME, 2.0)
    assert fsm.backtrack_used
    fsm.handle(Event.GOAL, 3.0)
    assert not fsm.backtrack_used


def _blocked_config(**changes) -> TaskConfig:
    """Kurtarmasi acik, bekleme suresiz ayarlar."""
    return TaskConfig(recovery_available=True, retry_delay_s=0.0, **changes)


def _follow_again(fsm: NavTaskFsm, now_s: float) -> None:
    """RETRY durumundaki makineyi yeniden izlemeye getirir."""
    fsm.handle(Event.TICK, now_s)
    fsm.handle(Event.PLAN_OK, now_s)


def test_path_blocked_replans_first_then_backs_off_then_calls_help() -> None:
    """Tikanma: yeniden plan, yinelenince kisa geri cekilme, sonra yine tikaliysa yardim."""
    fsm = _following(_blocked_config(max_retries=5))
    assert fsm.handle(Event.PATH_BLOCKED, 1.0) == []
    assert fsm.state is TaskState.RETRY and fsm.retry_count == 1
    _follow_again(fsm, 2.0)
    assert fsm.handle(Event.PATH_BLOCKED, 5.0) == [
        Action.SET_PROFILE_RECOVERY, Action.START_RECOVERY]
    assert fsm.state is TaskState.RECOVER and fsm.is_path_blocked
    fsm.backtrack_used = True                     # dugum kurtarma sonucundan yazar
    fsm.handle(Event.RECOVER_OK, 8.0)
    fsm.handle(Event.LOCALIZED, 9.0)
    fsm.handle(Event.PLAN_OK, 9.5)
    assert fsm.state is TaskState.FOLLOW
    assert fsm.handle(Event.PATH_BLOCKED, 12.0) == []      # once bir yeniden plan
    _follow_again(fsm, 13.0)
    assert fsm.handle(Event.PATH_BLOCKED, 15.0) == [Action.CALL_HELP]
    assert fsm.state is TaskState.FAILED


def test_path_blocked_never_ends_silently() -> None:
    """Seyrek tikanmalar (60 s ilerleme denetimi) da sinirlidir ve sonunda yardim cagrilir."""
    fsm = _following(_blocked_config(max_retries=2))
    now_s = 0.0
    for _ in range(2):
        now_s += 100.0
        assert fsm.handle(Event.PATH_BLOCKED, now_s) == []
        _follow_again(fsm, now_s + 1.0)
    assert fsm.handle(Event.PATH_BLOCKED, now_s + 100.0) == [Action.CALL_HELP]
    assert fsm.state is TaskState.FAILED


def test_path_blocked_without_recovery_calls_help_and_works_while_blocked() -> None:
    """Kurtarma dugumu yoksa yardim istenir; monitor beklemesinde gelen hata da ayni yoldadir."""
    fsm = _following(TaskConfig(recovery_available=False, retry_delay_s=0.0))
    fsm.handle(Event.MONITOR_STOPPED, 0.5)
    fsm.handle(Event.PATH_BLOCKED, 1.0)
    assert fsm.state is TaskState.RETRY
    _follow_again(fsm, 2.0)
    assert fsm.handle(Event.PATH_BLOCKED, 3.0) == [Action.CALL_HELP]


def test_wheel_stuck_after_blocked_recovery_uses_wheel_class() -> None:
    """Teker takilmasi merdiveni tikanma sinifini tasimaz."""
    fsm = _following(_blocked_config(max_retries=5, check_localization=False))
    fsm.handle(Event.PATH_BLOCKED, 1.0)
    _follow_again(fsm, 2.0)
    fsm.handle(Event.PATH_BLOCKED, 3.0)
    fsm.handle(Event.RECOVER_OK, 4.0)
    fsm.handle(Event.LOCALIZED, 5.0)
    fsm.handle(Event.PLAN_OK, 6.0)
    fsm.handle(Event.STUCK_DETECTED, 50.0)
    assert fsm.state is TaskState.RECOVER and not fsm.is_path_blocked
