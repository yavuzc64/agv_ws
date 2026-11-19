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


def test_plan_failure_fails_the_task() -> None:
    """Yol bulunamazsa gorev basarisiz biter, yardim cagrilmaz."""
    fsm = NavTaskFsm(TaskConfig())
    fsm.handle(Event.GOAL, 0.0)
    assert fsm.handle(Event.PLAN_FAILED, 1.0) == []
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
    fsm.handle(Event.STUCK_DETECTED, 0.0)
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


def test_loc_lost_searches_then_turns_then_replans() -> None:
    """Kayip: izleme kesilir, arama; bulunamazsa donus; duzelince donus kesilir ve plan."""
    fsm = _following(TaskConfig(recovery_available=True))
    assert fsm.handle(Event.LOC_LOST, 1.0) == [Action.CANCEL_FOLLOW, Action.RELOCALIZE_SEARCH]
    assert fsm.state is TaskState.RELOCALIZE and fsm.relocalize_count == 1
    assert fsm.handle(Event.RELOC_NOT_FOUND, 1.1) == [
        Action.SET_PROFILE_RECOVERY, Action.START_RECOVERY]
    assert fsm.recover_reason is RecoverReason.RELOCALIZE and fsm.is_relocalize_turning
    assert fsm.handle(Event.LOC_OK, 10.0) == [
        Action.CANCEL_RECOVERY, Action.SET_PROFILE_NAV, Action.REQUEST_PLAN]
    assert fsm.state is TaskState.PLAN


def test_loc_found_by_search_replans_without_turning() -> None:
    """Arama pozu bulup saglik duzelirse donulmeden yeniden planlanir."""
    fsm = _following(TaskConfig(recovery_available=True))
    fsm.handle(Event.MONITOR_STOPPED, 0.5)
    fsm.handle(Event.LOC_LOST, 1.0)
    assert fsm.handle(Event.TICK, 2.0) == []
    assert fsm.handle(Event.LOC_OK, 2.5) == [Action.REQUEST_PLAN]


def test_search_wait_starts_turn_and_finished_turn_calls_help() -> None:
    """Saglik bekleme suresinde duzelmezse donulur; donus bitip duzelmezse yardim."""
    fsm = _following(TaskConfig(recovery_available=True, relocalize_search_wait_s=3.0))
    fsm.handle(Event.LOC_LOST, 0.0)
    assert fsm.handle(Event.TICK, 3.0) == [Action.SET_PROFILE_RECOVERY, Action.START_RECOVERY]
    assert fsm.handle(Event.RECOVER_OK, 30.0) == [Action.SET_PROFILE_NAV, Action.CALL_HELP]
    assert fsm.state is TaskState.FAILED


def test_relocalize_limit_and_suspend() -> None:
    """Sinir asilinca yardim; donerken askiya alma donusu keser."""
    fsm = _following(TaskConfig(recovery_available=True, max_relocalizations=1))
    fsm.handle(Event.LOC_LOST, 0.0)
    fsm.handle(Event.RELOC_NOT_FOUND, 0.1)
    assert fsm.handle(Event.SUSPEND, 1.0) == [Action.CANCEL_RECOVERY, Action.SET_PROFILE_NAV]
    fsm.handle(Event.RESUME, 2.0)
    fsm.handle(Event.PLAN_OK, 2.5)
    assert fsm.handle(Event.LOC_LOST, 3.0) == [Action.CANCEL_FOLLOW, Action.CALL_HELP]
