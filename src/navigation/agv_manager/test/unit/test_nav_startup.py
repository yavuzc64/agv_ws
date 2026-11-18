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

"""Navigasyon acilis sirasini ve poz kaydini denetler (ROS gerekmez)."""

from agv_manager.core.nav_startup import (
    NavStartup, StartupAction, StartupConfig, StartupInputs)
from agv_manager.core.pose_store import is_restorable, load_pose, save_pose, SavedPose


def inputs(localization=True, pose=False, saved=False, active=False) -> StartupInputs:
    """Kisa girdi kurucusu."""
    return StartupInputs(localization, pose, saved, active)


def test_waits_for_localization_then_pose():
    startup = NavStartup(StartupConfig())
    assert startup.step(0.0, inputs(localization=False, pose=True)) is StartupAction.NONE
    assert startup.step(1.0, inputs(pose=False)) is StartupAction.NONE
    assert 'Pose Estimate' in startup.message
    assert startup.step(2.0, inputs(pose=True)) is StartupAction.STARTUP


def test_publishes_saved_pose_limited_times():
    startup = NavStartup(StartupConfig(pose_publish_period_s=3.0, max_pose_publishes=2))
    assert startup.step(0.0, inputs(saved=True)) is StartupAction.PUBLISH_POSE
    assert startup.step(1.0, inputs(saved=True)) is StartupAction.NONE
    assert startup.step(3.0, inputs(saved=True)) is StartupAction.PUBLISH_POSE
    assert startup.step(9.0, inputs(saved=True)) is StartupAction.NONE
    assert 'Pose Estimate' in startup.message


def test_failed_startup_retries_with_resume_after_delay():
    startup = NavStartup(StartupConfig(retry_s=5.0))
    assert startup.step(0.0, inputs(pose=True)) is StartupAction.STARTUP
    assert startup.step(0.1, inputs(pose=True)) is StartupAction.NONE   # cevap bekleniyor
    startup.on_call_result(1.0, False)
    assert startup.step(2.0, inputs(pose=True)) is StartupAction.NONE
    assert startup.step(6.0, inputs(pose=True)) is StartupAction.RESUME
    startup.on_call_result(6.5, True)
    assert startup.step(7.0, inputs(pose=True, active=True)) is StartupAction.NONE
    assert startup.message == ''


def test_reset_starts_over_with_startup():
    startup = NavStartup(StartupConfig())
    startup.step(0.0, inputs(pose=True))
    startup.on_call_result(0.5, False)
    startup.reset()
    assert startup.step(1.0, inputs(pose=True)) is StartupAction.STARTUP


def test_pose_round_trip_and_age(tmp_path):
    path = str(tmp_path / 'sub' / 'pose.json')
    map_file = str(tmp_path / 'map.yaml')
    save_pose(path, SavedPose(map_file, 1.0, -2.0, 0.5, 100.0))
    pose = load_pose(path)
    assert pose == SavedPose(map_file, 1.0, -2.0, 0.5, 100.0)
    assert is_restorable(pose, map_file, 150.0, 60.0)
    assert not is_restorable(pose, map_file, 200.0, 60.0)
    assert not is_restorable(pose, str(tmp_path / 'other.yaml'), 150.0, 60.0)
    assert not is_restorable(pose, map_file, 150.0, 0.0)


def test_load_missing_or_corrupt_pose(tmp_path):
    assert load_pose(str(tmp_path / 'none.json')) is None
    broken = tmp_path / 'broken.json'
    broken.write_text('{"x_m": 1')
    assert load_pose(str(broken)) is None
