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
from agv_manager.core.scan_match import (
    LidarMount, OccupancyMatcher, scan_points_in_base, search_best_pose, SearchWindow)
import numpy as np


def inputs(localization=True, pose=False, saved=False, active=False) -> StartupInputs:
    """Kisa girdi kurucusu."""
    return StartupInputs(localization, pose, saved, active)


def test_waits_for_localization_then_pose():
    """Lokalizasyon ve poz gelmeden STARTUP istenmez."""
    startup = NavStartup(StartupConfig())
    assert startup.step(0.0, inputs(localization=False, pose=True)) is StartupAction.NONE
    assert startup.step(1.0, inputs(pose=False)) is StartupAction.NONE
    assert 'Pose Estimate' in startup.message
    assert startup.step(2.0, inputs(pose=True)) is StartupAction.STARTUP


def test_publishes_saved_pose_limited_times():
    """Kayitli poz aralikla ve sinirli sayida yayinlanir."""
    startup = NavStartup(StartupConfig(pose_publish_period_s=3.0, max_pose_publishes=2))
    assert startup.step(0.0, inputs(saved=True)) is StartupAction.PUBLISH_POSE
    assert startup.step(1.0, inputs(saved=True)) is StartupAction.NONE
    assert startup.step(3.0, inputs(saved=True)) is StartupAction.PUBLISH_POSE
    assert startup.step(9.0, inputs(saved=True)) is StartupAction.NONE
    assert 'Pose Estimate' in startup.message


def test_failed_startup_retries_with_resume_after_delay():
    """Basarisiz STARTUP bekleme sonrasi RESUME ile tekrarlanir."""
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
    """Grup yeniden acilinca sira STARTUP ile bastan baslar."""
    startup = NavStartup(StartupConfig())
    startup.step(0.0, inputs(pose=True))
    startup.on_call_result(0.5, False)
    startup.reset()
    assert startup.step(1.0, inputs(pose=True)) is StartupAction.STARTUP


def test_waiting_message_carries_pose_note():
    """Poz beklerken kayitli pozun neden kullanilmadigi mesaja eklenir."""
    startup = NavStartup(StartupConfig())
    startup.step(0.0, StartupInputs(True, False, False, False, 'tarama uymuyor'))
    assert startup.message.endswith('tarama uymuyor')


def test_pose_round_trip_per_floor_and_age(tmp_path):
    """Kat basina poz yazilir, okunur; yas ve harita denetlenir."""
    path = str(tmp_path / 'sub' / 'pose.json')
    map_file = str(tmp_path / 'map.yaml')
    save_pose(path, '0', SavedPose(map_file, 1.0, -2.0, 0.5, 100.0), 1000.0)
    save_pose(path, '1', SavedPose(map_file, 3.0, 4.0, 0.0, 200.0), 1000.0)
    assert load_pose(path, '0') == SavedPose(map_file, 1.0, -2.0, 0.5, 100.0)
    assert load_pose(path, '1').x_m == 3.0
    assert load_pose(path, '2') is None
    pose = load_pose(path, '0')
    assert is_restorable(pose, map_file, 150.0, 60.0)
    assert not is_restorable(pose, map_file, 200.0, 60.0)
    assert not is_restorable(pose, str(tmp_path / 'other.yaml'), 150.0, 60.0)
    assert not is_restorable(pose, map_file, 150.0, 0.0)


def test_save_overwrites_and_drops_expired_floors(tmp_path):
    """Dosya ustune yazilir, buyumez; suresi gecen kat silinir."""
    path = str(tmp_path / 'pose.json')
    save_pose(path, '0', SavedPose('m', 0.0, 0.0, 0.0, 0.0), 100.0)
    size = (tmp_path / 'pose.json').stat().st_size
    for stamp in range(1, 50):
        save_pose(path, '1', SavedPose('m', 0.0, 0.0, 0.0, float(stamp)), 100.0)
    assert load_pose(path, '0') is not None
    assert (tmp_path / 'pose.json').stat().st_size < 3 * size   # buyumez
    save_pose(path, '1', SavedPose('m', 0.0, 0.0, 0.0, 500.0), 100.0)
    assert load_pose(path, '0') is None


def test_load_missing_or_corrupt_pose(tmp_path):
    """Eksik ya da bozuk dosya None dondurur."""
    assert load_pose(str(tmp_path / 'none.json'), '0') is None
    broken = tmp_path / 'broken.json'
    broken.write_text('{"floors": 1')
    assert load_pose(str(broken), '0') is None


def _room_matcher(tolerance_m=0.1) -> OccupancyMatcher:
    """4 m x 4 m oda, kenarlari dolu; 0.05 m hucre, koken (0, 0)."""
    size = 80
    grid = np.zeros((size, size), dtype=np.int8)
    grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = 100
    return OccupancyMatcher(grid.ravel().tolist(), size, size, 0.05, 0.0, 0.0, tolerance_m)


def _room_scan(x_m, y_m):
    """Odanin ortasina yakin bir noktadan, lidar base_link'te ve duz monte, 360 isinlik tarama."""
    angles = np.linspace(-np.pi, np.pi, 360, endpoint=False)
    ranges = []
    for angle in angles:
        c, s = np.cos(angle), np.sin(angle)
        hits = []
        for wall, origin, direction in ((3.975, x_m, c), (0.025, x_m, c),
                                        (3.975, y_m, s), (0.025, y_m, s)):
            if abs(direction) > 1e-9:
                distance = (wall - origin) / direction
                if distance > 0:
                    hits.append(distance)
        ranges.append(min(hits))
    return ranges, angles[0], angles[1] - angles[0]


def test_scan_matches_true_pose_not_shifted_pose():
    """Tarama dogru pozda haritaya oturur, kaymis pozda oturmaz."""
    matcher = _room_matcher()
    ranges, angle_min, increment = _room_scan(1.5, 2.0)
    points = scan_points_in_base(ranges, angle_min, increment, 0.05, 30.0,
                                 LidarMount(0.0, 0.0, 0.0, False))
    assert matcher.match_ratio(points, 1.5, 2.0, 0.0) > 0.95
    assert matcher.match_ratio(points, 2.3, 2.0, 0.0) < 0.5
    assert matcher.match_ratio(points, 1.5, 2.0, 0.6) < 0.5


def test_cluttered_scan_passes_low_threshold_wrong_pose_fails():
    """Isinlarin cogu haritada olmayan esyaya carpsa da dogru poz yuzde 20 esigini gecer."""
    matcher = _room_matcher()
    ranges, angle_min, increment = _room_scan(1.5, 2.0)
    cluttered = [r if i % 4 == 0 else 0.8 for i, r in enumerate(ranges)]
    points = scan_points_in_base(cluttered, angle_min, increment, 0.05, 30.0,
                                 LidarMount(0.0, 0.0, 0.0, False))
    assert matcher.match_ratio(points, 1.5, 2.0, 0.0) >= 0.2
    assert matcher.match_ratio(points, 2.3, 2.0, 0.0) < 0.2


def test_low_threshold_rejects_rotated_pose_only():
    """Yuzde 20 esigi donmus pozu reddeder, koridor yonundeki kaymayi ayirmaz (K23)."""
    matcher = _room_matcher()
    ranges, angle_min, increment = _room_scan(1.5, 2.0)
    points = scan_points_in_base(ranges, angle_min, increment, 0.05, 30.0,
                                 LidarMount(0.0, 0.0, 0.0, False))
    assert matcher.match_ratio(points, 1.5, 2.0, 0.6) < 0.2
    assert matcher.match_ratio(points, 2.3, 2.0, 0.0) > 0.2


def test_upside_down_lidar_mirrors_angles():
    """Ters monte lidarda aci isaret degistirir; gecersiz isinlar atilir."""
    upright = scan_points_in_base([1.0], 0.5, 0.0, 0.0, 10.0, LidarMount(0.25, 0.0, 0.0, False))
    flipped = scan_points_in_base([1.0], 0.5, 0.0, 0.0, 10.0, LidarMount(0.25, 0.0, 0.0, True))
    assert np.allclose(flipped[0], [upright[0][0], -upright[0][1]])
    assert len(scan_points_in_base([float('inf'), 0.01], 0.0, 0.1, 0.05, 10.0,
                                   LidarMount(0.0, 0.0, 0.0, False))) == 0


def test_search_finds_true_pose_from_offset_guess():
    """Kaymis tahminden baslayan arama dogru poza doner; tahmin dogruysa yerinde kalir."""
    matcher = _room_matcher()
    ranges, angle_min, increment = _room_scan(1.5, 2.0)
    points = scan_points_in_base(ranges, angle_min, increment, 0.05, 30.0,
                                 LidarMount(0.0, 0.0, 0.0, False))
    found = search_best_pose(matcher, points, 1.8, 1.75, 0.15, SearchWindow())
    assert found.ratio > 0.95
    assert abs(found.x_m - 1.5) < 0.06 and abs(found.y_m - 2.0) < 0.06
    assert abs(found.yaw_rad) < 0.04
    stay = search_best_pose(matcher, points, 1.5, 2.0, 0.0, SearchWindow())
    assert (stay.x_m, stay.y_m, stay.yaw_rad) == (1.5, 2.0, 0.0)


def test_search_prefers_nearest_among_equal_corridor_poses():
    """Koridor boyunca esit oranli adaylardan tahmine en yakini secilir."""
    size = 80
    grid = np.zeros((size, size), dtype=np.int8)
    grid[20, :] = grid[60, :] = 100
    matcher = OccupancyMatcher(grid.ravel().tolist(), size, size, 0.05, 0.0, 0.0, 0.1)
    points = np.column_stack((np.zeros(2), np.array([1.0, -1.0])))
    found = search_best_pose(matcher, points, 2.0, 2.05, 0.0, SearchWindow())
    assert found.ratio == 1.0
    assert found.x_m == 2.0 and abs(found.y_m - 2.05) <= 0.051
