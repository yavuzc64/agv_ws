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

"""Iki kalemin lidar okumalarindan bitis pozu ve kalem oturumu zinciri (ROS gerekmez)."""

import math
from pathlib import Path
from typing import Iterator, List, Sequence, Tuple

from odom_calibration import calibration, pen_session, pens, prompts
import pytest

MOUNT = pens.LidarMount(0.25, 0.0, 0.0)
PENS_WORLD = ((4.0, 0.8), (-0.9, 1.6))
"""Kalemlerin baslangic cercevesindeki gercek konumu [m]."""


def read_pens(pose: Tuple[float, float, float], mount: pens.LidarMount = MOUNT,
              world: Sequence[Tuple[float, float]] = PENS_WORLD) -> pens.PenPair:
    """Verilen arac pozunda lidarin kalemleri hangi mesafe ve acida gordugunu hesaplar."""
    x, y, th = pose
    lx = x + math.cos(th) * mount.x_m - math.sin(th) * mount.y_m
    ly = y + math.sin(th) * mount.x_m + math.cos(th) * mount.y_m
    out = []
    for px, py in world:
        dx, dy = px - lx, py - ly
        bearing = math.atan2(dy, dx) - th - mount.yaw_rad
        out.append((math.hypot(dx, dy), pens.normalize_bearing_deg(math.degrees(bearing))))
    return (out[0], out[1])


def scripted(answers: List[str]) -> Iterator[str]:
    """Cevaplari sirayla veren bir yineleyici kurar."""
    return iter(answers)


def as_text(pair: pens.PenPair) -> List[str]:
    """Okumayi operatorun yazacagi cevaplara (cm, derece) cevirir."""
    return [f'{pair[0][0] * 100:.4f}', f'{pair[0][1]:.5f}',
            f'{pair[1][0] * 100:.4f}', f'{pair[1][1]:.5f}']


def test_bearing_is_normalized() -> None:
    """0-360 okumasi (-180, 180] araligina gelir: 332 derece -28'dir."""
    assert pens.normalize_bearing_deg(332.0) == pytest.approx(-28.0)
    assert pens.normalize_bearing_deg(-10.0) == pytest.approx(-10.0)


def test_pen_in_base_adds_the_lidar_arm() -> None:
    """Tam onde 1 m'deki kalem base_link'te lidar kolu kadar ileridedir; arti aci soldur."""
    assert pens.pen_in_base((1.0, 0.0), MOUNT) == pytest.approx((1.25, 0.0))
    assert pens.pen_in_base((1.0, 90.0), MOUNT) == pytest.approx((0.25, 1.0))


def test_pose_is_recovered_from_two_pens() -> None:
    """Bilinen bir bitis pozunun okumalarindan ayni poz geri bulunur."""
    end = (0.07, -0.04, math.radians(-6.5))
    pose = pens.pose_from_pens(read_pens((0.0, 0.0, 0.0)), read_pens(end), MOUNT)
    assert (pose.x_m, pose.y_m) == pytest.approx(end[:2], abs=1e-9)
    assert pose.heading_deg == pytest.approx(-6.5)
    assert pose.is_consistent and pose.spacing_mismatch_m == pytest.approx(0.0, abs=1e-9)


def test_chained_start_need_not_be_the_origin() -> None:
    """Baslangic onceki kosunun bitisi olabilir; poz o baslangica gore verilir."""
    start = (0.3, -0.2, math.radians(10.0))
    end = (0.3 + 0.05 * math.cos(start[2]), -0.2 + 0.05 * math.sin(start[2]), start[2])
    pose = pens.pose_from_pens(read_pens(start), read_pens(end), MOUNT)
    assert (pose.x_m, pose.y_m, pose.heading_deg) == pytest.approx((0.05, 0.0, 0.0), abs=1e-9)


def test_lidar_mount_error_barely_changes_the_pose() -> None:
    """Lidar kolunda 2 cm ve yaw'da 1 derece hata bitis pozunu birkac mm bozar, yonu hic."""
    end = (0.06, 0.05, math.radians(5.0))
    start_r, end_r = read_pens((0.0, 0.0, 0.0)), read_pens(end)
    wrong = pens.LidarMount(0.27, 0.0, math.radians(1.0))
    pose = pens.pose_from_pens(start_r, end_r, wrong)
    # Hata ikinci derecedir: kol hatasi x yon + yaw hatasi x kayma, burada 2 mm civari.
    assert (pose.x_m, pose.y_m) == pytest.approx(end[:2], abs=3e-3)
    assert pose.heading_deg == pytest.approx(5.0, abs=1e-9)


def test_moved_pen_fails_the_spacing_check() -> None:
    """Kalem oynarsa ya da okuma yanlissa kalem arasi mesafe tutmaz."""
    start = read_pens((0.0, 0.0, 0.0))
    moved = read_pens((0.0, 0.0, 0.0), world=(PENS_WORLD[0], (-0.9, 1.9)))
    assert not pens.pose_from_pens(start, moved, MOUNT).is_consistent


def test_coincident_pens_are_rejected() -> None:
    """Ust uste gorunen kalemlerle yon tanimsizdir."""
    with pytest.raises(ValueError):
        pens.pose_from_pens(((1.0, 0.0), (1.0, 0.0)), ((1.0, 0.0), (1.0, 0.0)), MOUNT)


def test_clearance_flags_pens_on_the_square() -> None:
    """Kare yolundaki kalem yakin, iki karenin de disindaki kalem uzak cikar."""
    ccw = pens.square_corners(3.0, 'ccw')
    cw = pens.square_corners(3.0, 'cw')
    assert ccw[2] == (3.0, 3.0) and cw[2] == (3.0, -3.0)
    assert pens.path_clearance_m((1.5, 3.1), ccw) == pytest.approx(0.1)
    for world in PENS_WORLD:
        assert min(pens.path_clearance_m(world, c) for c in (ccw, cw)) >= \
            pens.MIN_PATH_CLEARANCE_M


def test_ask_pens_records_pose_and_readings() -> None:
    """Bitis okumasi sorulur, poz hesaplanir ve okumalar kayda girer."""
    start = read_pens((0.0, 0.0, 0.0))
    end = read_pens((-0.03, 0.02, math.radians(3.0)))
    answers = scripted(as_text(end) + ['hafif kayma'])
    out = prompts.ask_pens(start, MOUNT, lambda _p: next(answers), lambda *_a: None)
    assert out['x_m'] == pytest.approx(-0.03, abs=1e-5)
    assert out['heading_deg'] == pytest.approx(3.0, abs=1e-3)
    assert out['note'] == 'hafif kayma' and len(out['pens_end']) == 2
    summary = {'final_pose': {'x': 0.0, 'y': 0.0, 'yaw_rad': 0.0, 'yaw_unwrapped_rad': 0.0}}
    s = calibration.suggest(prompts.PEN_FORM, {'test': 'T5', 'laps': 1}, summary, out, {})
    assert s['pose_error']['dx_m'] == pytest.approx(0.03, abs=1e-5)


def test_ask_pens_reasks_after_inconsistent_reading() -> None:
    """Tutarsiz bitis okumasinda operator yeniden girebilir."""
    start = read_pens((0.0, 0.0, 0.0))
    bad = read_pens((0.0, 0.0, 0.0), world=(PENS_WORLD[0], (-0.9, 1.8)))
    good = read_pens((0.01, 0.0, 0.0))
    answers = scripted(as_text(bad) + [''] + as_text(good) + [''])
    out = prompts.ask_pens(start, MOUNT, lambda _p: next(answers), lambda *_a: None)
    assert out['x_m'] == pytest.approx(0.01, abs=1e-5)


def test_chain_reuses_last_reading_unless_moved(tmp_path: Path) -> None:
    """Zincirdeki okuma, arac oynatilmadiysa yeni kosunun baslangicidir."""
    directory = str(tmp_path)
    first = read_pens((0.0, 0.0, 0.0))
    pen_session.write_chain(directory, first, 'T5_1')
    chain = pen_session.read_chain(directory)
    assert [list(r) for r in chain] == [list(r) for r in first]
    meta = {'side_m': 3.0, 'direction': 'ccw'}
    kept = pen_session.prepare_start(directory, chain, meta, MOUNT, lambda _p: '',
                                     lambda *_a: None)
    assert kept == chain
    second = read_pens((0.2, 0.1, 0.0))
    answers = scripted(['e'] + as_text(second))
    fresh = pen_session.prepare_start(directory, chain, meta, MOUNT,
                                      lambda _p: next(answers), lambda *_a: None)
    assert fresh[0] == pytest.approx(second[0], abs=1e-4)
    assert pen_session.read_chain(directory)[1] == pytest.approx(second[1], abs=1e-4)
    pen_session.write_chain(directory, None, 'T5_2 durduruldu')
    assert pen_session.read_chain(directory) is None


def test_clearance_warning_is_printed(tmp_path: Path) -> None:
    """Kare yoluna yakin kalem icin uyari yazilir."""
    lines: List[str] = []
    near = read_pens((0.0, 0.0, 0.0), world=((1.5, 0.2), PENS_WORLD[1]))
    pen_session.warn_clearance({'side_m': 3.0, 'direction': 'ccw'}, near, MOUNT, lines.append)
    assert len(lines) == 1 and 'K1' in lines[0]


def test_measure_later_uses_the_recorded_start() -> None:
    """Sonradan olcumde kayittaki baslangic okumasi ve montaj kullanilir."""
    start = read_pens((0.0, 0.0, 0.0))
    end = read_pens((0.02, -0.01, math.radians(-2.0)))
    physical = prompts.pen_record(start, start, MOUNT)
    answers = scripted(as_text(end) + [''])
    out = pen_session.measure_later(physical, None, lambda _p: next(answers), lambda *_a: None)
    assert out['y_m'] == pytest.approx(-0.01, abs=1e-5)
