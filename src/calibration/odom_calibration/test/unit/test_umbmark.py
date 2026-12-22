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

"""UMBmark uyumu: bilinen geometri hatalari benzetilir ve geri bulunur (saf mantik, ROS yok)."""

import json
import math
from pathlib import Path
import random
from typing import List, Optional

from odom_calibration import cli, runlog, umbmark
import pytest

NOM_R = 0.10
NOM_B = 0.535
SIDE = 3.0


def errors(direction: str, true_track: float, ratio_left: float, ratio_right: float,
           n: int = 3, noise: float = 0.0, yaw: bool = True,
           rng: Optional[random.Random] = None) -> List[dict]:
    """Bir yon icin benzetilmis 'pose_error' kayitlari uretir (istege bagli gurultulu)."""
    dx, dy, dyaw = umbmark.odom_minus_real(direction, SIDE, NOM_B, true_track, ratio_left,
                                           ratio_right)
    rng = rng or random.Random(0)
    out = []
    for _ in range(n):
        out.append({'dx_m': dx + rng.gauss(0.0, noise), 'dy_m': dy + rng.gauss(0.0, noise),
                    'dyaw_rad': dyaw + rng.gauss(0.0, noise / 3.0) if yaw else None})
    return out


def fit(true_track: float, ratio_left: float, ratio_right: float, **kw: object
        ) -> umbmark.UmbmarkResult:
    """Iki yonu benzetip uyumu calistirir."""
    return umbmark.fit_umbmark(errors('cw', true_track, ratio_left, ratio_right, **kw),
                               errors('ccw', true_track, ratio_left, ratio_right, **kw),
                               SIDE, NOM_R, NOM_B)


def test_perfect_robot_closes_the_square() -> None:
    """Nominal geometride kare tam kapanir: hata sifirdir."""
    for direction in ('cw', 'ccw'):
        dx, dy, dyaw = umbmark.odom_minus_real(direction, SIDE, NOM_B, NOM_B, 1.0, 1.0)
        assert (dx, dy, dyaw) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)


def test_track_error_gives_mirrored_cw_ccw_errors() -> None:
    """Iz hatasi (Tip A) iki yonde ayna hata verir: dx ayni, dy ve yon zit isaretli."""
    cw = umbmark.odom_minus_real('cw', SIDE, NOM_B, 0.55, 1.0, 1.0)
    ccw = umbmark.odom_minus_real('ccw', SIDE, NOM_B, 0.55, 1.0, 1.0)
    assert abs(cw[0]) > 0.05 and abs(cw[2]) > 0.02
    assert cw[0] == pytest.approx(ccw[0], abs=1e-9)
    assert cw[1] == pytest.approx(-ccw[1], abs=1e-9)
    assert cw[2] == pytest.approx(-ccw[2], abs=1e-9)


def test_larger_true_track_turns_less_than_odometry_thinks() -> None:
    """Gercek iz genisse robot 90 dereceden az doner: CCW'de toplam yon eksik kalir."""
    _, _, yaw = umbmark.simulate_square('ccw', SIDE, NOM_B, 0.55, 1.0, 1.0)
    assert yaw < 2.0 * math.pi
    _, _, yaw_cw = umbmark.simulate_square('cw', SIDE, NOM_B, 0.55, 1.0, 1.0)
    assert yaw_cw > -2.0 * math.pi


def test_track_error_is_recovered() -> None:
    """Yalnizca iz genisligi hatali: iz bulunur, yaricap orani 1 kalir."""
    res = fit(0.55, 1.0, 1.0)
    assert res.track_width_m == pytest.approx(0.55, abs=1e-6)
    assert res.radius_ratio == pytest.approx(1.0, abs=1e-6)
    assert res.residual_m < 1e-6 and res.converged


def test_radius_difference_is_recovered() -> None:
    """Yalnizca sol/sag yaricap farki: oran bulunur, iz nominal kalir."""
    res = fit(NOM_B, 0.99, 1.01)
    assert res.radius_left_m == pytest.approx(0.099, abs=1e-7)
    assert res.radius_right_m == pytest.approx(0.101, abs=1e-7)
    assert res.track_width_m == pytest.approx(NOM_B, abs=1e-6)


def test_both_errors_are_separated() -> None:
    """Iz ve yaricap farki birlikte: ikisi de ayri ayri bulunur."""
    res = fit(0.52, 0.985, 1.015)
    assert res.track_width_m == pytest.approx(0.52, abs=1e-6)
    assert res.radius_ratio == pytest.approx(1.015 / 0.985, abs=1e-6)


def test_yaw_measurement_is_optional() -> None:
    """Yon olculmediyse yalnizca konum satirlariyla da ayni sonuc bulunur."""
    res = fit(0.52, 0.985, 1.015, yaw=False)
    assert res.track_width_m == pytest.approx(0.52, abs=1e-5)
    assert res.radius_ratio == pytest.approx(1.015 / 0.985, abs=1e-5)


def test_measurement_noise_gives_a_close_answer() -> None:
    """1 cm olcum gurultusunde bile oneri gercege yakindir."""
    rng = random.Random(7)
    res = fit(0.55, 0.99, 1.01, n=5, noise=0.01, rng=rng)
    assert res.track_width_m == pytest.approx(0.55, abs=0.01)
    assert res.radius_ratio == pytest.approx(1.01 / 0.99, abs=0.01)


def test_unexplainable_data_is_flagged_not_trusted() -> None:
    """Iki bilinmeyenle aciklanamayan olcumlerde cikti uyari ile baslar."""
    junk = [{'dx_m': -0.1, 'dy_m': 0.02, 'dyaw_rad': 0.0}] * 2
    junk_ccw = [{'dx_m': -0.1, 'dy_m': -0.02, 'dyaw_rad': 0.0}] * 2
    res = umbmark.fit_umbmark(junk, junk_ccw, SIDE, NOM_R, NOM_B)
    lines = umbmark.format_result(res, NOM_R, NOM_B)
    assert lines[0].startswith('DIKKAT')
    good = umbmark.format_result(fit(0.55, 1.0, 1.0), NOM_R, NOM_B)
    assert not good[0].startswith('DIKKAT')


def test_e_max_syst_is_the_larger_cluster_distance() -> None:
    """E_max,syst iki kume merkezinin baslangica uzakliklarinin buyugudur."""
    res = fit(0.55, 0.99, 1.01)
    assert res.e_max_syst_m == pytest.approx(max(res.cw.distance, res.ccw.distance))
    assert res.e_max_syst_m > 0.05


def test_both_directions_are_required() -> None:
    """Tek yonlu veriyle UMBmark hesaplanmaz."""
    with pytest.raises(ValueError):
        umbmark.fit_umbmark(errors('cw', 0.55, 1.0, 1.0), [], SIDE, NOM_R, NOM_B)


def test_cluster_averages_yaw_circularly() -> None:
    """+179 ve -179 derece ortalamasi 0 degil 180 derecedir."""
    c = umbmark.make_cluster([{'dx_m': 0.0, 'dy_m': 0.0, 'dyaw_rad': math.radians(179)},
                              {'dx_m': 0.0, 'dy_m': 0.0, 'dyaw_rad': math.radians(-179)}])
    assert abs(math.degrees(c.dyaw)) == pytest.approx(180.0, abs=1e-6)


def write_session(root: Path, rows: List[dict]) -> None:
    """Sentetik results.jsonl dosyasini 's' oturumuna yazar."""
    d = Path(runlog.session_dir(str(root), 's'))
    (d / 'results.jsonl').write_text('\n'.join(json.dumps(r) for r in rows) + '\n')


def record(name: str, direction: str, err: dict, completed: bool = True,
           track: float = NOM_B) -> dict:
    """Bir T5 sonuc kaydi kurar."""
    meta = {'direction': direction, 'side_m': SIDE, 'laps': 1}
    return {'name': name, 'test': 'T5', 'meta': meta,
            'params': {'wheel_radius': NOM_R, 'track_width': track},
            'summary': {'completed': completed}, 'suggestion': {'pose_error': err}}


def run_cli(root: Path) -> tuple:
    """`umbmark` komutunu calistirir; (cikis kodu, satirlar) verir."""
    args = cli.build_parser().parse_args(['umbmark', '--log-dir', str(root), '--session', 's'])
    lines: List[str] = []
    return cli.cmd_umbmark(args, say=lines.append), lines


def test_cli_computes_the_suggestion_from_results(tmp_path: Path) -> None:
    """results.jsonl'deki CW/CCW kayitlarindan iz onerisi cikar; durdurulmus kosu sayilmaz."""
    rows = [record(f'T5_{i}', 'cw', e) for i, e in enumerate(errors('cw', 0.55, 1.0, 1.0))]
    rows += [record(f'T5_{i + 9}', 'ccw', e) for i, e in enumerate(errors('ccw', 0.55, 1.0, 1.0))]
    far = {'dx_m': 5.0, 'dy_m': 5.0, 'dyaw_rad': 1.0}
    rows.append(record('T5_99', 'cw', far, completed=False))
    write_session(tmp_path, rows)
    code, lines = run_cli(tmp_path)
    text = '\n'.join(lines)
    assert code == 0
    assert '0.5350 -> 0.5500' in text and 'CW :' in text and 'n=3' in text


def test_cli_needs_both_directions(tmp_path: Path) -> None:
    """Yalnizca bir yon varsa komut aciklayici mesajla 1 doner."""
    write_session(tmp_path, [record('T5_1', 'cw', {'dx_m': 0.1, 'dy_m': 0.0, 'dyaw_rad': 0.0})])
    code, lines = run_cli(tmp_path)
    assert code == 1 and 'iki yonde' in lines[0]


def test_cli_refuses_to_mix_geometries(tmp_path: Path) -> None:
    """Farkli iz genisligiyle surulmus kosular tek uyuma karistirilmaz."""
    e = {'dx_m': 0.1, 'dy_m': 0.0, 'dyaw_rad': 0.0}
    write_session(tmp_path, [record('T5_1', 'cw', e), record('T5_2', 'ccw', e, track=0.55)])
    code, lines = run_cli(tmp_path)
    assert code == 1 and 'farkli geometriyle' in lines[0]
