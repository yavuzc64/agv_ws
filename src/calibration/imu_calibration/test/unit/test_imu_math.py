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

"""IMU saf matematigi: eksen donusumu, bias kestirimi, yaw olcegi (ROS yok, dizilerle)."""

import math
import random
from typing import List, Tuple

from imu_calibration import frames, gyro_stats, yaw_scale
import pytest

SQRT_HALF = math.sqrt(0.5)


def quat_about(axis: Tuple[float, float, float], angle: float) -> frames.Quaternion:
    """Birim eksen etrafinda `angle` donusunun kuaterniyonunu (x, y, z, w) verir."""
    s = math.sin(angle / 2.0)
    return axis[0] * s, axis[1] * s, axis[2] * s, math.cos(angle / 2.0)


def test_identity_quaternion_keeps_the_vector() -> None:
    """Birim kuaterniyon vektoru degistirmez."""
    out = frames.rotate_by_quaternion((0.0, 0.0, 0.0, 1.0), (1.0, 2.0, 3.0))
    assert out == pytest.approx((1.0, 2.0, 3.0))


def test_rotation_about_z_by_ninety_degrees() -> None:
    """Z etrafinda +90 derece: x ekseni y eksenine gider."""
    out = frames.rotate_by_quaternion(quat_about((0, 0, 1), math.pi / 2), (1.0, 0.0, 0.0))
    assert out == pytest.approx((0.0, 1.0, 0.0), abs=1e-12)


def test_unnormalized_quaternion_is_normalized() -> None:
    """Normlanmamis kuaterniyon ayni donusu verir."""
    q = quat_about((0, 0, 1), math.pi / 2)
    big = tuple(5.0 * c for c in q)
    assert frames.rotate_by_quaternion(big, (1.0, 0.0, 0.0)) == pytest.approx((0.0, 1.0, 0.0),
                                                                              abs=1e-12)


def test_zero_quaternion_is_rejected() -> None:
    """Sifir uzunluklu kuaterniyon hata verir."""
    with pytest.raises(ValueError):
        frames.rotate_by_quaternion((0.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.0))


def test_optical_frame_gyro_gives_base_link_yaw_rate() -> None:
    """Optik cerceve (x sag, y asagi, z ileri) -> base_link (x ileri, y sol, z yukari).

    Robot saat yonunun tersi (yukari ekseni etrafinda +) donerken optik cercevede gyro y
    ekseninde NEGATIF olcer (y asagi). Donusum bunu +yaw hizina cevirmeli.
    """
    # base_link <- optik: optik z -> base x, optik x -> -base y, optik y -> -base z.
    # Bu, once x etrafinda -90, sonra z etrafinda -90 dondurmeye (R = Rz(-90) * Rx(-90)) esittir.
    q_x = quat_about((1, 0, 0), -math.pi / 2)
    q_z = quat_about((0, 0, 1), -math.pi / 2)
    q = _multiply(q_z, q_x)
    forward = frames.rotate_by_quaternion(q, (0.0, 0.0, 1.0))
    right = frames.rotate_by_quaternion(q, (1.0, 0.0, 0.0))
    down = frames.rotate_by_quaternion(q, (0.0, 1.0, 0.0))
    assert forward == pytest.approx((1.0, 0.0, 0.0), abs=1e-12)
    assert right == pytest.approx((0.0, -1.0, 0.0), abs=1e-12)
    assert down == pytest.approx((0.0, 0.0, -1.0), abs=1e-12)
    assert frames.yaw_rate_in_target((0.0, -0.5, 0.0), q) == pytest.approx(0.5, abs=1e-12)


def _multiply(a: Tuple[float, ...], b: Tuple[float, ...]) -> Tuple[float, float, float, float]:
    """Iki kuaterniyonun Hamilton carpimi a*b (once b, sonra a donusu)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def samples(bias: float, std: float, n: int, rate_hz: float = 100.0,
            seed: int = 1) -> List[Tuple[float, float]]:
    """Gurultulu sabit bias ornekleri uretir."""
    rng = random.Random(seed)
    return [(i / rate_hz, bias + rng.gauss(0.0, std)) for i in range(n)]


def test_running_stats_matches_direct_computation() -> None:
    """Welford ortalamasi ve varyansi dogrudan hesapla ayni cikar."""
    values = [0.1, -0.2, 0.35, 0.0, 0.07]
    stats = gyro_stats.RunningStats()
    for v in values:
        stats.add(v)
    mean = sum(values) / len(values)
    var = sum((v - mean) ** 2 for v in values) / (len(values) - 1)
    assert stats.mean == pytest.approx(mean)
    assert stats.variance == pytest.approx(var)
    assert gyro_stats.RunningStats().variance == 0.0


def test_bias_is_recovered_from_a_stationary_window() -> None:
    """Gurultulu duragan pencerede bias bulunur ve pencere duragan sayilir."""
    res = gyro_stats.estimate_bias(samples(0.004, 0.002, 6000))
    assert res.stationary and res.reason == ''
    assert res.bias == pytest.approx(0.004, abs=1e-4)
    assert res.std == pytest.approx(0.002, rel=0.05)
    assert res.drift_deg_per_min == pytest.approx(math.degrees(0.004) * 60.0, rel=0.03)
    assert res.duration == pytest.approx(59.99)


def test_moving_window_is_rejected() -> None:
    """Robot donuyorsa (buyuk standart sapma) pencere duragan sayilmaz."""
    moving = [(i / 100.0, 0.5 * math.sin(i / 20.0)) for i in range(1000)]
    res = gyro_stats.estimate_bias(moving)
    assert not res.stationary and 'moving' in res.reason


def test_window_with_a_step_is_rejected() -> None:
    """Pencerenin ortasinda ortalamanin kaymasi (kipirdama) yakalanir."""
    window = [(i / 100.0, 0.0 if i < 500 else 0.008) for i in range(1000)]
    res = gyro_stats.estimate_bias(window, max_std=0.01)
    assert not res.stationary and 'changed' in res.reason


def test_too_few_samples_is_not_trusted() -> None:
    """Az ornekle kestirim guvenilir sayilmaz; bos giris hata verir."""
    res = gyro_stats.estimate_bias(samples(0.0, 0.001, 20))
    assert not res.stationary and 'samples' in res.reason
    with pytest.raises(ValueError):
        gyro_stats.estimate_bias([])


def constant_turn(rate: float, seconds: float, hz: float = 100.0) -> List[Tuple[float, float]]:
    """Sabit hizli donus orneklerini uretir."""
    n = int(seconds * hz)
    return [(i / hz, rate) for i in range(n + 1)]


def test_integration_subtracts_the_bias() -> None:
    """Entegrasyon bias'i cikarir: bias'li sabit hiz, gercek hiza esit donus verir."""
    window = constant_turn(0.5 + 0.01, 10.0)
    assert yaw_scale.integrate_rate(window, bias=0.01) == pytest.approx(5.0, abs=1e-9)
    assert yaw_scale.integrate_rate(window) == pytest.approx(5.1, abs=1e-9)
    assert yaw_scale.integrate_rate(window[:1]) == 0.0


def test_real_angle_follows_direction() -> None:
    """Fiziksel donus tam tur + kalan acidan hesaplanir; CW negatiftir."""
    assert yaw_scale.real_angle(2, 8.0, 'ccw') == pytest.approx(math.radians(728.0))
    assert yaw_scale.real_angle(2, 8.0, 'cw') == pytest.approx(-math.radians(728.0))
    with pytest.raises(ValueError):
        yaw_scale.real_angle(1, 0.0, 'left')


def test_scale_is_recovered_for_both_directions() -> None:
    """Gyro %2 eksik olcerse olcek 1.02 bulunur; her iki yonde de ayni."""
    for direction, sign in (('ccw', 1.0), ('cw', -1.0)):
        true_rate = sign * 0.5
        measured = constant_turn(true_rate * 0.98 + 0.003, 25.0)
        real = true_rate * 25.0
        imu = yaw_scale.integrate_rate(measured, bias=0.003)
        res = yaw_scale.compute_scale(imu, real)
        assert res.scale == pytest.approx(1.0 / 0.98, rel=1e-6)
        assert res.sign_ok
        assert yaw_scale.real_angle(int(abs(real) // (2 * math.pi)), 0.0, direction) != 0.0


def test_wrong_sign_is_flagged() -> None:
    """IMU ters yone donuyor gorunurse sign_ok False olur (eksen/TF hatasi suphesi)."""
    res = yaw_scale.compute_scale(-6.0, 6.2)
    assert not res.sign_ok and res.scale < 0.0


def test_tiny_turn_is_refused() -> None:
    """Cok kucuk donus ile olcek hesaplanmaz."""
    with pytest.raises(ValueError):
        yaw_scale.compute_scale(0.1, 0.1)


def test_combine_gives_mean_and_spread() -> None:
    """Kosularin olcekleri ortalanir; tek kosuda sapma 0, bos listede None."""
    runs = [yaw_scale.ScaleResult(6.0, 6.1, 1.01, True),
            yaw_scale.ScaleResult(6.0, 6.2, 1.03, True)]
    mean, std, n = yaw_scale.combine(runs)
    assert (mean, n) == (pytest.approx(1.02), 2) and std == pytest.approx(math.sqrt(2) * 0.01)
    assert yaw_scale.combine(runs[:1]) == (1.01, 0.0, 1)
    assert yaw_scale.combine([]) == (None, None, 0)
