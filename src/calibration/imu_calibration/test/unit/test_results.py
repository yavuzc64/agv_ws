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

"""Kayit ve ozet yardimcilari (saf mantik, ROS yok)."""

from pathlib import Path

from imu_calibration import results
import pytest


def bias_record(bias: float, stationary: bool = True) -> dict:
    """Bir bias kaydi kurar."""
    return {'bias_rad_s': bias, 'std_rad_s': 0.002, 'variance': 4e-6, 'n': 6000,
            'drift_deg_per_min': bias * 57.2958 * 60.0, 'stationary': stationary,
            'reason': '' if stationary else 'robot moving?', 'name': 'imu_bias_1'}


def test_names_increase_and_files_round_trip(tmp_path: Path) -> None:
    """Dosya adlari artar; kaydedilen kayitlar numara sirasiyla geri okunur."""
    d = str(tmp_path)
    assert results.next_name(d, 'imu_bias') == 'imu_bias_1'
    results.save_json(d, 'imu_bias', {'bias_rad_s': 0.1})
    results.save_json(d, 'imu_bias', {'bias_rad_s': 0.2})
    results.save_json(d, 'imu_scale', {'scale': 1.0})
    assert results.next_name(d, 'imu_bias') == 'imu_bias_3'
    loaded = results.load_all(d, 'imu_bias')
    assert [r['bias_rad_s'] for r in loaded] == [0.1, 0.2]
    assert [r['name'] for r in loaded] == ['imu_bias_1', 'imu_bias_2']
    assert results.load_all(str(tmp_path / 'yok'), 'imu_bias') == []


def test_tenth_file_sorts_after_ninth(tmp_path: Path) -> None:
    """Numaralar sayi olarak siralanir (10, 2'den sonra gelir)."""
    for i in range(10):
        results.save_json(str(tmp_path), 'imu_bias', {'bias_rad_s': float(i)})
    assert [r['bias_rad_s'] for r in results.load_all(str(tmp_path), 'imu_bias')] == [
        float(i) for i in range(10)]


def test_mean_std() -> None:
    """Ortalama/sapma: bos, tek ve cok degerde."""
    assert results.mean_std([]) == (None, None)
    assert results.mean_std([2.0]) == (2.0, 0.0)
    mean, std = results.mean_std([1.0, 3.0])
    assert mean == 2.0 and std == pytest.approx(2 ** 0.5)


def test_summary_averages_good_runs_and_flags_bad_ones() -> None:
    """Duragan olmayan bias ve ters isaretli olcek ortalamaya girmez ve isaretlenir."""
    bias_runs = [bias_record(0.004), bias_record(0.006), bias_record(0.5, stationary=False)]
    scale_runs = [
        {'name': 'imu_scale_1', 'direction': 'ccw', 'imu_deg': 700.0, 'real_deg': 714.0,
         'scale': 1.02, 'sign_ok': True},
        {'name': 'imu_scale_2', 'direction': 'cw', 'imu_deg': -700.0, 'real_deg': -714.0,
         'scale': 1.02, 'sign_ok': True},
        {'name': 'imu_scale_3', 'direction': 'cw', 'imu_deg': 700.0, 'real_deg': -714.0,
         'scale': -1.02, 'sign_ok': False}]
    text = '\n'.join(results.format_summary(bias_runs, scale_runs))
    assert 'bias ortalamasi +0.00500' in text and 'n=2' in text
    assert 'SAYILMADI' in text and 'ISARET TERS' in text
    assert 'olcek ortalamasi 1.0200' in text
    assert '-p gyro_bias_z:=0.005000 -p gyro_scale_z:=1.02000 -p gyro_variance:=4.000e-06' in text


def test_empty_summary() -> None:
    """Kayit yoksa 'Sonuc yok.' denir."""
    assert results.format_summary([], []) == ['Sonuc yok.']
