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

"""Saf kalibrasyon formulleri (ROS ve girdi/cikti yok).

Kurallar (REP-103): x ileri, y sol, pozitif yaw saat yonunun tersi. Tekerlek acisi tekerlek
ileri yuvarlanirken pozitiftir. Verilen mesafeler isaretlidir: arac geri gittiyse negatif.
Burada UMBmark uygulanmaz; isaret kurali saha olcumleriyle birlikte teyit edilecek.
"""

import math
import statistics
from typing import Iterable, Optional, Tuple


def wrap_angle(a: float) -> float:
    """Acisi (-pi, pi] araligina sarar.

    Args:
        a: Aci [rad].

    Returns:
        Sarilmis aci [rad].
    """
    return math.atan2(math.sin(a), math.cos(a))


def unwrap_step(prev_unwrapped: float, new_wrapped: float) -> float:
    """Acilmis bir acinin devamini yeni olculen sarili aciyla en kisa adimla getirir.

    Args:
        prev_unwrapped: Onceki acilmis aci [rad].
        new_wrapped: Yeni olculen sarili aci [rad].

    Returns:
        Yeni acilmis aci [rad].
    """
    return prev_unwrapped + wrap_angle(new_wrapped - prev_unwrapped)


def quaternion_to_yaw(z: float, w: float) -> float:
    """Duzlemsel bir quaternion'un yaw acisini verir.

    Surucunun yayinladigi gibi yalniz z ve w bilesenleri kullanilir.

    Args:
        z: Quaternion z bileseni.
        w: Quaternion w bileseni.

    Returns:
        Yaw [rad].
    """
    return 2.0 * math.atan2(z, w)


def rotation_from_turns(full_turns: float, residual_deg: float) -> float:
    """Sayilan tam turlar ve kalan aciyla fiziksel donusun buyuklugunu hesaplar.

    Args:
        full_turns: Sayilan tam tur sayisi.
        residual_deg: Tam turlardan sonra kalan aci [derece].

    Returns:
        Donus buyuklugu [rad].
    """
    return math.radians(full_turns * 360.0 + residual_deg)


def wheel_radius_from_run(distance_m: float, wheel_angle_rad: float) -> Optional[float]:
    """Gercek tekerlek yaricapini, gidilen mesafe / tekerlek aci degisimi olarak hesaplar.

    Args:
        distance_m: Ayni tekerlegin gittigi mesafe [m].
        wheel_angle_rad: Ayni tekerlegin aci degisimi [rad].

    Returns:
        Yaricap [m]; tekerlek neredeyse donmediyse oran anlamsiz oldugundan None.
    """
    if abs(wheel_angle_rad) < 1e-6:
        return None
    return abs(distance_m) / abs(wheel_angle_rad)


def radius_after_scale(current_radius: float, measured_distance_m: float,
                       odom_distance_m: float) -> Optional[float]:
    """Yeni yaricap = yaricap * olculen / odom (API.md kalibrasyon kurali).

    Args:
        current_radius: Surucudeki yaricap [m].
        measured_distance_m: Fiziksel olarak olculen mesafe [m].
        odom_distance_m: Odometrinin bildirdigi mesafe [m].

    Returns:
        Onerilen yaricap [m]; odom mesafesi sifirsa None.
    """
    if abs(odom_distance_m) < 1e-9:
        return None
    return current_radius * abs(measured_distance_m) / abs(odom_distance_m)


def heading_from_wheel_distances(d_left: float, d_right: float, track_width: float) -> float:
    """Diferansiyel surusun yon degisimini iki isaretli tekerlek mesafesinden hesaplar.

    Kucuk yon degisimli, neredeyse duz kosular icin gecerlidir; yay modelinde de yayin kesin
    yon degisimini verir.

    Args:
        d_left: Sol tekerlek mesafesi [m], isaretli.
        d_right: Sag tekerlek mesafesi [m], isaretli.
        track_width: Iz genisligi [m].

    Returns:
        Yon degisimi [rad], saat yonunun tersi pozitif.
    """
    return (d_right - d_left) / track_width


def wheel_distances_from_heading(d_mean: float, heading_rad: float,
                                 track_width: float) -> Tuple[float, float]:
    """Ortalama mesafe ve yonden (sol, sag) tekerlek mesafelerini verir (tersi yukaridaki).

    Args:
        d_mean: Ortalama mesafe [m].
        heading_rad: Yon degisimi [rad].
        track_width: Iz genisligi [m].

    Returns:
        (sol mesafe, sag mesafe) [m].
    """
    half = heading_rad * track_width / 2.0
    return d_mean - half, d_mean + half


def radius_ratio(radius_left: Optional[float], radius_right: Optional[float]) -> Optional[float]:
    """Sag / sol tekerlek yaricap oranini verir; biri bilinmiyorsa None.

    Args:
        radius_left: Sol yaricap [m] ya da None.
        radius_right: Sag yaricap [m] ya da None.

    Returns:
        Oran ya da None.
    """
    if not radius_left or not radius_right:
        return None
    return radius_right / radius_left


def radii_from_heading(d_mean: float, heading_rad: float, track_width: float,
                       angle_left_rad: float,
                       angle_right_rad: float) -> Tuple[Optional[float], Optional[float]]:
    """Ortalama mesafe ve olculen bitis yonunden tekerlek basina yaricap hesaplar.

    Tekerlek basina mesafe olcumu yerine bitis yonunu kullanir (dort nokta yonteminin capraz
    kontrolu).

    Args:
        d_mean: Ortalama gidilen mesafe [m], isaretli.
        heading_rad: Olculen bitis yonu [rad].
        track_width: Iz genisligi [m].
        angle_left_rad: Sol tekerlek aci degisimi [rad].
        angle_right_rad: Sag tekerlek aci degisimi [rad].

    Returns:
        (sol yaricap, sag yaricap) [m]; hesaplanamayan None olur.
    """
    d_left, d_right = wheel_distances_from_heading(d_mean, heading_rad, track_width)
    return (wheel_radius_from_run(d_left, angle_left_rad),
            wheel_radius_from_run(d_right, angle_right_rad))


def odom_rotation_from_wheels(angle_left_rad: float, angle_right_rad: float,
                              wheel_radius: float, track_width: float) -> float:
    """Surucu odometrisinin verilen tekerlek aci degisimleri icin bildirecegi donusu hesaplar.

    Args:
        angle_left_rad: Sol tekerlek aci degisimi [rad].
        angle_right_rad: Sag tekerlek aci degisimi [rad].
        wheel_radius: Tekerlek yaricapi [m].
        track_width: Iz genisligi [m].

    Returns:
        Donus [rad], saat yonunun tersi pozitif.
    """
    return wheel_radius * (angle_right_rad - angle_left_rad) / track_width


def track_width_from_spin(track_width: float, odom_rotation_rad: float,
                          real_rotation_rad: float) -> Optional[float]:
    """Yeni iz = iz * odom donusu / gercek donus (buyuklukler; API.md kurali).

    Odometri donusu fazla bildiriyorsa gercek (etkin) iz daha genistir.

    Args:
        track_width: Surucudeki iz genisligi [m].
        odom_rotation_rad: Odometrinin bildirdigi donus [rad].
        real_rotation_rad: Fiziksel donus [rad].

    Returns:
        Onerilen iz genisligi [m]; gercek donus sifirsa None.
    """
    if abs(real_rotation_rad) < 1e-6:
        return None
    return track_width * abs(odom_rotation_rad) / abs(real_rotation_rad)


def pose_error_in_start_frame(odom_pose: Tuple[float, float, float],
                              measured_pose: Tuple[Optional[float], Optional[float],
                                                   Optional[float]]) -> dict:
    """Odometri eksi olculen bitis pozunu baslangic cercevesinde hesaplar.

    Pozlar baslangic pozuna gore (x ileri, y sol, yaw saat yonunun tersi [rad]) verilir;
    odometri baslangicta sifirlandigi icin kendi pozu zaten bu cercevededir.

    Args:
        odom_pose: Odometri pozu (x, y, yaw).
        measured_pose: Olculen poz; olculmeyen bilesen None.

    Returns:
        Eksen basina hata (odom - olculen), konum hatasi normu ve sarili yon hatasi; eksik
        olcumun girdileri None.
    """
    ox, oy, oyaw = odom_pose
    mx, my, myaw = measured_pose
    out = {'dx_m': None, 'dy_m': None, 'dyaw_rad': None, 'dist_m': None}
    if mx is not None:
        out['dx_m'] = ox - mx
    if my is not None:
        out['dy_m'] = oy - my
    if myaw is not None:
        out['dyaw_rad'] = wrap_angle(oyaw - myaw)
    if out['dx_m'] is not None and out['dy_m'] is not None:
        out['dist_m'] = math.hypot(out['dx_m'], out['dy_m'])
    return out


def mean_std(values: Iterable[Optional[float]]) -> Tuple[Optional[float], Optional[float], int]:
    """None olmayan degerlerin ortalamasini, orneklem standart sapmasini ve sayisini verir.

    Args:
        values: Degerler; None olanlar atlanir.

    Returns:
        (ortalama, standart sapma, n); deger yoksa (None, None, 0).
    """
    v = [x for x in values if x is not None]
    if not v:
        return None, None, 0
    return statistics.fmean(v), (statistics.stdev(v) if len(v) > 1 else 0.0), len(v)
