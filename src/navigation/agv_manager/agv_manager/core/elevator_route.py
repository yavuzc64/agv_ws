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

"""Asansor yurutucusunun saf hesaplari (ROS'suz): segmentler, yonelim, eksen, hiz, donus boslugu.

Bir asama (ElevatorRide.Goal.stage) pozlardan olusan bir rotadir; ardisik iki poz bir segmenttir.
Robot her segmentin basinda sonraki noktaya bakacak sekilde yerinde doner, sonra agv_recovery
GatePass ile o noktaya duz gider (GatePass yon hatasi 0.6 rad'i asarsa iptal eder).
"""

from dataclasses import dataclass, field
import math
from typing import List, Optional, Sequence, Tuple

Pose = Tuple[float, float, float]

# ElevatorRide.Goal.STAGE_* ile ayni degerler (ROS'suz kalsin diye yinelenir, testte denetlenir).
STAGE_TO_FRONT = 0
STAGE_ENTER_CABIN = 1
STAGE_EXIT_CABIN = 2
STAGE_TO_DOOR = 3
STAGES = (STAGE_TO_FRONT, STAGE_ENTER_CABIN, STAGE_EXIT_CABIN, STAGE_TO_DOOR)


@dataclass
class SpeedSet:
    """Segment turune gore GatePass hizlari.

    Attributes:
        door_mps: Oda kapisindan gecen segment [m/s].
        door_retry_mps: Kapi gecisi takilip yeniden denenirken [m/s].
        route_mps: Oda ici ara rota segmentleri [m/s].
        cabin_mps: Kabinden cikis [m/s].
        cabin_enter_mps: Kabine giris [m/s]; None ise cabin_mps.
    """

    door_mps: float
    door_retry_mps: float
    route_mps: float
    cabin_mps: float
    cabin_enter_mps: Optional[float] = None


def segment_count(route: Sequence[Pose]) -> int:
    """Rotadaki segment sayisini verir.

    Args:
        route: Asamanin pozlari.

    Returns:
        Ardisik poz cifti sayisi; poz yoksa 0.
    """
    return max(0, len(route) - 1)


def is_door_entry(stage: int, index: int) -> bool:
    """Soyler: segment, odaya girilen kapi gecisi mi (takilinca geri cekilip yeniden denenir).

    Args:
        stage: Asama.
        index: Segment sirasi.

    Returns:
        TO_FRONT asamasinin ilk segmenti ise True.
    """
    return stage == STAGE_TO_FRONT and index == 0


def is_door_exit(stage: int, index: int, count: int) -> bool:
    """Soyler: segment, odadan cikilan kapi gecisi mi.

    Args:
        stage: Asama.
        index: Segment sirasi.
        count: Segment sayisi.

    Returns:
        TO_DOOR asamasinin son segmenti ise True.
    """
    return stage == STAGE_TO_DOOR and index == count - 1


def segment_speed_mps(stage: int, index: int, count: int, attempts: int,
                      speeds: SpeedSet) -> float:
    """Segmentin GatePass hizini verir.

    Args:
        stage: Asama.
        index: Segment sirasi.
        count: Segment sayisi.
        attempts: Bu segmentte yapilmis basarisiz deneme sayisi.
        speeds: Hiz kumesi.

    Returns:
        Hiz [m/s].
    """
    if stage == STAGE_ENTER_CABIN and speeds.cabin_enter_mps is not None:
        return speeds.cabin_enter_mps
    if stage in (STAGE_ENTER_CABIN, STAGE_EXIT_CABIN):
        return speeds.cabin_mps
    if is_door_entry(stage, index):
        return speeds.door_retry_mps if attempts > 0 else speeds.door_mps
    if is_door_exit(stage, index, count):
        return speeds.door_mps
    return speeds.route_mps


def wrap_angle_rad(angle_rad: float) -> float:
    """Acayi (-pi, pi] araligina getirir.

    Args:
        angle_rad: Aci [rad].

    Returns:
        Sarilmis aci [rad].
    """
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def heading_to_rad(origin: Tuple[float, float], target: Tuple[float, float]) -> float:
    """Bir noktadan digerine bakis yonunu verir.

    Args:
        origin: Baslangic (x, y) [m].
        target: Hedef (x, y) [m].

    Returns:
        Yon [rad]; map cercevesinde.
    """
    return math.atan2(target[1] - origin[1], target[0] - origin[0])


def pivot_rate_rad_s(error_rad: float, min_rad_s: float, max_rad_s: float) -> float:
    """Yerinde donus hizini hatayla orantili secer; asgari ve azami hizla sinirlar.

    Args:
        error_rad: Kalan aci (hedef - mevcut) [rad].
        min_rad_s: Asgari donus hizi [rad/s]; motorun takilmadan donebildigi en kucuk hiz.
        max_rad_s: Azami donus hizi [rad/s].

    Returns:
        Isaretli donus hizi [rad/s]; hata yonune doner.
    """
    speed = max(min_rad_s, min(max_rad_s, abs(error_rad)))
    return math.copysign(speed, error_rad)


def has_arrived(position: Tuple[float, float], start: Tuple[float, float],
                target: Tuple[float, float], tol_m: float, passed_tol_m: float) -> bool:
    """Soyler: oda ici parcanin hedefine varilmis sayilabilir mi.

    Hedefi gecmis robot icin hedefe kurulan hat geriye bakar ve GatePass yon hatasiyla hemen
    iptal eder (saha 2026-12-02, kabin cikisi); bu yuzden gecilmis hedef de varis sayilir.

    Args:
        position: Robot (x, y) [m].
        start: Parcanin harita baslangic noktasi (x, y) [m].
        target: Parcanin hedefi (x, y) [m].
        tol_m: Her yonden varis sayilan uzaklik [m].
        passed_tol_m: Hedef gecildiyse kabul edilen uzaklik [m].

    Returns:
        Varis sayilabilirse True.
    """
    distance_m = math.hypot(target[0] - position[0], target[1] - position[1])
    if distance_m <= tol_m:
        return True
    along = ((position[0] - target[0]) * (target[0] - start[0])
             + (position[1] - target[1]) * (target[1] - start[1]))
    return along > 0.0 and distance_m <= passed_tol_m


def axis_lateral_m(axis: Pose, point: Tuple[float, float]) -> float:
    """Noktanin, axis pozundan yon boyunca cikan eksene yanal uzakligini verir.

    Args:
        axis: Eksenin basi ve yonu (x, y, yaw).
        point: Olculen nokta (x, y) [m].

    Returns:
        Mutlak yanal uzaklik [m].
    """
    dx, dy = point[0] - axis[0], point[1] - axis[1]
    return abs(math.cos(axis[2]) * dy - math.sin(axis[2]) * dx)


def pivot_nearest_point(
        ranges: Sequence[float], angle_min_rad: float, angle_increment_rad: float,
        range_min_m: float, range_max_m: float, lidar_x_m: float,
        self_half_m: float = 0.0, nearest_rank: int = 1,
        max_bearing_rad: float = math.pi) -> Optional[Tuple[float, float, float]]:
    """Robot merkezine en yakin lidar noktasini verir (yerinde donus boslugu).

    Robot base_link merkezinde doner; lidar merkezden lidar_x_m onde, yonu robotla ayni (yaw 0,
    kullanici 2026-11-10). Nokta once base_link'e cevrilir, sonra uzakligi alinir. Lidar yalniz
    on 270 derecelik alani gorur; arka boslugu olcemez, bu yuzden sonuc arka icin gecerli degildir.
    Lidar govdenin kendi parcalarini da gorur (saha 2026-12-02: merkezden 0.185 m); govde karesinin
    icindeki noktalar engel olamayacagi icin atlanir.

    Args:
        ranges: Tarama mesafeleri [m].
        angle_min_rad: Ilk isinin acisi [rad].
        angle_increment_rad: Isinlar arasi aci [rad].
        range_min_m: Gecerli en kucuk mesafe [m].
        range_max_m: Gecerli en buyuk mesafe [m].
        lidar_x_m: Lidarin base_link'e gore x konumu [m].
        self_half_m: Govde karesinin yarim kenari [m]; |x| ve |y| bunun icindeyse nokta atlanir.
        nearest_rank: Mesafe olarak alinacak sira (1 = en yakin nokta).
        max_bearing_rad: Bu acinin disindaki isinlar atlanir; govde kenarindaki isinlar govde
            ile duvar arasinda hayalet nokta uretir (saha 2026-12-02: +-119..120 derece).

    Returns:
        (uzaklik, x, y) base_link cercevesinde [m] (x ileri, y sol); govde disinda
        nearest_rank'tan az nokta varsa en uzagi, hic yoksa None.
    """
    outside_m = []
    for index, distance_m in enumerate(ranges):
        if not (math.isfinite(distance_m) and range_min_m <= distance_m <= range_max_m):
            continue
        angle_rad = angle_min_rad + index * angle_increment_rad
        if abs(angle_rad) > max_bearing_rad:
            continue
        x_m = lidar_x_m + distance_m * math.cos(angle_rad)
        y_m = distance_m * math.sin(angle_rad)
        if abs(x_m) <= self_half_m and abs(y_m) <= self_half_m:
            continue
        outside_m.append((math.hypot(x_m, y_m), x_m, y_m))
    if not outside_m:
        return None
    outside_m.sort()
    return outside_m[min(nearest_rank, len(outside_m)) - 1]


def pivot_clearance_m(ranges: Sequence[float], angle_min_rad: float, angle_increment_rad: float,
                      range_min_m: float, range_max_m: float, lidar_x_m: float,
                      self_half_m: float = 0.0, nearest_rank: int = 1) -> Optional[float]:
    """pivot_nearest_point sonucunun yalniz uzakligini verir.

    Args:
        ranges: Tarama mesafeleri [m].
        angle_min_rad: Ilk isinin acisi [rad].
        angle_increment_rad: Isinlar arasi aci [rad].
        range_min_m: Gecerli en kucuk mesafe [m].
        range_max_m: Gecerli en buyuk mesafe [m].
        lidar_x_m: Lidarin base_link'e gore x konumu [m].
        self_half_m: Govde karesinin yarim kenari [m].
        nearest_rank: Alinacak sira (1 = en yakin nokta).

    Returns:
        Uzaklik [m]; gecerli nokta yoksa None.
    """
    nearest = pivot_nearest_point(ranges, angle_min_rad, angle_increment_rad, range_min_m,
                                  range_max_m, lidar_x_m, self_half_m, nearest_rank)
    return None if nearest is None else nearest[0]


@dataclass
class StageRoute:
    """Bir asamanin yurutucuye verilecek rotasi.

    Attributes:
        poses: Sirali pozlar (map cercevesi); ardisik ciftler segmenttir.
        axis_check: Eksen kontrolu yapilacak poz indeksleri.
        exit_heading_rad: Kabinden cikista donulecek yon [rad]; None ise sonraki noktaya.
    """

    poses: List[Pose]
    axis_check: List[int] = field(default_factory=list)
    exit_heading_rad: Optional[float] = None


def stage_route(stage: int, front: Pose, cabin: Pose, door_out: Optional[Pose] = None,
                door_in: Optional[Pose] = None, via: Sequence[Pose] = ()) -> StageRoute:
    """Asamanin rotasini harita noktalarindan kurar.

    Args:
        stage: Asama (STAGE_*).
        front: Asansor onu.
        cabin: Kabin ortasi.
        door_out: Oda kapisi disi; oda yoksa None.
        door_in: Oda kapisi ici; oda yoksa None.
        via: door_in'den front'a ara noktalar, sirali.

    Returns:
        Rota; TO_DOOR'da eksen kontrolu door_in noktasindadir.

    Raises:
        ValueError: Asama bilinmiyorsa ya da kapi asamasi icin kapi noktalari yoksa.
    """
    if stage == STAGE_ENTER_CABIN:
        return StageRoute([front, cabin])
    if stage == STAGE_EXIT_CABIN:
        return StageRoute([cabin, front], exit_heading_rad=heading_to_rad(cabin[:2], front[:2]))
    if stage not in (STAGE_TO_FRONT, STAGE_TO_DOOR):
        raise ValueError(f'bilinmeyen asama: {stage}')
    if door_out is None or door_in is None:
        raise ValueError('kapi asamasi icin door_out ve door_in noktalari gerekli')
    if stage == STAGE_TO_FRONT:
        return StageRoute([door_out, door_in, *via, front])
    # Eksen door_out'un yonudur; door_in'in kendi yonu onemsizdir.
    door_in_axis = (door_in[0], door_in[1], door_out[2])
    return StageRoute([front, *reversed(via), door_in_axis, door_out], axis_check=[len(via) + 1])
