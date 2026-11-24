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

"""Arayuze giden durumun saf yardimcilari: yol sadelestirme, yon, gorev gecmisi."""

import math
from typing import List, Optional, Sequence, Tuple

MAX_TASK_HISTORY = 20
TASK_NONE = 0
TASK_DONE = 8
TASK_FAILED = 9
TERMINAL_RESULTS = {TASK_DONE: 'DONE', TASK_FAILED: 'FAILED'}


def downsample(points: Sequence[Tuple[float, float]], max_points: int) -> List[List[float]]:
    """Yolu en fazla max_points noktaya seyreltir; ilk ve son nokta korunur.

    Args:
        points: [(x, y), ...].
        max_points: En fazla nokta sayisi (en az 2).

    Returns:
        [[x, y], ...].
    """
    if len(points) <= max_points:
        return [[x, y] for x, y in points]
    step = (len(points) - 1) / (max_points - 1)
    picked = [points[round(index * step)] for index in range(max_points)]
    return [[x, y] for x, y in picked]


def yaw_from_quaternion(z: float, w: float) -> float:
    """Yalniz z etrafindaki kuaterniyondan yonu cikarir.

    Args:
        z: Kuaterniyon z bileseni.
        w: Kuaterniyon w bileseni.

    Returns:
        Yon [rad].
    """
    return 2.0 * math.atan2(z, w)


def quaternion_from_yaw(yaw_rad: float) -> Tuple[float, float]:
    """Yonden (z, w) kuaterniyon bilesenlerini uretir.

    Args:
        yaw_rad: Yon [rad].

    Returns:
        (z, w).
    """
    return math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0)


def pose_uncertainty(covariance: Sequence[float]) -> Tuple[float, float]:
    """AMCL kovaryansindan konum ve yon belirsizligini (standart sapma) cikarir.

    Args:
        covariance: 6x6 kovaryans, satir sirali 36 eleman.

    Returns:
        (konum std [m], yon std [rad]).
    """
    xy_std = math.sqrt(max(covariance[0], 0.0) + max(covariance[7], 0.0))
    return xy_std, math.sqrt(max(covariance[35], 0.0))


class TaskHistory:
    """Gorev gecmisi: hedef, sonuc ve sure; arayuz acikken manager durumundan turetilir."""

    def __init__(self) -> None:
        """Bos gecmis olusturur."""
        self._entries: List[dict] = []
        self._start_s: Optional[float] = None
        self._goal: Optional[Tuple[float, float]] = None
        self._previous_state = TASK_NONE

    def update(self, now_s: float, task_state: int, goal_xy: Tuple[float, float]) -> None:
        """Gorev durumunu isler; gorev bitince gecmise kayit ekler.

        Args:
            now_s: Saat [s] (sureler icin).
            task_state: ManagerState.task_state degeri.
            goal_xy: Hedefin (x, y) konumu.
        """
        was_active = self._start_s is not None
        if not was_active and task_state not in (TASK_NONE, TASK_DONE, TASK_FAILED):
            self._start_s, self._goal = now_s, goal_xy
        elif was_active and task_state in (TASK_NONE, TASK_DONE, TASK_FAILED):
            result = TERMINAL_RESULTS.get(task_state, 'CANCELLED')
            self._entries.insert(0, {
                'goal': list(self._goal), 'result': result,
                'duration_s': round(now_s - self._start_s, 1), 'stamp_s': now_s})
            del self._entries[MAX_TASK_HISTORY:]
            self._start_s = None
        self._previous_state = task_state

    def entries(self) -> List[dict]:
        """Gecmisi en yeniden eskiye dondurur.

        Returns:
            Kayit listesi.
        """
        return list(self._entries)
