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

"""Oturum klasorlerinin adlandirilmasi ve bulunmasi."""

from datetime import date
import os
from pathlib import Path
from typing import Optional


def logs_root() -> Path:
    """Oturumlarin kok klasorunu verir.

    Returns:
        SLAM_DEMO_LOG_ROOT ayarliysa o, degilse ~/agv_ws/test_logs/slam_demo (git disi).
    """
    override = os.environ.get('SLAM_DEMO_LOG_ROOT')
    if override:
        return Path(override)
    return Path(os.path.expanduser('~')) / 'agv_ws' / 'test_logs' / 'slam_demo'


def next_session_dir(root: Path, name: str, today: Optional[date] = None) -> Path:
    """Bir sonraki bos oturum yolunu verir: <tarih>_<ad>_<n>.

    Args:
        root: Oturumlarin kok klasoru.
        name: Senaryo adi, ornek S3.
        today: Tarih; verilmezse bugun.

    Returns:
        Henuz var olmayan oturum yolu.
    """
    stamp = (today or date.today()).isoformat()
    number = 1
    while (root / f'{stamp}_{name}_{number}').exists():
        number += 1
    return root / f'{stamp}_{name}_{number}'


def resolve_session(root: Path, text: str) -> Path:
    """Yol veya senaryo adini oturum klasorune cevirir.

    Args:
        root: Oturumlarin kok klasoru.
        text: Klasor yolu veya senaryo adi; adla en son oturum secilir.

    Returns:
        Var olan oturum klasoru.

    Raises:
        FileNotFoundError: Eslesen oturum yoksa.
    """
    path = Path(text)
    if path.is_dir():
        return path
    if (root / text).is_dir():
        return root / text
    matches = [item for item in root.glob(f'*_{text}_*') if item.is_dir()]
    if not matches:
        raise FileNotFoundError(f'Oturum bulunamadi: {text} ({root})')
    return max(matches, key=lambda item: item.stat().st_mtime)
