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

"""maps_root altindaki yayinlanmis harita paketlerinin listesi (ROS gerekmez)."""

import os
from pathlib import Path
from typing import List

from navigation.core.map_bundle import BundleError, load_bundle


def list_maps(maps_root: str) -> List[dict]:
    """Paket klasorlerini dogrulayarak listeler.

    Args:
        maps_root: Paketlerin kok klasoru; ~ acilir.

    Returns:
        Ada gore sirali {'id', 'floor', 'addresses', 'error'}; bozuk pakette error doludur.
    """
    root = Path(os.path.expanduser(maps_root))
    if not root.is_dir():
        return []
    maps = []
    for directory in sorted(item for item in root.iterdir()
                            if item.is_dir() and not item.name.startswith('.')):
        entry = {'id': directory.name, 'floor': '', 'addresses': 0, 'error': ''}
        try:
            bundle = load_bundle(str(root), directory.name)
            entry.update(floor=bundle.floor, addresses=len(bundle.addresses))
        except (BundleError, OSError, KeyError, TypeError, ValueError) as error:
            entry['error'] = str(error)
        maps.append(entry)
    return maps
