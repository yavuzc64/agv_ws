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

"""Manager olurse acik kalan surec gruplarini kapatan bekci surec.

Manager kendi oturumunda calisan bu sureci bir boruyla baslatir ve actigi her surec grubunu
('+pgid'), kapandigini gordugunu ('-pgid') yazar. Boru kapandiginda (normal cikis, cokme,
SIGKILL, SSH kopmasi) listede kalan gruplara SIGINT, sonra SIGTERM, sonra SIGKILL gonderilir.
Sahipsiz kalan surucu, kol ya da twist_mux motoru komutlayabilir ve yeni oturumu bozar.
"""

import os
import signal
import sys
import time
from typing import Iterable, Set

ESCALATION = ((signal.SIGINT, 8.0), (signal.SIGTERM, 4.0), (signal.SIGKILL, 2.0))
"""(sinyal, gruplarin kapanmasi icin beklenen sure [s]) sirasi."""


def is_group_alive(group_id: int) -> bool:
    """Surec grubunda yasayan surec olup olmadigini dondurur.

    Args:
        group_id: Surec grubu kimligi.

    Returns:
        En az bir surec varsa True.
    """
    try:
        os.killpg(group_id, 0)
    except ProcessLookupError:
        return False
    return True


def stop_groups(group_ids: Iterable[int]) -> None:
    """Gruplari giderek sertlesen sinyallerle kapatir.

    Args:
        group_ids: Surec grubu kimlikleri.
    """
    remaining = [group_id for group_id in group_ids if is_group_alive(group_id)]
    for signal_number, wait_s in ESCALATION:
        for group_id in remaining:
            try:
                os.killpg(group_id, signal_number)
            except ProcessLookupError:
                pass
        deadline_s = time.monotonic() + wait_s
        while remaining and time.monotonic() < deadline_s:
            time.sleep(0.1)
            remaining = [group_id for group_id in remaining if is_group_alive(group_id)]
        if not remaining:
            return


def main() -> None:
    """Boru kapanana kadar grup listesini izler, sonra kalanlari kapatir."""
    # Bekci, kapatmayi bitirmeden terminal sinyalleriyle olmemelidir.
    for signal_number in (signal.SIGINT, signal.SIGHUP):
        signal.signal(signal_number, signal.SIG_IGN)
    groups: Set[int] = set()
    for line in sys.stdin:
        text = line.strip()
        if len(text) < 2 or not text[1:].isdigit():
            continue
        if text[0] == '+':
            groups.add(int(text[1:]))
        elif text[0] == '-':
            groups.discard(int(text[1:]))
    stop_groups(groups)


if __name__ == '__main__':
    main()
