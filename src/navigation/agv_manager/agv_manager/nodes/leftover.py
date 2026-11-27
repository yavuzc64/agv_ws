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

"""Acilista onceki oturumdan kalan ya da elle acilmis cakisan surecleri bulur (/proc).

Ayni dugumun iki kopyasi motor surucusune ve komut zincirine birlikte yazar (saha 2026-11-27:
iki roboteq_driver ve iki twist_mux). Manager boyle bir surec varken gruplarini acmaz.
"""

import os
from typing import Iterable, List, Tuple

NODE_PREFIX = '__node:='


def is_conflicting(arguments: List[str], node_names: Iterable[str],
                   launches: Iterable[Tuple[str, str]]) -> bool:
    """Komut satiri gruplarin actigi bir launch ya da dugum mu.

    Args:
        arguments: Surecin komut satiri.
        node_names: Gruplarin actigi dugum adlari.
        launches: Gruplarin (paket, launch dosyasi) ciftleri.

    Returns:
        Cakisiyorsa True.
    """
    if any(NODE_PREFIX + name in arguments for name in node_names):
        return True
    for index in range(len(arguments) - 3):
        if (os.path.basename(arguments[index]) == 'ros2' and arguments[index + 1] == 'launch'
                and (arguments[index + 2], arguments[index + 3]) in set(launches)):
            return True
    return False


def find_conflicts(node_names: Iterable[str], launches: Iterable[Tuple[str, str]],
                   domain_id: str, proc_root: str = '/proc') -> List[Tuple[int, str]]:
    """Ayni ROS domaininde calisan cakisan surecleri listeler.

    Args:
        node_names: Gruplarin actigi dugum adlari.
        launches: Gruplarin (paket, launch dosyasi) ciftleri.
        domain_id: Bu oturumun ROS_DOMAIN_ID degeri (tanimsizsa '0').
        proc_root: Surec dizini.

    Returns:
        (pid, komut satiri) listesi; okunamayan (baska kullanicinin) surecler atlanir.
    """
    names, pairs = list(node_names), list(launches)
    found = []
    for entry in os.listdir(proc_root):
        if not entry.isdigit() or int(entry) == os.getpid():
            continue
        try:
            with open(os.path.join(proc_root, entry, 'cmdline'), 'rb') as handle:
                arguments = handle.read().decode(errors='replace').split('\0')
            if not is_conflicting(arguments, names, pairs):
                continue
            with open(os.path.join(proc_root, entry, 'environ'), 'rb') as handle:
                environment = handle.read().split(b'\0')
        except OSError:
            continue
        domain = next((item.split(b'=', 1)[1].decode() for item in environment
                       if item.startswith(b'ROS_DOMAIN_ID=')), '0')
        if domain == domain_id:
            found.append((int(entry), ' '.join(arguments).strip()))
    return sorted(found)
