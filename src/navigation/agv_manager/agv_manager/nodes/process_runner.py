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

"""Surec gruplarini cocuk surec olarak baslatan ve durduran calistirici.

Her grup kendi oturumunda (session) baslar; durdurma sinyali oturumun tum sureclerine gider.
Boylece `ros2 launch` ve actigi dugumler birlikte kapanir ve ada gore surec aranmaz.
"""

import os
import signal
import subprocess
import time
from typing import Dict, List

# ros2 launch SIGINT'te dugumlerini duzgun kapatir; lifecycle dugumlerinin deactivate etmesi
# birkac saniye surebilir. Bu sureler dolmadan sertlesmek surucuyu ve PLC'yi yarim birakir.
SIGINT_TIMEOUT_S = 10.0
SIGTERM_TIMEOUT_S = 5.0


class SubprocessRunner:
    """agv_manager.core.supervisor.ProcessRunner arayuzunun subprocess ile uygulamasi."""

    def __init__(self) -> None:
        """Bos surec tablosuyla kurar."""
        self._processes: Dict[str, subprocess.Popen] = {}
        self._stop_requested_s: Dict[str, float] = {}

    def start(self, name: str, command: List[str]) -> None:
        """Grubun komutunu yeni bir oturumda baslatir; zaten calisiyorsa dokunmaz.

        Args:
            name: Grup adi.
            command: Komut ve argumanlari.
        """
        if self.is_alive(name):
            return
        self._processes[name] = subprocess.Popen(command, start_new_session=True)
        self._stop_requested_s.pop(name, None)

    def is_alive(self, name: str) -> bool:
        """Grubun ana sureci calisiyor mu.

        Args:
            name: Grup adi.

        Returns:
            Calisiyorsa True.
        """
        process = self._processes.get(name)
        return process is not None and process.poll() is None

    def request_stop(self, name: str) -> None:
        """Grubu kapatmaya baslar ya da suren kapatmayi sertlestirir.

        Ilk cagrida SIGINT, SIGINT_TIMEOUT_S sonra SIGTERM, ardindan SIGTERM_TIMEOUT_S sonra
        SIGKILL gonderilir. Tekrar tekrar cagrilmasi beklenir.

        Args:
            name: Grup adi.
        """
        if not self.is_alive(name):
            return
        now_s = time.monotonic()
        first_s = self._stop_requested_s.setdefault(name, now_s)
        elapsed_s = now_s - first_s
        if elapsed_s == 0.0:
            self._signal(name, signal.SIGINT)
        elif elapsed_s > SIGINT_TIMEOUT_S + SIGTERM_TIMEOUT_S:
            self._signal(name, signal.SIGKILL)
        elif elapsed_s > SIGINT_TIMEOUT_S:
            self._signal(name, signal.SIGTERM)

    def stop_all(self) -> None:
        """Tum gruplari kapatir ve kapanmalarini bekler (dugum kapanisinda)."""
        deadline_s = time.monotonic() + SIGINT_TIMEOUT_S + SIGTERM_TIMEOUT_S + 2.0
        while time.monotonic() < deadline_s:
            alive = [name for name in self._processes if self.is_alive(name)]
            if not alive:
                return
            for name in alive:
                self.request_stop(name)
            time.sleep(0.2)

    def _signal(self, name: str, signal_number: int) -> None:
        """Grubun oturumundaki tum sureclere sinyal gonderir.

        Args:
            name: Grup adi.
            signal_number: Gonderilecek sinyal.
        """
        try:
            os.killpg(self._processes[name].pid, signal_number)
        except ProcessLookupError:
            pass
