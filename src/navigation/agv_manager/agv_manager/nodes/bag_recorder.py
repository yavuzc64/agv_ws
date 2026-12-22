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

"""Asansor asamalari boyunca ros2 bag kaydi: asama baslayinca acar, bitince kapatir."""

from pathlib import Path
import signal
import subprocess
import time
from typing import List, Optional

CLOSE_WAIT_S = 5.0


def _restore_sigint() -> None:
    """Varsayilan SIGINT davranisini geri koyar; arka plan sureclerinde yok sayilmis olabilir."""
    signal.signal(signal.SIGINT, signal.SIG_DFL)


class BagRecorder:
    """Ayni anda tek bir 'ros2 bag record' surecini yonetir."""

    def __init__(self, logger, directory: str, topics: List[str], max_s: float) -> None:
        """Kayit ayarlarini saklar.

        Args:
            logger: Dugum gunlukcusu.
            directory: Kayit klasoru; '~' genisletilir.
            topics: Kaydedilecek konular.
            max_s: Bir kaydin en uzun suresi [s]; surec sahipsiz kalirsa da biter.
        """
        self._logger = logger
        self._directory = Path(directory).expanduser()
        self._topics = list(topics)
        self._max_s = int(max_s)
        self._process: Optional[subprocess.Popen] = None
        self._closing: List[subprocess.Popen] = []
        self._log_path: Optional[Path] = None

    def start(self, label: str) -> None:
        """Yeni bir kayit acar; acik kayit varsa once kapatir. Hata asamayi durdurmaz.

        Args:
            label: Klasor adina eklenecek etiket.
        """
        self.stop()
        path = self._directory / f'{time.strftime("%Y-%m-%d_%H%M%S")}_{label}'
        suffix = 1
        while path.exists():
            suffix += 1
            path = path.with_name(f'{path.name.split("+")[0]}+{suffix}')
        command = ['timeout', '--foreground', '--signal=INT', str(self._max_s),
                   'ros2', 'bag', 'record', '--disable-keyboard-controls', '-o', str(path),
                   '--topics', *self._topics]
        try:
            self._directory.mkdir(parents=True, exist_ok=True)
            self._log_path = path.with_name(f'{path.name}.log')
            with self._log_path.open('wb') as log:
                self._process = subprocess.Popen(
                    command, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                    preexec_fn=_restore_sigint)
        except OSError as error:
            self._logger.error(f'bag kaydi baslatilamadi: {error}')
            return
        self._logger.info(f'bag kaydi basladi: {path}')

    def is_ready(self) -> bool:
        """Kaydin ilk konuya abone olup yazmaya basladigini kayit gunlugunden okur.

        Returns:
            Hazirsa ya da beklenecek bir kayit sureci yoksa True.
        """
        if self._process is None or self._process.poll() is not None or not self._topics:
            return True
        try:
            text = self._log_path.read_text(errors='replace')
        except OSError:
            return True
        return f"Subscribed to topic '{self._topics[0]}'" in text

    def stop(self) -> None:
        """Acik kayda SIGINT gonderir; kapanmasini beklemez."""
        self._closing = [process for process in self._closing if process.poll() is None]
        process, self._process = self._process, None
        if process is None:
            return
        if process.poll() is not None:
            self._logger.error(f'bag kaydi kendiliginden bitmis (kod {process.returncode})')
            return
        process.send_signal(signal.SIGINT)
        self._closing.append(process)
        self._logger.info('bag kaydi durduruldu')

    def close(self) -> None:
        """Kapanirken kaydi durdurur ve dosyanin yazilmasini en fazla CLOSE_WAIT_S bekler."""
        self.stop()
        for process in self._closing:
            try:
                process.wait(timeout=CLOSE_WAIT_S)
            except subprocess.TimeoutExpired:
                process.kill()
