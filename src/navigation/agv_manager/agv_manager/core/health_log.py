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

"""Surus sirasinda motion_health olcumlerini CSV'ye yazar (ROS'suz); esikler bu kayitla secilir."""

import os
import time

COLUMNS = ('time', 'task', 'class', 'r_stall', 'r_yaw', 'r_slip', 'g_stall', 'g_yaw', 'g_slip',
           'v_ref_valid', 'wheel_v', 'wheel_w')


class HealthLog:
    """Ilk satirda dosya acar; yazilamazsa kendini kapatir."""

    def __init__(self, directory: str) -> None:
        """Kaydediciyi kurar.

        Args:
            directory: Kayit klasoru; bos metin kaydi kapatir.
        """
        self.directory = os.path.expanduser(directory)
        self.path = ''
        self._file = None

    def write(self, row: tuple) -> None:
        """Bir satir ekler.

        Args:
            row: COLUMNS sirasiyla degerler.
        """
        if not self.directory:
            return
        try:
            if self._file is None:
                os.makedirs(self.directory, exist_ok=True)
                name = f"health_{time.strftime('%Y%m%d_%H%M%S')}.csv"
                self.path = os.path.join(self.directory, name)
                self._file = open(self.path, 'a', buffering=1)
                self._file.write(','.join(COLUMNS) + '\n')
            self._file.write(','.join(str(value) for value in row) + '\n')
        except OSError:
            self.directory = ''
