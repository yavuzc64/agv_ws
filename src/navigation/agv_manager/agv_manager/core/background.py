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

"""Uzun suren tek bir hesabi ayri is parcaciginda yurutur (ROS'suz).

Dugum tek is parcacikli calisir: izgara aramasi geri cagirmalarda yapilirsa teker verisi
islenemez ve motor gucu kesik sanilir (saha 2026-11-25). Sonuc zamanlayicida toplanir.
"""

from concurrent.futures import Future, ThreadPoolExecutor
from typing import Any, Callable, Optional, Tuple


class BackgroundJob:
    """Ayni anda tek is; yeni is ya da iptal eskisinin sonucunu yok sayar."""

    def __init__(self) -> None:
        """Tek isci is parcacigini kurar."""
        self._executor = ThreadPoolExecutor(max_workers=1)
        self._future: Optional[Future] = None
        self._context: Any = None

    @property
    def is_pending(self) -> bool:
        """Baslatilmis ve sonucu henuz alinmamis is var mi."""
        return self._future is not None

    def start(self, function: Callable[[], Any], context: Any) -> None:
        """Isi baslatir; bekleyen is varsa sonucu atilir.

        Args:
            function: Arka planda calisacak argumansiz fonksiyon.
            context: Sonucla birlikte geri verilecek bilgi.
        """
        self.cancel()
        self._context = context
        self._future = self._executor.submit(function)

    def take(self) -> Optional[Tuple[Any, Optional[BaseException], Any]]:
        """Is bittiyse sonucunu bir kez dondurur.

        Returns:
            Bitmediyse ya da is yoksa None; aksi halde (sonuc, hata, context). Hata varsa sonuc
            None'dir.
        """
        if self._future is None or not self._future.done():
            return None
        future, context = self._future, self._context
        self._future, self._context = None, None
        error = future.exception()
        return (None if error else future.result()), error, context

    def cancel(self) -> None:
        """Bekleyen isin sonucunu yok sayar (calisan hesap biter, sonucu kullanilmaz)."""
        if self._future is not None:
            self._future.cancel()
        self._future, self._context = None, None

    def shut_down(self) -> None:
        """Is parcacigini beklemeden kapatir."""
        self.cancel()
        self._executor.shutdown(wait=False)
