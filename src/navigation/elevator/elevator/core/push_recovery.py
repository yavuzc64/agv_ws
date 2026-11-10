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

"""Esik takilmasi ve itme kurtarma sirasi (ROS'suz).

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 8.6 ve G9-G11. Basamaklar: dur-bekle, ileri
itme, geri al (<= 1 sn, oncesinde isik + buzzer + 3 sn bekleme) + ileri itme, N denemeden sonra
HELP. Itme profili surucunun ivme ve hiz sinirlari icinde kalir. Onde engel, temas ya da surucu
hatasinda anlik sifir komut.
"""

from enum import Enum


class PushStep(Enum):
    """Kurtarma basamagi."""

    STOP_AND_WAIT = 1
    FORWARD_PUSH = 2
    WARN_BEFORE_REVERSE = 3
    REVERSE_AND_PUSH = 4
    GIVE_UP_HELP = 5


def choose_next_push_step(
        current: PushStep, attempts_made: int, rear_area_free: bool, front_area_free: bool
) -> PushStep:
    """Bir sonraki kurtarma basamagini secer.

    Args:
        current: Az once denenen basamak.
        attempts_made: Bu takilmada yapilan deneme sayisi.
        rear_area_free: Arka bolge haritada ve yerel izgarada bos dogrulandi mi.
        front_area_free: Onde itme mesafesi + durma payi kadar bosluk var mi.

    Returns:
        Sonraki basamak.

    Raises:
        NotImplementedError: Henuz yazilmadi.
    """
    # TODO(yavuz): takilma turu ayrimi (patinaj / stall / asili kalma) ve /diagnostics 2 Hz destegi
    raise NotImplementedError
