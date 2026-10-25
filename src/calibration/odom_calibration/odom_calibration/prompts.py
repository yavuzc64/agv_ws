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

"""Fiziksel olcumlerin etkilesimli girisi (operatore gosterilen metin Turkcedir)."""

from dataclasses import dataclass
from typing import Callable, Dict, Optional, Union


@dataclass
class Field:
    """Formdaki tek bir alan.

    Attributes:
        key: Sonuc sozlugundeki anahtar.
        text: Operatore gosterilen soru.
        kind: Deger turu: 'float', 'int' ya da 'text'.
    """

    key: str
    text: str
    kind: str = 'float'


FORMS = {
    'straight': [
        Field('d_left', 'Sol tekerlek gittigi mesafe |A_sol B_sol| (m)'),
        Field('d_right', 'Sag tekerlek gittigi mesafe |A_sag B_sag| (m)'),
        Field('heading_deg', 'Bitis yonu (derece; + = saat yonunun tersi, baslangica gore)'),
        Field('lateral_m', 'Yanal sapma (m; + = sola)'),
        Field('note', 'Not (kayma, ses, sarsinti...)', 'text'),
    ],
    'spin': [
        Field('full_turns', 'Sayilan TAM tur sayisi (donus yonunde)', 'int'),
        Field('residual_deg', 'Tam turlardan sonra kalan aci (derece, donus yonunde, 0-360)'),
        Field('center_shift_m', 'Donus merkezinin kaymasi: bitis - baslangic noktasi arasi (m)'),
        Field('note', 'Not (kayma, ses, sarsinti...)', 'text'),
    ],
    'square': [
        Field('x_m', 'Bitis konumu: baslangic yonunde ileri x (m; + = ileri)'),
        Field('y_m', 'Bitis konumu: sola y (m; + = sol)'),
        Field('heading_deg', 'Bitis yonu (derece; + = saat yonunun tersi, baslangica gore)'),
        Field('note', 'Not', 'text'),
    ],
    'circle': [
        Field('x_m', 'Bitis konumu: baslangic yonunde ileri x (m; + = ileri)'),
        Field('y_m', 'Bitis konumu: sola y (m; + = sol)'),
        Field('heading_deg', 'Bitis yonu (derece; + = saat yonunun tersi, baslangica gore)'),
        Field('diameter_m', 'Dairenin gercek capi (m; isaretlediysen)'),
        Field('note', 'Not', 'text'),
    ],
    'stop': [
        Field('stop_distance_cm', 'Durma mesafesi (cm; komut/e-stop anindan durusa)'),
        Field('stop_time_s', 'Durma suresi (s; videodan)'),
        Field('jolt', 'Sarsinti (yok / hafif / sert)', 'text'),
        Field('note', 'Not (bayraklar, davranis)', 'text'),
    ],
    'none': [
        Field('note', 'Not', 'text'),
    ],
}


def parse_value(raw: str, kind: str) -> Union[float, int, str, None]:
    """Tek bir cevabi ayristirir; ondalik virgulu kabul eder.

    Args:
        raw: Operatorun yazdigi metin.
        kind: Beklenen tur ('float', 'int', 'text').

    Returns:
        Deger; bos cevap icin None.

    Raises:
        ValueError: Cevap beklenen turde degilse.
    """
    raw = raw.strip()
    if raw == '':
        return None
    if kind == 'text':
        return raw
    raw = raw.replace(',', '.')
    return int(raw) if kind == 'int' else float(raw)


def ask_form(form: str, input_fn: Callable[[str], str] = input,
             print_fn: Callable[[str], None] = print
             ) -> Dict[str, Optional[Union[float, int, str]]]:
    """Formun her alanini sorar; Enter alani bos birakir (olcmedim).

    Args:
        form: FORMS anahtari.
        input_fn: Girdi okuyucu (testlerde degistirilir).
        print_fn: Cikti yazici (testlerde degistirilir).

    Returns:
        Alan anahtarindan degere sozluk.
    """
    answers = {}
    print_fn('Fiziksel olcumleri gir '
             '(bos birakmak = olcmedim; sayida virgul kullanabilirsin):')
    for f in FORMS[form]:
        while True:
            try:
                answers[f.key] = parse_value(input_fn(f'  {f.text}: '), f.kind)
                break
            except ValueError:
                print_fn("  Anlasilmadi, sayi gir ya da Enter'a bas.")
    return answers
