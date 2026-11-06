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
from typing import Callable, Dict, List, Optional, Tuple, Union

from . import marks, pens

Answers = Dict[str, Optional[Union[float, int, str]]]

HELP_KEY = '?'
"""Aci olcer yoksa konum/aci alaninda bu yazilir; program isaret koordinatlarindan hesaplar."""

POSE_GROUP = 'pose'
"""Isaret koordinatlarindan birlikte hesaplanan alanlarin grup adi."""

HINT = ' [aci olcer yoksa ? yaz]'

PEN_FORM = 'pens'
"""Iki kalemin lidar okumalariyla olculen form (T5); FORMS disindadir, akisi ask_pens'tedir."""

BEARING_TEXT = 'aci (derece; 0 = lidarin tam onu, + = aracin solu; 0-360 da yazabilirsin)'


@dataclass
class Field:
    """Formdaki tek bir alan.

    Attributes:
        key: Sonuc sozlugundeki anahtar.
        text: Operatore gosterilen soru.
        kind: Deger turu: 'float', 'int' ya da 'text'.
        group: Isaretlerden birlikte hesaplanabilen alanlarin grubu (POSE_GROUP) ya da None.
    """

    key: str
    text: str
    kind: str = 'float'
    group: Optional[str] = None


FORMS = {
    'straight': [
        Field('d_left', 'Sol tekerlek gittigi mesafe |A_sol B_sol| '
              '(m; hep pozitif, geri kosuda da)'),
        Field('d_right', 'Sag tekerlek gittigi mesafe |A_sag B_sag| '
              '(m; hep pozitif, geri kosuda da)'),
        Field('heading_deg', 'Bitis yonu (derece; + = sola donuk, baslangic cizgilerine gore)'
              + HINT, group=POSE_GROUP),
        Field('lateral_m', 'Yanal sapma: bitis orta noktasinin baslangic x cizgisine uzakligi '
              '(m; + = sol)' + HINT, group=POSE_GROUP),
        Field('note', 'Not (kayma, ses, sarsinti...)', 'text'),
    ],
    'spin': [
        Field('full_turns', 'Sayilan TAM tur sayisi (donus yonunde; en yakin tam tura yuvarla)',
              'int'),
        Field('residual_deg', 'Tam turlardan sonra kalan aci (derece; donus yonunde +, '
              'tam turun gerisinde kaldiysa -)' + HINT, group=POSE_GROUP),
        Field('center_shift_m', 'Donus merkezinin kaymasi: bitis orta noktasi ile baslangic orta '
              'noktasi arasi (m)' + HINT, group=POSE_GROUP),
        Field('note', 'Not (kayma, ses, sarsinti...)', 'text'),
    ],
    'square': [
        Field('x_m', 'Bitis konumu: baslangic yonunde ileri x (m; + = ileri; baslangic x '
              'cizgisi boyunca)' + HINT, group=POSE_GROUP),
        Field('y_m', 'Bitis konumu: sola y (m; + = sol; baslangic x cizgisine dik)',
              group=POSE_GROUP),
        Field('heading_deg', 'Bitis yonu (derece; + = sola donuk, baslangic cizgilerine gore)',
              group=POSE_GROUP),
        Field('note', 'Not', 'text'),
    ],
    'circle': [
        Field('x_m', 'Bitis konumu: baslangic yonunde ileri x (m; + = ileri; baslangic x '
              'cizgisi boyunca)' + HINT, group=POSE_GROUP),
        Field('y_m', 'Bitis konumu: sola y (m; + = sol; baslangic x cizgisine dik)',
              group=POSE_GROUP),
        Field('heading_deg', 'Bitis yonu (derece; + = sola donuk, baslangic cizgilerine gore)',
              group=POSE_GROUP),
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

INTRO = ('Fiziksel olcumleri gir (bos birakmak = olcmedim; sayida virgul kullanabilirsin).\n'
         'Referans YERDEKI baslangic cizgileridir, arac degil. Farki program hesaplar; sen '
         'yalnizca aracin bitiste yerde nerede durdugunu olc.')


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


def _ask_float(text: str, input_fn: Callable[[str], str],
               print_fn: Callable[[str], None]) -> Optional[float]:
    """Tek bir sayiyi sorar; anlasilmazsa yeniden sorar, bos cevap None verir."""
    while True:
        try:
            value = parse_value(input_fn(f'    {text}: '), 'float')
        except ValueError:
            print_fn("    Anlasilmadi, sayi gir ya da Enter'a bas.")
            continue
        return None if value is None else float(value)


def ask_required(text: str, input_fn: Callable[[str], str],
                 print_fn: Callable[[str], None]) -> float:
    """Zorunlu bir sayiyi, bos birakilirsa yeniden sorarak alir."""
    while True:
        value = _ask_float(text, input_fn, print_fn)
        if value is not None:
            return value
        print_fn('    Bu deger hesap icin gerekli; sayi gir.')


def _wheel_x(answers: Answers, key: str, y_m: float, start_y_m: float,
             print_fn: Callable[[str], None]) -> Optional[float]:
    """Onceden girilen tekerlek mesafesinden x buyuklugunu turetir; yoksa None."""
    distance = answers.get(key)
    if not isinstance(distance, (int, float)):
        return None
    x_m = marks.x_from_wheel_distance(float(distance), y_m, start_y_m)
    if x_m is None:
        print_fn(f'    UYARI: {key} ({distance} m), y farkindan kisa; x dogrudan sorulacak.')
    return x_m


def _ask_marks_xy(form: str, answers: Answers, track_m: float, direction: str,
                  input_fn: Callable[[str], str],
                  print_fn: Callable[[str], None]) -> Tuple[marks.Point, marks.Point]:
    """B_sol ve B_sag koordinatlarini sorar; duz formda x'i mesafelerden turetir."""
    use_distances = form == 'straight'
    sign = -1.0 if direction == 'backward' else 1.0
    points = []
    sides = (('sol', 'd_left', track_m / 2.0), ('sag', 'd_right', -track_m / 2.0))
    ask_y = 'y (m; baslangic x cizgisinden sola +, saga -)'
    ask_x = 'x (m; baslangic x cizgisi boyunca, one +, geriye -)'
    for side, key, start_y in sides:
        x_m: Optional[float] = None
        if use_distances and isinstance(answers.get(key), (int, float)):
            y_m = ask_required(f'B_{side} {ask_y}', input_fn, print_fn)
            x_m = _wheel_x(answers, key, y_m, start_y, print_fn)
            if x_m is not None:
                x_m *= sign
                print_fn(f"    B_{side} x = {x_m:+.3f} m ({key} ve y'den hesaplandi)")
        else:
            x_m = ask_required(f'B_{side} {ask_x}', input_fn, print_fn)
            y_m = ask_required(f'B_{side} {ask_y}', input_fn, print_fn)
        if x_m is None:
            x_m = ask_required(f'B_{side} {ask_x}', input_fn, print_fn)
        points.append((x_m, y_m))
    return points[0], points[1]


def _ask_spin_direction(meta: Optional[dict], input_fn: Callable[[str], str],
                        print_fn: Callable[[str], None]) -> str:
    """Donus yonunu meta'dan alir; yoksa operatora sorar."""
    direction = (meta or {}).get('direction')
    if direction in ('ccw', 'cw'):
        return direction
    while True:
        raw = input_fn('    Donus yonu (s = sola/CCW, g = saga/CW): ').strip().lower()
        if raw in ('s', 'g'):
            return 'ccw' if raw == 's' else 'cw'
        print_fn('    s ya da g yaz.')


def _pose_values(form: str, pose: marks.MarkPose, direction: str) -> Dict[str, float]:
    """Hesaplanan pozu formun grup alanlarina (anahtar -> deger) esler."""
    if form == 'straight':
        return {'heading_deg': pose.heading_deg, 'lateral_m': pose.y_m}
    if form == 'spin':
        return {'residual_deg': marks.spin_residual_deg(pose.heading_deg, direction),
                'center_shift_m': pose.center_shift_m}
    return {'x_m': pose.x_m, 'y_m': pose.y_m, 'heading_deg': pose.heading_deg}


def _ask_marks(form: str, answers: Answers, meta: Optional[dict],
               input_fn: Callable[[str], str],
               print_fn: Callable[[str], None]) -> Optional[Dict[str, float]]:
    """Isaret koordinatlarini sorar ve formun grup alanlarini hesaplar.

    Args:
        form: FORMS anahtari.
        answers: Su ana kadarki cevaplar (duz formda d_left ve d_right buradan okunur).
        meta: Kosu bilgisi (donus ve kosu yonu icin) ya da None.
        input_fn: Girdi okuyucu.
        print_fn: Cikti yazici.

    Returns:
        Grup alanlarinin degerleri ve 'mark_*' kayit alanlari; |A_sol A_sag| girilmediyse None.
    """
    print_fn("  Isaretlerden hesaplanacak. Baslangic cizgileri: y ekseni = A_sol ile A_sag'i "
             'birlestiren cizgi (sola +); x ekseni = orta noktadan gonye ile cizilen dik (one +).')
    track_m = _ask_float('Baslangicta |A_sol A_sag| (m; isaretler arasi, dis yuz mesafesi)',
                         input_fn, print_fn)
    if track_m is None:
        print_fn('  |A_sol A_sag| girilmedi; hesaplanamadi, alanlari tek tek gir.')
        return None
    direction = (meta or {}).get('direction', 'forward')
    left_xy, right_xy = _ask_marks_xy(form, answers, track_m, direction, input_fn, print_fn)
    try:
        pose = marks.pose_from_marks(track_m, left_xy, right_xy)
    except ValueError:
        print_fn('  B_sol ve B_sag ayni nokta; hesaplanamadi, alanlari tek tek gir.')
        return None
    for line in marks.describe(track_m, left_xy, right_xy, pose):
        print_fn('  ' + line)
    spin_direction = _ask_spin_direction(meta, input_fn, print_fn) if form == 'spin' else direction
    values = _pose_values(form, pose, spin_direction)
    if form == 'spin':
        print_fn(f'  Kalan aci ({"sola" if spin_direction == "ccw" else "saga"} donus yonunde): '
                 f'{values["residual_deg"]:+.2f} derece. Tam turu en yakin tam tura gore saydin '
                 'mi? Arac turun gerisindeyse bu deger eksi cikar, normaldir.')
    values.update({'mark_track_m': track_m, 'mark_left_x_m': left_xy[0],
                   'mark_left_y_m': left_xy[1], 'mark_right_x_m': right_xy[0],
                   'mark_right_y_m': right_xy[1]})
    return values


def ask_form(form: str, input_fn: Callable[[str], str] = input,
             print_fn: Callable[[str], None] = print,
             meta: Optional[dict] = None) -> Answers:
    """Formun her alanini sorar; Enter alani bos birakir (olcmedim).

    Konum/aci alanlarinda `?` yazilirsa isaret koordinatlari sorulur ve o gruptaki kalan
    alanlar birlikte hesaplanir (aci olcer gerekmez).

    Args:
        form: FORMS anahtari.
        input_fn: Girdi okuyucu (testlerde degistirilir).
        print_fn: Cikti yazici (testlerde degistirilir).
        meta: Kosu bilgisi (yon); yalnizca `?` hesabinda kullanilir.

    Returns:
        Alan anahtarindan degere sozluk; `?` kullanildiysa ek olarak 'mark_*' alanlari.
    """
    answers: Answers = {}
    computed: Dict[str, float] = {}
    print_fn(INTRO)
    fields: List[Field] = FORMS[form]
    for f in fields:
        if f.key in computed:
            answers[f.key] = computed[f.key]
            print_fn(f'  {f.key} = {computed[f.key]:+.3f} (isaretlerden hesaplandi)')
            continue
        while True:
            raw = input_fn(f'  {f.text}: ')
            if f.group and raw.strip() == HELP_KEY:
                computed = _ask_marks(form, answers, meta, input_fn, print_fn) or {}
                if f.key in computed:
                    answers[f.key] = computed[f.key]
                    print_fn(f'  {f.key} = {computed[f.key]:+.3f} (isaretlerden hesaplandi)')
                    break
                continue
            try:
                answers[f.key] = parse_value(raw, f.kind)
                break
            except ValueError:
                print_fn("  Anlasilmadi, sayi gir ya da Enter'a bas.")
    answers.update({k: v for k, v in computed.items() if k.startswith('mark_')})
    return answers


def _ask_pen_distance_m(name: str, input_fn: Callable[[str], str],
                        print_fn: Callable[[str], None]) -> float:
    """Kalem mesafesini cm olarak sorar, pozitif olana kadar yineler ve metreye cevirir."""
    while True:
        distance_cm = ask_required(f'{name} mesafe (cm; lidardan kaleme)', input_fn, print_fn)
        if distance_cm > 0.0:
            return distance_cm / 100.0
        print_fn('    Mesafe sifirdan buyuk olmali.')


def ask_pen_pair(title: str, mount: pens.LidarMount, input_fn: Callable[[str], str] = input,
                 print_fn: Callable[[str], None] = print) -> pens.PenPair:
    """K1 ve K2 kalemlerinin lidar okumalarini sorar ve base_link konumlarini gosterir.

    Args:
        title: Okumanin ne zaman alindigini anlatan baslik.
        mount: Lidarin base_link'e gore konumu.
        input_fn: Girdi okuyucu.
        print_fn: Cikti yazici.

    Returns:
        (K1, K2) okumalari; mesafe [m], aci (-180, 180] [derece].
    """
    print_fn(title)
    readings = []
    for name in ('K1', 'K2'):
        distance_m = _ask_pen_distance_m(name, input_fn, print_fn)
        bearing = pens.normalize_bearing_deg(
            ask_required(f'{name} {BEARING_TEXT}', input_fn, print_fn))
        readings.append((distance_m, bearing))
    pair = (readings[0], readings[1])
    for line in pens.describe_reading(pair, mount):
        print_fn(line)
    return pair


def _ask_consistent_end(start: pens.PenPair, mount: pens.LidarMount,
                        input_fn: Callable[[str], str],
                        print_fn: Callable[[str], None]) -> Tuple[pens.PenPair, pens.PenPose]:
    """Bitis okumasini sorar; tutarsizsa operator isterse yeniden sordurur."""
    while True:
        end = ask_pen_pair('  Bitis okumasi (kalemlere dokunma; K1, K2 baslangictaki kalemler):',
                           mount, input_fn, print_fn)
        try:
            pose = pens.pose_from_pens(start, end, mount)
        except ValueError:
            print_fn('  K1 ve K2 ayni noktada gorunuyor; okumalari yeniden gir.')
            continue
        for line in pens.describe_pose(pose):
            print_fn('  ' + line)
        if pose.is_consistent:
            return end, pose
        again = input_fn('  Okumalari yeniden gir? (bos = evet, h = hayir, boyle kaydet): ')
        if again.strip().lower().startswith('h'):
            return end, pose


def ask_pens(start: pens.PenPair, mount: pens.LidarMount,
             input_fn: Callable[[str], str] = input,
             print_fn: Callable[[str], None] = print) -> Answers:
    """Kosu bitisinde kalem okumalarini sorar ve bitis pozunu hesaplar (T5).

    Args:
        start: Bu kosunun baslangicindaki K1, K2 okumalari.
        mount: Lidarin base_link'e gore konumu.
        input_fn: Girdi okuyucu.
        print_fn: Cikti yazici.

    Returns:
        Kapanis formunun alanlari (x_m, y_m, heading_deg, note) ve kayit icin okumalar.
    """
    end, pose = _ask_consistent_end(start, mount, input_fn, print_fn)
    answers: Answers = {'x_m': pose.x_m, 'y_m': pose.y_m, 'heading_deg': pose.heading_deg,
                        'pen_spacing_m': pose.spacing_m,
                        'pen_spacing_mismatch_m': pose.spacing_mismatch_m}
    answers['note'] = parse_value(input_fn('  Not (kayma, ses, sarsinti...): '), 'text')
    answers.update(pen_record(start, end, mount))
    return answers


def pen_record(start: pens.PenPair, end: pens.PenPair, mount: pens.LidarMount) -> dict:
    """Okumalari ve lidar montajini JSON kaydina yazilacak bicime cevirir."""
    return {'pens_start': [list(r) for r in start], 'pens_end': [list(r) for r in end],
            'lidar_mount': {'x_m': mount.x_m, 'y_m': mount.y_m, 'yaw_rad': mount.yaw_rad}}
