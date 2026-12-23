#!/usr/bin/env python3
"""tools/phrases.yaml cumlelerinden erkek ve kadin konusma dosyalari uretir.

Modeller (ilk calistirmada iner; lisanslar: media/LISANS.txt)
  erkek: Supertonic 3 (OpenRAIL-M, ~400 MB)
  kadin: seslen-tts "zeynep", neseli ton (CC BY-SA 4.0, ~330 MB)

Kurulum (bir kez):
  python3 -m venv ~/tts-venv
  ~/tts-venv/bin/pip install supertonic seslen-tts==0.3.16 soundfile numpy pyyaml 'setuptools<81'
Kullanim:
  ~/tts-venv/bin/python -I tools/make_voices.py --out media/files/ses \
      --addresses ~/agv_ws/maps/nav/zemin/addresses.yaml
Robot yazilimi calisirken: basina "nice -n 19" ekleyin (varsayilan 2 is parcacigi).
"""

import argparse
import pathlib
import re

import numpy as np
import soundfile
import yaml

# ses klasoru -> (model, modeldeki ses, seslen icin okuma tonu)
VOICES = {'erkek': ('supertonic', 'M1', None), 'kadin': ('seslen', 'zeynep', 'neseli')}

PEAK = 0.89             # yaklasik -1 dBFS
TARGET_RMS = 0.13       # tablet hoparloru icin yeterince yuksek ortak seviye

ONES = ['', 'bir', 'iki', 'üç', 'dört', 'beş', 'altı', 'yedi', 'sekiz', 'dokuz']
TENS = ['', 'on', 'yirmi', 'otuz', 'kırk', 'elli', 'altmış', 'yetmiş', 'seksen', 'doksan']


def number_to_turkish(n):
    """0-9999 arasi sayiyi Turkce yaziya cevirir; daha buyukleri rakam rakam okur."""
    if n > 9999:
        return ' '.join(number_to_turkish(int(d)) for d in str(n))
    if n == 0:
        return 'sıfır'
    words = []
    thousands, rest = divmod(n, 1000)
    hundreds, rest = divmod(rest, 100)
    if thousands:
        words += ([ONES[thousands]] if thousands > 1 else []) + ['bin']
    if hundreds:
        words += ([ONES[hundreds]] if hundreds > 1 else []) + ['yüz']
    words += [TENS[rest // 10], ONES[rest % 10]]
    return ' '.join(w for w in words if w)


ORDINAL_ONES = ['', 'birinci', 'ikinci', 'üçüncü', 'dördüncü', 'beşinci', 'altıncı', 'yedinci',
                'sekizinci', 'dokuzuncu']
ORDINAL_TENS = ['', 'onuncu', 'yirminci', 'otuzuncu', 'kırkıncı', 'ellinci', 'altmışıncı',
                'yetmişinci', 'sekseninci', 'doksanıncı']


def ordinal_to_turkish(n: int) -> str:
    """0-999 arasi sayiyi Turkce sira sayisina cevirir (3 -> ucuncu, 101 -> yuz birinci)."""
    if n == 0:
        return 'sıfırıncı'
    hundreds, rest = divmod(n, 100)
    tens, ones = divmod(rest, 10)
    words = []
    if hundreds:
        words += ([ONES[hundreds]] if hundreds > 1 else []) + ['yüz']
    if ones:
        words += [TENS[tens]] if tens else []
        words.append(ORDINAL_ONES[ones])
    elif tens:
        words.append(ORDINAL_TENS[tens])
    else:
        words[-1] += 'üncü'
    return ' '.join(w for w in words if w)


def floor_key(floor: str) -> str:
    """Kat adini dosya anahtarina cevirir (-1 -> m1); src/media/catalog.js floorFileKey ile ayni."""
    text = str(floor).strip().lower()
    return 'm' + text[1:] if text.startswith('-') else text


def floor_phrase(floor: str, names: dict) -> str:
    """Kat icin "...kata" biciminde okunus verir; floor_names istisnasi once gelir."""
    if str(floor) in names:
        return str(names[str(floor)])
    number = int(floor)
    return (f'eksi {ordinal_to_turkish(-number)} kata' if number < 0
            else f'{ordinal_to_turkish(number)} kata')


def spoken(text):
    return re.sub(r'\d+', lambda m: number_to_turkish(int(m.group())), text)


def finish(x, rate):
    """Bas/son sessizligi kirpar, ses seviyesini esitler, tiklamayi onleyen yumusatma ekler."""
    loud = np.flatnonzero(np.abs(x) > 0.01 * np.abs(x).max())
    pad = int(0.06 * rate)
    x = x[max(0, loud[0] - pad):loud[-1] + pad * 2]
    active = x[np.abs(x) > 0.05 * np.abs(x).max()]
    x = x * (TARGET_RMS / np.sqrt(np.mean(active ** 2)))
    # Yumusak sinirlayici: tepe degerler kirpilmadan PEAK altinda kalir.
    knee = 0.7 * PEAK
    over = np.abs(x) > knee
    x[over] = np.sign(x[over]) * (knee + (PEAK - knee) * np.tanh((np.abs(x[over]) - knee) / (PEAK - knee)))
    fade = np.linspace(0, 1, int(0.01 * rate))
    x[:fade.size] *= fade
    x[-fade.size:] *= fade[::-1]
    return x


def collect_floors(doc: dict) -> dict:
    """per_floor cumlelerinden {kat/<grup>/<anahtar>: metin} uretir; kat listesi phrases.yaml'dadir."""
    names = doc.get('floor_names') or {}
    texts = {}
    for floor in doc.get('floors') or []:
        for group, template in (doc.get('per_floor') or {}).items():
            texts[f'{group}/{floor_key(floor)}'] = template.replace(
                '{kat}', floor_phrase(floor, names))
    return texts


def collect(phrases_file, addresses_file):
    """{goreli dosya adi: okunacak metin} sozlugu."""
    doc = yaml.safe_load(phrases_file.read_text(encoding='utf-8'))
    texts = dict(doc.get('phrases') or {})
    texts.update(collect_floors(doc))
    if addresses_file:
        for point in yaml.safe_load(addresses_file.read_text(encoding='utf-8'))['addresses']:
            if not re.fullmatch(r'[a-z0-9][a-z0-9_]{0,47}', str(point['id'])):
                raise SystemExit(f"gecersiz adres kimligi: {point['id']}")
            for group, template in (doc.get('per_destination') or {}).items():
                texts[f"{group}/{point['id']}"] = template.replace('{ad}', str(point.get('name', point['id'])))
    return {key: spoken(text) for key, text in texts.items()}


def load_engines(names, args):
    """{model adi: (metin, ses, ton) -> (dalga, ornekleme hizi)}; yalniz gerekli modeller yuklenir."""
    engines = {}
    if 'supertonic' in names:
        from supertonic import TTS
        tts = TTS(auto_download=True, intra_op_num_threads=args.threads, inter_op_num_threads=1)

        def supertonic(text, preset, _tone):
            wav, _ = tts.synthesize(text, voice_style=tts.get_voice_style(preset), lang='tr',
                                    total_steps=args.steps, speed=args.speed)
            x = np.asarray(wav, dtype=np.float64).reshape(-1)
            return x, tts.sample_rate

        engines['supertonic'] = supertonic
    if 'seslen' in names:
        from seslen_tts import ORAN, Seslen
        model = Seslen(is_parcacigi=args.threads)

        def seslen(text, voice, tone):
            wav = model.tum(text, ses=voice, ton=tone,
                            hiz=None if args.speed == 1.0 else args.speed)
            return np.asarray(wav, dtype=np.float64), ORAN

        engines['seslen'] = seslen
    return engines


def main():
    root = pathlib.Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--out', type=pathlib.Path, required=True, help='cikti: <media>/files/ses')
    parser.add_argument('--phrases', type=pathlib.Path, default=root / 'tools' / 'phrases.yaml')
    parser.add_argument('--addresses', type=pathlib.Path,
                        help='yayinlanmis harita paketinin addresses.yaml dosyasi')
    parser.add_argument('--voices', nargs='+', choices=VOICES, default=list(VOICES))
    parser.add_argument('--steps', type=int, default=16, help='supertonic kalite adimi (yuksek = yavas)')
    parser.add_argument('--speed', type=float, default=1.0)
    parser.add_argument('--threads', type=int, default=2)
    parser.add_argument('--skip-existing', action='store_true',
                        help='var olan dosyalari atla (yarida kalan uretimi surdurur)')
    args = parser.parse_args()

    texts = collect(args.phrases, args.addresses)
    engines = load_engines({VOICES[v][0] for v in args.voices}, args)
    total = len(texts) * len(args.voices)
    done = 0
    for voice in args.voices:
        engine, model_voice, tone = VOICES[voice]
        for key, text in texts.items():
            target = args.out / voice / f'{key}.ogg'
            if args.skip_existing and target.exists():
                done += 1
                continue
            x, rate = engines[engine](text, model_voice, tone)
            x = finish(x, rate)
            target.parent.mkdir(parents=True, exist_ok=True)
            # Once gecici dosya: sunucu yarim yazilmis sesi yayinlamasin (".": katalog atlar).
            temp = target.with_name(f'.{target.name}')
            soundfile.write(temp, x, rate, format='OGG', subtype='VORBIS')
            temp.replace(target)
            done += 1
            print(f'[{done}/{total}] {voice}/{key}  {len(x) / rate:.1f} sn  "{text}"', flush=True)


if __name__ == '__main__':
    main()
