"""Interactive entry of the physical measurements (operator-facing text is Turkish)."""

from dataclasses import dataclass


@dataclass
class Field:
    key: str
    text: str
    kind: str = "float"      # float | int | text


FORMS = {
    "straight": [
        Field("d_left", "Sol tekerlek gittiği mesafe |A_sol B_sol| (m)"),
        Field("d_right", "Sağ tekerlek gittiği mesafe |A_sağ B_sağ| (m)"),
        Field("heading_deg", "Bitiş yönü (°; + = saat yönünün tersi, başlangıca göre)"),
        Field("lateral_m", "Yanal sapma (m; + = sola)"),
        Field("note", "Not (kayma, ses, sarsıntı...)", "text"),
    ],
    "spin": [
        Field("full_turns", "Sayılan TAM tur sayısı (dönüş yönünde)", "int"),
        Field("residual_deg", "Tam turlardan sonra kalan açı (°, dönüş yönünde, 0-360)"),
        Field("center_shift_m", "Dönüş merkezinin kayması: bitiş - başlangıç noktası arası (m)"),
        Field("note", "Not (kayma, ses, sarsıntı...)", "text"),
    ],
    "square": [
        Field("x_m", "Bitiş konumu: başlangıç yönünde ileri x (m; + = ileri)"),
        Field("y_m", "Bitiş konumu: sola y (m; + = sol)"),
        Field("heading_deg", "Bitiş yönü (°; + = saat yönünün tersi, başlangıca göre)"),
        Field("note", "Not", "text"),
    ],
    "circle": [
        Field("x_m", "Bitiş konumu: başlangıç yönünde ileri x (m; + = ileri)"),
        Field("y_m", "Bitiş konumu: sola y (m; + = sol)"),
        Field("heading_deg", "Bitiş yönü (°; + = saat yönünün tersi, başlangıca göre)"),
        Field("diameter_m", "Dairenin gerçek çapı (m; işaretlediysen)"),
        Field("note", "Not", "text"),
    ],
    "stop": [
        Field("stop_distance_cm", "Durma mesafesi (cm; komut/e-stop anından duruşa)"),
        Field("stop_time_s", "Durma süresi (s; videodan)"),
        Field("jolt", "Sarsıntı (yok / hafif / sert)", "text"),
        Field("note", "Not (bayraklar, davranış)", "text"),
    ],
    "none": [
        Field("note", "Not", "text"),
    ],
}


def parse_value(raw, kind):
    """Parse one answer; '' -> None; accepts a decimal comma. Raises ValueError when invalid."""
    raw = raw.strip()
    if raw == "":
        return None
    if kind == "text":
        return raw
    raw = raw.replace(",", ".")
    return int(raw) if kind == "int" else float(raw)


def ask_form(form, input_fn=input, print_fn=print):
    """Ask every field of `form`; Enter leaves a field empty (not measured). Returns a dict."""
    answers = {}
    print_fn("Fiziksel ölçümleri gir (boş bırakmak = ölçmedim; sayıda virgül kullanabilirsin):")
    for f in FORMS[form]:
        while True:
            try:
                answers[f.key] = parse_value(input_fn(f"  {f.text}: "), f.kind)
                break
            except ValueError:
                print_fn("  Anlaşılmadı, sayı gir ya da Enter'a bas.")
    return answers
