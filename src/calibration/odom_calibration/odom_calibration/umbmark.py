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

"""UMBmark: CW ve CCW kare yolu hata kumelerinden iz genisligi ve yaricap orani (saf mantik).

Yontem: kare, odometriyle kapali cevrim surulur (her kenar ve kose odometriye gore tam hedefte
biter). Gercek robot farkli geometridedir, bu yuzden gercek yol kapanmaz. Burada bu kare,
bilinen bir 'gercek' geometri icin benzetilir ve olculen (odom - gercek) hata kumelerine en iyi
uyan iki bilinmeyen bulunur: iz genisligi olcegi (Tip A) ve sol/sag yaricap farki (Tip B).
Isaret kurallari kapali formuller yerine benzetimin kendisinden gelir ve testle kanitlanir.

Varsayimlar: ortalama yaricap olcegi 1'dir (once T3 islenmeli); kenar ve kose odometriyle tam
hedefte biter (gercekte programin erken frenlemesi birkac cm gurultu ekler).
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

from .calib_math import wrap_angle

Pose = Tuple[float, float, float]

SIGMA_POSITION = 0.02
"""Konum olcum belirsizligi [m]; uyum agirliklari icin."""

SIGMA_YAW = 0.03
"""Yon olcum belirsizligi [rad] (yaklasik 2 derece); uyum agirliklari icin."""

MAX_TRUSTED_RESIDUAL = 0.05
"""Bundan buyuk uyum kalintisinda [m] oneri uyari ile verilir."""


def _arc(pose: Pose, ds: float, dth: float) -> Pose:
    """Sabit egrilikli bir yay boyunca poz ilerletir (surucunun yay modeli)."""
    x, y, th = pose
    if abs(dth) > 1e-9:
        r = ds / dth
        x += r * (math.sin(th + dth) - math.sin(th))
        y -= r * (math.cos(th + dth) - math.cos(th))
    else:
        x += ds * math.cos(th + dth / 2.0)
        y += ds * math.sin(th + dth / 2.0)
    return x, y, th + dth


def simulate_square(direction: str, side: float, nominal_track: float, true_track: float,
                    ratio_left: float, ratio_right: float, laps: int = 1) -> Pose:
    """Odometriyle kapali cevrim surulen karenin GERCEK bitis pozunu hesaplar.

    Args:
        direction: 'ccw' (sola) ya da 'cw' (saga).
        side: Kare kenari [m] (odometriye gore).
        nominal_track: Odometrinin kullandigi iz genisligi [m].
        true_track: Gercek iz genisligi [m].
        ratio_left: Gercek / nominal sol yaricap.
        ratio_right: Gercek / nominal sag yaricap.
        laps: Tur sayisi.

    Returns:
        Gercek bitis pozu (x, y, yaw); baslangic cercevesinde, yaw sarilmamis.
    """
    sign = 1.0 if direction == 'ccw' else -1.0
    # Odometri 90 derece donusunu her tekerlekten pi/4 * nominal iz kadar yolla gorur.
    corner = math.pi / 4.0 * nominal_track
    pose: Pose = (0.0, 0.0, 0.0)
    for _ in range(4 * laps):
        # Kenar: odometriye gore iki tekerlek de `side` kadar gider.
        pose = _arc(pose, side * (ratio_left + ratio_right) / 2.0,
                    side * (ratio_right - ratio_left) / true_track)
        # Kose: yerinde donus, tekerlekler zit yonde `corner` kadar.
        dl, dr = -sign * corner * ratio_left, sign * corner * ratio_right
        pose = _arc(pose, (dl + dr) / 2.0, (dr - dl) / true_track)
    return pose


def odom_minus_real(direction: str, side: float, nominal_track: float, true_track: float,
                    ratio_left: float, ratio_right: float, laps: int = 1) -> Pose:
    """Programin kaydettigi hatayi (odom - olculen) benzetimle uretir.

    Odometri kendini baslangicta (0, 0, 0) sanir; bu yuzden hata gercek pozun eksisidir.

    Returns:
        (dx, dy, dyaw) baslangic cercevesinde; dyaw sarili [rad].
    """
    x, y, yaw = simulate_square(direction, side, nominal_track, true_track, ratio_left,
                                ratio_right, laps)
    return -x, -y, wrap_angle(-yaw)


@dataclass
class Cluster:
    """Bir yondeki kosularin hata kumesi (odom - olculen ortalamalari).

    Attributes:
        n: Kosu sayisi.
        dx: Ortalama x hatasi [m].
        dy: Ortalama y hatasi [m].
        dyaw: Ortalama yon hatasi [rad]; yon olculmediyse None.
        spread: Kosularin kume merkezine ortalama uzakligi [m] (rastgele hata gostergesi).
    """

    n: int
    dx: float
    dy: float
    dyaw: Optional[float]
    spread: float

    @property
    def distance(self) -> float:
        """Kume merkezinin baslangica uzakligi [m] (sistematik hata buyuklugu)."""
        return math.hypot(self.dx, self.dy)


def make_cluster(errors: Sequence[dict]) -> Cluster:
    """Kosu hatalarindan (dx_m, dy_m, dyaw_rad) kume merkezini hesaplar.

    Args:
        errors: calibration.suggest 'pose_error' sozlukleri.

    Returns:
        Kume; dx ve dy'si olmayan kosular dahil edilmez.

    Raises:
        ValueError: Konum hatasi olan kosu yoksa.
    """
    pts = [(e['dx_m'], e['dy_m']) for e in errors
           if e.get('dx_m') is not None and e.get('dy_m') is not None]
    if not pts:
        raise ValueError('no run with a measured final position')
    mx = sum(p[0] for p in pts) / len(pts)
    my = sum(p[1] for p in pts) / len(pts)
    yaws = [e['dyaw_rad'] for e in errors if e.get('dyaw_rad') is not None]
    mean_yaw = None
    if yaws:
        # Aci ortalamasi dairesel olmali: +179 ve -179 derece 0 degil 180'e yakindir.
        mean_yaw = math.atan2(sum(math.sin(a) for a in yaws), sum(math.cos(a) for a in yaws))
    spread = sum(math.hypot(p[0] - mx, p[1] - my) for p in pts) / len(pts)
    return Cluster(len(pts), mx, my, mean_yaw, spread)


@dataclass
class UmbmarkResult:
    """UMBmark uyumunun sonucu.

    Attributes:
        track_width_m: Onerilen iz genisligi [m].
        radius_left_m: Onerilen sol yaricap [m].
        radius_right_m: Onerilen sag yaricap [m].
        radius_ratio: Sag / sol yaricap orani.
        e_max_syst_m: Iki kumenin merkezinden buyugunun baslangica uzakligi [m].
        cw: Saat yonu kumesi.
        ccw: Saat yonunun tersi kumesi.
        residual_m: Uyum sonrasi kume merkezi konum kalintisi (kok ortalama kare) [m].
        iterations: Gauss-Newton adim sayisi.
        converged: Uyum adim sinirina takilmadan yakinsadi mi.
    """

    track_width_m: float
    radius_left_m: float
    radius_right_m: float
    radius_ratio: float
    e_max_syst_m: float
    cw: Cluster
    ccw: Cluster
    residual_m: float
    iterations: int
    converged: bool = True


def _residuals(p: Sequence[float], clusters: dict, side: float, nominal_track: float,
               laps: int) -> List[float]:
    """Parametreler p = (iz olcegi, yaricap farki e) icin agirlikli uyum kalintilari."""
    scale, e = p
    out: List[float] = []
    for direction, cluster in clusters.items():
        dx, dy, dyaw = odom_minus_real(direction, side, nominal_track, nominal_track * scale,
                                       1.0 - e, 1.0 + e, laps)
        out += [(dx - cluster.dx) / SIGMA_POSITION, (dy - cluster.dy) / SIGMA_POSITION]
        if cluster.dyaw is not None:
            out.append(wrap_angle(dyaw - cluster.dyaw) / SIGMA_YAW)
    return out


def _gauss_newton(clusters: dict, side: float, nominal_track: float,
                  laps: int) -> Tuple[List[float], int, bool]:
    """Iki bilinmeyen icin sonlu farkli Gauss-Newton.

    Returns:
        (parametreler, adim sayisi, yakinsadi mi).
    """
    p = [1.0, 0.0]
    step = 1e-6
    for iteration in range(1, 101):
        base = _residuals(p, clusters, side, nominal_track, laps)
        cols = []
        for k in range(2):
            q = list(p)
            q[k] += step
            cols.append([(a - b) / step for a, b in
                         zip(_residuals(q, clusters, side, nominal_track, laps), base)])
        damp = 1e-9
        a11 = sum(v * v for v in cols[0]) + damp
        a22 = sum(v * v for v in cols[1]) + damp
        a12 = sum(u * v for u, v in zip(cols[0], cols[1]))
        g1 = sum(u * r for u, r in zip(cols[0], base))
        g2 = sum(u * r for u, r in zip(cols[1], base))
        det = a11 * a22 - a12 * a12
        if abs(det) < 1e-18:
            return p, iteration, False
        d1 = -(a22 * g1 - a12 * g2) / det
        d2 = -(a11 * g2 - a12 * g1) / det
        p[0] = max(0.2, min(5.0, p[0] + d1))
        p[1] = max(-0.5, min(0.5, p[1] + d2))
        if max(abs(d1), abs(d2)) < 1e-9:
            return p, iteration, True
    return p, 100, False


def fit_umbmark(cw_errors: Sequence[dict], ccw_errors: Sequence[dict], side: float,
                nominal_radius: float, nominal_track: float, laps: int = 1) -> UmbmarkResult:
    """CW ve CCW hata kumelerine en iyi uyan iz genisligi ve yaricap oranini bulur.

    Args:
        cw_errors: Saat yonu kosularinin 'pose_error' sozlukleri.
        ccw_errors: Saat yonunun tersi kosularinin 'pose_error' sozlukleri.
        side: Kare kenari [m].
        nominal_radius: Odometrinin kullandigi tekerlek yaricapi [m].
        nominal_track: Odometrinin kullandigi iz genisligi [m].
        laps: Kosudaki tur sayisi.

    Returns:
        Uyum sonucu; yaricaplar nominal yaricaptan (1 -/+ e) ile turetilir.

    Raises:
        ValueError: Iki yonden biri icin de olcum yoksa.
    """
    if not cw_errors or not ccw_errors:
        raise ValueError('UMBmark needs both clockwise and counter-clockwise runs')
    clusters = {'cw': make_cluster(cw_errors), 'ccw': make_cluster(ccw_errors)}
    (scale, e), iterations, converged = _gauss_newton(clusters, side, nominal_track, laps)
    final = _residuals((scale, e), clusters, side, nominal_track, laps)
    position = [v * SIGMA_POSITION for i, v in enumerate(final) if _is_position_row(i, clusters)]
    rms = math.sqrt(sum(v * v for v in position) / len(position))
    return UmbmarkResult(
        track_width_m=nominal_track * scale,
        radius_left_m=nominal_radius * (1.0 - e),
        radius_right_m=nominal_radius * (1.0 + e),
        radius_ratio=(1.0 + e) / (1.0 - e),
        e_max_syst_m=max(c.distance for c in clusters.values()),
        cw=clusters['cw'], ccw=clusters['ccw'], residual_m=rms, iterations=iterations,
        converged=converged)


def _is_position_row(index: int, clusters: dict) -> bool:
    """Kalinti vektorunun `index`. satirinin bir konum (yon degil) satiri oldugunu soyler."""
    pos = 0
    for cluster in clusters.values():
        width = 3 if cluster.dyaw is not None else 2
        if index < pos + width:
            return index - pos < 2
        pos += width
    return False


def format_result(res: UmbmarkResult, nominal_radius: float, nominal_track: float) -> List[str]:
    """Sonucu operatore gosterilecek satirlar olarak bicimler.

    Args:
        res: Uyum sonucu.
        nominal_radius: Odometrinin kullandigi yaricap [m].
        nominal_track: Odometrinin kullandigi iz genisligi [m].

    Returns:
        Metin satirlari.
    """
    def line(name: str, c: Cluster) -> str:
        yaw = '-' if c.dyaw is None else f'{math.degrees(c.dyaw):+.2f} derece'
        return (f'  {name}: n={c.n} merkez dx={c.dx:+.3f} dy={c.dy:+.3f} m '
                f'(|e|={c.distance:.3f} m, yayilim {c.spread:.3f} m) dyaw={yaw}')

    warnings = []
    if not res.converged:
        warnings.append('DIKKAT: uyum yakinsamadi; oneriye GUVENMEYIN, olcumleri kontrol edin.')
    elif res.residual_m > MAX_TRUSTED_RESIDUAL:
        warnings.append(f'DIKKAT: model olcumlere {res.residual_m * 100:.0f} cm kalintiyla uyuyor '
                        '(iki bilinmeyenle aciklanamayan hata var: kayma, olcum hatasi?).')
    return warnings + [
        'UMBmark (odom - olculen, baslangic cercevesinde):',
        line('CW ', res.cw), line('CCW', res.ccw),
        f'  E_max,syst = {res.e_max_syst_m:.3f} m  (iki kume merkezinin buyugu; kucuk olmali)',
        'Oneri (otomatik uygulanmaz):',
        f'  track_width : {nominal_track:.4f} -> {res.track_width_m:.4f} m',
        f'  r_sol       : {nominal_radius:.5f} -> {res.radius_left_m:.5f} m',
        f'  r_sag       : {nominal_radius:.5f} -> {res.radius_right_m:.5f} m '
        f'(sag/sol = {res.radius_ratio:.4f})',
        f'  uyum kalintisi: {res.residual_m * 100:.1f} cm, {res.iterations} adim',
        "Not: ortalama yaricap olcegi 1 varsayilir; T3'u isleyip sonra kareyi surun.",
    ]
