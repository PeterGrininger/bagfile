#!/usr/bin/env python3
"""
Zusatz Exercise 1: Orientierungskorrektur mit einem Winkelhistogramm.

  python3 Scripts/angle_histogram.py                      # 5minSTILL vs. 5min_90d
  python3 Scripts/angle_histogram.py A.csv B.csv --estimate 90

Vorgehen (Folie 5 der Zusatzangabe):
  1. Benachbarte Scanpunkte werden mit einer Linie verbunden. Linien ueber
     Sprungstellen (> --max-gap) liegen auf keiner Wand und werden verworfen.
  2. Die Orientierung jeder Linie (0...180°) wird in ein Histogramm mit 1°-Klassen
     gezaehlt und leicht geglaettet (Gauss, --smooth), weil die Peaks einige Grad
     breit und verrauscht sind.
  3. Die Histogramme beider Scans werden zyklisch gegeneinander verschoben
     (Kreuzkorrelation). Die Verschiebung mit der besten Uebereinstimmung ist die
     Drehung zwischen den Scans. Linien sind nur modulo 180° definiert und die Waende
     des Testfelds stehen rechtwinklig, daher ist das Ergebnis nur modulo 90°
     eindeutig. Es wird der Peak gewaehlt, der der Schaetzung (--estimate, z. B. aus
     der Odometrie) am naechsten liegt -> die Schaetzung wird korrigiert.
  4. Zur Kontrolle wird danach nur noch die Verschiebung bestimmt (ICP, nur
     Translation) und der Restabstand der Punkte ausgegeben.

Eingabe sind die Statistik-CSVs (Spalten angle_deg, mean) aus analyze_scan_bag.py,
also der mittlere Scan je Bag. Dafuer wird kein ROS benoetigt.
Ausgabe: Images/vergleich_5min_winkelhistogramm.png
"""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree

# Repo-Ordnerstruktur: Scripts/ (dieses Skript), Messaufnahmen/, Results/, Images/
REPO = Path(__file__).resolve().parent.parent
RESULTS, IMAGES = REPO / 'Results', REPO / 'Images'
BLUE, ORANGE = '#257de0', '#f47230'


def load_points(csv):
    """Mittlere Distanz je Strahl -> (n, 2) Punkte im Scanner-Frame [m], NaN = ungueltig."""
    d = np.genfromtxt(csv, delimiter=',', names=True, skip_header=1)  # 1. Zeile: '# scans=N'
    th = np.radians(d['angle_deg'])
    return np.c_[d['mean'] * np.cos(th), d['mean'] * np.sin(th)]


def line_orientations(p, max_gap):
    """Orientierung [°, 0...180) der Linien zwischen benachbarten Scanpunkten."""
    d = np.roll(p, -1, axis=0) - p                 # Nachbarpunkt (360° geschlossen)
    length = np.hypot(d[:, 0], d[:, 1])
    ok = np.isfinite(length) & (length <= max_gap)
    return np.degrees(np.arctan2(d[ok, 1], d[ok, 0])) % 180.0


def histogram(phi, smooth):
    """Zaehlt die Orientierungen in 1°-Klassen (0...180°), zyklisch geglaettet."""
    h, _ = np.histogram(phi, bins=180, range=(0, 180))
    h = h.astype(float)
    if smooth > 0:
        k = np.arange(-int(4 * smooth), int(4 * smooth) + 1)
        g = np.exp(-0.5 * (k / smooth) ** 2)
        h = sum(w * np.roll(h, s) for s, w in zip(k, g / g.sum()))
    return h


def best_rotation(h_a, h_b, estimate_deg):
    """Drehung der Szene von A nach B [°]; Peak der Korrelation, der der Schaetzung am naechsten ist."""
    a0, b0 = h_a - h_a.mean(), h_b - h_b.mean()
    corr = np.array([np.dot(np.roll(a0, s), b0) for s in range(180)])  # Verschiebung s in Grad
    # rechtwinklige Waende -> zwei Peaks im Abstand von 90°, den zur Schaetzung passenden nehmen
    cand = [int(np.argmax(corr[:90])), 90 + int(np.argmax(corr[90:]))]
    s = min(cand, key=lambda c: abs((c - estimate_deg + 90) % 180 - 90))
    # Subgrad-Genauigkeit: Parabel durch den Peak und seine Nachbarn
    y0, y1, y2 = corr[(s - 1) % 180], corr[s], corr[(s + 1) % 180]
    den = y0 - 2 * y1 + y2
    rot = s + (0.5 * (y0 - y2) / den if den != 0 else 0.0)
    rot += 180 * np.round((estimate_deg - rot) / 180)   # modulo 180° -> Bereich der Schaetzung
    return rot, corr


def rotate(p, deg):
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    return np.c_[c * p[:, 0] - s * p[:, 1], s * p[:, 0] + c * p[:, 1]]


def fit_translation(src, dst, iterations=30):
    """ICP nur mit Translation: Verschiebung t, sodass src + t auf dst liegt; Rest-RMS [m]."""
    src = src[np.all(np.isfinite(src), 1)]
    tree = cKDTree(dst[np.all(np.isfinite(dst), 1)])
    t = np.zeros(2)
    for _ in range(iterations):
        dist, idx = tree.query(src + t)
        ok = dist < 0.05                        # Ausreisser (verdeckte Bereiche) ignorieren
        t += np.mean(tree.data[idx[ok]] - (src[ok] + t), axis=0)
    dist, _ = tree.query(src + t)
    return t, float(np.sqrt(np.mean(np.minimum(dist, 0.05) ** 2)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv_a', nargs='?', default=str(RESULTS / '5minSTILL_scan_statistics.csv'))
    ap.add_argument('csv_b', nargs='?', default=str(RESULTS / '5min_90d_scan_statistics.csv'))
    ap.add_argument('--labels', nargs=2,
                    default=['Ausgangslage (5minSTILL)', 'um 90° gedreht (5min_90d)'])
    ap.add_argument('--estimate', type=float, default=90.0,
                    help='geschaetzte Drehung der Szene von A nach B [°] (z. B. aus Odometrie)')
    ap.add_argument('--max-gap', type=float, default=0.05,
                    help='max. Abstand benachbarter Punkte fuer eine Linie [m]')
    ap.add_argument('--smooth', type=float, default=2.0,
                    help='Glaettung des Histogramms (Gauss-Sigma in Grad, 0 = aus)')
    ap.add_argument('--out', default=str(IMAGES / 'vergleich_5min_winkelhistogramm.png'))
    args = ap.parse_args()
    la, lb = args.labels

    A, B = load_points(args.csv_a), load_points(args.csv_b)
    phi_a = line_orientations(A, args.max_gap)
    phi_b = line_orientations(B, args.max_gap)
    h_a, h_b = histogram(phi_a, args.smooth), histogram(phi_b, args.smooth)
    rot, corr = best_rotation(h_a, h_b, args.estimate)
    t_est, rms_est = fit_translation(rotate(B, -args.estimate), A)
    t, rms = fit_translation(rotate(B, -rot), A)
    B_back = rotate(B, -rot) + t                 # Scan B im Frame von A

    plt.switch_backend('Agg')
    fig = plt.figure(figsize=(16, 9.5))
    gs = fig.add_gridspec(2, 3, height_ratios=[1, 1.2])
    ax_h = fig.add_subplot(gs[0, :2])
    ax_c = fig.add_subplot(gs[0, 2])
    ax1 = fig.add_subplot(gs[1, 0])
    ax2 = fig.add_subplot(gs[1, 1], sharex=ax1, sharey=ax1)
    ax3 = fig.add_subplot(gs[1, 2], sharex=ax1, sharey=ax1)

    # Histogramme wie auf der Folie: -90...90°
    x = np.arange(180) + 0.5
    x = np.where(x >= 90, x - 180, x)
    o = np.argsort(x)
    ax_h.plot(x[o], h_a[o], color=BLUE, lw=2.2, label=la)
    ax_h.plot(x[o], h_b[o], color=ORANGE, lw=1.4, label=lb)
    ax_h.plot(x[o], np.roll(h_b, -int(round(rot)) % 180)[o], color=ORANGE, lw=1.4, ls=':',
              label=f'{lb}, um {rot:.1f}° zurückgeschoben')
    ax_h.set_xlim(-90, 90)
    ax_h.set_xticks(range(-90, 91, 10))
    ax_h.set_xlabel('Orientierung der Linie zwischen benachbarten Scanpunkten [°]')
    ax_h.set_ylabel(f'Anzahl Linien (geglättet, σ = {args.smooth:g}°)')
    ax_h.set_title('Winkelhistogramm (1°-Klassen)')
    ax_h.grid(True, alpha=0.3)
    ax_h.legend(fontsize=9)

    ax_c.plot(np.arange(180), corr / corr.max(), color='0.3')
    ax_c.axvline(rot % 180, color=ORANGE, ls='--', label=f'gewählt: {rot:.1f}°')
    ax_c.axvline(args.estimate % 180, color='0.6', ls=':', label=f'Schätzung: {args.estimate:.0f}°')
    ax_c.set_xlim(0, 180)
    ax_c.set_xticks(range(0, 181, 30))
    ax_c.set_xlabel('Verschiebung [°]')
    ax_c.set_ylabel('Korrelation (normiert)')
    ax_c.set_title('Kreuzkorrelation der Histogramme')
    ax_c.grid(True, alpha=0.3)
    ax_c.legend(fontsize=9, loc='lower center')

    for ax, pb, title in [
            (ax1, B, 'wie aufgenommen'),
            (ax2, rotate(B, -args.estimate) + t_est,
             f'nur Schätzung {args.estimate:.0f}° (Rest {rms_est * 1000:.1f} mm)'),
            (ax3, B_back, f'korrigiert: {rot:.1f}° (Rest {rms * 1000:.1f} mm)')]:
        for p, col, lw, lab in [(pb, ORANGE, 1.2, lb), (A, BLUE, 2.0, la)]:
            ax.plot(np.r_[p[:, 0], p[:1, 0]], np.r_[p[:, 1], p[:1, 1]], '-', color=col,
                    lw=lw, label=lab)
        ax.plot(0, 0, 'k+', ms=10)
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.3)
        ax.set_title(title, fontsize=10)
        ax.set_xlabel('x [m]')
    ax1.set_ylabel('y [m]')
    ax1.legend(fontsize=8, loc='lower left')
    fig.suptitle('Orientierungskorrektur über das Winkelhistogramm', fontsize=13)
    fig.tight_layout()
    fig.savefig(args.out, dpi=150)

    def peaks(h):
        return ', '.join(f'{(p + 0.5 + 90) % 180 - 90:.0f}°' for p in np.sort(np.argsort(h)[-1:]))
    print(f'Linien: {la} {len(phi_a)}, {lb} {len(phi_b)} (max. Abstand {args.max_gap} m)')
    print(f'Hauptpeak {la}: {peaks(h_a)}, {lb}: {peaks(h_b)}')
    print(f'Schätzung {args.estimate:.1f}° -> korrigierte Drehung {rot:.2f}° '
          f'(Korrektur {rot - args.estimate:+.2f}°)')
    print(f'Restabstand nach Drehung + Verschiebung: nur Schätzung {rms_est * 1000:.1f} mm, '
          f'korrigiert {rms * 1000:.1f} mm (Verschiebung {t[0] * 1000:.0f}, {t[1] * 1000:.0f} mm)')
    print(f'-> {args.out}')


if __name__ == '__main__':
    main()
