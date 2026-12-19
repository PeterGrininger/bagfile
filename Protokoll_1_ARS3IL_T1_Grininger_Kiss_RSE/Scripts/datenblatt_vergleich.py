#!/usr/bin/env python3
"""
Vergleich der Laserscanner-Messungen mit dem Datenblatt des LDS-01 (ROBOTIS e-Manual).

  source /opt/ros/jazzy/setup.bash
  python3 Scripts/datenblatt_vergleich.py                         # 5minSTILL und 5min_90d
  python3 Scripts/datenblatt_vergleich.py subset_5minSTILL

Datenblatt LDS-01 (https://emanual.robotis.com/docs/en/platform/turtlebot3/appendix_lds_01/):
  Messbereich 120 ... 3500 mm, 360°, Winkelaufloesung 1°, 300 ± 10 rpm, Abtastrate 1,8 kHz
  Genauigkeit  ±15 mm (120 ... 499 mm), ±5,0 % (500 ... 3500 mm)
  Praezision   ±10 mm (120 ... 499 mm), ±3,5 % (500 ... 3500 mm)

Die Praezision (Wiederholgenauigkeit) laesst sich im Stillstand pruefen: Streuung jedes
Strahls um seinen eigenen Mittelwert bzw. Median. Die Genauigkeit (Abweichung vom wahren
Abstand) braucht eine Referenzmessung und wird hier nicht geprueft.
Ausgabe: Images/datenblatt_vergleich.png und eine Tabelle auf der Konsole.
"""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan

# Repo-Ordnerstruktur: Scripts/ (dieses Skript), Messaufnahmen/, Results/, Images/
REPO = Path(__file__).resolve().parent.parent
BAGS, IMAGES = REPO / 'Messaufnahmen', REPO / 'Images'
BLUE, ORANGE = '#257de0', '#f47230'

# Datenblatt LDS-01
RPM_NOM, RPM_TOL = 300.0, 10.0
SAMPLING_HZ = 1800.0


def precision_limit(d):
    """Praezisionsangabe [m] fuer die Distanz d [m]: ±10 mm unter 0,5 m, sonst ±3,5 %."""
    return np.where(d < 0.5, 0.010, 0.035 * d)


def accuracy_limit(d):
    """Genauigkeitsangabe [m]: ±15 mm unter 0,5 m, sonst ±5 %."""
    return np.where(d < 0.5, 0.015, 0.05 * d)


def read_scans(bag, topic='/scan'):
    """Alle Scans eines Bags -> (Zeitstempel [s], ranges [N x 360], erste Nachricht)."""
    bag = Path(bag) if Path(bag).exists() else BAGS / bag
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=''),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    stamps, ranges, first = [], [], None
    while reader.has_next():
        _, data, _ = reader.read_next()
        msg = deserialize_message(data, LaserScan)
        first = first or msg
        stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        ranges.append(msg.ranges)
    return bag.name, np.array(stamps), np.array(ranges, dtype=float), first


def evaluate(name, stamps, R, msg):
    valid = (R >= msg.range_min) & (R <= msg.range_max)
    Rv = np.where(valid, R, np.nan)
    n = valid.sum(axis=0)
    ok = n >= 10                                    # Richtungen mit genug Messungen
    mean = np.nanmean(Rv[:, ok], axis=0)
    median = np.nanmedian(Rv[:, ok], axis=0)
    std = np.nanstd(Rv[:, ok], axis=0, ddof=1)
    lim = precision_limit(mean)
    dev = (Rv[:, ok] - median) / median             # relative Abweichung vom Median der Richtung
    dev_lim = (np.abs(Rv[:, ok] - median) <= precision_limit(median))[valid[:, ok]]
    rate = (len(stamps) - 1) / (stamps[-1] - stamps[0])
    return dict(
        name=name, mean=mean, std=std, dev=dev[np.isfinite(dev)],
        rate=rate, rpm=rate * 60, sampling=1 / msg.time_increment if msg.time_increment else np.nan,
        beams=len(msg.ranges), res=np.degrees(msg.angle_increment),
        fov=np.degrees(msg.angle_max - msg.angle_min + msg.angle_increment),
        rmin=msg.range_min, rmax=msg.range_max, dmin=np.nanmin(Rv), dmax=np.nanmax(Rv),
        valid=valid.mean(),
        sigma_ok=np.mean(std <= lim), sigma3_ok=np.mean(3 * std <= lim),
        single_ok=dev_lim.mean(), worst=np.max(std / lim),
        median_rel=np.median(std / mean))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='*', default=['subset_5minSTILL', 'subset_5min_90d'])
    ap.add_argument('--labels', nargs='*',
                    default=['Ausgangslage (5minSTILL)', 'um 90° gedreht (5min_90d)'])
    ap.add_argument('--out', default=str(IMAGES / 'datenblatt_vergleich.png'))
    args = ap.parse_args()
    labels = (args.labels + args.bags)[:len(args.bags)] if len(args.labels) < len(args.bags) \
        else args.labels[:len(args.bags)]
    res = [evaluate(*read_scans(b)) for b in args.bags]

    plt.switch_backend('Agg')
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 4.8))
    d = np.linspace(0.4, 1.1, 300)
    ax1.plot(d, precision_limit(d) * 1000, color='0.15', lw=2,
             label='Datenblatt: Präzision (±10 mm / ±3,5 %)')
    ax1.plot(d, accuracy_limit(d) * 1000, color='0.15', lw=1.2, ls='--',
             label='Datenblatt: Genauigkeit (±15 mm / ±5 %)')
    for r, lab, col in zip(res, labels, [BLUE, ORANGE]):
        ax1.scatter(r['mean'], r['std'] * 1000, s=12, color=col, alpha=0.8,
                    label=f'{lab}: σ je Strahl')
    ax1.set_yscale('log')
    ax1.set_xlim(0.4, 1.05)
    ax1.set_xlabel('mittlere Distanz des Strahls [m]')
    ax1.set_ylabel('Standardabweichung σ [mm]')
    ax1.set_title('(a) Streuung je Strahl und Präzisionsangabe')
    ax1.grid(True, which='both', alpha=0.25)
    ax1.legend(fontsize=8, loc='lower right')

    bins = np.arange(-6.125, 6.126, 0.25)          # Klasse um 0 zentriert (1-mm-Raster)
    for r, lab, col in zip(res, labels, [BLUE, ORANGE]):
        ax2.hist(r['dev'] * 100, bins=bins, histtype='step', lw=1.6, color=col,
                 density=True, label=f'{lab}: {r["single_ok"] * 100:.1f} % innerhalb ±3,5 %'.replace('.', ','))
    for x in (-3.5, 3.5):
        ax2.axvline(x, color='0.15', lw=2)
    ax2.set_yscale('log')
    ax2.set_xlabel('Abweichung der Einzelmessung vom Median ihrer Richtung [%]')
    ax2.set_ylabel('Dichte (logarithmisch)')
    ax2.set_title('(b) Einzelmessungen und Präzisionsgrenze ±3,5 %')
    ax2.grid(True, which='both', alpha=0.25)
    ax2.legend(fontsize=8, loc='upper left')
    fig.tight_layout()
    fig.savefig(args.out, dpi=150)

    rows = [('Strahlen je Scan', lambda r: f'{r["beams"]}'),
            ('Winkelauflösung / FoV', lambda r: f'{r["res"]:.2f}° / {r["fov"]:.0f}°'),
            ('Scanrate', lambda r: f'{r["rate"]:.2f} Hz = {r["rpm"]:.1f} rpm '
                                   f'(Datenblatt {RPM_NOM:.0f} ± {RPM_TOL:.0f})'),
            ('Abtastrate (1/time_increment)', lambda r: f'{r["sampling"]:.0f} Hz (Datenblatt 1800)'),
            ('range_min ... range_max', lambda r: f'{r["rmin"]:.2f} ... {r["rmax"]:.2f} m'),
            ('gemessene Distanzen', lambda r: f'{r["dmin"]:.3f} ... {r["dmax"]:.3f} m'),
            ('gültige Messwerte', lambda r: f'{r["valid"] * 100:.2f} %'),
            ('Median σ/Distanz', lambda r: f'{r["median_rel"] * 100:.2f} %'),
            ('Strahlen mit σ <= Präzision', lambda r: f'{r["sigma_ok"] * 100:.1f} %'),
            ('Strahlen mit 3σ <= Präzision', lambda r: f'{r["sigma3_ok"] * 100:.1f} %'),
            ('Einzelwerte innerhalb ±Präzision', lambda r: f'{r["single_ok"] * 100:.2f} %'),
            ('größtes σ / Präzision', lambda r: f'{r["worst"]:.2f}')]
    for r, lab in zip(res, labels):
        print(f'--- {lab}')
        for name, f in rows:
            print(f'  {name:34s} {f(r)}')
    print(f'-> {args.out}')


if __name__ == '__main__':
    main()
