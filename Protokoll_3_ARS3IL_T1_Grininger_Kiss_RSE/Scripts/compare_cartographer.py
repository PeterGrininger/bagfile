#!/usr/bin/env python3
"""
Compares Cartographer runs (default, variants, tuned) with key figures and a plot.

  source /opt/ros/jazzy/setup.bash
  python3 Scripts/compare_cartographer.py rosbag2_2026_12_17-15_22_07 \
      cartographer_default varianten/cartographer_v1_posegraph \
      varianten/cartographer_v2_deskew_raw varianten/cartographer_v3_deskew_fixed \
      cartographer_tuned

Key figures per run (prefix = Results/<prefix>_poses.csv, _map.yaml):
  Schärfe        all scans projected with the ONLINE pose map->base_footprint
                 (timing as found by scan_timing.py) -> number of 5 cm cells hit
                 (fewer = sharper; reference: the same with /odom)
  Δψ             yaw of map->base_footprint minus yaw of /odom (both relative to the start).
                 The odometry heading comes from the IMU and is reliable over short
                 times, so large Δψ means the scan matcher lost the orientation.
  Drift Ende     position / yaw difference to the odometry at the end of the bag
  belegt         occupied cells of the saved map
Output: Markdown table on the console, Images/cartographer_vergleich_gierwinkel.png
"""

import argparse

import matplotlib.pyplot as plt
import numpy as np

from map_tools import GridMap, IMAGES, OCCUPIED, read_poses, wrap
import scan_timing

LABELS = {
    'cartographer_default': 'Default (turtlebot3_lds_2d.lua)',
    'cartographer_v1_posegraph': 'V1: Submaps/Pose-Graph',
    'cartographer_v2_deskew_raw': 'V2: Entzerrung, /scan roh',
    'cartographer_v3_deskew_fixed': 'V3: Entzerrung, /scan_fixed',
    'cartographer_tuned': 'Tuned (V1 + V3)',
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('prefixes', nargs='+')
    ap.add_argument('--out', default=str(IMAGES / 'cartographer_vergleich_gierwinkel.png'))
    args = ap.parse_args()

    odom, scans = scan_timing.read_bag(args.bag)
    ref = scan_timing.sharpness(scan_timing.project(scans, odom, -0.175, 'descending'))
    print(f'Referenz: Projektion nur mit /odom -> {ref} Zellen\n')
    print('| Konfiguration | Schärfe [Zellen] | max Δψ [°] | Zeit mit Δψ > 10° [s] '
          '| Drift Ende [cm / °] | belegte Zellen |')
    print('|---|---:|---:|---:|---:|---:|')

    fig, ax = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True,
                           gridspec_kw={'height_ratios': [3, 1.3]})
    for prefix in args.prefixes:
        name = prefix.split('/')[-1]
        p = read_poses(f'{prefix}_poses.csv')
        m, o = p['map'], p['odom']
        dpsi = np.degrees(wrap((m[:, 3] - o[:, 3]) - (m[0, 3] - o[0, 3])))
        # odometry aligned with the map at the start -> position drift at the end
        th = m[0, 3] - o[0, 3]
        c, s = np.cos(th), np.sin(th)
        ox = c * (o[-1, 1] - o[0, 1]) - s * (o[-1, 2] - o[0, 2]) + m[0, 1]
        oy = s * (o[-1, 1] - o[0, 1]) + c * (o[-1, 2] - o[0, 2]) + m[0, 2]
        drift = np.hypot(ox - m[-1, 1], oy - m[-1, 2])
        dt = np.median(np.diff(m[:, 0]))
        sharp = scan_timing.sharpness(scan_timing.project(scans, m, -0.175, 'descending'))
        occ = int(np.sum(GridMap(f'{prefix}_map.yaml').grid == OCCUPIED))
        print(f'| {LABELS.get(name, name)} | {sharp} | {np.abs(dpsi).max():.0f} | '
              f'{np.sum(np.abs(dpsi) > 10) * dt:.1f} | {drift * 100:.1f} / {abs(dpsi[-1]):.1f} '
              f'| {occ} |')
        ax[0].plot(m[:, 0] - odom[0, 0], dpsi, lw=1.2, label=LABELS.get(name, name))
    w = np.gradient(odom[:, 3], odom[:, 0])
    ax[1].plot(odom[:, 0] - odom[0, 0], w, color='k', lw=1)
    ax[0].axhline(0, color='k', lw=0.6)
    ax[0].set_ylabel('Δψ = ψ(map) − ψ(odom) [°]')
    ax[0].set_title('Abweichung des Cartographer-Gierwinkels von der Odometrie')
    ax[0].legend(fontsize=8, ncol=2)
    ax[0].grid(alpha=0.3)
    ax[1].set_ylabel('ω (/odom) [rad/s]')
    ax[1].set_xlabel('Zeit seit Beginn der Aufnahme [s]')
    ax[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(args.out, dpi=150)
    print(f'\n-> {args.out}')


if __name__ == '__main__':
    main()
