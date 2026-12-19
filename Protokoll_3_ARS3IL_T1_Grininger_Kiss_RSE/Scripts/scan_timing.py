#!/usr/bin/env python3
"""
Timing of the LDS-01 scans relative to the odometry (why scan_fix is needed).

  source /opt/ros/jazzy/setup.bash
  python3 Scripts/scan_timing.py rosbag2_2026_12_17-15_22_07
  python3 Scripts/scan_timing.py rosbag2_2026_12_17-15_22_07 \
      --poses Results/cartographer_default_poses.csv Results/cartographer_tuned_poses.csv

All scans of the bag are projected into one point cloud with the /odom pose at the
time each beam was measured. If the assumed time is wrong, the walls are smeared
during the fast rotations. Sharpness = number of 5 cm cells hit by scan points
(fewer cells = thinner, sharper walls).

Three timing models are compared for a range of offsets d (stamp = header.stamp):
  same time    all beams at stamp + d                          (no deskewing)
  ascending    beam i at stamp + d + i*time_increment          (Cartographer's convention)
  descending   beam i at stamp + d + (N-1-i)*time_increment    (LDS-01 turns clockwise)
The best model/offset gives first_beam_offset of the scan_fix node.

--poses: evaluates pose tracks of the pose_logger (frame 'map') the same way, using the
best timing model -> sharpness of the trajectory found by Cartographer / AMCL.

Output: Images/scan_timing.png and a table on the console.
"""

import argparse
import math

import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan

from map_tools import bag_dir, IMAGES, read_poses

SCANNER_X = -0.032      # base_footprint -> base_scan (tf_static)
CELL = 0.05


def read_bag(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir(bag)), storage_id=''),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/scan', '/odom']))
    odom, scans = [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/odom':
            m = deserialize_message(data, Odometry)
            q = m.pose.pose.orientation
            odom.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                         m.pose.pose.position.x, m.pose.pose.position.y,
                         math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))))
        else:
            scans.append(deserialize_message(data, LaserScan))
    odom = np.array(odom)
    odom[:, 3] = np.unwrap(odom[:, 3])
    return odom, scans


def project(scans, track, offset, model):
    """All valid scan points in the frame of `track` (array[stamp, x, y, yaw])."""
    pts = []
    for s in scans:
        st = s.header.stamp.sec + s.header.stamp.nanosec * 1e-9
        r = np.asarray(s.ranges)
        n = len(r)
        i = np.arange(n)
        ok = (r >= s.range_min) & (r <= s.range_max)
        ang = s.angle_min + i * s.angle_increment
        dt = {'same': 0.0 * i, 'ascending': i * s.time_increment,
              'descending': (n - 1 - i) * s.time_increment}[model]
        tb = st + offset + dt
        x = np.interp(tb, track[:, 0], track[:, 1])
        y = np.interp(tb, track[:, 0], track[:, 2])
        th = np.interp(tb, track[:, 0], track[:, 3])
        lx, ly = SCANNER_X + r * np.cos(ang), r * np.sin(ang)
        pts.append(np.column_stack([x + np.cos(th) * lx - np.sin(th) * ly,
                                    y + np.sin(th) * lx + np.cos(th) * ly])[ok])
    return np.vstack(pts)


def sharpness(points):
    return len(np.unique(np.floor(points / CELL).astype(np.int64), axis=0))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag', help='bag folder or bag name in Messaufnahmen/')
    ap.add_argument('--poses', nargs='*', default=[], help='pose_logger csv files to evaluate')
    ap.add_argument('--out', default=str(IMAGES / 'scan_timing.png'))
    args = ap.parse_args()

    odom, scans = read_bag(args.bag)
    offsets = np.round(np.arange(-0.35, 0.101, 0.025), 3)
    curves = {}
    for model in ('same', 'ascending', 'descending'):
        curves[model] = [sharpness(project(scans, odom, d, model)) for d in offsets]
    best = {m: (offsets[int(np.argmin(c))], min(c)) for m, c in curves.items()}
    best_model = min(best, key=lambda m: best[m][1])
    best_off = best[best_model][0]

    print(f'{len(scans)} scans, scan_time {scans[0].scan_time:.4f} s, '
          f'time_increment {scans[0].time_increment * 1e3:.4f} ms')
    print(f'{"model":12s} {"cells @ d=0":>12s} {"best d [s]":>11s} {"cells":>7s}')
    for m in curves:
        print(f'{m:12s} {curves[m][int(np.argmin(np.abs(offsets)))]:12d} '
              f'{best[m][0]:+11.3f} {best[m][1]:7d}')
    print(f'-> best: {best_model}, offset {best_off:+.3f} s '
          f'(scan_fix: first_beam_offset = {best_off:+.3f})')

    labels = {'same': 'alle Strahlen gleichzeitig (keine Entzerrung)',
              'ascending': 'Strahl i bei +i·Δt (Konvention Cartographer)',
              'descending': 'Strahl i bei +(359−i)·Δt (LDS-01 dreht im Uhrzeigersinn)'}
    fig = plt.figure(figsize=(16, 5.6))
    ax0 = fig.add_subplot(1, 3, 1)
    for m, c in curves.items():
        ax0.plot(offsets * 1e3, c, 'o-', ms=3, label=labels[m])
    ax0.axvline(best_off * 1e3, color='k', ls=':', lw=1)
    ax0.set_xlabel('Zeitversatz d zum header.stamp [ms]')
    ax0.set_ylabel(f'belegte {CELL * 100:.0f}-cm-Zellen (weniger = schärfer)')
    ax0.set_title('Schärfe der Odometrie-Projektion aller Scans')
    ax0.legend(fontsize=7.5)
    ax0.grid(alpha=0.3)
    for k, (title, model, d) in enumerate([
            ('Stempel unverändert (d = 0)', 'same', 0.0),
            (f'umgekehrt, d = {best_off * 1e3:.0f} ms', best_model, best_off)]):
        ax = fig.add_subplot(1, 3, k + 2)
        p = project(scans, odom, d, model)
        ax.plot(p[:, 0], p[:, 1], 'k.', ms=0.5, alpha=0.25)
        ax.plot(odom[:, 1], odom[:, 2], color='tab:red', lw=1.2, label='/odom')
        ax.set_title(f'{title}: {sharpness(p)} Zellen', fontsize=10)
        ax.set_aspect('equal')
        ax.set_xlim(-4.2, 3.2)
        ax.set_ylim(-3.2, 4.6)
        ax.set_xlabel('x [m] (odom)')
        ax.grid(alpha=0.3)
    fig.tight_layout()
    IMAGES.mkdir(exist_ok=True)
    fig.savefig(args.out, dpi=150)
    print(f'-> {args.out}')

    if args.poses:
        print(f'\nSharpness of pose tracks (model {best_model}, d = {best_off:+.3f} s):')
        print(f'  {"/odom":45s} {sharpness(project(scans, odom, best_off, best_model)):6d}')
        for path in args.poses:
            track = read_poses(path)['map']
            print(f'  {path:45s} {sharpness(project(scans, track, best_off, best_model)):6d}')


if __name__ == '__main__':
    main()
