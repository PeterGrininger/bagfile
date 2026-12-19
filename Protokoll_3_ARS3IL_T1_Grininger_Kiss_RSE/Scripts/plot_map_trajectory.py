#!/usr/bin/env python3
"""
Map + trajectory of one or more Cartographer runs (part 1).

  python3 Scripts/plot_map_trajectory.py cartographer_default cartographer_tuned

For every prefix it reads Results/<prefix>_map.yaml/.pgm, <prefix>_poses.csv and
<prefix>_poses_nodes.csv (written by cartographer_bag.launch.py) and draws
  - the map (white free, black occupied, grey unknown)
  - the optimized Cartographer trajectory (pose graph nodes, red)
  - the robot pose map->base_footprint during the run (blue)
  - the pure odometry, aligned with the map at the start (orange): the gap to the
    blue line is the drift that Cartographer corrects via map->odom
Output: Images/<prefix...>_karte.png and key figures on the console.
"""

import argparse
import math

import matplotlib.pyplot as plt
import numpy as np

from map_tools import FREE, GridMap, IMAGES, interp_pose, OCCUPIED, read_csv, read_poses, wrap


def align_odom(poses):
    """Odom track transformed into the map frame with map->odom of the FIRST sample."""
    m, o = poses['map'], poses['odom']
    dth = m[0, 3] - o[0, 3]
    c, s = math.cos(dth), math.sin(dth)
    x = c * (o[:, 1] - o[0, 1]) - s * (o[:, 2] - o[0, 2]) + m[0, 1]
    y = s * (o[:, 1] - o[0, 1]) + c * (o[:, 2] - o[0, 2]) + m[0, 2]
    return np.column_stack([o[:, 0], x, y, o[:, 3] + dth])


def figures(prefix):
    gm = GridMap(f'{prefix}_map.yaml')
    poses = read_poses(f'{prefix}_poses.csv')
    nodes = read_csv(f'{prefix}_poses_nodes.csv')
    m = poses['map']
    od = align_odom(poses)
    d = np.hypot(od[:, 1] - m[:, 1], od[:, 2] - m[:, 2])
    dyaw = np.degrees(np.abs(wrap(od[:, 3] - m[:, 3])))
    o = poses['odom']
    path_len = np.sum(np.hypot(np.diff(o[:, 1]), np.diff(o[:, 2])))
    info = {
        'Kartengröße [m]': f'{gm.width * gm.resolution:.2f} x {gm.height * gm.resolution:.2f}',
        'Auflösung [m/Zelle]': f'{gm.resolution:.3f}',
        'Zellen frei / belegt': f'{np.sum(gm.grid == FREE)} / {np.sum(gm.grid == OCCUPIED)}',
        'Weglänge (/odom) [m]': f'{path_len:.2f}',
        'Posen / optimierte Knoten': f'{len(m)} / {len(nodes.get("x", []))}',
        'Odometrie-Drift Ende [m, °]': f'{d[-1]:.3f}, {dyaw[-1]:.1f}',
        'Odometrie-Drift max [m, °]': f'{d.max():.3f}, {dyaw.max():.1f}',
    }
    return gm, poses, nodes, od, info


def draw(ax, prefix, gm, poses, nodes, od):
    ax.imshow(gm.image(), cmap='gray', vmin=0, vmax=1, origin='lower', extent=gm.extent,
              interpolation='nearest')
    m = poses['map']
    ax.plot(od[:, 1], od[:, 2], color='tab:orange', lw=1.3, ls='--',
            label='Odometrie /odom (am Start ausgerichtet)')
    ax.plot(m[:, 1], m[:, 2], color='tab:blue', lw=1.3, label='Pose map→base_footprint (online)')
    if nodes:
        ax.plot(nodes['x'], nodes['y'], color='tab:red', lw=1.8,
                label='Cartographer-Trajektorie (optimiert)')
    ax.plot(m[0, 1], m[0, 2], 'o', color='tab:green', ms=8, label='Start')
    ax.plot(m[-1, 1], m[-1, 2], 's', color='tab:purple', ms=7, label='Ende')
    L = 0.15
    ax.arrow(m[0, 1], m[0, 2], L * math.cos(m[0, 3]), L * math.sin(m[0, 3]),
             width=0.012, color='tab:green', length_includes_head=True)
    ax.set_title(prefix.replace('cartographer_', 'Cartographer: ') + ' Konfiguration')
    ax.set_xlabel('x [m] (map)')
    ax.set_ylabel('y [m] (map)')
    ax.set_aspect('equal')
    ax.grid(alpha=0.25)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('prefixes', nargs='+', help='e.g. cartographer_default cartographer_tuned')
    ap.add_argument('--out', help='output png (default Images/<prefixes>_karte.png)')
    ap.add_argument('--crop', type=float, default=0.3,
                    help='margin [m] around the known part of the map (default 0.3)')
    args = ap.parse_args()

    fig, axes = plt.subplots(1, len(args.prefixes), figsize=(7.2 * len(args.prefixes), 7.2),
                             squeeze=False)
    for ax, prefix in zip(axes[0], args.prefixes):
        gm, poses, nodes, od, info = figures(prefix)
        draw(ax, prefix, gm, poses, nodes, od)
        known = np.argwhere(gm.grid != -1)
        (r0, c0), (r1, c1) = known.min(0), known.max(0)
        x0, _, y0, _ = gm.extent
        ax.set_xlim(x0 + c0 * gm.resolution - args.crop, x0 + (c1 + 1) * gm.resolution + args.crop)
        ax.set_ylim(y0 + r0 * gm.resolution - args.crop, y0 + (r1 + 1) * gm.resolution + args.crop)
        print(f'== {prefix}')
        for k, v in info.items():
            print(f'  {k:30s} {v}')
    axes[0][0].legend(loc='lower left', fontsize=8, framealpha=0.9)
    fig.tight_layout()
    out = args.out or str(IMAGES / ('_'.join(p.replace('cartographer_', '')
                                             for p in args.prefixes) + '_karte.png'))
    IMAGES.mkdir(exist_ok=True)
    fig.savefig(out, dpi=150)
    print(f'-> {out}')


if __name__ == '__main__':
    main()
