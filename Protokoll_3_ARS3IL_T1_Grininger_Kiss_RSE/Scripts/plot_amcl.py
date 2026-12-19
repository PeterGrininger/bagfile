#!/usr/bin/env python3
"""
Evaluation of AMCL runs (part 2): error, particle count and spread, particle snapshots.

  source /opt/ros/jazzy/setup.bash
  python3 Scripts/plot_amcl.py amcl_default amcl_tuned --labels Default Tuned --out amcl_tracking
  python3 Scripts/plot_amcl.py amcl_carry_default amcl_carry_tuned --labels Default Tuned \
      --event 24 36 --snapshots amcl_carry_tuned --out amcl_kidnapping

Input per run (written by amcl_bag.launch.py, prefix in Results/):
  <prefix>_amcl_pose.csv   pose estimate of AMCL
  <prefix>_summary.csv     particle count, mean and std of every particle cloud
  <prefix>_particles.csv   all particles (for the snapshots)

Reference (true pose): /odom read directly from the bag (not affected by the frozen TF of
the kidnapping), aligned with the map by the start pose found by Cartographer
(--ref, default cartographer_tuned). The odometry uses the IMU heading; compared with the
final Cartographer trajectory it is only 3 cm / 3 deg off at the end of the bag, and it does
not jump during fast rotations like the online SLAM pose.
Time axis: seconds since the start of the bag (metadata.yaml), same as `at` of the kidnapper.

Output: Images/<out>_verlauf.png, Images/<out>_partikel.png (with --snapshots),
key figures as Markdown table on the console.
"""

import argparse
import math

import matplotlib.pyplot as plt
import numpy as np
import yaml

from map_tools import bag_dir, GridMap, IMAGES, read_csv, read_poses, results_file, wrap
import scan_timing

BAG = 'rosbag2_2026_12_17-15_22_07'


def bag_start(bag):
    with open(bag_dir(bag) / 'metadata.yaml') as f:
        meta = yaml.safe_load(f)['rosbag2_bagfile_information']
    return meta['starting_time']['nanoseconds_since_epoch'] * 1e-9


def reference(bag, ref_prefix):
    """/odom of the bag, transformed into the map with the Cartographer start pose."""
    odom, _ = scan_timing.read_bag(bag)
    carto = read_poses(f'{ref_prefix}_poses.csv')
    m0, o0 = carto['map'][0], carto['odom'][0]
    dth = m0[3] - o0[3]
    c, s = math.cos(dth), math.sin(dth)
    x = c * (odom[:, 1] - o0[1]) - s * (odom[:, 2] - o0[2]) + m0[1]
    y = s * (odom[:, 1] - o0[1]) + c * (odom[:, 2] - o0[2]) + m0[2]
    return np.column_stack([odom[:, 0], x, y, odom[:, 3] + dth])


def errors(prefix, ref):
    est = read_csv(f'{prefix}_amcl_pose.csv')
    t = est['stamp']
    rx, ry, ryaw = (np.interp(t, ref[:, 0], ref[:, i]) for i in (1, 2, 3))
    e_pos = np.hypot(est['x'] - rx, est['y'] - ry)
    e_yaw = np.degrees(np.abs(wrap(est['yaw'] - ryaw)))
    return t, e_pos, e_yaw, est


def localized_since(t, e_pos, e_yaw, after, pos_tol=0.15, yaw_tol=15.0):
    """First time >= after from which on the error stays below the tolerances."""
    ok = (e_pos < pos_tol) & (e_yaw < yaw_tol)
    for k in np.where(t >= after)[0]:
        if ok[k:].all():
            return t[k]
    return None


def plot_course(prefixes, labels, ref, t0, event, out):
    fig, ax = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    rows = []
    for prefix, label in zip(prefixes, labels):
        t, e_pos, e_yaw, _ = errors(prefix, ref)
        summ = read_csv(f'{prefix}_summary.csv')
        ts = summ['stamp'] - t0
        line, = ax[0].plot(t - t0, e_pos * 100, '.-', ms=3, lw=1, label=label)
        col = line.get_color()
        ax[1].plot(t - t0, e_yaw, '.-', ms=3, lw=1, color=col)
        ax[2].plot(ts, summ['n'], '.-', ms=3, lw=1, color=col)
        ax[3].plot(ts, np.hypot(summ['std_x'], summ['std_y']) * 100, '.-', ms=3, lw=1, color=col)
        after = t0 + (event[-1] if event else 0.0)
        since = localized_since(t, e_pos, e_yaw, after)
        sel = t >= since if since is not None else np.zeros(len(t), bool)
        rows.append({
            'Lauf': label, 'Filter-Updates': len(summ['n']), 'max. Partikel': int(summ['n'].max()),
            'Partikel am Ende': int(summ['n'][-1]),
            'lokalisiert ab [s]': '–' if since is None else f'{since - t0:.1f}',
            'Ø Fehler danach [cm]': f'{np.mean(e_pos[sel]) * 100:.1f}' if sel.any() else '–',
            'max Fehler danach [cm]': f'{np.max(e_pos[sel]) * 100:.1f}' if sel.any() else '–',
            'Ø Winkelfehler danach [°]': f'{np.mean(e_yaw[sel]):.1f}' if sel.any() else '–',
            'Fehler am Ende [cm / °]': f'{e_pos[-1] * 100:.0f} / {e_yaw[-1]:.0f}',
        })
    ax[0].set_ylabel('Positionsfehler [cm]')
    ax[1].set_ylabel('Winkelfehler [°]')
    ax[2].set_ylabel('Anzahl Partikel')
    ax[2].set_yscale('log')
    ax[3].set_ylabel('Streuung √(σx²+σy²) [cm]')
    ax[3].set_yscale('log')
    ax[3].set_xlabel('Zeit seit Beginn der Aufnahme [s]')
    ax[0].legend(fontsize=9)
    for a in ax:
        a.grid(alpha=0.3, which='both')
        if event and len(event) == 2:
            a.axvspan(event[0], event[1], color='tab:red', alpha=0.12, lw=0)
        elif event:
            a.axvline(event[0], color='tab:red', ls='--', lw=1)
    if event:
        txt = ' Roboter wird getragen' if len(event) == 2 else ' Ereignis'
        ax[0].text(event[0], ax[0].get_ylim()[1], txt, color='tab:red', va='top', fontsize=9)
    ax[0].set_title('AMCL: Fehler gegenüber der Referenz, Partikelanzahl (KLD) und Streuung')
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    return rows


def plot_snapshots(prefix, ref, t0, map_yaml, times, out, title, zoom=None):
    gm = GridMap(map_yaml)
    par = read_csv(f'{prefix}_particles.csv')
    est = read_csv(f'{prefix}_amcl_pose.csv')
    stamps = np.unique(par['stamp'])
    if times:
        chosen = [stamps[int(np.argmin(np.abs(stamps - (t0 + t))))] for t in times]
    else:
        chosen = stamps[np.linspace(0, len(stamps) - 1, 8).astype(int)]
    cols = 4
    rows = math.ceil(len(chosen) / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(4.2 * cols, 4.2 * rows), squeeze=False)
    known = np.argwhere(gm.grid != -1)
    (r0, c0), (r1, c1) = known.min(0), known.max(0)
    x0, _, y0, _ = gm.extent
    lim = (x0 + c0 * gm.resolution, x0 + (c1 + 1) * gm.resolution,
           y0 + r0 * gm.resolution, y0 + (r1 + 1) * gm.resolution)
    if zoom is not None:   # bounding box of the reference path + margin
        lim = (ref[:, 1].min() - zoom, ref[:, 1].max() + zoom,
               ref[:, 2].min() - zoom, ref[:, 2].max() + zoom)
    for ax, s in zip(axes.flat, chosen):
        sel = par['stamp'] == s
        ax.imshow(gm.image(), cmap='gray', vmin=0, vmax=1, origin='lower', extent=gm.extent,
                  interpolation='nearest')
        px, py, pyaw = par['x'][sel], par['y'][sel], par['yaw'][sel]
        L = 0.08
        ax.quiver(px, py, L * np.cos(pyaw), L * np.sin(pyaw), color='tab:green', angles='xy',
                  scale_units='xy', scale=1, width=0.004, alpha=0.6)
        rx, ry, ryaw = (np.interp(s, ref[:, 0], ref[:, i]) for i in (1, 2, 3))
        ax.plot(rx, ry, 'o', ms=9, mfc='none', mec='tab:blue', mew=2)
        ax.arrow(rx, ry, 0.25 * math.cos(ryaw), 0.25 * math.sin(ryaw), width=0.02,
                 color='tab:blue', length_includes_head=True)
        k = int(np.argmin(np.abs(est['stamp'] - s)))
        ax.plot(est['x'][k], est['y'][k], 'x', ms=10, mew=2.5, color='tab:red')
        ax.set_title(f't = {s - t0:.1f} s, {int(sel.sum())} Partikel', fontsize=10)
        ax.set_xlim(lim[0], lim[1])
        ax.set_ylim(lim[2], lim[3])
        ax.set_aspect('equal')
        ax.tick_params(labelsize=7)
    for ax in list(axes.flat)[len(chosen):]:
        ax.axis('off')
    fig.suptitle(f'{title}  (grün: Partikel, blau: Referenzpose, rot ×: AMCL-Schätzung)',
                 fontsize=11)
    fig.tight_layout()
    fig.savefig(out, dpi=130)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('prefixes', nargs='+', help='AMCL runs (prefix in Results/)')
    ap.add_argument('--labels', nargs='*')
    ap.add_argument('--bag', default=BAG)
    ap.add_argument('--ref', default='cartographer_tuned', help='Cartographer run (start pose)')
    ap.add_argument('--map', default='cartographer_tuned_map.yaml')
    ap.add_argument('--event', type=float, nargs='*',
                    help='time [s] of global init / wrong pose, or start end of the carrying')
    ap.add_argument('--snapshots', help='run whose particle clouds are shown')
    ap.add_argument('--times', type=float, nargs='*', help='snapshot times [s] (default: 8 evenly)')
    ap.add_argument('--zoom', type=float, help='snapshots: show only the driven area + margin [m]')
    ap.add_argument('--title', default='Entwicklung der Partikel')
    ap.add_argument('--out', default='amcl', help='name of the output images in Images/')
    args = ap.parse_args()
    labels = args.labels or args.prefixes

    t0 = bag_start(args.bag)
    ref = reference(args.bag, args.ref)
    IMAGES.mkdir(exist_ok=True)
    rows = plot_course(args.prefixes, labels, ref, t0, args.event,
                       IMAGES / f'{args.out}_verlauf.png')
    keys = list(rows[0])
    print('| ' + ' | '.join(keys) + ' |')
    print('|---|' + '---:|' * (len(keys) - 1))
    for r in rows:
        print('| ' + ' | '.join(str(r[k]) for k in keys) + ' |')
    print(f'-> {IMAGES / (args.out + "_verlauf.png")}')
    if args.snapshots:
        plot_snapshots(args.snapshots, ref, t0, results_file(args.map), args.times,
                       IMAGES / f'{args.out}_partikel.png', args.title, args.zoom)
        print(f'-> {IMAGES / (args.out + "_partikel.png")}')


if __name__ == '__main__':
    main()
