"""
Helpers shared by the plot scripts: repo paths, reading maps (map_saver format) and csv files.

A map saved by nav2_map_server consists of <name>.yaml and <name>.pgm:
  resolution  [m/cell], origin [x, y, yaw] of the LOWER LEFT pixel in the map frame,
  pgm values: 254 = free, 0 = occupied, 205 = unknown (trinary mode)
"""

import csv
from pathlib import Path

import numpy as np
import yaml

# Repo-Ordnerstruktur: Scripts/ (dieses Skript), Messaufnahmen/, Results/, Images/
REPO = Path(__file__).resolve().parent.parent
BAGS, RESULTS, IMAGES = REPO / 'Messaufnahmen', REPO / 'Results', REPO / 'Images'

FREE, OCCUPIED, UNKNOWN = 0, 100, -1


def bag_dir(p):
    """Bag folder as given, or by name from Messaufnahmen/."""
    p = Path(p)
    return p if p.exists() else BAGS / p


def results_file(p):
    """File as given, or by name from Results/."""
    p = Path(p)
    return p if p.exists() else RESULTS / p


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    # header: P5 <whitespace> width height maxval, comments start with '#'
    fields, pos = [], 0
    while len(fields) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        fields.append(data[pos:end])
        pos = end
    if fields[0] != b'P5':
        raise ValueError(f'{path}: only binary PGM (P5) supported')
    w, h, maxval = (int(v) for v in fields[1:])
    pos += 1
    dtype = np.uint8 if maxval < 256 else '>u2'
    return np.frombuffer(data, dtype=dtype, count=w * h, offset=pos).reshape(h, w)


class GridMap:
    """Occupancy grid in ROS convention: row 0 = lowest y (as nav_msgs/OccupancyGrid)."""

    def __init__(self, yaml_path):
        yaml_path = results_file(yaml_path)
        with open(yaml_path) as f:
            meta = yaml.safe_load(f)
        self.name = yaml_path.stem
        self.resolution = float(meta['resolution'])
        self.origin = [float(v) for v in meta['origin']]
        img = read_pgm(yaml_path.parent / meta['image']).astype(float)
        p = (255.0 - img) / 255.0 if not meta.get('negate', 0) else img / 255.0
        occ = np.full(img.shape, UNKNOWN, dtype=np.int8)
        occ[p > float(meta['occupied_thresh'])] = OCCUPIED
        occ[p < float(meta['free_thresh'])] = FREE
        self.grid = occ[::-1]            # pgm row 0 is the TOP row
        self.height, self.width = self.grid.shape

    @property
    def extent(self):
        """For imshow(origin='lower'): [x_min, x_max, y_min, y_max] in metres."""
        x0, y0 = self.origin[0], self.origin[1]
        return [x0, x0 + self.width * self.resolution, y0, y0 + self.height * self.resolution]

    def world_to_cell(self, x, y):
        c = np.floor((np.asarray(x) - self.origin[0]) / self.resolution).astype(int)
        r = np.floor((np.asarray(y) - self.origin[1]) / self.resolution).astype(int)
        return r, c

    def image(self):
        """Grey image for plotting: free white, occupied black, unknown grey."""
        img = np.full(self.grid.shape, 0.80)
        img[self.grid == FREE] = 1.0
        img[self.grid == OCCUPIED] = 0.0
        return img


def read_poses(path):
    """pose_logger csv -> {frame: array[stamp, x, y, yaw]} (yaw unwrapped)."""
    data = {}
    with open(results_file(path)) as f:
        for row in csv.DictReader(f):
            data.setdefault(row['frame'], []).append(
                [float(row['stamp']), float(row['x']), float(row['y']), float(row['yaw'])])
    out = {}
    for k, v in data.items():
        a = np.array(v)
        a[:, 3] = np.unwrap(a[:, 3])
        out[k] = a
    return out


def read_csv(path):
    """Generic numeric csv -> dict of column arrays."""
    with open(results_file(path)) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]} if rows else {}


def interp_pose(ref, stamps):
    """Interpolate a pose track array[stamp, x, y, yaw] at the given stamps."""
    return np.column_stack([stamps] + [np.interp(stamps, ref[:, 0], ref[:, i])
                                       for i in (1, 2, 3)])


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi
