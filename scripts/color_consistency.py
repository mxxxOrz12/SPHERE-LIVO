#!/usr/bin/env python3
"""Sharpness of a colored map, from raw PCD files.

Points that fall into the same small voxel should have the same color. Pose or
extrinsic errors mix the colors of neighboring surfaces, so the spread of the
gray value inside a voxel grows. Lower is sharper. Compare runs on the same
sequence only, with the same voxel size and raw (not downsampled) clouds.

  python3 color_consistency.py Log/pcd/*.pcd
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from render_color_cloud import read_pcd  # noqa: E402


def spread(xyz, gray, voxel, minimum):
    k = np.floor(xyz / voxel).astype(np.int64) + (1 << 20)
    _, inverse, count = np.unique((k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2],
                                  return_inverse=True, return_counts=True)
    inverse = inverse.reshape(-1)
    mean = np.bincount(inverse, gray) / count
    variance = np.bincount(inverse, (gray - mean[inverse]) ** 2) / count
    return np.sqrt(variance[count >= minimum])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('pcd', nargs='+')
    ap.add_argument('--voxel', type=float, default=0.03)
    ap.add_argument('--min-points', type=int, default=10)
    args = ap.parse_args()
    clouds = [read_pcd(path) for path in args.pcd]
    xyz = np.concatenate([c[0] for c in clouds])
    gray = np.concatenate([c[1] @ np.array([0.299, 0.587, 0.114]) for c in clouds])
    s = spread(xyz, gray, args.voxel, args.min_points)
    if not len(s):
        sys.exit('no voxel holds enough points')
    print(f'points {len(xyz)}, voxels {len(s)}, gray spread: mean {s.mean():.2f}, '
          f'median {np.median(s):.2f}, P75 {np.percentile(s, 75):.2f}, P90 {np.percentile(s, 90):.2f}')


if __name__ == '__main__':
    main()
