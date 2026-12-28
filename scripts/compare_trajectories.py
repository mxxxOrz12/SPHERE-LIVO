#!/usr/bin/env python3
"""Difference between two trajectories of the same recording, over time.

Each program defines its world frame by the IMU attitude at its own start, so
two maps can be rotated against each other without any drift. The second
trajectory is therefore first aligned to the first one (rotation and
translation, no scale) on the opening seconds only. What grows afterwards is
relative drift. This does not tell which of the two is right, except through
the start-to-end distance when the recording ends where it began.

  python3 compare_trajectories.py reference.txt other.txt

Files: time x y z qx qy qz qw per line (Log/result/<seq>.txt or
Log/pcd/lidar_poses.txt).
"""
import argparse
import sys

import numpy as np


def load(path):
    a = np.loadtxt(path)
    a = a[np.unique(a[:, 0], return_index=True)[1]]
    x, y, z, w = (a[:, 4:8] / np.linalg.norm(a[:, 4:8], axis=1, keepdims=True)).T
    R = np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
                  2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
                  2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], axis=1)
    return a[:, 0], a[:, 1:4], R.reshape(-1, 3, 3)


def nearest_rotation(M):
    U, _, Vt = np.linalg.svd(M)
    return U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt


def rotation_vector(R):
    angle = np.arccos(np.clip((np.trace(R, axis1=-2, axis2=-1) - 1) / 2, -1, 1))
    v = np.stack([R[..., 2, 1] - R[..., 1, 2], R[..., 0, 2] - R[..., 2, 0], R[..., 1, 0] - R[..., 0, 1]], -1)
    s = np.where(angle > 1e-7, angle / np.maximum(2 * np.sin(angle), 1e-12), 0.5)
    return np.degrees(v * s[..., None])


def compare(reference, other, align_seconds, max_dt=0.02):
    (ta, pa, Ra), (tb, pb, Rb) = reference, other
    j = np.clip(np.searchsorted(tb, ta), 1, len(tb) - 1)
    j -= (ta - tb[j - 1]) < (tb[j] - ta)
    ok = np.abs(tb[j] - ta) < max_dt
    if ok.sum() < 10:
        sys.exit('the two files share almost no time stamps')
    t, pa, Ra, pb, Rb = ta[ok] - ta[ok][0], pa[ok], Ra[ok], pb[j[ok]], Rb[j[ok]]
    head = t <= align_seconds
    R = nearest_rotation(np.einsum('nij,nkj->ik', Ra[head], Rb[head]))
    shift = (pa[head] - pb[head] @ R.T).mean(axis=0)
    aligned = pb @ R.T + shift
    # axes: horizontal direction of the walk, sideways, up
    d = (pa - pa.mean(axis=0))[:, :2]
    along = np.append(np.linalg.svd(d, full_matrices=False)[2][0], 0.0)
    axes = np.stack([along, np.cross([0, 0, 1.0], along), [0, 0, 1.0]])
    return t, pa, (aligned - pa) @ axes.T, rotation_vector(R @ Rb @ np.swapaxes(Ra, 1, 2)), rotation_vector(R)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('reference')
    ap.add_argument('other')
    ap.add_argument('--align-seconds', type=float, default=10.0)
    ap.add_argument('--step', type=float, default=10.0, help='seconds per printed row')
    args = ap.parse_args()
    a, b = load(args.reference), load(args.other)
    t, p, e, r, frame = compare(a, b, args.align_seconds)
    for name, (_, q, _) in (('reference', a), ('other', b)):
        print(f'{name}: path {np.linalg.norm(np.diff(q, axis=0), axis=1).sum():.1f} m, '
              f'start to end {np.linalg.norm(q[-1] - q[0]):.3f} m')
    print(f'world frames differ by {np.linalg.norm(frame):.3f} deg (removed below; about vertical {frame[2]:.3f})')
    print('difference after aligning the first %g s: position cm (along, sideways, up), rotation deg (yaw, tilt)'
          % args.align_seconds)
    for start in np.arange(0, t[-1], args.step):
        m = (t >= start) & (t < start + args.step)
        if m.any():
            x, w = 100 * np.median(e[m], axis=0), np.median(r[m], axis=0)
            print(f'{start:6.0f} s  {x[0]:7.1f} {x[1]:7.1f} {x[2]:7.1f}   {w[2]:7.3f} {np.hypot(w[0], w[1]):7.3f}')


if __name__ == '__main__':
    main()
