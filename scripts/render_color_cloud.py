#!/usr/bin/env python3
"""Render a still image of a colored point cloud from raw PCD files.

Intended for comparing the colored maps of several methods: use the same view,
size and options for each. Every raw point is used (no voxel downsampling).
A pixel shows the mean color of the points on the nearest surface that project
into it, and pixels without a point are filled from their neighbors only when
they are surrounded by surface. No color is sharpened or invented.

  python3 render_color_cloud.py out.png Log/pcd/*.pcd \
      --traj Log/result/seq.txt --size 3840x2160
  python3 render_color_cloud.py detail.png Log/pcd/*.pcd \
      --eye 1 2 0.5 --target 9 2 1.5 --fov 30

The view is printed, so it can be repeated for another method. Both maps start
at the same initial pose, so one view fits both. Needs only numpy and Pillow.
"""
import argparse
import sys

import numpy as np
from PIL import Image


def read_pcd(path):
    """x, y, z (float32) and r, g, b (uint8) from a binary PCD with an rgb field."""
    with open(path, 'rb') as f:
        head = {}
        while True:
            line = f.readline()
            if not line:
                sys.exit(f'{path}: truncated PCD header')
            words = line.decode('ascii', 'replace').split()
            if words and words[0] != '#':
                head[words[0]] = words[1:]
            if words and words[0] == 'DATA':
                break
        if head['DATA'][0] != 'binary':
            sys.exit(f'{path}: only DATA binary is supported')
        names, formats, offsets, offset = [], [], [], 0
        for name, size, kind, count in zip(head['FIELDS'], head['SIZE'], head['TYPE'],
                                           head.get('COUNT', ['1'] * len(head['FIELDS']))):
            if name in ('x', 'y', 'z', 'rgb', 'rgba'):
                names.append('rgb' if name == 'rgba' else name)
                formats.append('<u4' if name.startswith('rgb') else '<' + kind.lower() + size)
                offsets.append(offset)
            offset += int(size) * int(count)
        if 'rgb' not in names:
            sys.exit(f'{path}: no rgb field, this cloud is not colored')
        dtype = np.dtype({'names': names, 'formats': formats, 'offsets': offsets, 'itemsize': offset})
        a = np.frombuffer(f.read(int(head['POINTS'][0]) * offset), dtype=dtype)
    xyz = np.stack([a['x'], a['y'], a['z']], axis=1).astype(np.float32)
    c = a['rgb']
    rgb = np.stack([(c >> 16) & 255, (c >> 8) & 255, c & 255], axis=1).astype(np.uint8)
    ok = np.isfinite(xyz).all(axis=1)
    return xyz[ok], rgb[ok]


def drop_isolated(xyz, cell, minimum):
    """Mask of points in cells holding at least `minimum` points."""
    k = np.floor(xyz / cell).astype(np.int64) + (1 << 20)
    _, inverse, count = np.unique((k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2],
                                  return_inverse=True, return_counts=True)
    return count[inverse.reshape(-1)] >= minimum


def view_rotation(eye, target, up):
    f = target - eye
    f = f / np.linalg.norm(f)
    r = np.cross(f, up)
    if np.linalg.norm(r) < 1e-6:
        sys.exit('the view direction is parallel to --up')
    r /= np.linalg.norm(r)
    return np.stack([r, np.cross(f, r), f])  # rows: right, down, forward


def neighborhood(a, radius, reduce):
    """Reduce over a (2r+1)^2 window; outside the image counts as infinity / zero."""
    pad = np.inf if reduce is np.minimum else 0
    for axis in (0, 1):
        width = [(0, 0)] * a.ndim
        width[axis] = (radius, radius)
        p = np.pad(a, width, constant_values=pad)
        out = None
        for i in range(2 * radius + 1):
            s = np.take(p, range(i, i + a.shape[axis]), axis=axis)
            out = s.copy() if out is None else reduce(out, s)
        a = out
    return a


def render(xyz, rgb, eye, R, fov, width, height, tolerance, fill, background):
    f = 0.5 * width / np.tan(np.radians(fov) / 2)
    p = (xyz - eye.astype(np.float32)) @ R.T.astype(np.float32)
    ok = p[:, 2] > 0.2
    p, rgb = p[ok], rgb[ok]
    u = np.floor(f * p[:, 0] / p[:, 2] + width / 2)
    v = np.floor(f * p[:, 1] / p[:, 2] + height / 2)
    ok = (u >= 0) & (u < width) & (v >= 0) & (v < height)
    pixel = v[ok].astype(np.int64) * width + u[ok].astype(np.int64)
    z, rgb = p[ok, 2], rgb[ok]
    if not len(z):
        sys.exit('no point in this view')
    nearest = np.full(width * height, np.inf, np.float32)
    order = np.argsort(-z, kind='stable')  # far first, so that the nearest is written last
    nearest[pixel[order]] = z[order]
    # A surface seen through the gaps of a nearer one is hidden: compare with
    # the nearest depth in a small window, not only in the same pixel.
    front = neighborhood(nearest.reshape(height, width), max(1, fill), np.minimum).reshape(-1)
    ok = z <= front[pixel] * (1 + tolerance)
    pixel, rgb = pixel[ok], rgb[ok]
    weight = np.bincount(pixel, minlength=width * height).reshape(height, width).astype(np.float32)
    total = np.stack([np.bincount(pixel, rgb[:, i], width * height) for i in range(3)],
                     axis=1).reshape(height, width, 3).astype(np.float32)
    covered = weight > 0
    image = np.where(covered[..., None], total / np.maximum(weight, 1)[..., None], 0)
    points_per_pixel = weight[covered].mean()
    before = covered.mean()
    # Beside a nearer object the hidden points leave a thin gap with a straight
    # border (3 neighbors); empty pixels need 4, so outlines do not grow.
    needed = np.where(np.isfinite(nearest.reshape(height, width)), 3, 4)
    for _ in range(fill):
        count = neighborhood(covered.astype(np.float32), 1, np.add)
        color = neighborhood(image * covered[..., None], 1, np.add)
        hole = ~covered & (count >= needed)
        image[hole] = color[hole] / count[hole][:, None]
        covered = covered | hole
    image[~covered] = background
    print(f'pixels with a point {100 * before:.1f} %, after filling {100 * covered.mean():.1f} %, '
          f'{points_per_pixel:.1f} points per covered pixel')
    return Image.fromarray(np.clip(np.round(image), 0, 255).astype(np.uint8))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out')
    ap.add_argument('pcd', nargs='+', help='raw colored PCD files (not all_downsampled_points.pcd)')
    ap.add_argument('--traj', help='TUM trajectory; default view: from its middle towards the map')
    ap.add_argument('--eye', type=float, nargs=3)
    ap.add_argument('--target', type=float, nargs=3)
    ap.add_argument('--up', type=float, nargs=3, default=[0, 0, 1])
    ap.add_argument('--fov', type=float, default=60.0, help='horizontal field of view, degrees')
    ap.add_argument('--size', default='3840x2160')
    ap.add_argument('--tolerance', type=float, default=0.02, help='relative depth range of one surface')
    ap.add_argument('--fill', type=int, default=3, help='rounds of filling small gaps; 0 shows bare points')
    ap.add_argument('--min-neighbors', type=int, default=5, help='drop points whose 10 cm cell holds fewer')
    ap.add_argument('--background', type=int, nargs=3, default=[255, 255, 255])
    args = ap.parse_args()

    clouds = [read_pcd(path) for path in args.pcd]
    xyz = np.concatenate([c[0] for c in clouds])
    rgb = np.concatenate([c[1] for c in clouds])
    raw = len(xyz)
    if args.min_neighbors > 1:
        keep = drop_isolated(xyz, 0.1, args.min_neighbors)
        xyz, rgb = xyz[keep], rgb[keep]
    print(f'{raw} raw points, {len(xyz)} after dropping isolated ones')

    if args.eye:
        eye = np.array(args.eye)
    elif args.traj:
        eye = np.median(np.loadtxt(args.traj)[:, 1:4], axis=0)
    else:
        sys.exit('give --eye or --traj')
    target = np.array(args.target) if args.target else np.median(xyz, axis=0).astype(float)
    print('view: --eye %.2f %.2f %.2f --target %.2f %.2f %.2f --fov %g' % (*eye, *target, args.fov))
    width, height = map(int, args.size.lower().split('x'))
    render(xyz, rgb, eye, view_rotation(eye, target, np.array(args.up, float)), args.fov, width, height,
           args.tolerance, args.fill, args.background).save(args.out)


if __name__ == '__main__':
    main()
