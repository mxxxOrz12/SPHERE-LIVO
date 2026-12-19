#!/usr/bin/env python3
"""Demo video of a SPHERE-LIVO run: colored map growing along the trajectory.

Two steps, so that rendering does not need ROS:

1. extract (needs ROS1 `rosbag`): read a bag recorded during the run and write
   one .npz with the map points, the time each point first appeared, and the
   trajectory. Record the bag while the mapper runs, for example

     rosbag record -O demo_rec.bag /cloud_registered /aft_mapped_to_init \
         /camera/left/image_raw/compressed /camera/third/image_raw/compressed ...

   then

     python3 scripts/demo_video.py extract demo_rec.bag demo.npz \
         --image-topics /camera/left/image_raw/compressed /camera/third/image_raw/compressed ...

   All times are the bag's record times, so the cloud, the odometry and the
   camera images stay in step whatever their header stamps are. If the input
   bag was played at a reduced rate (e.g. 0.2x), pass --rate 0.2 so that the
   video clock shows data seconds.

2. render (numpy + Pillow + ffmpeg only):

     python3 scripts/demo_video.py render demo.npz demo_9x16.mp4 \
         --size 1080x1920 --title SPHERE-LIVO \
         --subtitle "多鱼眼 LiDAR-惯性-视觉里程计" --footer "M2DGR gate_03"

   Use --size 1920x1080 for a slide. The map is drawn with a point z-buffer
   from an oblique camera that slowly turns around the map center; the
   trajectory so far is a cyan line, the current position a dot. The camera
   images, if extracted, are shown as a strip (portrait) or a 2x2 grid (landscape).
"""
import argparse
import os
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

CYAN = (40, 220, 255)
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
FONT_BOLD = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'


# ----------------------------------------------------------------- extract
def cloud_to_numpy(msg):
    """x, y, z (float32) and r, g, b (uint8) from a sensor_msgs/PointCloud2."""
    types = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}
    fields = {f.name: f for f in msg.fields}
    names = [n for n in ('x', 'y', 'z', 'rgb', 'rgba', 'r', 'g', 'b') if n in fields]
    dt = np.dtype({'names': names,
                   'formats': [('<' if not msg.is_bigendian else '>') + types[fields[n].datatype] for n in names],
                   'offsets': [fields[n].offset for n in names],
                   'itemsize': msg.point_step})
    arr = np.frombuffer(msg.data, dtype=dt, count=msg.width * msg.height)
    xyz = np.stack([arr['x'], arr['y'], arr['z']], axis=1).astype(np.float32)
    if 'rgb' in names or 'rgba' in names:
        packed = np.ascontiguousarray(arr['rgb' if 'rgb' in names else 'rgba']).view(np.uint32)
        rgb = np.stack([(packed >> 16) & 255, (packed >> 8) & 255, packed & 255], axis=1).astype(np.uint8)
    elif 'r' in names:
        rgb = np.stack([arr['r'], arr['g'], arr['b']], axis=1).astype(np.uint8)
    else:
        rgb = np.full((len(xyz), 3), 200, np.uint8)
    ok = np.isfinite(xyz).all(axis=1)
    return xyz[ok], rgb[ok]


def voxel_keys(xyz, voxel):
    k = np.floor(xyz / voxel).astype(np.int64) + (1 << 20)
    return (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]


def extract(args):
    import rosbag  # ROS1; only needed for this step

    pts, cols, times, traj = [], [], [], []
    img_t = {topic: [] for topic in args.image_topics}
    img_dir = os.path.splitext(args.out)[0] + '_images'
    topics = [args.cloud_topic, args.odom_topic] + list(args.image_topics)
    with rosbag.Bag(args.bag) as bag:
        t0 = None
        for topic, msg, t in bag.read_messages(topics=topics):
            t = t.to_sec()
            t0 = t if t0 is None else t0
            t = t0 + (t - t0) * args.rate
            if topic == args.cloud_topic:
                xyz, rgb = cloud_to_numpy(msg)
                if len(xyz) == 0:
                    continue
                _, first = np.unique(voxel_keys(xyz, args.voxel), return_index=True)
                pts.append(xyz[first])
                cols.append(rgb[first])
                times.append(np.full(len(first), t - t0))
            elif topic == args.odom_topic:
                p = msg.pose.pose.position
                traj.append((t - t0, p.x, p.y, p.z))
            else:
                cam = args.image_topics.index(topic)
                kept = img_t[topic]
                if kept and t - t0 - kept[-1] < 1.0 / args.image_rate:
                    continue
                os.makedirs(os.path.join(img_dir, f'cam{cam}'), exist_ok=True)
                path = os.path.join(img_dir, f'cam{cam}', f'{len(kept):06d}.jpg')
                if hasattr(msg, 'format'):  # CompressedImage
                    with open(path, 'wb') as f:
                        f.write(bytes(msg.data))
                else:  # raw Image, mono8 / bgr8 / rgb8
                    ch = 1 if msg.encoding in ('mono8', '8UC1') else 3
                    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
                    a = a.reshape(msg.height, msg.width, ch)
                    if msg.encoding == 'bgr8':
                        a = a[:, :, ::-1]
                    Image.fromarray(a.squeeze()).convert('RGB').save(path, quality=90)
                kept.append(t - t0)
    if not pts or not traj:
        sys.exit(f'no data on {args.cloud_topic} or {args.odom_topic}')
    pts, cols, times = np.concatenate(pts), np.concatenate(cols), np.concatenate(times)
    # keep the earliest observation of each voxel: that is when it appears
    order = np.argsort(times, kind='stable')
    _, first = np.unique(voxel_keys(pts[order], args.voxel), return_index=True)
    keep = order[first]
    keep = keep[np.argsort(times[keep], kind='stable')]
    np.savez_compressed(args.out, xyz=pts[keep], rgb=cols[keep], t=times[keep].astype(np.float32),
                        traj=np.array(traj, np.float64),
                        **{f'img_t{j}': np.array(img_t[tp], np.float64) for j, tp in enumerate(args.image_topics)})
    print(f'{len(keep)} map points, {len(traj)} poses, {[len(v) for v in img_t.values()]} images, '
          f'{times.max():.1f} s -> {args.out}')


# ----------------------------------------------------------------- render
def look_at(eye, target):
    f = target - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, [0.0, 0.0, 1.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    return np.stack([r, -u, f])  # rows: camera x (right), y (down), z (forward)


def project(R, eye, pts, fpx, cx, cy):
    pc = (pts - eye) @ R.T
    z = pc[:, 2]
    with np.errstate(divide='ignore', invalid='ignore'):
        u = fpx * pc[:, 0] / z + cx
        v = fpx * pc[:, 1] / z + cy
    return u, v, z


def splat(img, u, v, z, rgb, radius):
    h, w, _ = img.shape
    ok = (z > 0.1) & np.isfinite(u) & np.isfinite(v)
    u, v, z, rgb = u[ok], v[ok], z[ok], rgb[ok]
    order = np.argsort(-z)  # far first; nearer points overwrite
    u, v, rgb = u[order], v[order], rgb[order]
    ui, vi = np.round(u).astype(np.int32), np.round(v).astype(np.int32)
    for du in range(radius):
        for dv in range(radius):
            uu, vv = ui + du, vi + dv
            m = (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h)
            img[vv[m], uu[m]] = rgb[m]


def render(args):
    d = np.load(args.data)
    xyz, rgb, tp, traj = d['xyz'], d['rgb'], d['t'], d['traj']
    if len(xyz) > args.max_points:  # thin uniformly, keeping time order
        idx = np.sort(np.random.default_rng(0).choice(len(xyz), args.max_points, replace=False))
        xyz, rgb, tp = xyz[idx], rgb[idx], tp[idx]
    rgb = np.clip(rgb.astype(np.float32) * args.gain, 0, 255).astype(np.uint8)
    W, H = map(int, args.size.lower().split('x'))
    portrait = H > W

    # camera: oblique view of the whole map, slowly turning about its center
    lo, hi = np.percentile(xyz, 1, axis=0), np.percentile(xyz, 99, axis=0)
    center = (lo + hi) / 2
    center[2] = np.percentile(xyz[:, 2], 20)
    radius = np.linalg.norm((hi - lo)[:2]) / 2
    fov = np.radians(args.fov)
    fpx = (min(W, H) / 2) / np.tan(fov / 2)
    dist = radius / np.sin(fov / 2) * args.zoom
    elev = np.radians(args.elevation)
    t_end = float(max(tp.max(), traj[-1, 0]))
    n_run = int(round(t_end / args.speed * args.fps))
    n_hold = int(round(args.hold * args.fps))

    img_ts = [d[f'img_t{j}'] for j in range(6) if f'img_t{j}' in d.files]
    img_dir = os.path.splitext(args.data)[0] + '_images'
    ncam = len(img_ts)
    if ncam:  # camera cells: a strip along the bottom (portrait) or a 2x2 grid at the left (landscape)
        aspect = Image.open(os.path.join(img_dir, 'cam0', '000000.jpg')).size
        aspect = aspect[1] / aspect[0]
        if portrait:
            cw = int((W - 2 * 40 * min(W, H) / 1080 - (ncam - 1) * 8) / ncam)
            ch = int(cw * aspect)
            y0 = H - int(150 * min(W, H) / 1080) - ch - int(50 * min(W, H) / 1080)
            cells = [(int(40 * min(W, H) / 1080) + j * (cw + 8), y0) for j in range(ncam)]
        else:
            cw = int(W * 0.15)
            ch = int(cw * aspect)
            cols_ = 2 if ncam > 1 else 1
            rows_ = (ncam + cols_ - 1) // cols_
            y0 = H - int(110 * min(W, H) / 1080) - rows_ * ch - (rows_ - 1) * 8
            cells = [(int(56 * min(W, H) / 1080) + (j % cols_) * (cw + 8), y0 + (j // cols_) * (ch + 8))
                     for j in range(ncam)]

    def font(size, bold=False):
        try:
            return ImageFont.truetype(FONT_BOLD if bold else FONT, size, index=2)  # index 2: SC
        except OSError:
            return ImageFont.load_default()

    s = min(W, H) / 1080
    f_title, f_sub, f_small = font(int(64 * s), True), font(int(36 * s)), font(int(30 * s))
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                           '-s', f'{W}x{H}', '-r', str(args.fps), '-i', '-', '-c:v', 'libx264',
                           '-pix_fmt', 'yuv420p', '-crf', str(args.crf), '-preset', 'medium',
                           '-movflags', '+faststart', args.out], stdin=subprocess.PIPE)
    total = n_run + n_hold
    for k in range(total):
        prog = k / max(total - 1, 1)
        t = t_end * min(k / max(n_run - 1, 1), 1.0)
        az = np.radians(args.azimuth) + np.radians(args.turn) * prog
        eye = center + dist * np.array([np.cos(elev) * np.cos(az), np.cos(elev) * np.sin(az), np.sin(elev)])
        R = look_at(eye, center)
        cy = H * (0.45 if portrait and ncam else 0.52 if portrait else 0.5)
        cx = W * (0.6 if ncam and not portrait else 0.5)
        img = np.zeros((H, W, 3), np.uint8)
        n = np.searchsorted(tp, t, side='right')
        u, v, z = project(R, eye, xyz[:n], fpx, cx, cy)
        splat(img, u, v, z, rgb[:n], args.point_px)
        im = Image.fromarray(img)
        dr = ImageDraw.Draw(im)

        m = traj[:, 0] <= t
        if m.sum() >= 2:
            tu, tv, tz = project(R, eye, traj[m, 1:4], fpx, cx, cy)
            line = [(float(a), float(b)) for a, b, c in zip(tu, tv, tz) if c > 0.1]
            dr.line(line, fill=CYAN, width=max(3, int(5 * s)), joint='curve')
            r = int(11 * s)
            x0, y0 = line[-1]
            dr.ellipse([x0 - r, y0 - r, x0 + r, y0 + r], fill=(255, 255, 255), outline=CYAN, width=int(4 * s))

        # camera images at this time
        for j, (x, y) in enumerate(cells if ncam else []):
            i = np.searchsorted(img_ts[j], t, side='right') - 1
            if i >= 0:
                cam = Image.open(os.path.join(img_dir, f'cam{j}', f'{i:06d}.jpg')).convert('RGB')
                im.paste(cam.resize((cw, ch)), (x, y))
            dr.rectangle([x - 1, y - 1, x + cw, y + ch], outline=(150, 150, 150), width=1)

        # text
        pad = int(56 * s)
        top = int((130 if portrait else 48) * s)
        dr.rectangle([pad, top + int(10 * s), pad + int(8 * s), top + int(150 * s)], fill=CYAN)
        dr.text((pad + int(28 * s), top), args.title, font=f_title, fill=(255, 255, 255))
        if args.subtitle:
            dr.text((pad + int(28 * s), top + int(92 * s)), args.subtitle, font=f_sub, fill=(200, 200, 200))
        info = f'{args.footer}    t = {t:5.1f} s    {args.speed:g}× 速度'.strip()
        bw, bh = dr.textbbox((0, 0), info, font=f_small)[2:]
        by = H - int((150 if portrait else 56) * s)
        dr.text(((W - bw) / 2 if portrait else W - pad - bw, by), info, font=f_small, fill=(210, 210, 210))
        ff.stdin.write(im.tobytes())
        if k % 100 == 0:
            print(f'frame {k}/{total}', flush=True)
    ff.stdin.close()
    if ff.wait():
        sys.exit('ffmpeg failed')
    print('saved', args.out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    e = sub.add_parser('extract', help='recorded bag -> npz (needs ROS1 rosbag)')
    e.add_argument('bag')
    e.add_argument('out')
    e.add_argument('--cloud-topic', default='/cloud_registered')
    e.add_argument('--odom-topic', default='/aft_mapped_to_init')
    e.add_argument('--image-topics', nargs='*', default=[], help='camera topics to show, in display order')
    e.add_argument('--image-rate', type=float, default=10.0, help='images kept per second of data')
    e.add_argument('--rate', type=float, default=1.0, help='playback rate of the input bag during recording')
    e.add_argument('--voxel', type=float, default=0.05, help='map voxel size in m')
    r = sub.add_parser('render', help='npz -> mp4')
    r.add_argument('data')
    r.add_argument('out')
    r.add_argument('--size', default='1080x1920', help='WxH; 1080x1920 portrait, 1920x1080 landscape')
    r.add_argument('--fps', type=int, default=30)
    r.add_argument('--speed', type=float, default=4.0, help='data seconds per video second')
    r.add_argument('--hold', type=float, default=4.0, help='seconds of turning view after the end')
    r.add_argument('--title', default='SPHERE-LIVO')
    r.add_argument('--subtitle', default='多鱼眼 LiDAR-惯性-视觉里程计')
    r.add_argument('--footer', default='')
    r.add_argument('--elevation', type=float, default=50.0, help='view elevation in degrees')
    r.add_argument('--azimuth', type=float, default=-60.0, help='start azimuth in degrees')
    r.add_argument('--turn', type=float, default=60.0, help='total azimuth change in degrees')
    r.add_argument('--fov', type=float, default=45.0)
    r.add_argument('--zoom', type=float, default=0.85, help='<1 closer, >1 farther')
    r.add_argument('--point-px', type=int, default=2, help='point size in pixels')
    r.add_argument('--gain', type=float, default=1.0, help='color brightness factor')
    r.add_argument('--max-points', type=int, default=6_000_000)
    r.add_argument('--crf', type=int, default=18)
    a = ap.parse_args()
    extract(a) if a.cmd == 'extract' else render(a)


if __name__ == '__main__':
    main()
