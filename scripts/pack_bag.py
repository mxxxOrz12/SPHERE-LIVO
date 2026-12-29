#!/usr/bin/env python3
"""Pack a Livox + camera + IMU bag into small files, and unpack them into a bag.

  python3 pack_bag.py pack  Retail_Street.bag out_dir    (needs ROS python)
  python3 pack_bag.py unpack out_dir packed.bag

Points are stored in steps of 4 mm (beyond 131 m dropped), point times in steps
of 2 us, images as JPEG quality 95. Header stamps, IMU values and the recording
times of all messages are kept exactly. Every file stays below --max-mb.
"""
import argparse
import glob
import io
import os
import zipfile

import numpy as np
from PIL import Image

POINT = np.dtype([('t', '<u2'), ('x', '<i2'), ('y', '<i2'), ('z', '<i2'), ('r', 'u1'), ('g', 'u1'), ('l', 'u1')])
LIDAR, IMU, IMAGE = '/livox/lidar', '/livox/imu', '/left_camera/image'
STEP, TIME_STEP = 0.004, 2000  # m, ns


class Writer:
    def __init__(self, folder, limit):
        self.folder, self.limit, self.part, self.size, self.zip = folder, limit, -1, limit, None

    def add(self, name, data):
        if self.size + len(data) > self.limit:
            if self.zip:
                self.zip.close()
            self.part += 1
            self.size = 0
            self.zip = zipfile.ZipFile(os.path.join(self.folder, f'part{self.part:02d}.zip'), 'w', zipfile.ZIP_STORED)
        self.zip.writestr(name, data)
        self.size += len(data) + 200


def compress(array):
    import lzma
    # one byte plane after another: neighboring points share their high bytes
    raw = array.view('u1').reshape(len(array), -1).T.tobytes() if len(array) else b''
    return lzma.compress(raw, preset=1)


def pack(args):
    import rosbag

    os.makedirs(args.out, exist_ok=True)
    w = Writer(args.out, args.max_mb * 1000000)
    imu, scans, images = [], [], []
    with rosbag.Bag(args.bag) as bag:
        for topic, m, t in bag.read_messages(topics=[LIDAR, IMU, IMAGE]):
            stamp, t = m.header.stamp.to_nsec(), t.to_nsec()
            if topic == IMU:
                g, a = m.angular_velocity, m.linear_acceleration
                imu.append((stamp, t, g.x, g.y, g.z, a.x, a.y, a.z))
            elif topic == LIDAR:
                p = np.array([(q.offset_time, q.x, q.y, q.z, q.reflectivity, q.tag, q.line) for q in m.points], float)
                p = p[np.abs(p[:, 1:4]).max(axis=1) < 131] if len(p) else p.reshape(0, 7)
                a = np.empty(len(p), POINT)
                a['t'] = np.round(p[:, 0] / TIME_STEP)
                for k, c in enumerate('xyz'):
                    a[c] = np.round(p[:, 1 + k] / STEP)
                a['r'], a['g'], a['l'] = p[:, 4], p[:, 5], p[:, 6]
                w.add(f'scan/{len(scans):06d}.xz', compress(a))
                scans.append((stamp, t, m.timebase, len(a)))
            else:
                x = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :3 * m.width].reshape(m.height, m.width, 3)
                if m.encoding not in ('rgb8', 'bgr8'):
                    raise SystemExit('unsupported image encoding ' + m.encoding)
                f = io.BytesIO()
                Image.fromarray(x if m.encoding == 'rgb8' else x[:, :, ::-1]).save(f, 'JPEG', quality=95, subsampling=0)
                w.add(f'image/{len(images):06d}.jpg', f.getvalue())
                images.append((stamp, t))
    f = io.BytesIO()
    first = lambda rows: np.array([r[:2] for r in rows], np.int64).reshape(-1, 2)
    np.savez_compressed(f, imu_time=first(imu), imu=np.array([r[2:] for r in imu]), image_time=first(images),
                        scan_time=np.array(scans, np.int64).reshape(-1, 4))
    w.add('index.npz', f.getvalue())
    w.zip.close()
    print(f'{len(scans)} scans, {len(images)} images, {len(imu)} IMU messages')
    for path in sorted(glob.glob(os.path.join(args.out, 'part*.zip'))):
        print(f'{path}: {os.path.getsize(path) / 1e6:.0f} MB')


def unpack(args):
    import lzma

    import rosbag
    import rospy
    from livox_ros_driver.msg import CustomMsg, CustomPoint
    from sensor_msgs.msg import Image as RosImage
    from sensor_msgs.msg import Imu

    names = {}
    for path in sorted(glob.glob(os.path.join(args.bag, 'part*.zip'))):
        z = zipfile.ZipFile(path)
        names.update({n: z for n in z.namelist()})
    d = np.load(io.BytesIO(names['index.npz'].read('index.npz')))
    stamp = lambda ns: rospy.Time(int(ns) // 10 ** 9, int(ns) % 10 ** 9)
    events = [(t, 0, i) for i, t in enumerate(d['imu_time'][:, 1])] + \
             [(t, 1, i) for i, t in enumerate(d['scan_time'][:, 1])] + \
             [(t, 2, i) for i, t in enumerate(d['image_time'][:, 1])]
    with rosbag.Bag(args.out, 'w') as bag:
        for t, kind, i in sorted(events):
            if kind == 0:
                m, topic, v = Imu(), IMU, d['imu'][i]
                m.header.stamp = stamp(d['imu_time'][i, 0])
                m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = v[:3]
                m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = v[3:]
            elif kind == 1:
                name, n = f'scan/{i:06d}.xz', int(d['scan_time'][i, 3])
                raw = np.frombuffer(lzma.decompress(names[name].read(name)), np.uint8)
                a = np.ascontiguousarray(raw.reshape(POINT.itemsize, n).T).view(POINT).reshape(-1)
                m, topic = CustomMsg(), LIDAR
                m.header.stamp, m.timebase, m.point_num = stamp(d['scan_time'][i, 0]), int(d['scan_time'][i, 2]), n
                m.points = [CustomPoint(p[0] * TIME_STEP, p[1] * STEP, p[2] * STEP, p[3] * STEP, p[4], p[5], p[6])
                            for p in a.tolist()]
            else:
                name = f'image/{i:06d}.jpg'
                x = np.asarray(Image.open(io.BytesIO(names[name].read(name))).convert('RGB'))
                m, topic = RosImage(), IMAGE
                m.header.stamp = stamp(d['image_time'][i, 0])
                m.height, m.width, m.encoding, m.step, m.data = x.shape[0], x.shape[1], 'rgb8', 3 * x.shape[1], x.tobytes()
            bag.write(topic, m, stamp(t))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=['pack', 'unpack'])
    ap.add_argument('bag', help='the bag (pack) or the folder of packed files (unpack)')
    ap.add_argument('out')
    ap.add_argument('--max-mb', type=int, default=200)
    args = ap.parse_args()
    (pack if args.mode == 'pack' else unpack)(args)


if __name__ == '__main__':
    main()
