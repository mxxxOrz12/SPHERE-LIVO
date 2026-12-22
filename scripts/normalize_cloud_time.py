#!/usr/bin/env python3
"""Republish LiDAR scans with per-point times that every baseline reads correctly.

Baselines interpret the per-point time field differently (seconds or
microseconds, offsets from the scan start or end), and FAST-LIO2 has no Hesai
reader. This node writes one common Velodyne layout:

  x y z intensity (float32), time (float32, microseconds from scan start, >= 0),
  ring (uint16); points in time order; header.stamp = scan start.

Absolute point times are unchanged. Input units are explicit, never guessed:

  --field time --unit s        M2DGR /velodyne_points (offsets from the stamp)
  --field timestamp --unit s --absolute   Hesai XT32 (absolute epoch seconds)
  --field t --unit ns          Ouster (offsets from the stamp)

Use the output as a Velodyne cloud with times in microseconds.
"""
import argparse

import numpy as np

TYPES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}
NS = {'s': 1e9, 'ms': 1e6, 'us': 1e3, 'ns': 1.0}
OUT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'), ('time', '<f4'), ('ring', '<u2')])


def normalize(points, stamp_ns, field, unit, absolute):
    """Structured points -> (points in OUT layout, scan start in ns)."""
    points = points[np.isfinite(points['x']) & np.isfinite(points['y']) & np.isfinite(points['z'])]
    if len(points) == 0:
        return np.empty(0, OUT), stamp_ns
    raw = points[field]
    if absolute:
        # Subtract whole seconds first: epoch seconds in ns exceed float64 precision.
        per_second = 1e9 / NS[unit]
        second = int(np.floor(float(raw.min()) / per_second))
        offset = (raw.astype(np.float64) - second * per_second) * NS[unit]
        base = second * 1_000_000_000
    else:
        offset = raw.astype(np.float64) * NS[unit]
        base = stamp_ns
    earliest = int(np.floor(offset.min()))
    order = np.argsort(offset, kind='stable')
    out = np.empty(len(points), OUT)
    for name in ('x', 'y', 'z', 'intensity', 'ring'):
        out[name] = points[name][order]
    out['time'] = (offset[order] - earliest) / 1e3
    return out, base + earliest


def main():
    import rospy
    from sensor_msgs.msg import PointCloud2, PointField

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--input', required=True)
    ap.add_argument('--output', required=True)
    ap.add_argument('--field', required=True)
    ap.add_argument('--unit', required=True, choices=sorted(NS))
    ap.add_argument('--absolute', action='store_true', help='the field holds epoch times, not offsets')
    ap.add_argument('--max-span-ms', type=float, default=120.0, help='stop if a scan spans more than this')
    ap.add_argument('--min-span-ms', type=float, default=50.0, help='stop if a scan spans less than this')
    args = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node('normalize_cloud_time', anonymous=True)
    pub = rospy.Publisher(args.output, PointCloud2, queue_size=100)
    fields = [PointField(n, OUT.fields[n][1], {'<f4': 7, '<u2': 4}[OUT[n].str], 1) for n in OUT.names]

    def callback(msg):
        used = [f for f in msg.fields if f.name in ('x', 'y', 'z', 'intensity', 'ring', args.field)]
        dtype = np.dtype({'names': [f.name for f in used],
                          'formats': [('>' if msg.is_bigendian else '<') + TYPES[f.datatype] for f in used],
                          'offsets': [f.offset for f in used], 'itemsize': msg.point_step})
        points = np.frombuffer(msg.data, dtype=dtype, count=msg.width * msg.height)
        out, start = normalize(points, msg.header.stamp.to_nsec(), args.field, args.unit, args.absolute)
        if len(out) == 0:
            return
        span = float(out['time'][-1]) / 1e3
        if not args.min_span_ms <= span <= args.max_span_ms:
            rospy.logfatal('scan spans %.6f ms: wrong --field, --unit or --absolute', span)
            rospy.signal_shutdown('unexpected scan span')
            return
        res = PointCloud2(height=1, width=len(out), fields=fields, is_bigendian=False,
                          point_step=OUT.itemsize, row_step=OUT.itemsize * len(out), is_dense=True,
                          data=out.tobytes())
        res.header.frame_id = msg.header.frame_id
        res.header.stamp = rospy.Time(start // 1_000_000_000, start % 1_000_000_000)
        pub.publish(res)

    rospy.Subscriber(args.input, PointCloud2, callback, queue_size=100, buff_size=1 << 26)
    rospy.spin()


if __name__ == '__main__':
    main()
