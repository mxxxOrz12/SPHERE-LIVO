#!/usr/bin/env python3
"""Republish LiDAR scans with a reduced horizontal field of view during set periods.

For the LiDAR degeneracy study: during a window only a sector of the scan is
kept, as when the sensor faces a wall. Kept points are copied byte for byte, so
every field, the point order and the header stay the same and all methods
receive identical input. Windows are defined by scan stamps relative to
--origin (the stamp of the first scan in the bag), not by arrival time.

  --period 20 --duration 3 --first 15 --width 30   30-degree sector for 3 s
                                                   every 20 s, from 15 s on
  --duration 0                                     never (control)
"""
import argparse
import math

import numpy as np

TYPES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


def in_window(t, first, period, duration):
    """t: seconds since the origin."""
    return duration > 0 and t >= first and (t - first) % period < duration


def sector_mask(x, y, center_deg, width_deg):
    """Points whose azimuth in the LiDAR frame is within width/2 of the center."""
    c, s = math.cos(math.radians(center_deg)), math.sin(math.radians(center_deg))
    forward, left = c * x + s * y, -s * x + c * y
    with np.errstate(invalid='ignore'):
        return np.abs(np.arctan2(left, forward)) <= math.radians(width_deg) / 2


def crop(data, point_step, x_offset, y_offset, float_type, center_deg, width_deg):
    raw = np.frombuffer(data, np.uint8).reshape(-1, point_step)
    read = lambda o: np.ndarray(len(raw), float_type, data, o, (point_step,)).astype(np.float64)
    return raw[sector_mask(read(x_offset), read(y_offset), center_deg, width_deg)]


def main():
    import rospy
    from sensor_msgs.msg import PointCloud2

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--input', required=True)
    ap.add_argument('--output', required=True)
    ap.add_argument('--origin', type=float, required=True, help='stamp of the first scan in the bag, seconds')
    ap.add_argument('--first', type=float, default=15.0)
    ap.add_argument('--period', type=float, default=20.0)
    ap.add_argument('--duration', type=float, required=True)
    ap.add_argument('--center', type=float, default=0.0, help='sector center, degrees from +x in the LiDAR frame')
    ap.add_argument('--width', type=float, default=30.0)
    args = ap.parse_args(rospy.myargv()[1:])
    if args.period <= 0 or not 0 <= args.duration < args.period or not 0 < args.width <= 360:
        ap.error('need period > duration >= 0 and 0 < width <= 360')
    rospy.init_node('degrade_lidar', anonymous=True)
    pub = rospy.Publisher(args.output, PointCloud2, queue_size=100)

    def callback(msg):
        if in_window(msg.header.stamp.to_sec() - args.origin, args.first, args.period, args.duration):
            fields = {f.name: f for f in msg.fields}
            float_type = ('>' if msg.is_bigendian else '<') + TYPES[fields['x'].datatype]
            # row_step may include padding; the drivers used here have none.
            if len(msg.data) != msg.width * msg.height * msg.point_step:
                rospy.logfatal('padded clouds are not supported')
                rospy.signal_shutdown('padded cloud')
                return
            kept = crop(msg.data, msg.point_step, fields['x'].offset, fields['y'].offset, float_type,
                        args.center, args.width)
            rospy.loginfo('degraded scan %.6f: %d of %d points', msg.header.stamp.to_sec(), len(kept),
                          msg.width * msg.height)
            msg.height, msg.width = 1, len(kept)
            msg.row_step, msg.data = msg.point_step * len(kept), kept.tobytes()
        pub.publish(msg)

    rospy.Subscriber(args.input, PointCloud2, callback, queue_size=100, buff_size=1 << 26)
    rospy.spin()


if __name__ == '__main__':
    main()
