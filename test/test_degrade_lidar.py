#!/usr/bin/env python3
"""Checks for scripts/degrade_lidar.py (numpy only): python3 test/test_degrade_lidar.py"""
import os
import sys

import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from degrade_lidar import crop, in_window  # noqa: E402

rng = np.random.default_rng(5)
layout = np.dtype({'names': ['x', 'y', 'z', 'intensity', 't', 'ring'], 'formats': ['<f4', '<f4', '<f4', '<f4', '<u4', 'u1'],
                   'offsets': [0, 4, 8, 16, 20, 26], 'itemsize': 48})
p = np.zeros(20000, layout)
az = rng.uniform(-np.pi, np.pi, len(p)); r = rng.uniform(1, 40, len(p))
p['x'], p['y'], p['z'] = r * np.cos(az), r * np.sin(az), rng.normal(size=len(p))
p['t'] = np.arange(len(p)); p['ring'] = np.arange(len(p)) % 128
p['x'][:50] = np.nan
raw = np.frombuffer(p.tobytes(), np.uint8).reshape(-1, 48).copy()
raw[:, 40:] = rng.integers(0, 256, (len(raw), 8))  # padding bytes
data = raw.tobytes()
for center, width in ((0, 30), (90, 30), (180, 70), (-175, 40), (0, 360)):
    kept = crop(data, 48, 0, 4, '<f4', center, width)
    out = np.frombuffer(kept.tobytes(), layout)
    d = np.abs((np.degrees(az) - center + 180) % 360 - 180)
    want = d <= width / 2
    want[:50] = False
    near = np.abs(d - width / 2) < 1e-3
    got = np.isin(p['t'], out['t'])
    assert (got == want)[~near].all(), (center, width)
    assert (np.diff(out['t'].astype(np.int64)) > 0).all()          # order kept
    assert (kept == raw[got]).all()                                 # bytes unchanged, padding included
t = np.arange(0, 100, 0.1)
w = np.array([in_window(x, 15, 20, 3) for x in t])
assert not w[t < 14.95].any() and abs(w.sum() - 5 * 30) <= 5 and not any(in_window(x, 15, 20, 0) for x in t)
print('all LiDAR degradation checks passed')
