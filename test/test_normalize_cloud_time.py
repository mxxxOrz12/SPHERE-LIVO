#!/usr/bin/env python3
"""Checks for scripts/normalize_cloud_time.py (numpy only): python3 test/test_normalize_cloud_time.py"""
import os
import sys

import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from normalize_cloud_time import normalize  # noqa: E402

rng = np.random.default_rng(3)
N, STAMP = 60000, 1628059246_278812345


def make(time_type):
    p = np.zeros(N, [('x', 'f4'), ('y', 'f4'), ('z', 'f4'), ('intensity', 'f4'), ('ring', 'u2'), ('tt', time_type)])
    p['x'], p['y'], p['z'] = rng.normal(size=(3, N)) * 20
    p['intensity'] = np.arange(N)  # point identity
    p['ring'] = np.arange(N) % 32
    return p


def check(name, p, true_ns, unit, absolute, tol_ns):
    out, start = normalize(p, STAMP, 'tt', unit, absolute)
    ids = out['intensity'].astype(int)
    err = np.abs((start - STAMP) + out['time'].astype(np.float64) * 1e3 - (true_ns[ids] - STAMP)).max()
    assert len(out) == N and (np.sort(ids) == np.arange(N)).all(), name
    assert (out['x'] == p['x'][ids]).all() and (out['ring'] == p['ring'][ids]).all(), name
    assert out['time'][0] >= 0 and (np.diff(out['time']) >= 0).all() and out['time'][-1] > 9e4, name
    assert err <= tol_ns, (name, err)
    print(f'{name}: largest absolute time error {err:.0f} ns')


# M2DGR: seconds from the scan END, -100 ms to +0.6 ms, unordered
offset = rng.uniform(-0.100, 0.0006, N)
p = make('f4'); p['tt'] = offset
check('velodyne, seconds, end stamp', p, STAMP + np.round(p['tt'].astype(np.float64) * 1e9).astype(np.int64), 's', False, 20)
# Hesai XT32: absolute epoch seconds in float64 (resolution about 240 ns)
p = make('f8'); p['tt'] = STAMP / 1e9 + rng.uniform(0, 0.1, N)
sec = np.floor(p['tt']).astype(np.int64)
check('hesai, epoch seconds', p, sec * 10**9 + np.round((p['tt'] - sec) * 1e9).astype(np.int64), 's', True, 20)
# Ouster: nanoseconds from the scan start
p = make('u4'); p['tt'] = rng.integers(0, 99_900_000, N)
check('ouster, nanoseconds', p, STAMP + p['tt'].astype(np.int64), 'ns', False, 20)
# A wrong unit must be visible as a wrong span (the node stops on it)
p = make('f4'); p['tt'] = offset
out, _ = normalize(p, STAMP, 'tt', 'us', False)
assert out['time'][-1] / 1e3 < 50
bad = make('f4'); bad['tt'] = offset; bad['x'][:10] = np.nan
assert len(normalize(bad, STAMP, 'tt', 's', False)[0]) == N - 10
print('all cloud time checks passed')
