#!/usr/bin/env python
"""Absolute trajectory error (TUM-style) of RGBDTAM keyframe trajectories.

Associates estimated keyframe timestamps with ground truth (|dt| < 0.02 s), aligns with a
rigid SE(3) transform (Horn/Umeyama, no scale: RGB-D is metric) and reports translational RMSE.
Prints [demo] RESULT: PASS if the best available trajectory has RMSE < --max and the
reconstruction has points.
"""
from __future__ import print_function
import argparse
import os
import sys
import numpy as np


def read(path):
    d = {}
    for line in open(path):
        if line.startswith('#') or not line.strip():
            continue
        v = [float(x) for x in line.split()]
        d[v[0]] = np.array(v[1:4])
    return d


def associate(est, gt, max_dt=0.02):
    gts = np.array(sorted(gt.keys()))
    a, b = [], []
    for t in sorted(est.keys()):
        i = np.argmin(np.abs(gts - t))
        if abs(gts[i] - t) < max_dt:
            a.append(est[t])
            b.append(gt[gts[i]])
    return np.array(a), np.array(b)


def align(model, data, scale=False):
    """Umeyama: find s,R,t minimising |data - (s R model + t)|."""
    mu_m, mu_d = model.mean(0), data.mean(0)
    m, d = model - mu_m, data - mu_d
    U, S, Vt = np.linalg.svd(d.T.dot(m) / len(m))
    W = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        W[2, 2] = -1
    R = U.dot(W).dot(Vt)
    s = np.trace(np.diag(S).dot(W)) / (m ** 2).sum(1).mean() if scale else 1.0
    t = mu_d - s * R.dot(mu_m)
    err = data - (s * R.dot(model.T).T + t)
    return np.sqrt((err ** 2).sum(1).mean()), s


def main():
    p = argparse.ArgumentParser()
    p.add_argument('gt')
    p.add_argument('est', nargs='+')
    p.add_argument('--max', type=float, default=0.10)
    p.add_argument('--min-points', type=int, default=0)
    a = p.parse_args()
    gt = read(a.gt)
    best = None
    for f in a.est:
        if not os.path.isfile(f):
            print('[ate] %s: missing' % f)
            continue
        est = read(f)
        A, B = associate(est, gt)
        if len(A) < 3:
            print('[ate] %s: only %d associated poses' % (os.path.basename(f), len(A)))
            continue
        rmse, _ = align(A, B)
        rmse_s, s = align(A, B, scale=True)
        length = np.linalg.norm(np.diff(B, axis=0), axis=1).sum()
        print('[ate] %s: %d keyframes (%d associated), gt path %.2f m, ATE RMSE SE3 %.4f m, Sim3 %.4f m (s=%.3f)'
              % (os.path.basename(f), len(est), len(A), length, rmse, rmse_s, s))
        if best is None or rmse < best[0]:
            best = (rmse, os.path.basename(f), len(A))
    if best is None:
        print('[demo] RESULT: FAIL (no trajectory)')
        sys.exit(1)
    ok = best[0] < a.max and a.min_points > 0
    print('[demo] best: %s ATE %.4f m over %d keyframes; reconstruction points %d; threshold %.3f m'
          % (best[1], best[0], best[2], a.min_points, a.max))
    print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'))
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
