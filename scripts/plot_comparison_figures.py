#!/usr/bin/env python3
"""Comparison figures for group-meeting slides and the paper (SPHERE vs Omni).

White background, large text, one fixed colour per method:
  GT black, SPHERE blue, Omni orange, S-LIO green.

Subcommands
  overlay  selected patches of one frame drawn on the camera images, one row
           per method, coloured by incidence angle (<60, 60-90, >90 deg)
  hist     incidence-angle distribution of all selected patches of a run
  traj     top view of aligned trajectories + position error over time
  bars     mean +- std of a metric per sequence and method

Patch CSVs: SPHERE `debug/patch_dump: true` -> Log/result/<seq>_patches.csv;
Omni with scripts/omni_patch_dump.diff and OMNI_PATCH_DUMP=<file>.
Columns: timestamp,camera,u,v,incidence_deg.

Examples
  plot_comparison_figures.py overlay --time 1628.4 --runs SPHERE=s.csv Omni=o.csv \
      --images left.png third.png fourth.png fifth.png \
      --intrinsics 540.645,539.855,626.413,523.948,-0.070151,0.008586,-0.021969,0.007442 ... \
      --out overlay.png
  plot_comparison_figures.py hist --runs SPHERE=s.csv Omni=o.csv --out hist.png
  plot_comparison_figures.py traj --gt gt.tum --runs SPHERE=s.tum Omni=o.tum S-LIO=l.tum --out traj.png
  plot_comparison_figures.py bars --csv ate.csv --ylabel "ATE / mm" --out bars.png
      (ate.csv columns: sequence,method,mean,std)
"""
import argparse
import csv
import math
import sys

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

INK = "#111111"
MUTE = "#555555"
METHOD_COLORS = {"GT": "#111111", "SPHERE": "#257de0", "Omni": "#f47230", "S-LIO": "#00a888",
                 "O-LIO": "#8a8a8a", "FAST-LIVO2": "#6a4ce2"}
FALLBACK = ["#257de0", "#f47230", "#00a888", "#6a4ce2", "#ee7fac"]
ZONES = [(0, 60, "#9DC3F0", "< 60°"), (60, 90, "#f2a600", "60°–90°"), (90, 180, "#ec4647", "> 90°")]
FS = 20


def setup_fonts():
    names = {f.name for f in font_manager.fontManager.ttflist}
    for cand in ["Noto Sans CJK SC", "Noto Sans SC", "Source Han Sans SC", "WenQuanYi Zen Hei", "Microsoft YaHei",
                 "SimHei", "PingFang SC"]:
        if cand in names:
            plt.rcParams["font.family"] = [cand]
            break
    else:
        print("warning: no CJK font found; Chinese labels may not render", file=sys.stderr)
    plt.rcParams["axes.unicode_minus"] = False
    plt.rcParams["savefig.facecolor"] = "white"


def method_color(name, i):
    return METHOD_COLORS.get(name, FALLBACK[i % len(FALLBACK)])


def parse_runs(items):
    runs = []
    for item in items:
        if "=" not in item:
            sys.exit(f"--runs entries are NAME=PATH, got {item}")
        name, path = item.split("=", 1)
        runs.append((name, path))
    return runs


def read_patches(path):
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            rows.append((float(r["timestamp"]), int(r["camera"]), float(r["u"]), float(r["v"]),
                         float(r["incidence_deg"])))
    if not rows:
        sys.exit(f"no patches in {path}")
    return np.array(rows)


def nearest_frame(p, t):
    times = np.unique(p[:, 0])
    t0 = times[np.argmin(np.abs(times - t))]
    return t0, p[p[:, 0] == t0]


def zone_color(inc):
    for lo, hi, color, _ in ZONES:
        if lo <= inc < hi:
            return color
    return ZONES[-1][2]


def incidence_image(w, h, intr):
    fx, fy, cx, cy, k1, k2, k3, k4 = intr
    th = np.linspace(0, math.pi * 0.99, 20000)
    t2 = th * th
    rd = th * (1 + k1 * t2 + k2 * t2 ** 2 + k3 * t2 ** 3 + k4 * t2 ** 4)
    d = np.diff(rd)
    if np.any(d <= 0):
        n = int(np.argmax(d <= 0)) + 1
        th, rd = th[:n], rd[:n]
    u, v = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
    r = np.hypot((u - cx) / fx, (v - cy) / fy)
    return np.degrees(np.interp(r, rd, th, right=np.nan))


def cmd_overlay(a):
    setup_fonts()
    runs = parse_runs(a.runs)
    n_cam = len(a.images)
    intr = [tuple(float(x) for x in s.split(",")) for s in a.intrinsics] if a.intrinsics else None
    if intr and len(intr) != n_cam:
        sys.exit("--intrinsics needs one entry per image")
    imgs = [plt.imread(p) for p in a.images]
    imgs = [im if im.ndim == 2 else im[..., :3].mean(axis=2) for im in imgs]
    h0, w0 = imgs[0].shape[:2]
    fig, axes = plt.subplots(len(runs), n_cam, figsize=(4.6 * n_cam, 4.6 * h0 / w0 * len(runs) + 1.6),
                             dpi=150, squeeze=False)
    for r, (name, path) in enumerate(runs):
        t0, frame = nearest_frame(read_patches(path), a.time)
        total = len(frame)
        hi60 = np.mean(frame[:, 4] > 60) * 100 if total else 0
        hi90 = np.mean(frame[:, 4] > 90) * 100 if total else 0
        for c in range(n_cam):
            ax = axes[r, c]
            ax.imshow(imgs[c], cmap="gray", vmin=0, vmax=imgs[c].max() or 1, alpha=0.75)
            if intr:
                inc = incidence_image(imgs[c].shape[1], imgs[c].shape[0], intr[c])
                ax.contour(inc, levels=[60, 90], colors=["white", "white"], linewidths=[1.2, 2.0],
                           linestyles=["--", "-"])
            pts = frame[frame[:, 1] == c]
            for _, _, u, v, inc_deg in pts:
                ax.plot(u, v, "s", ms=7, mfc=zone_color(inc_deg), mec="white", mew=1.0)
            ax.set_xticks([]); ax.set_yticks([])
            ax.set_xlim(0, imgs[c].shape[1]); ax.set_ylim(imgs[c].shape[0], 0)
            if r == 0 and a.camera_names:
                ax.set_title(a.camera_names[c], fontsize=FS, color=INK)
            if c == 0:
                ax.set_ylabel(name, fontsize=FS + 2, color=INK)
        axes[r, n_cam - 1].text(1.02, 0.5, f"共 {total} 个\n>60°：{hi60:.0f}%\n>90°：{hi90:.0f}%",
                                transform=axes[r, n_cam - 1].transAxes, fontsize=FS - 2, color=INK, va="center")
    handles = [Patch(facecolor=col, edgecolor="#888888", label=lab) for _, _, col, lab in ZONES]
    if intr:
        handles.append(Line2D([0], [0], color="#888888", lw=2, label="白实线：90° 入射角"))
    fig.legend(handles=handles, loc="lower center", ncol=len(handles), fontsize=FS - 2, frameon=False)
    fig.subplots_adjust(left=0.04, right=0.9, top=0.93, bottom=0.12, wspace=0.03, hspace=0.05)
    fig.savefig(a.out)
    print(f"wrote {a.out}")


def cmd_hist(a):
    setup_fonts()
    runs = parse_runs(a.runs)
    bins = np.arange(0, 112, 5)
    fig, ax = plt.subplots(figsize=(11, 6.5), dpi=150)
    for i, (name, path) in enumerate(runs):
        inc = read_patches(path)[:, 4]
        w = np.ones_like(inc) * 100.0 / len(inc)
        ax.hist(inc, bins=bins, weights=w, histtype="step", lw=3, color=method_color(name, i),
                label=f"{name}（>60° {np.mean(inc > 60) * 100:.0f}%，>90° {np.mean(inc > 90) * 100:.1f}%）")
    ax.axvline(90, color=INK, ls="--", lw=2)
    ax.text(91, ax.get_ylim()[1] * 0.92, "90°", fontsize=FS, color=INK)
    ax.set_xlabel("补丁中心入射角（°）", fontsize=FS + 2, color=INK)
    ax.set_ylabel("占全部补丁的比例（%）", fontsize=FS + 2, color=INK)
    ax.tick_params(labelsize=FS - 2, colors=INK)
    ax.grid(True, color="#E3E3E3")
    for s in ["top", "right"]:
        ax.spines[s].set_visible(False)
    ax.legend(fontsize=FS - 2, frameon=False, loc="upper left")
    fig.tight_layout()
    fig.savefig(a.out)
    print(f"wrote {a.out}")


def read_tum(path):
    data = []
    with open(path) as f:
        for line in f:
            if not line.strip() or line.startswith("#"):
                continue
            v = line.split()
            data.append([float(x) for x in v[:4]])
    return np.array(data)


def associate(t_ref, t_est, max_dt):
    idx = np.searchsorted(t_ref, t_est)
    idx = np.clip(idx, 1, len(t_ref) - 1)
    left = t_ref[idx - 1]
    right = t_ref[idx]
    idx = np.where(np.abs(t_est - left) < np.abs(t_est - right), idx - 1, idx)
    ok = np.abs(t_ref[idx] - t_est) <= max_dt
    return idx[ok], np.nonzero(ok)[0]


def align_se3(src, dst):
    """R, t minimising |R src + t - dst| (Umeyama without scale)."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    cov = (dst - mu_d).T @ (src - mu_s) / len(src)
    U, _, Vt = np.linalg.svd(cov)
    S = np.eye(3)
    if np.linalg.det(U @ Vt) < 0:
        S[2, 2] = -1
    R = U @ S @ Vt
    return R, mu_d - R @ mu_s


def cmd_traj(a):
    setup_fonts()
    gt = read_tum(a.gt)
    runs = parse_runs(a.runs)
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(18, 7.5), dpi=150, gridspec_kw=dict(width_ratios=[1, 1.25]))
    ax1.plot(gt[:, 1], gt[:, 2], color=METHOD_COLORS["GT"], lw=4, alpha=0.35, label="真值")
    t_first = gt[0, 0]
    for i, (name, path) in enumerate(runs):
        est = read_tum(path)
        gi, ei = associate(gt[:, 0], est[:, 0], a.max_dt)
        if len(gi) < 10:
            sys.exit(f"{name}: fewer than 10 matched poses; check timestamps")
        R, t = align_se3(est[ei, 1:4], gt[gi, 1:4])
        p = est[:, 1:4] @ R.T + t
        err = np.linalg.norm(p[ei] - gt[gi, 1:4], axis=1)
        rmse = math.sqrt(np.mean(err ** 2)) * 1000
        col = method_color(name, i)
        ax1.plot(p[:, 0], p[:, 1], color=col, lw=2, label=f"{name}（ATE {rmse:.0f} mm）")
        ax2.plot(est[ei, 0] - t_first, err * 1000, color=col, lw=2, label=name)
    ax1.set_aspect("equal", adjustable="datalim")
    ax1.set_xlabel("x（m）", fontsize=FS + 2, color=INK)
    ax1.set_ylabel("y（m）", fontsize=FS + 2, color=INK)
    ax1.legend(fontsize=FS - 2, frameon=False, loc="best")
    ax2.set_xlabel("时间（s）", fontsize=FS + 2, color=INK)
    ax2.set_ylabel("位置误差（mm）", fontsize=FS + 2, color=INK)
    for ax in (ax1, ax2):
        ax.tick_params(labelsize=FS - 2, colors=INK)
        ax.grid(True, color="#E3E3E3")
        for s in ["top", "right"]:
            ax.spines[s].set_visible(False)
    if a.title:
        fig.suptitle(a.title, fontsize=FS + 4, color=INK)
    fig.tight_layout()
    fig.savefig(a.out)
    print(f"wrote {a.out}")


def cmd_bars(a):
    setup_fonts()
    rows = list(csv.DictReader(open(a.csv)))
    seqs = list(dict.fromkeys(r["sequence"] for r in rows))
    methods = list(dict.fromkeys(r["method"] for r in rows))
    val = {(r["sequence"], r["method"]): (float(r["mean"]), float(r.get("std") or 0)) for r in rows}
    x = np.arange(len(seqs))
    w = 0.8 / len(methods)
    fig, ax = plt.subplots(figsize=(max(9, 2.6 * len(seqs)), 6.5), dpi=150)
    for i, m in enumerate(methods):
        means = [val.get((s, m), (np.nan, 0))[0] for s in seqs]
        stds = [val.get((s, m), (np.nan, 0))[1] for s in seqs]
        ax.bar(x + (i - (len(methods) - 1) / 2) * w, means, w * 0.92, yerr=stds, capsize=5,
               color=method_color(m, i), edgecolor="white", linewidth=2, label=m,
               error_kw=dict(ecolor=INK, lw=1.5))
        for xi, mv in zip(x, means):
            if not np.isnan(mv):
                ax.text(xi + (i - (len(methods) - 1) / 2) * w, mv * 1.02, f"{mv:.0f}", ha="center",
                        va="bottom", fontsize=FS - 4, color=INK)
    ax.set_xticks(x)
    ax.set_xticklabels(seqs, fontsize=FS, color=INK)
    ax.set_ylabel(a.ylabel, fontsize=FS + 2, color=INK)
    ax.tick_params(axis="y", labelsize=FS - 2, colors=INK)
    ax.grid(True, axis="y", color="#E3E3E3")
    ax.set_axisbelow(True)
    for s in ["top", "right"]:
        ax.spines[s].set_visible(False)
    ax.legend(fontsize=FS - 2, frameon=False, ncol=len(methods), loc="upper left")
    fig.tight_layout()
    fig.savefig(a.out)
    print(f"wrote {a.out}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    o = sub.add_parser("overlay")
    o.add_argument("--time", type=float, required=True, help="frame time (s); nearest dumped frame is used")
    o.add_argument("--runs", nargs="+", required=True)
    o.add_argument("--images", nargs="+", required=True, help="one image per camera, camera index order")
    o.add_argument("--camera-names", nargs="+")
    o.add_argument("--intrinsics", nargs="+", help="fx,fy,cx,cy,k1,k2,k3,k4 per camera (draws 60/90 deg lines)")
    o.add_argument("--out", required=True)
    h = sub.add_parser("hist")
    h.add_argument("--runs", nargs="+", required=True)
    h.add_argument("--out", required=True)
    t = sub.add_parser("traj")
    t.add_argument("--gt", required=True)
    t.add_argument("--runs", nargs="+", required=True)
    t.add_argument("--max-dt", type=float, default=0.02)
    t.add_argument("--title")
    t.add_argument("--out", required=True)
    b = sub.add_parser("bars")
    b.add_argument("--csv", required=True)
    b.add_argument("--ylabel", default="ATE（mm）")
    b.add_argument("--out", required=True)
    a = p.parse_args()
    {"overlay": cmd_overlay, "hist": cmd_hist, "traj": cmd_traj, "bars": cmd_bars}[a.cmd](a)


if __name__ == "__main__":
    main()
