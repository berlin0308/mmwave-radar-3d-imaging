"""Radar 3D points and GRT's occupancy at one moment, from above, on the LiDAR scan. A sample for the talk.

    python -m src.report.points_vs_grt /data/berlin/grt/2026-11-03.17-01-12 --trace data/raw/2026-11-03.17-01-12 --time 95 --out figures/points_vs_grt_scotty.png

Left: the camera frame. Middle: the CFAR detections of `--accumulate` radar frames, through the joint calibration.
Right: GRT's first occupied cell per direction, above the ground, from one frame. The LiDAR scan is in gray in both.
"""
import argparse, os, subprocess

import numpy as np

from ..radar import RadarTrace, detect, to_xyz
from ..calib.lidar import LidarTrace
from ..calib.transform import RadarToLidar
from ..grt.occupancy import GridGeometry


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("dump"); ap.add_argument("--trace", required=True); ap.add_argument("--time", type=float, required=True, help="seconds into the camera video")
    ap.add_argument("--accumulate", type=int, default=10); ap.add_argument("--threshold", type=float, default=0.9); ap.add_argument("--z-min", type=float, default=-0.8)
    ap.add_argument("--snr", type=float, default=12.0); ap.add_argument("--out", required=True)
    a = ap.parse_args(); tr = RadarTrace(a.trace); lt = LidarTrace(a.trace); T = RadarToLidar.load_joint(trace=a.trace); G = GridGeometry(a.trace)
    ts = np.load(os.path.join(a.dump, "ts.npy")); cam_ts = np.fromfile(os.path.join(a.trace, "camera", "ts"), "<f8"); kc = int(np.searchsorted(cam_ts, cam_ts[0] + a.time)); t0 = cam_ts[kc]
    kd = int(np.abs(ts - t0).argmin()); kr = tr.index_at(t0); kl = lt.index_at(t0)
    png = a.out + "._frame.png"; subprocess.run(["ffmpeg", "-v", "error", "-y", "-ss", f"{kc / 30:.3f}", "-i", os.path.join(a.trace, "camera", "video.avi"), "-frames:v", "1", "-vf", "scale=960:-1", png], check=True)
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    img = plt.imread(png); os.remove(png)
    pts = np.concatenate([detect(tr.frame(k), tr.params)[0] for k in range(kr, kr + a.accumulate)]); pts = pts[pts["snr"] > a.snr]; xyz_c = T(to_xyz(pts))
    lid = lt.xyz(kl); lid = lid[lid[:, 2] > a.z_min]
    occ = np.asarray(np.load(os.path.join(a.dump, "occ3d_logit.npy"), mmap_mode="r")[kd], np.float32) > np.log(a.threshold / (1 - a.threshold))
    el, az = np.nonzero(occ.any(axis=-1)); xyz_g = G.xyz(np.stack([el, az, occ.argmax(axis=-1)[el, az]], axis=1)); xyz_g = xyz_g[xyz_g[:, 2] > a.z_min]
    box = lambda p: (np.abs(p[:, 1]) < 9) & (-p[:, 0] > 0) & (-p[:, 0] < 10)
    fig, ax = plt.subplots(1, 3, figsize=(13.0, 3.9), constrained_layout=True, gridspec_kw=dict(width_ratios=[1.25, 1, 1]))
    ax[0].imshow(img); ax[0].set_xticks([]); ax[0].set_yticks([]); ax[0].set_title("photo", fontsize=12, fontweight="bold")
    for axx, p, col, s, title, note in [(ax[1], xyz_c, "#ff3b30", 26, "radar 3D points", f"{int(box(xyz_c).sum())} points from {a.accumulate} frames ({a.accumulate / 20:.1f} s)"),
                                        (ax[2], xyz_g, "#b8860b", 9, "GRT (learned radar)", f"{int(box(xyz_g).sum())} occupied cells from one frame")]:
        axx.scatter(-lid[:, 1], -lid[:, 0], s=.5, c="#c4cbd3", linewidths=0); axx.scatter(-p[:, 1], -p[:, 0], s=s, c=col, edgecolors="white" if s > 20 else "none", linewidths=.6)
        axx.set_aspect("equal"); axx.set_xlim(-9, 9); axx.set_ylim(0, 10); axx.set_xlabel(f"right (m). {note}", fontsize=9.5); axx.set_title(title, fontsize=12, fontweight="bold")
        axx.plot(0, 0, marker="^", ms=9, color="black"); axx.text(0.4, 0.15, "rig", fontsize=9); axx.spines[["top", "right"]].set_visible(False)
    ax[1].set_ylabel("forward (m)"); ax[2].scatter([], [], s=12, c="#c4cbd3", label="LiDAR scan"); ax[2].legend(loc="upper right", fontsize=9, frameon=False)
    fig.savefig(a.out, dpi=200); print("saved", a.out, "| radar frame", kr, "GRT frame", kd, f"({ts[kd] - t0:+.2f} s)")


if __name__ == "__main__":
    main()
