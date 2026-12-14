"""Does the photo make the filled depth better or worse? One figure for the day walk and the night walk.

    python -m src.fusion.orbit_dense_effect --json figures/orbit_dense_day_night.json --out figures/orbit_dense_effect.png

Left: the photo of the frame drawn by orbit_dense, with the radar seeds and the statue's outline.
Middle: at every pixel with a LiDAR return, the depth error with the photo (joint bilateral) minus the error
without it (Gaussian). Blue is where the photo moved the depth toward the LiDAR, red is where it moved it away.
Right: the same difference on the statue for every scored frame of the two walks, one dot per frame.
Reads the traces, times, parameters and per-frame numbers from the JSON written by orbit_dense.
"""
import argparse, json, os

import numpy as np

from .orbit_dense import one_frame
from ..calib.transform import RadarToLidar
from ..eval.silhouette import close_up

COL = {"day": "#e69f00", "night": "#0072b2"}
SAME = 0.1                                                               # a change below this (m) counts as no change


def swarm(y, step=0.07, dx=0.055):
    """Horizontal offsets so that dots with nearly the same value sit side by side."""
    x = np.zeros(len(y)); b = np.round(np.asarray(y) / step).astype(int)
    for v in np.unique(b):
        j = np.nonzero(b == v)[0]; x[j] = (np.arange(len(j)) - (len(j) - 1) / 2) * dx
    return x


def plot(out, shown, J):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from scipy import ndimage as ndi
    fig = plt.figure(figsize=(13.0, 5.6), constrained_layout=True); gs = fig.add_gridspec(2, 3, width_ratios=[1.3, 1.3, 1.0])
    cmap = matplotlib.colormaps["RdBu_r"].copy(); cmap.set_bad("#cfcfcf"); maps = []
    for i, (label, f) in enumerate(shown):
        r = f["res"]; y0, y1, x0, x1 = close_up(f["sil"], top=30, bottom=12, half_width=1.1); cut = lambda x: x[y0:y1, x0:x1]
        ey, ex = np.nonzero(cut(f["sil"] & ~ndi.binary_erosion(f["sil"]))); photo = np.clip(f["small"], 0, 1)
        if r["luma"] < 30:                                                # at night, blur the lit windows: there may be people behind them
            lit = ndi.binary_dilation(photo.mean(axis=-1) > 0.25, iterations=4)
            photo = np.where(lit[..., None], ndi.gaussian_filter(photo, sigma=(5, 5, 0)), photo)
        a = fig.add_subplot(gs[i, 0]); a.imshow(cut(photo)); a.scatter(ex, ey, s=2, c="white", linewidths=0)
        m = (f["uvs"][:, 0] >= x0) & (f["uvs"][:, 0] < x1)
        a.scatter(f["uvs"][m, 0] - x0, f["uvs"][m, 1] - y0, s=46, c="#ff3b30", edgecolors="white", linewidths=.9)
        a.set_ylabel(label, fontsize=13, fontweight="bold"); a.set_xticks([]); a.set_yticks([])
        if i == 0:
            a.set_title("photo, radar seeds, statue outline", fontsize=11, fontweight="bold")
        d = np.abs(f["fills"]["joint bilateral"] - f["ref"]) - np.abs(f["fills"]["Gaussian"] - f["ref"])
        dist, (iy, ix) = ndi.distance_transform_edt(~np.isfinite(f["ref"]), return_indices=True)   # spread each LiDAR pixel over its 3 px surroundings
        a = fig.add_subplot(gs[i, 1]); im = a.imshow(cut(np.where(dist <= 3, d[iy, ix], np.nan)), cmap=cmap, vmin=-2, vmax=2)
        a.scatter(ex, ey, s=2, c="black", linewidths=0); a.set_xticks([]); a.set_yticks([]); maps.append(a)
        g, jb = r["fills"]["Gaussian"]["mae_object"], r["fills"]["joint bilateral"]["mae_object"]
        a.set_xlabel(f"error on the statue: {g:.2f} m without the photo, {jb:.2f} m with it", fontsize=9.5)
        if i == 0:
            a.set_title("what the photo did to the depth error", fontsize=11, fontweight="bold")
    cb = fig.colorbar(im, ax=maps, location="bottom", shrink=.9, aspect=40, ticks=[-2, -1, 0, 1, 2])
    cb.set_label("blue: the photo moved the depth toward the LiDAR.  red: away from it.  (m)", fontsize=9.5)
    a = fig.add_subplot(gs[:, 2]); a.axhspan(-SAME, SAME, color="#000000", alpha=.07, lw=0); a.axhline(0, color="#444444", lw=.8); counts = {}
    for k, label in enumerate(("day", "night")):
        F = J[label]["frames"]; ts = sorted(F, key=float)
        y = np.array([F[t]["fills"]["joint bilateral"]["mae_object"] - F[t]["fills"]["Gaussian"]["mae_object"] for t in ts]); x = k + swarm(y)
        a.scatter(x, y, s=42, c=COL[label], edgecolors="white", linewidths=.7, zorder=3)
        j = int(np.argmin([abs(float(t) - J[label]["shown"]["t"]) for t in ts]))
        a.scatter(x[j], y[j], s=150, facecolors="none", edgecolors="black", linewidths=1.3, zorder=4)
        counts[label] = dict(worse=int((y > SAME).sum()), same=int((np.abs(y) <= SAME).sum()), better=int((y < -SAME).sum()), median=float(np.median(y)), n=len(y))
    a.scatter([], [], s=150, facecolors="none", edgecolors="black", linewidths=1.3, label="the frame on the left"); a.legend(loc="lower left", fontsize=8.5, frameon=False)
    a.set_xticks([0, 1]); a.set_xticklabels([f"{l}\n{c['worse']} worse\n{c['same']} same\n{c['better']} better" for l, c in counts.items()], fontsize=10)
    a.set_xlim(-.55, 1.55); a.set_ylim(-1.7, 1.7); a.set_ylabel("statue error with the photo minus without it (m)", fontsize=9.5)
    a.text(1.5, 1.6, "worse with the photo", ha="right", va="top", fontsize=9.5, color="#b2182b")
    a.text(1.5, -1.6, "better with the photo", ha="right", va="bottom", fontsize=9.5, color="#2166ac")
    a.set_title("the statue, every frame of the walk", fontsize=11, fontweight="bold"); a.grid(axis="y", lw=.4, alpha=.5); a.spines[["top", "right"]].set_visible(False)
    fig.savefig(out, dpi=200); print("saved", out)
    return counts


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--json", required=True); ap.add_argument("--out", required=True); ap.add_argument("--raw", default="data/raw")
    g = ap.parse_args(); J = json.load(open(g.json)); a = argparse.Namespace(**J["params"]); tmp = g.out + "._frame.png"; shown = []
    for label in ("day", "night"):
        name = J[label]["trace"]; tr = os.path.join(g.raw, name); ts0 = np.fromfile(os.path.join(tr, "camera", "ts"), "<f8")[0]
        P = np.load(f"data/poses/{name}/radar.npz"); pts = np.load(f"data/recon/{name}/radar_points.npz"); T_rl = RadarToLidar.load_joint(trace=tr)
        shown.append((label, one_frame(tr, P, pts, T_rl, ts0 + J[label]["shown"]["t"], J["params"]["centre_" + label], a, tmp)))
    for label, c in plot(g.out, shown, J).items():
        print(label, c)
    if os.path.exists(tmp):
        os.remove(tmp)


if __name__ == "__main__":
    main()
