"""Radar points fused with the depth of a monocular network, on the frames of orbit_dense.

    python -m src.fusion.orbit_dense_mono --json figures/orbit_dense_day_night.json --mono out/mono_depth.npz --out figures/orbit_dense_mono.png

out/mono_depth.npz comes from src/fusion/mono_depth.py --all. The network sees one photo and returns a depth
map whose shape is useful and whose scale is wrong on this lens. The radar has the opposite: a few points
with the right distance. Two ways to put them together, both without the LiDAR:

    scaled by the radar    the network's map times one number, the weighted median of radar / network at the seeds
    guided by the network  the fill of orbit_dense, with the network's depth in place of the photo's color:
                           a seed counts less at a pixel whose network depth differs from the seed's (in log, sigma 0.1)

They are scored like the fills of orbit_dense, next to the fills without the photo and with its colors, and
next to the network scaled with the LiDAR itself, which is the best that one number can do.
Writes a JSON with the numbers per frame and per walk and a figure with the error on the statue per frame.
"""
import argparse, json, os

import numpy as np

from .orbit_dense import one_frame
from .jbu import upsample, seed_colours
from ..calib.transform import RadarToLidar
from ..eval.lidar_depth import errors

NAMES = ["radar only", "radar + photo colors", "camera only, scaled by the LiDAR", "camera depth, scaled by the radar", "radar, guided by the camera depth"]
GRT = "learned radar (GRT)"                                             # added to NAMES when --grt is given
COL = {"radar only": "#0072b2", "radar + photo colors": "#d55e00", "camera only, scaled by the LiDAR": "#999999",
       "camera depth, scaled by the radar": "#009e73", "radar, guided by the camera depth": "#cc79a7", GRT: "#b8860b", "GRT, filtered with the camera depth": "#7b3294", "camera depth, calibrated by GRT": "#56b4e9"}


SHORT = {"radar only": "radar only", "radar + photo colors": "radar +\nphoto colors", "camera depth, scaled by the radar": "camera depth,\nscaled by radar",
         "radar, guided by the camera depth": "radar, guided by\ncamera depth", GRT: "learned radar\n(GRT)", "GRT, filtered with the camera depth": "GRT, filtered with\ncamera depth", "camera depth, calibrated by GRT": "camera depth,\ncalibrated by GRT"}


def weighted_median(x, w):
    j = np.argsort(x); c = np.cumsum(w[j]); return float(x[j][np.searchsorted(c, 0.5 * c[-1])])


def joint_bilateral_filter(D, guide, sx, sy, sr):
    """Dense depth D (NaN where it is missing) averaged over nearby pixels whose guide value is close to the pixel's own.

    The fast form: for a set of guide levels, weight every pixel by how close its guide is to the level, blur
    depth x weight and weight with the spatial Gaussian, divide, and read each pixel off at its own level.
    """
    from scipy.ndimage import gaussian_filter
    ok = np.isfinite(D); lo, hi = float(guide.min()), float(guide.max()); n = max(int(np.ceil((hi - lo) / (sr / 2))) + 1, 2); c = np.linspace(lo, hi, n)
    J = np.empty((n,) + D.shape, np.float32); D0 = np.where(ok, D, 0.0)
    for k, ck in enumerate(c):
        w = np.exp(-0.5 * ((guide - ck) / sr) ** 2) * ok; den = gaussian_filter(w, (sy, sx)); J[k] = np.where(den > 1e-6, gaussian_filter(w * D0, (sy, sx)) / np.maximum(den, 1e-6), np.nan)
    pos = (guide - lo) / (c[1] - c[0]); k0 = np.clip(np.floor(pos).astype(int), 0, n - 2); fr = pos - k0; yy, xx = np.indices(D.shape)
    a0, a1 = J[k0, yy, xx], J[k0 + 1, yy, xx]
    return np.where(np.isfinite(a0) & np.isfinite(a1), a0 * (1 - fr) + a1 * fr, np.where(np.isfinite(a0), a0, a1))


def calibrate(mono, D, bins=24):
    """The network's depth turned into meters with a dense metric map D: per level of the network's depth, the median of D.

    The pixels with D are cut into `bins` groups of equal size by the network's depth; each group gives one
    point (its median network depth, its median D); the points are made non-decreasing and interpolated.
    """
    ok = np.isfinite(D); x = np.log(mono[ok]); y = D[ok]; q = np.quantile(x, np.linspace(0, 1, bins + 1)); i = np.clip(np.searchsorted(q, x, side="right") - 1, 0, bins - 1)
    cx = np.array([np.median(x[i == k]) for k in range(bins) if (i == k).any()]); cy = np.maximum.accumulate(np.array([np.median(y[i == k]) for k in range(bins) if (i == k).any()]))
    return np.interp(np.log(mono), cx, cy)


FUSED = ["GRT, filtered with the camera depth", "camera depth, calibrated by GRT"]   # added when --grt is given


def fuse_grt(grt, mono, a, sigma=0.1):
    """The two ways GRT's depth and the network's depth are put together."""
    g = np.log(np.maximum(mono, 1e-3))
    return {FUSED[0]: joint_bilateral_filter(grt, g, a.sigma_x * a.scale, a.sigma_y * a.scale, sigma), FUSED[1]: calibrate(mono, grt)}


def fuse(f, mono, a, sigma=0.1):
    """The five depth maps of one frame, and the scale the radar gives the network."""
    g = np.log(np.maximum(mono, 1e-3))[..., None]; ms = np.exp(seed_colours(g, f["uvs"])[:, 0]); k = weighted_median(f["d"] / ms, f["w"])
    ok = np.isfinite(f["ref"]); sx, sy = a.sigma_x * a.scale, a.sigma_y * a.scale
    maps = {"radar only": f["fills"]["Gaussian"], "radar + photo colors": f["fills"]["joint bilateral"],
            "camera only, scaled by the LiDAR": float(np.median(f["ref"][ok] / mono[ok])) * mono,
            "camera depth, scaled by the radar": k * mono,
            "radar, guided by the camera depth": upsample(g, f["uvs"], f["d"], sx, sy, sigma, f["w"])[0]}
    return maps, k, float(np.median(f["ref"][ok] / mono[ok]))


def plot(out, rows, sums):
    """Error on the statue per frame, per method, for the two walks. Reads only what main() put in the JSON."""
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    names = [n for n in NAMES + [GRT] + FUSED if n in next(iter(rows["day"].values()))]; shown = [n for n in names if n != "camera only, scaled by the LiDAR"]
    fig, ax = plt.subplots(1, 2, figsize=(11.0 + 2.6 * (len(shown) - 4), 4.4), constrained_layout=True, sharey=True)
    for a, label in zip(ax, ("day", "night")):
        for j, n in enumerate(shown):
            y = np.array([r[n]["statue"] for r in rows[label].values()], float); x = j + np.linspace(-.28, .28, len(y))
            a.scatter(x, y, s=22, c=COL[n], edgecolors="white", linewidths=.5, zorder=3)
            m = sums[label][n]["statue"]; a.plot([j - .36, j + .36], [m, m], color="black", lw=1.6, zorder=4); a.text(j, m + .12, f"{m:.2f} m", ha="center", fontsize=9.5, fontweight="bold")
        a.set_xticks(range(len(shown))); a.set_xticklabels([SHORT[n] for n in shown], fontsize=9.5)
        a.set_title(f"{label}: error on the statue, {len(rows[label])} frames (bar: median)", fontsize=11, fontweight="bold")
        a.grid(axis="y", lw=.4, alpha=.5); a.spines[["top", "right"]].set_visible(False); a.set_ylim(0, 4.5)
    ax[0].set_ylabel("mean error against the LiDAR (m)")
    fig.savefig(out, dpi=200); print("saved", out)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--json", required=True); ap.add_argument("--mono", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--grt", help="folder with the GRT dumps (<grt>/<trace>/occ3d_logit.npy): also score GRT's own depth")
    ap.add_argument("--raw", default="data/raw"); ap.add_argument("--sigma", type=float, default=0.1, help="how close in log depth a pixel and a seed must be in the network's map")
    g = ap.parse_args(); J = json.load(open(g.json)); a = argparse.Namespace(**J["params"]); mono = np.load(g.mono); tmp = g.out + "._frame.png"; rows, sums = {}, {}
    names = NAMES + ([GRT] + FUSED if g.grt else [])
    for label in ("day", "night"):
        name = J[label]["trace"]; tr = os.path.join(g.raw, name); ts0 = np.fromfile(os.path.join(tr, "camera", "ts"), "<f8")[0]; rows[label] = {}
        P = np.load(f"data/poses/{name}/radar.npz"); pts = np.load(f"data/recon/{name}/radar_points.npz"); T_rl = RadarToLidar.load_joint(trace=tr)
        for t in J[label]["frames"]:
            f = one_frame(tr, P, pts, T_rl, ts0 + float(t), J["params"]["centre_" + label], a, tmp); maps, k, k_lidar = fuse(f, mono[f"{label}_{t}"], a, g.sigma)
            if g.grt:
                from .grt_depth import grt_depth_image
                maps[GRT] = grt_depth_image(tr, os.path.join(g.grt, name), ts0 + float(t), a.scale)[0]; maps.update(fuse_grt(maps[GRT], mono[f"{label}_{t}"], a, g.sigma))
            r = {n: dict(statue=errors(D, f["ref"], f["obj"])["0-20 m"]["mae"], all=errors(D, f["ref"], f["above"])["0-20 m"]["mae"],
                         covered=float((np.isfinite(D) & np.isfinite(f["ref"]) & f["obj"]).sum() / max((np.isfinite(f["ref"]) & f["obj"]).sum(), 1))) for n, D in maps.items()}
            r["scale_radar"], r["scale_lidar"], r["seeds"] = k, k_lidar, int(len(f["d"])); rows[label][t] = r
            print(f"{label} {float(t):6.1f} s: scale {k:.2f} (LiDAR {k_lidar:.2f}), statue " + ", ".join(f"{r[n]['statue']:.2f}" for n in names), flush=True)
        sums[label] = {n: {k: float(np.nanmedian([r[n][k] for r in rows[label].values()])) for k in ("statue", "all", "covered")} for n in names}
        sums[label]["scale_radar"] = float(np.median([r["scale_radar"] for r in rows[label].values()])); sums[label]["scale_lidar"] = float(np.median([r["scale_lidar"] for r in rows[label].values()]))
        cand = [n for n in names if n != "camera only, scaled by the LiDAR"]
        best = [min(cand, key=lambda n: r[n]["statue"] if np.isfinite(r[n]["statue"]) else np.inf) for r in rows[label].values()]; sums[label]["best_on_statue"] = {n: best.count(n) for n in names}
    for label in sums:
        print(f"\n{label}: scale from the radar {sums[label]['scale_radar']:.2f}, from the LiDAR {sums[label]['scale_lidar']:.2f}")
        for n in names:
            print(f"  {n:36s} statue {sums[label][n]['statue']:.2f} m (on {sums[label][n]['covered']:.0%} of it), above ground {sums[label][n]['all']:.2f} m, best on the statue in {sums[label]['best_on_statue'][n]} frames")
    json.dump(dict(params=dict(sigma=g.sigma), summary=sums, frames=rows), open(os.path.splitext(g.out)[0] + ".json", "w"), indent=1); plot(g.out, rows, sums)
    if os.path.exists(tmp):
        os.remove(tmp)


if __name__ == "__main__":
    main()
