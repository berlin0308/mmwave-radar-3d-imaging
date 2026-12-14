"""Depth along one image row through the statue, for the two frames drawn by orbit_dense.

    python -m src.fusion.orbit_dense_profile --json figures/orbit_dense_day_night.json --out figures/orbit_dense_profile.png

The row is the one the radar seeds sit on (or --row middle, through the middle of the statue). For every
image column the plot gives the distance of the LiDAR, of the fill without the photo (Gaussian) and of the
fill with it (joint bilateral), in meters, so the error is the vertical gap to the LiDAR. The photo strip
above each plot has the same columns.
Reads the traces, times and parameters from the JSON written by orbit_dense.

With --mono out/mono_depth.npz (written by src/fusion/mono_depth.py) the plot also has the depth of a
pretrained monocular network, which sees the photo only. Its distances come out too large on this lens, so
the line drawn is multiplied by one number per frame, the median of LiDAR / network over the LiDAR pixels.
That number comes from the LiDAR, so this line shows the shape the network finds and not its scale.
A second figure next to the first (_mono.png) has the network's depth map beside the LiDAR.
"""
import argparse, json, os, warnings

import numpy as np

from .orbit_dense import one_frame
from ..calib.transform import RadarToLidar
from ..eval.silhouette import close_up

C = {"LiDAR": "#222222", "Gaussian": "#0072b2", "joint bilateral": "#d55e00", "seed": "#ff3b30", "camera only": "#009e73", "guided": "#cc79a7", "GRT": "#b8860b", "GRT+camera": "#7b3294", "camera~GRT": "#56b4e9"}


def profile(f, half=6, row="seeds", width=105, mono=None, guided=None, grt=None, fused=None):
    """Per column near the statue: LiDAR, the two fills and the statue's extent, on a band of rows."""
    y0, y1, _, _ = close_up(f["sil"], top=30, bottom=12, half_width=1.1)
    sy, sx = np.nonzero(f["sil"]); cx = int(round(sx.mean())); x0, x1 = max(cx - width, 0), min(cx + width, f["sil"].shape[1])
    m = (f["uvs"][:, 0] >= x0) & (f["uvs"][:, 0] < x1)
    v = int(round(sy.mean())) if row == "middle" else int(round(np.median(f["uvs"][m, 1])))
    rows = slice(max(v - half, 0), v + half + 1); cols = np.arange(x0, x1)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        out = {"LiDAR": np.nanmedian(f["ref"][rows, x0:x1], axis=0)}
    for n in ("Gaussian", "joint bilateral"):
        out[n] = f["fills"][n][rows, x0:x1].mean(axis=0)
    out["statue"] = f["sil"][rows, x0:x1].mean(axis=0) > 0.5
    if mono is not None:
        ok = np.isfinite(f["ref"]); k = float(np.median(f["ref"][ok] / mono[ok]))
        out["camera only"] = k * mono[rows, x0:x1].mean(axis=0); out["mono_scale"] = k; out["mono_raw"] = mono[rows, x0:x1].mean(axis=0)
    if guided is not None:                                                # the radar fill guided by the network's depth, in place of the camera-only line
        out["guided"] = guided[rows, x0:x1].mean(axis=0); out.pop("camera only", None)
    if grt is not None:                                                   # GRT's own depth, NaN in the columns where it has no occupied cell
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning); out["GRT"] = np.nanmedian(grt[rows, x0:x1], axis=0)
    for k, D in (fused or {}).items():                                    # GRT's depth put together with the network's depth (orbit_dense_mono.fuse_grt)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning); out[k] = np.nanmean(D[rows, x0:x1], axis=0)
    return dict(cols=cols, rows=(rows.start, rows.stop), box=(y0, y1, x0, x1), seeds=(f["uvs"][m, 0], f["uvs"][m, 1], f["d"][m]), **out)


LABELS = {"Gaussian": "fill without the photo", "joint bilateral": "fill with the photo", "guided": "fill guided by the camera depth", "GRT": "learned radar (GRT)",
          "GRT+camera": "GRT filtered with the camera depth", "camera~GRT": "camera depth calibrated by GRT"}
FAMILIES = {"Gaussian": "radar points only (Gaussian)", "joint bilateral": "radar points + photo colors (joint bilateral)", "guided": "radar points + learned camera depth",
            "camera~GRT": "learned radar + learned camera depth"}                 # one line per family of methods
SHORT = {"Gaussian": "no photo", "joint bilateral": "photo colors", "camera only": "camera only", "guided": "points + camera", "GRT": "GRT", "GRT+camera": "GRT + camera", "camera~GRT": "camera cal. by GRT"}
SHORT_F = {"Gaussian": "points", "joint bilateral": "+ colors", "guided": "+ depth", "camera~GRT": "GRT + depth"}


def plot(out, shown, hide=(), families=False):
    L = {**LABELS, **FAMILIES} if families else LABELS
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from scipy import ndimage as ndi
    fig, ax = plt.subplots(2, 2, figsize=(11.0, 6.0), constrained_layout=True, gridspec_kw=dict(height_ratios=[1, 1.5]))
    for i, (label, f, p) in enumerate(shown):
        y0, y1, x0, x1 = p["box"]; photo = np.clip(f["small"], 0, 1)
        if f["res"]["luma"] < 30:                                         # at night, blur the lit windows: there may be people behind them
            lit = ndi.binary_dilation(photo.mean(axis=-1) > 0.25, iterations=4)
            photo = np.where(lit[..., None], ndi.gaussian_filter(photo, sigma=(5, 5, 0)), photo)
        a = ax[0, i]; a.imshow(photo[y0:y1, x0:x1], extent=(x0, x1, y1, y0), aspect="auto")
        for y in p["rows"]:
            a.axhline(y, color="white", lw=.8, ls=(0, (4, 3)))
        a.scatter(p["seeds"][0], p["seeds"][1], s=46, c=C["seed"], edgecolors="white", linewidths=.9, zorder=3)
        a.set_xlim(x0, x1); a.set_ylim(y1, y0)
        a.set_title(f"{label}: photo, radar seeds, and the rows that are plotted", fontsize=11, fontweight="bold"); a.set_xticks([]); a.set_yticks([])
        a = ax[1, i]; x = p["cols"]; s = p["statue"]
        if s.any():
            a.axvspan(x[s].min(), x[s].max(), color="#000000", alpha=.07, lw=0); a.text(x[s].mean(), 0.25, "statue", ha="center", fontsize=9, color="#555555")
        ok = np.isfinite(p["LiDAR"]); a.plot(x[ok], p["LiDAR"][ok], ".", ms=4, color=C["LiDAR"], label="LiDAR (reference)")
        if "Gaussian" not in hide:
            a.plot(x, p["Gaussian"], lw=2, color=C["Gaussian"], label=L["Gaussian"])
        if "joint bilateral" not in hide:
            a.plot(x, p["joint bilateral"], lw=2, color=C["joint bilateral"], label=L["joint bilateral"])
        if "camera only" in p and "camera only" not in hide:
            a.plot(x, p["camera only"], lw=2, color=C["camera only"], label="camera only (depth network, scaled to the LiDAR)")
        for k, lw in [("guided", 2.4), ("GRT", 2), ("GRT+camera", 2.4), ("camera~GRT", 2.4)]:
            if k in p and k not in hide:
                a.plot(x, p[k], lw=lw, color=C[k], label=L[k])
        a.scatter(p["seeds"][0], p["seeds"][2], s=46, c=C["seed"], edgecolors="white", linewidths=.9, zorder=3, label="radar seed", clip_on=False)
        e = {n: float(np.nanmean(np.abs(p[n] - p["LiDAR"])[s & ok])) for n in ("Gaussian", "joint bilateral", "camera only", "guided", "GRT", "GRT+camera", "camera~GRT") if n in p and n not in hide}
        t = f"error on the statue in these rows: {e['Gaussian']:.2f} m without the photo, {e['joint bilateral']:.2f} m with it" if "Gaussian" in e and "joint bilateral" in e else ""
        if "camera only" in e and "Gaussian" in e:
            t = f"statue error: {e['Gaussian']:.2f} m no photo, {e['joint bilateral']:.2f} m with photo, {e['camera only']:.2f} m camera only"
        if "guided" in e and "Gaussian" in e:
            t = f"statue error: {e['Gaussian']:.2f} m no photo, {e['joint bilateral']:.2f} m photo colors, {e['guided']:.2f} m camera depth"
        if "GRT" in e or not t or families:
            t = "statue error (m): " + ", ".join(f"{k} {e[n]:.2f}" for n, k in (SHORT_F if families else SHORT).items() if n in e)
        a.set_title(t, fontsize=9 if len(e) > 2 else 9.5, loc="left")
        a.set_xlabel("image column (same as in the photo above)", fontsize=9)
        a.set_xlim(x0, x1); a.set_ylim(0, 9); a.set_ylabel("distance from the camera (m)" if i == 0 else ""); a.grid(axis="y", lw=.4, alpha=.5)
        a.spines[["top", "right"]].set_visible(False)
        p["row_error_m"] = e
    h, l = ax[1, 0].get_legend_handles_labels(); fig.legend(h, l, loc="outside lower center", ncol=3 if families else len(l), fontsize=9.5 if families or len(l) <= 4 else 9, frameon=False)
    fig.savefig(out, dpi=200); print("saved", out)


def plot_mono(out, shown, mono):
    """Rows: day, night. Columns: the photo, the network's depth as it comes out, the same scaled to the LiDAR, the LiDAR."""
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from scipy import ndimage as ndi
    cmap = matplotlib.colormaps["gray_r"].copy(); cmap.set_bad("#bcd3e8"); kw = dict(cmap=cmap, vmin=1.0, vmax=10.0)
    fig, ax = plt.subplots(2, 4, figsize=(13.0, 4.2), constrained_layout=True)
    for i, (label, f, p) in enumerate(shown):
        y0, y1, x0, x1 = close_up(f["sil"], top=30, bottom=12, half_width=1.1); cut = lambda x: x[y0:y1, x0:x1]
        ey, ex = np.nonzero(cut(f["sil"] & ~ndi.binary_erosion(f["sil"]))); photo = np.clip(f["small"], 0, 1); m = mono[label]; k = p["mono_scale"]
        if f["res"]["luma"] < 30:
            lit = ndi.binary_dilation(photo.mean(axis=-1) > 0.25, iterations=4)
            photo = np.where(lit[..., None], ndi.gaussian_filter(photo, sigma=(5, 5, 0)), photo)
        ax[i, 0].imshow(cut(photo)); ax[i, 0].set_ylabel(label, fontsize=12, fontweight="bold")
        ok = np.isfinite(f["ref"]) & f["sil"]; raw = float(np.abs(m - f["ref"])[ok].mean()); sc = float(np.abs(k * m - f["ref"])[ok].mean()); p["mono_statue_error_m"] = dict(raw=raw, scaled=sc)
        ax[i, 1].imshow(cut(m), cmap=cmap, vmin=3.0, vmax=30.0); ax[i, 1].set_xlabel(f"error on the statue {raw:.1f} m (gray scale here: 3 to 30 m)", fontsize=9)
        im = ax[i, 2].imshow(cut(k * m), **kw); ax[i, 2].set_xlabel(f"times {k:.2f}: error on the statue {sc:.2f} m", fontsize=9)
        dist, (iy, ix) = ndi.distance_transform_edt(~np.isfinite(f["ref"]), return_indices=True)
        ax[i, 3].imshow(cut(np.where(dist <= 3, f["ref"][iy, ix], np.nan)), **kw)
        for a in ax[i, 1:]:
            a.scatter(ex, ey, s=1.5, c="#ff7f0e", linewidths=0)
    for a, t in zip(ax[0], ["photo", "camera only, as it comes out", "camera only, scaled to the LiDAR", "LiDAR (reference)"]):
        a.set_title(t, fontsize=11, fontweight="bold")
    for a in ax.ravel():
        a.set_xticks([]); a.set_yticks([])
    fig.colorbar(im, ax=ax, location="bottom", shrink=.35, aspect=40, label="distance from the camera (m), near is white")
    fig.savefig(out, dpi=170, bbox_inches="tight", pad_inches=0.08); print("saved", out)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--json", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--raw", default="data/raw"); ap.add_argument("--half", type=int, default=6, help="rows on each side of the plotted row (at the working scale)")
    ap.add_argument("--row", choices=["seeds", "middle"], default="seeds", help="plot the row through the middle of the statue, or the row of the seeds")
    ap.add_argument("--mono", help="npz from src/fusion/mono_depth.py: also draw the camera-only depth")
    ap.add_argument("--grt", help="folder with the GRT dumps: also draw GRT's own depth (src/fusion/grt_depth.py)")
    ap.add_argument("--fused", action="store_true", help="with --mono and --grt: also draw GRT's depth put together with the network's depth")
    ap.add_argument("--hide", nargs="*", default=[], help="lines to leave out: Gaussian, joint bilateral, camera only, guided, GRT, GRT+camera, camera~GRT")
    ap.add_argument("--families", action="store_true", help="with --mono --guided --grt --fused: one line per family of methods, named by what the radar and the camera give")
    ap.add_argument("--guided", action="store_true", help="with --mono: draw the radar fill guided by the network's depth (orbit_dense_mono) and not the camera-only line")
    g = ap.parse_args(); J = json.load(open(g.json)); mono = np.load(g.mono) if g.mono else None; a = argparse.Namespace(**J["params"]); tmp = g.out + "._frame.png"; shown = []
    for label in ("day", "night"):
        tr = os.path.join(g.raw, J[label]["trace"]); name = J[label]["trace"]
        ts0 = np.fromfile(os.path.join(tr, "camera", "ts"), "<f8")[0]
        P = np.load(f"data/poses/{name}/radar.npz"); pts = np.load(f"data/recon/{name}/radar_points.npz"); T_rl = RadarToLidar.load_joint(trace=tr)
        f = one_frame(tr, P, pts, T_rl, ts0 + J[label]["shown"]["t"], J["params"]["centre_" + label], a, tmp)
        gd = None
        if g.guided:
            from .orbit_dense_mono import fuse
            gd = fuse(f, mono[label], a)[0]["radar, guided by the camera depth"]
        gr = None
        if g.grt:
            from .grt_depth import grt_depth_image
            gr = grt_depth_image(tr, os.path.join(g.grt, name), ts0 + J[label]["shown"]["t"], a.scale)[0]
        fu = None
        if g.fused:
            from .orbit_dense_mono import fuse_grt, FUSED
            m = fuse_grt(gr, mono[label], a); fu = {"GRT+camera": m[FUSED[0]], "camera~GRT": m[FUSED[1]]}
        p = profile(f, g.half, g.row, mono=None if mono is None else mono[label], guided=gd, grt=gr, fused=fu); shown.append((label, f, p))
        if mono is not None:                                              # the network must have seen the same frame
            same = np.corrcoef(f["small"][..., :3].mean(axis=-1).ravel(), mono[label + "_bgr"].mean(axis=-1).ravel())[0, 1]
            print(label, f"network depth times {p['mono_scale']:.3f}; its frame and this one correlate {same:.4f}")
        print(label, J[label]["shown"]["t"], "s, seeds (column, m):", [(round(float(u)), round(float(d), 2)) for u, _, d in zip(*p["seeds"])])
    plot(g.out, shown, hide=g.hide + (["GRT", "GRT+camera", "camera only"] if g.families else []), families=g.families)
    for label, _, p in shown:
        print(label, "row error on the statue (m):", {k: round(v, 2) for k, v in p["row_error_m"].items()})
    if mono is not None and not g.guided:
        plot_mono(os.path.splitext(g.out)[0] + "_mono.png", shown, mono)
        for label, _, p in shown:
            print(label, "camera only, error on the whole statue (m):", {k: round(v, 2) for k, v in p["mono_statue_error_m"].items()})
    if os.path.exists(tmp):
        os.remove(tmp)


if __name__ == "__main__":
    main()
