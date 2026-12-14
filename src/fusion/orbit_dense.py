"""Dense depth along a walk, with and without the photo, in the daytime and at night.

    python -m src.fusion.orbit_dense --day data/raw/2026-11-03.17-01-12 30 165 typical --centre-day -13.17 -9.88 \
        --night data/raw/2026-11-19.17-55-35 10 143 typical --centre-night -2.76 0.08 --out figures/orbit_dense_day_night.png

Each walk is given as trace, start, end and the frame drawn in the figure: a time (s from the first camera
frame), or `typical` for the scored frame on which the photo changes the depth by the walk's median amount.
The centre is the object's position in the world frame of the poses.

dense_depth needs a rig that stands still, because its seeds are the cells that keep detecting. On a walk
the seeds come from the accumulated points instead (data/recon/<trace>/radar_points.npz, written by
src.recon.accumulate): the static points of the frames within one second of the camera frame are moved
into the radar frame of that moment with the poses, and from there on the chain is the one of dense_depth.

Every fill is run twice, once with the photo as the guide and once without it:
    joint bilateral          against  Gaussian (the same weights without the colour term)
    edge-aware least squares against  the same solve on a blank guide
so the difference between the two columns is what the photo adds. The LiDAR is the reference only.
Writes the figure and, next to it, a JSON with the numbers per frame and per walk.
"""
import argparse, json, os

import numpy as np

from .seeds import SEED_DTYPE, drop_sidelobes, first_returns, to_image
from .jbu import upsample
from .wls import fill as wls_fill
from .dense_depth import guide_image
from ..calib.transform import RadarToLidar
from ..eval.lidar_depth import lidar_depth_image, errors
from ..eval.silhouette import silhouette, outline, classes, edge_accuracy, close_up
from ..radar.angle import N_AZ, SIN_AZ
from ..recon.closeup import camera_frame

PAIRS = [("joint bilateral", "Gaussian"), ("least squares", "least squares, blank guide")]   # (with the photo, without it)
DR = 0.0874                                                              # range bin (m)


def walk_seeds(P, pts, T_rl, t_unix, window=1.0, min_share=0.3, r_max=20.0):
    """Seeds at one moment of a walk: static points of the frames within `window` s, in the radar frame of that moment.

    For a rig that stands still a seed is a cell (range bin, azimuth bin) detected in at least min_share of the
    frames. On a walk the same surface lands in neighbouring cells from frame to frame, so a cell is counted
    together with its eight neighbours, and only the cell with the most points in each neighbourhood is kept.
    Returns a SEED_DTYPE array and the number of frames used.
    """
    from scipy.ndimage import maximum_filter, uniform_filter
    k = int(np.abs(P["t"] - t_unix).argmin()); T = P["T"][k]
    frames = P["index"][np.abs(P["t"] - t_unix) <= window]; nf = len(frames)
    m = pts["static"].astype(bool) & np.isin(pts["frame"], frames)
    xyz = T_rl.inverse((pts["xyz"][m] - T[:3, 3]) @ T[:3, :3])           # world -> LiDAR now -> radar now
    r = np.hypot(xyz[:, 0], xyz[:, 1]); az = np.arctan2(-xyz[:, 0], xyz[:, 1]); ok = (r > 0.5) & (r < r_max) & (np.abs(az) < np.radians(60))
    r, az, snr = r[ok], az[ok], pts["snr"][m][ok]; fi = np.searchsorted(frames, pts["frame"][m][ok])
    ia = np.clip(np.round((np.sin(az) + 1) * (N_AZ / 2)).astype(int), 0, N_AZ - 1); ir = np.round(r / DR).astype(int); nr = int(r_max / DR) + 2
    hit = np.zeros((nf, N_AZ, nr), bool); hit[fi, ia, ir] = True
    near = maximum_filter(hit, size=(1, 3, 3)).sum(axis=0)                # frames with a point in the cell or a neighbour
    cnt = np.zeros((N_AZ, nr)); np.add.at(cnt, (ia, ir), 1)
    box = lambda x: uniform_filter(x, size=3, mode="constant") * 9
    rs = np.zeros((N_AZ, nr)); np.add.at(rs, (ia, ir), r); sa = np.zeros((N_AZ, nr)); np.add.at(sa, (ia, ir), np.sin(az)); ss = np.zeros((N_AZ, nr)); np.add.at(ss, (ia, ir), snr)
    n9 = np.maximum(box(cnt), 1e-9)
    score = box(cnt) + 1e-3 * cnt + 1e-7 * np.arange(cnt.size).reshape(cnt.shape)   # ties: the cell with more points of its own, then any one
    peak = (cnt > 0) & (score >= maximum_filter(score, size=3)) & (near >= min_share * nf)
    ja, jr = np.nonzero(peak); out = np.empty(len(ja), SEED_DTYPE)
    out["r"] = (box(rs) / n9)[ja, jr]; out["az"] = np.arcsin(np.clip((box(sa) / n9)[ja, jr], -1, 1))
    out["snr"] = (box(ss) / n9)[ja, jr]; out["share"] = near[ja, jr] / nf
    return out, nf


def one_frame(trace, P, pts, T_rl, t_unix, centre, a, tmp):
    """All fills of one camera frame and their scores, or a string saying why the frame cannot be scored."""
    cells, n = walk_seeds(P, pts, T_rl, t_unix, a.window)
    if len(cells) < 3:
        return f"{len(cells)} persistent cells"
    seeds = first_returns(drop_sidelobes(cells)[0]); uv, d, ok = to_image(seeds, trace); seeds, uv, d = seeds[ok], uv[ok], d[ok]
    if len(seeds) < 3:
        return f"{len(seeds)} seeds in the image"
    rgb, _ = camera_frame(trace, t_unix, tmp); small, lab = guide_image(rgb, a.scale); H, W = lab.shape[:2]
    ref, height, xyimg = lidar_depth_image(trace, t_unix, a.scale, scans=1, return_xy=True); above = height > 0.3
    T = P["T"][int(np.abs(P["t"] - t_unix).argmin())]
    c = (np.array([centre[0], centre[1], T[2, 3]]) - T[:3, 3]) @ T[:3, :3]   # the object's centre in the LiDAR frame of this moment
    obj = (np.hypot(xyimg[..., 0] - c[0], xyimg[..., 1] - c[1]) < a.radius) & above
    if obj.sum() < 200:
        return f"object on {int(obj.sum())} LiDAR pixels"
    uvs = uv * a.scale; w = seeds["share"].astype(float); sx, sy = a.sigma_x * a.scale, a.sigma_y * a.scale
    order = np.argsort(uvs[:, 0]); cols = np.arange(W, dtype=float)       # the least-squares fill is anchored on the whole seed row, as in dense_depth
    row = np.interp(cols, uvs[order, 0], uvs[order, 1]); jn = np.abs(cols[:, None] - uvs[None, :, 0]).argmin(axis=1)
    anchor = np.stack([cols, row], axis=1)
    fills = {"Gaussian": upsample(lab, uvs, d, sx, sy, None, w)[0],
             "joint bilateral": upsample(lab, uvs, d, sx, sy, a.sigma_c, w)[0],
             "least squares, blank guide": wls_fill(np.zeros_like(lab), anchor, d[jn], a.ls_sigma, a.ls_lambda, radius=0, weight=w[jn])[0],
             "least squares": wls_fill(lab, anchor, d[jn], a.ls_sigma, a.ls_lambda, radius=0, weight=w[jn])[0],
             "constant (median seed)": np.full((H, W), float(np.median(d)))}
    sil = silhouette(obj); ol = outline(sil, lab, ref); cls = classes(ol)
    res = dict(seeds=int(len(seeds)), frames=int(n), object_px=int(obj.sum()), range_m=float(np.hypot(c[0], c[1])),
               luma=float(np.median(rgb[..., :3].mean(axis=-1)) * (255 if rgb.max() <= 1 else 1)),
               outline_px={k: int(v.sum()) for k, v in cls.items()}, fills={})
    for name, D in fills.items():
        res["fills"][name] = dict(mae=errors(D, ref, above)["0-20 m"]["mae"], mae_object=errors(D, ref, obj)["0-20 m"]["mae"],
                                  outline=edge_accuracy(D, sil, ol, cls))
    valid = above & np.isfinite(ref)
    res["photo_changes_m"] = {wp: float(np.abs(fills[wp] - fills[wo])[valid].mean()) for wp, wo in PAIRS}
    return dict(res=res, small=small, uvs=uvs, d=d, ref=ref, fills=fills, sil=sil, cls=cls, above=above, obj=obj, w=w, lab=lab)


def walk(trace, t0, t1, centre, a, tmp):
    name = os.path.basename(trace.rstrip("/")); ts0 = np.fromfile(os.path.join(trace, "camera", "ts"), "<f8")[0]
    P = np.load(f"data/poses/{name}/radar.npz"); pts = np.load(f"data/recon/{name}/radar_points.npz"); T_rl = RadarToLidar.load_joint(trace=trace)
    rows = {}
    for t in np.arange(t0 + a.window, t1 - a.window, a.step):
        f = one_frame(trace, P, pts, T_rl, ts0 + t, centre, a, tmp)
        if isinstance(f, str):
            print(f"{name} {t:6.1f} s: skipped, {f}"); continue
        r = f["res"]; rows[float(t)] = r
        print(f"{name} {t:6.1f} s: {r['seeds']} seeds, object at {r['range_m']:.1f} m, outline {r['outline_px']}, "
              + ", ".join(f"{k} {v['mae']:.2f}" for k, v in r["fills"].items()), flush=True)
    return rows, (P, pts, T_rl, ts0)


def summary(rows):
    """Per walk: median error per fill, the outline pooled over the frames, and how much the photo moves the depth."""
    names = list(next(iter(rows.values()))["fills"]); out = dict(frames=len(rows), fills={})
    out["seeds_median"] = float(np.median([r["seeds"] for r in rows.values()])); out["luma_median"] = float(np.median([r["luma"] for r in rows.values()]))
    out["outline_px"] = {k: int(sum(r["outline_px"][k] for r in rows.values())) for k in ("distinct", "similar")}
    for n in names:
        o = dict(mae=float(np.median([r["fills"][n]["mae"] for r in rows.values()])), mae_object=float(np.median([r["fills"][n]["mae_object"] for r in rows.values()])))
        for k in ("distinct", "similar"):
            e = [r["fills"][n]["outline"][k] for r in rows.values() if r["fills"][n]["outline"][k]["n"]]
            tot = sum(x["n"] for x in e); o["outline_kept_" + k] = float(sum(x["accuracy"] * x["n"] for x in e) / tot) if tot else None
            o["outline_n_" + k] = int(tot)
        e = [r["fills"][n]["outline"] for r in rows.values()]; tot = sum(x[k]["n"] for x in e for k in x)
        o["outline_kept_all"] = float(sum(x[k]["accuracy"] * x[k]["n"] for x in e for k in x if x[k]["n"]) / tot) if tot else None
        out["fills"][n] = o
    out["photo_changes_m"] = {wp: float(np.median([r["photo_changes_m"][wp] for r in rows.values()])) for wp, _ in PAIRS}
    return out


def plot(out, shown, sums):
    """Rows: day, night. Columns: the photo with the seeds and the outline, joint bilateral without and with the photo, what the photo changed, the LiDAR."""
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from scipy import ndimage as ndi
    cmap = matplotlib.colormaps["gray_r"].copy(); cmap.set_bad("#bcd3e8"); kw = dict(cmap=cmap, vmin=1.0, vmax=10.0)
    fig, ax = plt.subplots(2, 5, figsize=(16.0, 4.9), constrained_layout=True)
    for i, (label, f) in enumerate(shown):
        r = f["res"]; y0, y1, x0, x1 = close_up(f["sil"], top=30, bottom=12, half_width=1.1)
        cut = lambda x: x[y0:y1, x0:x1]; edge = f["sil"] & ~ndi.binary_erosion(f["sil"])
        photo = np.clip(f["small"], 0, 1)
        if sums[label]["luma_median"] < 30:                               # at night, blur the lit windows: there may be people behind them
            lit = ndi.binary_dilation(photo.mean(axis=-1) > 0.25, iterations=4)
            photo = np.where(lit[..., None], ndi.gaussian_filter(photo, sigma=(5, 5, 0)), photo)
        a = ax[i, 0]; a.imshow(cut(photo))
        for k, col in [("similar", "#35b7ff"), ("distinct", "#ff7f0e")]:
            ey, ex = np.nonzero(cut(f["cls"][k])); a.scatter(ex, ey, s=5, c=col, marker="s", linewidths=0)
        m = (f["uvs"][:, 0] >= x0) & (f["uvs"][:, 0] < x1)
        a.scatter(f["uvs"][m, 0] - x0, f["uvs"][m, 1] - y0, s=46, c="#ff3b30", edgecolors="white", linewidths=.9)
        a.set_ylabel(label, fontsize=12, fontweight="bold"); n = r["outline_px"]
        a.set_xlabel(f"outline with a color edge: {n['distinct']} px, without: {n['similar']} px", fontsize=9)
        for j, n in [(1, "Gaussian"), (2, "joint bilateral")]:
            a = ax[i, j]; im = a.imshow(cut(f["fills"][n]), **kw); ey, ex = np.nonzero(cut(edge)); a.scatter(ex, ey, s=1.5, c="#ff7f0e", linewidths=0)
            a.set_xlabel(f"error on the statue {r['fills'][n]['mae_object']:.2f} m", fontsize=9)
        a = ax[i, 3]; dm = a.imshow(cut(np.abs(f["fills"]["joint bilateral"] - f["fills"]["Gaussian"])), cmap="magma", vmin=0, vmax=3)
        a.set_xlabel(f"mean change {r['photo_changes_m']['joint bilateral']:.2f} m", fontsize=9)
        dist, (iy, ix) = ndi.distance_transform_edt(~np.isfinite(f["ref"]), return_indices=True)
        ax[i, 4].imshow(cut(np.where(dist <= 3, f["ref"][iy, ix], np.nan)), **kw)
    for a, t in zip(ax[0], ["photo, radar seeds, outline", "depth without the photo", "depth with the photo", "what the photo changed", "LiDAR (reference)"]):
        a.set_title(t, fontsize=11, fontweight="bold")
    for a in ax.ravel():
        a.set_xticks([]); a.set_yticks([])
    fig.colorbar(dm, ax=ax[:, 3], location="bottom", shrink=.8, aspect=30, label="change in depth (m)")
    fig.colorbar(im, ax=ax[:, 4], location="bottom", shrink=.8, aspect=30, label="range from the camera (m), near is white")
    fig.savefig(out, dpi=170); print("saved", out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--day", nargs=4, required=True, metavar=("TRACE", "T0", "T1", "T_SHOWN")); ap.add_argument("--night", nargs=4, required=True, metavar=("TRACE", "T0", "T1", "T_SHOWN"))
    ap.add_argument("--centre-day", type=float, nargs=2, required=True); ap.add_argument("--centre-night", type=float, nargs=2, required=True)
    ap.add_argument("--step", type=float, default=5.0, help="seconds between scored frames"); ap.add_argument("--window", type=float, default=1.0, help="seeds use the frames within this many seconds")
    ap.add_argument("--radius", type=float, default=0.9, help="the object: LiDAR points within this distance of the centre (m)")
    ap.add_argument("--scale", type=float, default=0.25); ap.add_argument("--sigma-x", type=float, default=100.0); ap.add_argument("--sigma-y", type=float, default=320.0)
    ap.add_argument("--sigma-c", type=float, default=0.08); ap.add_argument("--ls-sigma", type=float, default=0.05); ap.add_argument("--ls-lambda", type=float, default=1.0)
    ap.add_argument("--out", required=True)
    a = ap.parse_args(); tmp = a.out + "._frame.png"
    res, shown, sums = {}, [], {}
    for label, (tr, t0, t1, ts), c in [("day", a.day, a.centre_day), ("night", a.night, a.centre_night)]:
        rows, (P, pts, T_rl, ts0) = walk(tr.rstrip("/"), float(t0), float(t1), c, a, tmp)
        sums[label] = summary(rows); res[label] = dict(trace=os.path.basename(tr.rstrip("/")), window=[float(t0), float(t1)], summary=sums[label], frames=rows)
        if ts == "typical":                                                 # the frame whose change by the photo is nearest to the walk's median
            ts = min(rows, key=lambda t: abs(rows[t]["photo_changes_m"]["joint bilateral"] - sums[label]["photo_changes_m"]["joint bilateral"]))
        else:
            ts = min(rows, key=lambda t: abs(t - float(ts)))               # the scored frame nearest to the one asked for
        f = one_frame(tr.rstrip("/"), P, pts, T_rl, ts0 + ts, c, a, tmp)
        res[label]["shown"] = dict(t=ts, **f["res"]); shown.append((label, f))
        s = sums[label]; print(f"\n{label}: {s['frames']} frames, {s['seeds_median']:.0f} seeds, outline pixels {s['outline_px']}, photo moves the depth by {s['photo_changes_m']}")
        for n, o in s["fills"].items():
            print(f"  {n:28s} MAE {o['mae']:.2f} m, statue {o['mae_object']:.2f} m, outline kept {o['outline_kept_all']:.0%} "
                  f"(distinct {o['outline_kept_distinct'] if o['outline_kept_distinct'] is None else round(o['outline_kept_distinct'], 2)}, "
                  f"similar {o['outline_kept_similar'] if o['outline_kept_similar'] is None else round(o['outline_kept_similar'], 2)})")
    res["params"] = {k: v for k, v in vars(a).items() if k not in ("day", "night", "out")}
    json.dump(res, open(os.path.splitext(a.out)[0] + ".json", "w"), indent=1)
    plot(a.out, shown, sums)


if __name__ == "__main__":
    main()
