"""What the camera loses at night on the two walks around the statue, measured on the photos alone.

    python -m src.recon.camera_day_night --day data/raw/2026-11-03.17-01-12 30 165 95 \
        --night data/raw/2026-11-19.17-55-35 10 143 70 --out figures/camera_day_night.png

Each walk is given as trace, start, end and the time of the frame drawn (s from the first camera frame).
One frame every --step seconds is measured:
  brightness      median grey level of the frame, and the share of pixels darker than 16 of 255
  depth steps     the LiDAR in the image marks where the range steps by more than 1 m inside a 9 x 9 window
                  (quarter-size image, nearest side closer than 10 m); the colour difference across such a
                  step is the distance in Lab between the mean colour on its near side and on its far side.
                  A step counts as visible in the photo from 15 Lab units on, the threshold of the outline test.
  feature matches ORB keypoints matched to the frame 0.2 s later (ratio test 0.75), and how many of the
                  matches agree with one fundamental matrix (RANSAC, 2 px)
The LiDAR only says where the depth steps are. Writes the figure and a JSON next to it.
"""
import argparse, json, os

import numpy as np

from ..eval.lidar_depth import lidar_depth_image

SCALE, R, JUMP, VISIBLE, HIDDEN = 0.25, 4, 1.0, 15.0, 7.0
DAY, NIGHT = "#e69f00", "#0072b2"


def step_contrast(lab, ref, rng, max_n=1500):
    """Pixels on a LiDAR depth step (y, x) and the Lab colour difference between the near and the far side of each."""
    H, W = ref.shape; ys, xs = np.where(np.isfinite(ref)); yx, out = [], []
    for i in rng.permutation(len(ys)):
        y, x = ys[i], xs[i]
        if y < R or x < R or y >= H - R or x >= W - R:
            continue
        d = ref[y - R:y + R + 1, x - R:x + R + 1]; v = np.isfinite(d); lo, hi = d[v].min(), d[v].max()
        if hi - lo <= JUMP or lo > 10:
            continue
        near = v & (d < lo + 0.3 * (hi - lo)); far = v & (d > hi - 0.3 * (hi - lo))
        if near.sum() < 3 or far.sum() < 3:
            continue
        w = lab[y - R:y + R + 1, x - R:x + R + 1]
        yx.append((y, x)); out.append(np.linalg.norm(w[near].mean(0) - w[far].mean(0)))
        if len(out) >= max_n:
            break
    return np.array(yx).reshape(-1, 2), np.array(out)


def measure(cap, ts, trace, k, rng, gap=6):
    import cv2
    def grab(i):
        cap.set(cv2.CAP_PROP_POS_FRAMES, i); ok, f = cap.read(); assert ok, i; return f
    a, b = grab(k), grab(k + gap); ga, gb = cv2.cvtColor(a, cv2.COLOR_BGR2GRAY), cv2.cvtColor(b, cv2.COLOR_BGR2GRAY)
    orb = cv2.ORB_create(nfeatures=5000); ka, da = orb.detectAndCompute(ga, None); kb, db = orb.detectAndCompute(gb, None)
    good = inl = 0
    if da is not None and db is not None and len(ka) > 8 and len(kb) > 8:
        m = [p[0] for p in cv2.BFMatcher(cv2.NORM_HAMMING).knnMatch(da, db, k=2) if len(p) == 2 and p[0].distance < 0.75 * p[1].distance]; good = len(m)
        if good >= 8:
            F, mask = cv2.findFundamentalMat(np.float32([ka[p.queryIdx].pt for p in m]), np.float32([kb[p.trainIdx].pt for p in m]), cv2.FM_RANSAC, 2.0, 0.99)
            inl = int(mask.sum()) if mask is not None else 0
    small = cv2.resize(a, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_AREA); lab = cv2.cvtColor(small.astype(np.float32) / 255, cv2.COLOR_BGR2Lab)
    ref, _ = lidar_depth_image(trace, ts[k], scale=SCALE, scans=1); yx, c = step_contrast(lab, ref, rng)
    row = dict(brightness=float(np.median(ga)), dark=float((ga < 16).mean()), keypoints=len(ka), matches=good, inliers=inl, steps=int(len(c)))
    return row, c, yx, small[..., ::-1], ga


def walk(trace, t0, t1, t_shown, step):
    import cv2
    ts = np.fromfile(os.path.join(trace, "camera", "ts"), "<f8"); cap = cv2.VideoCapture(os.path.join(trace, "camera", "video.avi")); rng = np.random.default_rng(0)
    rows, cs, grey = [], [], np.zeros(256)
    for t in np.arange(t0, t1, step):
        row, c, _, _, g = measure(cap, ts, trace, int(np.searchsorted(ts, ts[0] + t)), rng); rows.append(dict(t=float(t), **row)); cs.append(c); grey += np.bincount(g.ravel(), minlength=256)
    _, c1, yx, photo, _ = measure(cap, ts, trace, int(np.searchsorted(ts, ts[0] + t_shown)), rng)
    c = np.concatenate(cs); med = lambda k: float(np.median([r[k] for r in rows]))
    s = dict(frames=len(rows), brightness=med("brightness"), dark=med("dark"), keypoints=med("keypoints"), matches=med("matches"), inliers=med("inliers"),
             steps=int(len(c)), step_contrast_median=float(np.median(c)), steps_visible=float((c >= VISIBLE).mean()), steps_hidden=float((c < HIDDEN).mean()))
    return dict(summary=s, rows=rows), c, grey / grey.sum(), (photo, yx, c1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--day", nargs=4, required=True, metavar=("TRACE", "T0", "T1", "T_SHOWN")); ap.add_argument("--night", nargs=4, required=True, metavar=("TRACE", "T0", "T1", "T_SHOWN"))
    ap.add_argument("--step", type=float, default=3.0); ap.add_argument("--out", required=True)
    a = ap.parse_args()
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    res, keep = {}, {}
    for label, (tr, t0, t1, ts) in [("day", a.day), ("night", a.night)]:
        r, c, grey, shown = walk(tr.rstrip("/"), float(t0), float(t1), float(ts), a.step)
        res[label] = dict(trace=os.path.basename(tr.rstrip("/")), window=[float(t0), float(t1)], shown=float(ts), **r); keep[label] = (c, grey, shown)
        s = r["summary"]; print(f"{label}: {s['frames']} frames, brightness {s['brightness']:.0f}, darker than 16: {s['dark']:.1%}, depth steps {s['steps']}, "
                                f"colour difference {s['step_contrast_median']:.1f}, visible {s['steps_visible']:.1%}, hidden {s['steps_hidden']:.1%}, "
                                f"ORB {s['keypoints']:.0f} keypoints, {s['matches']:.0f} matches, {s['inliers']:.0f} inliers")
    json.dump(res, open(os.path.splitext(a.out)[0] + ".json", "w"), indent=1)

    fig, ax = plt.subplots(2, 2, figsize=(11.0, 6.6), gridspec_kw=dict(height_ratios=[270 / 480 * 1.0, 0.62]), constrained_layout=True)
    for j, (label, col) in enumerate([("day", DAY), ("night", NIGHT)]):
        c, grey, (photo, yx, c1) = keep[label]; s = res[label]["summary"]; A = ax[0, j]
        A.imshow(photo); vis = c1 >= VISIBLE
        A.scatter(yx[~vis, 1], yx[~vis, 0], s=2.5, c="#35b7ff", linewidths=0); A.scatter(yx[vis, 1], yx[vis, 0], s=5, c="#ff7f0e", linewidths=0)
        A.set_title(f"{label}, {res[label]['trace'][5:10].replace('-', '/')}", fontsize=11, fontweight="bold"); A.set_xticks([]); A.set_yticks([])
        ax[1, 0].plot(np.arange(256), np.convolve(grey, np.ones(3) / 3, mode="same") * 100, color=col, lw=2, label=f"{label}: median {s['brightness']:.0f}")
        h, e = np.histogram(c, bins=np.arange(0, 62, 2)); ax[1, 1].step(e[:-1], h / len(c) * 100, where="post", color=col, lw=2,
                                                                        label=f"{label}: median {s['step_contrast_median']:.1f}, {s['steps_visible']:.0%} at 15 or more")
    ax[0, 0].set_ylabel("photo and LiDAR depth steps", fontsize=10, fontweight="bold")
    ax[0, 0].scatter([], [], s=20, c="#ff7f0e", label="depth step with a color edge"); ax[0, 0].scatter([], [], s=20, c="#35b7ff", label="depth step without one")
    ax[0, 0].legend(loc="lower left", fontsize=8, framealpha=.9)
    A = ax[1, 0]; A.set_xlabel("pixel brightness (0 to 255)"); A.set_ylabel("share of pixels (%)"); A.set_xlim(0, 255); A.set_yscale("log"); A.set_ylim(0.01, 30)
    A.legend(fontsize=9, frameon=False); A.set_title("brightness of the photos", fontsize=10, fontweight="bold")
    A = ax[1, 1]; A.axvline(VISIBLE, color="0.4", lw=1, ls="--"); A.set_xlabel("color difference across a depth step (Lab units)"); A.set_ylabel("share of depth steps (%)")
    A.set_xlim(0, 60); A.legend(fontsize=9, frameon=False); A.set_title("color difference where the depth steps", fontsize=10, fontweight="bold")
    for A in ax[1]:
        A.spines[["top", "right"]].set_visible(False)
    fig.savefig(a.out, dpi=170); print("saved", a.out)


if __name__ == "__main__":
    main()
