"""Accumulate the radar model's reconstruction of one object over an orbit and write a PLY.

    python -m src.ext.obj_radar.export_ply data/raw/2026-11-03.17-01-12 \
        --dump /data/berlin/grt/2026-11-03.17-01-12 --centre -13.20 -9.87 --orbit 30 165 \
        --pedestal-radius 0.39 --out out/scotty_radar.ply

The radar's own 3D of the object, in the frame `src.ext.obj_lidar.export_ply` writes: x, y in the
world's orientation about the refined pedestal centre, z = height above that scan's local ground. The
two PLYs therefore overlay without a fit, and so does the DA3 one once `align_to_lidar` has placed it.

GRT (`--source grt`, the default) predicts a 64 x 128 x 64 (elevation, azimuth, range) occupancy grid
per radar frame, already in the LiDAR sensor frame, so no extrinsic enters here. Cells above
--threshold are taken as points. Only the **first** occupied cell of each (el, az) column is kept:
behind a surface the grid keeps firing, and accumulating those over an orbit fills the object solid.

`--source cfar` instead replays the CFAR point cloud of `data/recon/<trace>/radar_points.npz`. Those
points carry no elevation, so they are drawn at the radar's height above the ground — a flat ring, not
a shape. It is there as the baseline the model is supposed to beat, not as a reconstruction.

Per scan the object's centre is refined on its pedestal exactly as the LiDAR export does, and the local
ground comes from the LiDAR points of that instant (the GRT grid has no ground fit of its own).

`--colour photo` takes the colour from the camera instead of the height, the same way the LiDAR export
does: the points of each frame are projected into the camera image of that same instant through the
fisheye model and the rig solve, and the pixel they land on is the colour.

For GRT that is geometrically honest — the occupancy grid has 64 elevation bins and its cells are
already in the LiDAR frame, so a cell is projected from where the model says it is. For CFAR it is not:
those detections carry no usable elevation and are placed at the radar's own height, so the colour is
whatever the camera sees in that direction **at radar height**, which is right for a wall and wrong for
anything low or high. It is still worth having — it says what the radar was pointed at — but it is not
the colour of the thing that returned the echo. Points with no colour keep `--no-colour` grey.

--scene widens the cut-out and drops the per-scan re-centring, for the background layer of the viewer.
The re-centring is what takes the odometry's jitter out of the object, but it is a correction measured
on the pedestal: applied to something 10 m away it would move that thing by the same amount for no
reason. So the scene is accumulated in the world frame and only shifted, once, so that the refined
pedestal centre is the origin — the same thing `src.ext.obj_lidar.export_scene` does for the LiDAR.
"""
import argparse, json, os

import numpy as np

from ...calib.lidar import LidarTrace
from ...calib.transform import joint_path
from ...recon.accumulate import height_above_ground
from ...recon.closeup import Scan
from ..obj_lidar.export_ply import sample_colour

CAM = "calib/camera_fisheye_iq1m.json"


class FreeScan:
    """One scan with its pose and ground, but no object to re-centre on.

    `Scan` refines a centre on the object's pedestal, which is what makes an object frame possible.
    A scene has no pedestal to fit, so --no-pedestal uses this instead: the same pose and the same
    per-scan ground, with the centre left wherever --centre says and no correction applied."""

    def __init__(self, lt, L, t_unix, c_world):
        self.j = int(np.argmin(np.abs(L["t"] - t_unix)))
        self.T = L["T"][self.j]
        xyz = lt.xyz(lt.index_at(t_unix))
        self.xyz = xyz[np.linalg.norm(xyz[:, :2], axis=1) > 0.5]
        self.h = height_above_ground(self.xyz)
        self.c = (self.T[:3, :3].T @ (np.r_[c_world, self.T[2, 3]] - self.T[:3, 3]))[:2]
        self.fit, self.n_slice, self.radius = 1.0, 10 ** 9, None

    def cut(self, r):
        return np.hypot(*(self.xyz[:, :2] - self.c).T) < r

    def world_xy(self, xy):
        return xy @ self.T[:2, :2].T + self.T[:2, 3]
from ...grt.occupancy import GridGeometry
from ..obj_lidar.export_ply import voxel_mean, write_ply


def first_return(occ):
    """(el, az, rng) bool -> (el, az) index of the first occupied range cell, -1 where none."""
    any_ = occ.any(axis=-1)
    k = occ.argmax(axis=-1)
    k[~any_] = -1
    return k


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("trace")
    ap.add_argument("--dump", help="GRT dump dir (occ3d_logit.npy, ts.npy); required for --source grt")
    ap.add_argument("--source", choices=("grt", "cfar"), default="grt")
    ap.add_argument("--centre", type=float, nargs=2, required=True)
    ap.add_argument("--orbit", type=float, nargs=2, required=True)
    ap.add_argument("--radius", type=float, default=1.2, help="cut-out radius (m)")
    ap.add_argument("--scene", action="store_true",
                    help="the surroundings instead of the object: world frame, no per-scan re-centring")
    ap.add_argument("--slice", type=float, nargs=2, default=(0.45, 1.0))
    ap.add_argument("--pedestal-radius", type=float, default=None)
    ap.add_argument("--no-pedestal", action="store_true",
                    help="--scene with no object in it: skip the pedestal fit, keep the pose and ground")
    ap.add_argument("--threshold", type=float, default=0.5, help="GRT occupancy probability")
    ap.add_argument("--all-cells", action="store_true", help="keep every occupied cell, not just the first of each column")
    ap.add_argument("--all-detections", action="store_true", help="--source cfar: keep the points the static-world filter rejected too")
    ap.add_argument("--z-min", type=float, default=0.05)
    ap.add_argument("--z-max", type=float, default=2.6)
    ap.add_argument("--stride", type=int, default=2, help="use every n-th LiDAR scan")
    ap.add_argument("--voxel", type=float, default=0.02)
    ap.add_argument("--colour", choices=("height", "photo"), default="height")
    ap.add_argument("--frames-dir", default=None,
                    help="--colour photo: dir of camera frames named <index>.jpg, index into camera/ts")
    ap.add_argument("--no-colour", type=int, nargs=3, default=(110, 110, 115),
                    help="--colour photo: grey for points the camera could not give a colour")
    ap.add_argument("--poses-dir", default="data/poses")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()

    name = os.path.basename(a.trace.rstrip("/"))
    lt = LidarTrace(a.trace)
    L = np.load(os.path.join(a.poses_dir, name, "lidar.npz"))
    t0 = np.fromfile(os.path.join(a.trace, "radar", "ts"), "<f8")[0]
    c_guess = np.array(a.centre)

    radius = a.pedestal_radius
    if a.no_pedestal:
        if not a.scene:
            raise SystemExit("--no-pedestal only makes sense with --scene")
        print("no pedestal: the world frame, shifted so --centre is the origin")
    elif radius is None:
        radius = Scan(lt, L, t0 + a.orbit[0], c_guess, None, a.slice).radius
        print(f"pedestal radius {radius:.2f} m (free fit on the first scan)")

    if a.source == "grt":
        if not a.dump:
            raise SystemExit("--dump is required for --source grt")
        G = GridGeometry(a.trace)
        ts_d = np.load(os.path.join(a.dump, "ts.npy"))
        logit = np.load(os.path.join(a.dump, "occ3d_logit.npy"), mmap_mode="r")
        print(f"GRT {logit.shape} cells, {len(ts_d)} frames, {ts_d[0] - t0:.1f}..{ts_d[-1] - t0:.1f} s; "
              f"cells {G.d_rng * 100:.0f} cm in range, {np.degrees(G.az[0] - G.az[1]):.2f} deg across")
    else:
        rec = np.load(os.path.join("data/recon", name, "radar_points.npz"))
        P = np.load(os.path.join(a.poses_dir, name, "radar.npz"))
        keep = rec["static"] if not a.all_detections else np.ones(len(rec["xyz"]), bool)
        cf_xyz, cf_t = rec["xyz"][keep], P["t"][rec["frame"][keep]]
        print(f"CFAR {keep.sum():,} of {len(keep):,} points" + ("" if a.all_detections else " pass the static filter"))

    photo = a.colour == "photo"
    if photo:
        if not a.frames_dir:
            raise SystemExit("--colour photo needs --frames-dir")
        import matplotlib.image as mpimg
        cam = json.load(open(CAM))
        lc = json.load(open(joint_path(a.trace)))["lidar_to_camera"]
        R_lc, t_lc = np.array(lc["R"]), np.array(lc["t_m"])
        cam_ts = np.fromfile(os.path.join(a.trace, "camera", "ts"), "<f8")
        grey = np.array(a.no_colour, np.uint8)
        # what the clocks allow, before any choice this script makes: every radar frame against its
        # nearest camera frame. 20 Hz and 30 Hz beat with a 100 ms period, so a stride that is a
        # multiple of 100 ms always lands on the same phase and flatters the number below.
        _r = np.fromfile(os.path.join(a.trace, "radar", "ts"), "<f8")
        _k = np.searchsorted(cam_ts, _r).clip(1, len(cam_ts) - 1)
        _d = np.minimum(np.abs(cam_ts[_k] - _r), np.abs(cam_ts[_k - 1] - _r)) * 1000
        print(f"temporal alignment, every radar frame to its nearest camera frame: "
              f"median {np.median(_d):.1f} ms, 95th {np.percentile(_d, 95):.1f} ms, max {_d.max():.1f} ms")
        print(f"photo colour: {len(cam_ts)} camera frames"
              + ("" if a.source == "grt" else "; CFAR has no elevation, so the colour is sampled"
                                              " at the radar's height, not at the target"))

        dt_cam = []                              # |camera time - the radar instant the points are from|
        _cache = {}

        def frame_index(t_unix):
            """Nearest camera frame BY TIMESTAMP. The streams start seconds apart and run at
            different rates, so a frame number would be the wrong frame; see rig-health."""
            k = int(np.argmin(np.abs(cam_ts - t_unix)))
            dt_cam.append(abs(float(cam_ts[k] - t_unix)))
            return k

        def frame_by_index(k):
            if k in _cache:
                return _cache[k]
            f = os.path.join(a.frames_dir, f"{k:06d}.jpg")
            img = mpimg.imread(f) if os.path.exists(f) else None
            _cache.clear(); _cache[k] = img      # one at a time: these are 1920x1080
            return img

    sel = np.flatnonzero((L["t"] >= t0 + a.orbit[0]) & (L["t"] < t0 + a.orbit[1]))[::a.stride]
    pts, hts, cols, used, n_frames = [], [], [], 0, 0
    n_got, n_tot = 0, 0
    scans = []                                   # (t, refined centre in world xy, ground z in world) per fitted scan
    for j in sel:
        t = L["t"][j]
        s = (FreeScan(lt, L, t, c_guess) if a.no_pedestal
             else Scan(lt, L, t, c_guess, radius, a.slice))
        if s.fit < 0.3 or s.n_slice < 200:
            continue
        used += 1
        # local ground of this scan, in the sensor frame: z of the LiDAR points minus their height
        # the ground is read near the sensor, not near the object: on a scene the sensor can be tens
        # of metres from --centre, and a cut around the centre would then find nothing to fit
        near = (np.linalg.norm(s.xyz[:, :2], axis=1) < 12.0 if a.no_pedestal
                else s.cut(min(a.radius + 1.0, 12.0)))
        if near.sum() < 200:
            continue
        # z - h is the ground under each point, but only for points that are ON the ground: over a
        # bench, a wall or a tree the pair can disagree, and on an open scene with few returns the
        # plane fit inside height_above_ground can tilt, which took the Cut's estimate to +-10 m.
        # Restricting the median to near-ground points brings it back to the metre it should be.
        # |h| < 0.3, not h < 0.3: a tilted plane fit gives far points large NEGATIVE h, and
        # z - h then lands metres ABOVE the sensor. Those are exactly the points to exclude.
        low = near & (np.abs(s.h) < 0.3)
        ground_z = float(np.median(s.xyz[low if low.sum() >= 50 else near, 2]
                            - s.h[low if low.sum() >= 50 else near]))
        # ground_z is measured at the sensor; anchoring it at --centre and rotating is only safe
        # while the centre is close. On a scene it is not, so anchor it under the sensor.
        anchor = np.r_[0.0, 0.0, ground_z] if a.no_pedestal else np.r_[s.c, ground_z]
        scans.append((t, s.world_xy(s.c), float((s.T[:3, :3] @ anchor + s.T[:3, 3])[2]), s.T))

        if a.source == "cfar":
            continue
        if a.source == "grt":
            k = int(np.argmin(np.abs(ts_d - t)))
            if abs(ts_d[k] - t) > 0.15:
                continue
            n_frames += 1
            p = 1.0 / (1.0 + np.exp(-np.asarray(logit[k], dtype=np.float32)))
            occ = p > a.threshold
            if a.all_cells:
                cells = np.argwhere(occ)
            else:
                kk = first_return(occ)
                el, az = np.nonzero(kk >= 0)
                cells = np.stack([el, az, kk[el, az]], axis=1)
            if not len(cells):
                continue
            xyz = G.xyz(cells)
        h = xyz[:, 2] - ground_z
        if a.scene:
            w = s.world_xy(xyz[:, :2])                        # no re-centring: it is a pedestal fit
            m = (np.hypot(*(w - s.world_xy(s.c)).T) < a.radius) & (h > a.z_min) & (h < a.z_max)
            if not m.any():
                continue
            pts.append(w[m])
        else:
            m = (np.hypot(*(xyz[:, :2] - s.c).T) < a.radius) & (h > a.z_min) & (h < a.z_max)
            if not m.any():
                continue
            pts.append((xyz[m, :2] - s.c) @ s.T[:2, :2].T)
        hts.append(h[m])
        if photo:
            c = np.tile(grey, (int(m.sum()), 1))
            # ts_d[k] is the radar frame these cells came from; t is the LiDAR scan that gave the
            # pose. They are within --max-dt of each other and the camera is matched to the radar.
            img = frame_by_index(frame_index(ts_d[k]))
            if img is not None:
                cc, got = sample_colour(xyz[m], img, R_lc, t_lc, cam)
                c[got] = cc[got]
                n_got += int(got.sum())
            n_tot += int(m.sum())
            cols.append(c)

    if a.source == "cfar":
        # every detection goes to the scan nearest it in time: that scan's refined centre and ground
        if not scans:
            raise SystemExit("no scan passed the pedestal fit")
        s_t = np.array([r[0] for r in scans]); s_c = np.array([r[1] for r in scans]); s_g = np.array([r[2] for r in scans])
        j = np.clip(np.searchsorted(s_t, cf_t), 0, len(s_t) - 1)
        j = np.where((j > 0) & (np.abs(s_t[np.maximum(j - 1, 0)] - cf_t) < np.abs(s_t[j] - cf_t)), j - 1, j)
        h = cf_xyz[:, 2] - s_g[j]
        # The object frame's orientation is the world's, so only a shift is needed. On a --scene that
        # shift is applied once below, for every source together; applying it here as well would move
        # the cloud twice, which is what it used to do.
        rel = cf_xyz[:, :2] - s_c[j]
        d = cf_xyz[:, :2] if a.scene else rel
        m = (np.hypot(*rel.T) < a.radius) & (h > a.z_min) & (h < a.z_max)
        n_frames = len(np.unique(rec["frame"]))
        pts, hts = [d[m]], [h[m]]
        if photo:
            sub = np.flatnonzero(m)
            c = np.tile(grey, (len(sub), 1))
            s_T = [r[3] for r in scans]
            # every detection carries its own radar timestamp, so the camera frame is chosen per
            # point, not per LiDAR scan: radar runs at 20 Hz against the LiDAR's 10, and grouping by
            # scan would use a frame up to 50 ms stale. The pose is still the scan's, which is the
            # best available and is what the point's world position was built from.
            kc = np.array([frame_index(tt) for tt in cf_t[sub]])
            order = np.argsort(kc, kind="stable")
            for kk in np.unique(kc):
                sel_p = order[np.searchsorted(kc[order], kk):np.searchsorted(kc[order], kk, "right")]
                img = frame_by_index(kk)
                if img is None:
                    continue
                for jj in np.unique(j[sub][sel_p]):
                    q = sel_p[j[sub][sel_p] == jj]
                    T = s_T[jj]
                    xs = (cf_xyz[sub[q]] - T[:3, 3]) @ T[:3, :3]
                    cc, got = sample_colour(xs, img, R_lc, t_lc, cam)
                    c[q[got]] = cc[got]
                    n_got += int(got.sum())
            n_tot += len(sub)
            cols = [c]

    if not pts:
        raise SystemExit("nothing landed on the object; check --centre, --threshold and --orbit")

    xy = np.concatenate(pts); h = np.concatenate(hts)
    if a.scene:
        c_ref = (np.array(a.centre) if a.no_pedestal
                 else np.array([r[1] for r in scans]).mean(0))    # one shift, so the object is the origin
        xy = xy - c_ref
        print(f"scene: world frame, shifted so the refined centre {c_ref.round(2)} is the origin")
    xyz = np.column_stack([xy, h])

    if photo:
        rgb = np.concatenate(cols)
        d = np.array(dt_cam)
        print(f"photo colour: {n_got:,} of {n_tot:,} points got a pixel "
              f"({100 * n_got / max(n_tot, 1):.0f}%)")
        print(f"  the {len(d):,} frames actually used: median {np.median(d) * 1000:.1f} ms, "
              f"max {d.max() * 1000:.1f} ms")
        if np.median(d) * 1000 < 0.5 * np.median(_d):
            print(f"  (that is better than the stream's {np.median(_d):.1f} ms only because this stride"
                  f" is a multiple of the 100 ms beat between 20 and 30 Hz, so every sample lands on"
                  f" the same phase — not because the clocks are tighter than they are)")
    else:
        import matplotlib
        rgb = (matplotlib.colormaps["turbo"](np.clip(h / (2.5 if a.scene else 2.2), 0, 1))[:, :3] * 255).astype(np.uint8)

    n_raw = len(xyz)
    if a.voxel > 0:
        xyz, rgb = voxel_mean(xyz, rgb.astype(float), a.voxel)

    write_ply(a.out, xyz, rgb)
    print(f"{name} {a.orbit[0]:.0f}-{a.orbit[1]:.0f} s, source {a.source}: {used} of {len(sel)} scans fitted, "
          f"{n_frames} radar frames contributed")
    print(f"{n_raw:,} points -> {len(xyz):,} after {a.voxel * 100:.0f} cm voxels; "
          f"extent x {xyz[:, 0].min():+.2f}..{xyz[:, 0].max():+.2f}, y {xyz[:, 1].min():+.2f}..{xyz[:, 1].max():+.2f}, "
          f"height {xyz[:, 2].min():.2f}..{xyz[:, 2].max():.2f} m")
    print("saved", a.out, f"({os.path.getsize(a.out) / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
