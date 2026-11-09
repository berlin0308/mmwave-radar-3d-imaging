"""Score object clouds against the LiDAR reference, with no fit between them.

Every cloud named here is already in the object frame (x, y about the refined pedestal centre,
z the height above that scan's local ground, the whole thing rotated onto the vertical measured
from the ground planes), so the only honest comparison is nearest-point distance with nothing
fitted. A fit would hide exactly the disagreement this experiment is trying to measure.

Both directions are always reported. The two radar clouds fail in opposite directions and a
one-directional score rates either of them well; see the experiment page.

    python -m src.ext.obj_score.compare --reference out/scotty_lidar_rgb.ply \
        "radar, GRT p > 0.9=out/scotty_radar_rgb.ply" \
        "radar, CFAR static=out/scotty_cfar_rgb.ply" \
        "RGB, DA3 with poses, 96 frames=out/da3_posed_n96_r504/object.ply"
"""
import argparse

import numpy as np
from scipy.spatial import cKDTree

from src.ext.obj_rgb.align_to_lidar import read_ply, voxel


def prepare(path, radius, z, voxel_size):
    """The cut-out both clouds are scored inside: a cylinder about the object's axis."""
    xyz, _ = read_ply(path)
    keep = (np.hypot(*xyz[:, :2].T) < radius) & (xyz[:, 2] > z[0]) & (xyz[:, 2] < z[1])
    return voxel(xyz[keep], voxel_size), float(xyz[:, 2].max())


def trimmed(d, keep):
    """Mean of the nearest `keep` share, so a handful of stray points cannot set the score."""
    return float(np.sort(d)[: max(1, int(keep * len(d)))].mean())


def compare(cloud, reference, keep, within):
    fwd = cKDTree(reference).query(cloud, workers=4)[0]
    rev = cKDTree(cloud).query(reference, workers=4)[0]
    return {
        "chamfer": 0.5 * (trimmed(fwd, keep) + trimmed(rev, keep)),
        "fwd": float(np.median(fwd)),
        "rev": float(np.median(rev)),
        "fwd_within": float((fwd < within).mean()),
        "rev_within": float((rev < within).mean()),
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("clouds", nargs="+", metavar="NAME=PATH")
    p.add_argument("--reference", required=True, help="the LiDAR cloud, in the same object frame")
    p.add_argument("--radius", type=float, default=1.2, help="cut-out radius about the axis (m)")
    p.add_argument("--z", type=float, nargs=2, default=(0.25, 2.2), help="height band (m)")
    p.add_argument("--voxel", type=float, default=0.02, help="both clouds thinned to this grid (m)")
    p.add_argument("--keep", type=float, default=0.8, help="share kept by the trimmed mean")
    p.add_argument("--within", type=float, default=0.05, help="the 'within' column (m)")
    a = p.parse_args()

    ref, ref_top = prepare(a.reference, a.radius, a.z, a.voxel)
    print(f"| Cloud | Points | Top | -> LiDAR, median | LiDAR ->, median "
          f"| Within {a.within * 100:.0f} cm | Symmetric trimmed Chamfer |")
    print("|---|---|---|---|---|---|---|")
    for spec in a.clouds:
        if "=" not in spec:
            p.error(f"expected NAME=PATH, got {spec!r}")
        name, path = spec.split("=", 1)
        cloud, top = prepare(path, a.radius, a.z, a.voxel)
        r = compare(cloud, ref, a.keep, a.within)
        print(f"| {name} | {len(cloud):,} | {top:.2f} m | {r['fwd'] * 100:.1f} cm "
              f"| {r['rev'] * 100:.1f} cm | {r['fwd_within']:.0%} / {r['rev_within']:.0%} "
              f"| {r['chamfer'] * 100:.2f} cm |")
    print(f"| LiDAR (reference) | {len(ref):,} | {ref_top:.2f} m | — | — | — | — |")
    print(f"\n*Both directions, {a.voxel * 100:.0f} cm voxels, {a.z[0]}–{a.z[1]} m, within "
          f"{a.radius} m of the axis. The Chamfer averages the nearest "
          f"{a.keep:.0%} of each direction. Nothing is fitted.*")


if __name__ == "__main__":
    main()
