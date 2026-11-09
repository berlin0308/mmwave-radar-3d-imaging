"""Pack every scene's clouds into one JSON payload for the shareable page.

The served viewer (`serve.py`) streams whole PLYs off nunga; the shareable page has to carry its
points inside the HTML, so each cloud is thinned, quantised to int16 against a per-scene scale and
base64'd. Scene definitions come from `serve.SCENES`, so the two viewers cannot drift apart.

    python -m src.ext.viewer.pack_artifact --out out/artifact_payload.json
"""
import argparse
import base64
import json
import os

import numpy as np

from src.ext.obj_rgb.align_to_lidar import read_ply
from src.ext.viewer.serve import SCENES


def thin(xyz, rgb, n, seed=0):
    if len(xyz) <= n:
        return xyz, rgb
    idx = np.random.default_rng(seed).choice(len(xyz), n, replace=False)
    idx.sort()
    return xyz[idx], (rgb[idx] if rgb is not None else None)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", default="out/artifact_payload.json")
    p.add_argument("--object-points", type=int, default=6000)
    p.add_argument("--scene-points", type=int, default=12000)
    a = p.parse_args()

    out = {"scenes": []}
    for sc in SCENES:
        is_scene = sc["pedestal_radius"] == 0.0
        budget = a.scene_points if is_scene else a.object_points
        clouds, loaded = [], []
        for name, path, colour, note, _photo, _scene_ply, on in sc["models"]:
            if not os.path.exists(path):
                print(f"  missing, skipped: {path}")
                continue
            xyz, rgb = read_ply(path)
            loaded.append((name, path, colour, note, on, xyz, rgb))
        if not loaded:
            print(f"{sc['key']}: nothing to pack")
            continue
        # one scale for the whole scene, so the clouds stay registered to each other
        allxyz = np.concatenate([x for *_, x, _ in loaded])
        sr = float(np.percentile(np.abs(allxyz[:, :2]), 99.9)) or 1.0
        sz = float(np.percentile(allxyz[:, 2], 99.9)) or 1.0
        for name, path, colour, note, on, xyz, rgb in loaded:
            xyz, rgb = thin(xyz, rgb, budget)
            q = np.empty((len(xyz), 3), "<i2")
            q[:, 0] = np.clip(xyz[:, 0] / sr * 32000, -32000, 32000)
            q[:, 1] = np.clip(xyz[:, 1] / sr * 32000, -32000, 32000)
            q[:, 2] = np.clip(xyz[:, 2] / sz * 32000, -32000, 32000)
            c = dict(name=name, colour=colour, note=note, n=len(xyz), on=bool(on),
                     xyz=base64.b64encode(q.tobytes()).decode())
            if rgb is not None:
                c["rgb"] = base64.b64encode(rgb.astype("u1").tobytes()).decode()
            clouds.append(c)
            print(f"  {sc['key']:<11} {name:<26} {len(xyz):>6,} pts"
                  f"{'  + photo' if rgb is not None else ''}")
        out["scenes"].append(dict(key=sc["key"], title=sc["title"], subtitle=sc["subtitle"],
                                  scale=dict(r=round(sr, 3), z=round(sz, 3)),
                                  scene=is_scene, clouds=clouds))

    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    with open(a.out, "w") as f:
        json.dump(out, f, separators=(",", ":"))
    print(f"\nsaved {a.out} ({os.path.getsize(a.out) / 1e6:.1f} MB), "
          f"{len(out['scenes'])} scenes, {sum(len(s['clouds']) for s in out['scenes'])} clouds")


if __name__ == "__main__":
    main()
