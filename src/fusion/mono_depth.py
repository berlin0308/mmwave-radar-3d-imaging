"""Camera-only depth for the frames of orbit_dense, from a pretrained monocular network.

    ~/nrdk-venv/bin/python src/fusion/mono_depth.py --json figures/orbit_dense_day_night.json \
        --code data/models/depth_anything_v2/code/metric_depth \
        --weights data/models/depth_anything_v2/weights/depth_anything_v2_metric_vkitti_vitl.pth --out out/mono_depth.npz

The network is Depth Anything V2 (Yang et al. 2024), the metric outdoor model, used as it is: one photo in,
distance in meters out, with no radar and no LiDAR. It is a comparison only and no part of the method.
It needs torch, so it is run as a file with an interpreter that has torch, not with the project's .venv.
The code and the weights are not in the repository (data/ is ignored); see the paths above.
Writes, per walk, the depth at the working scale of orbit_dense and the frame it was computed from.
With --all it also writes the depth of every scored frame of the two walks, under the keys day_<t> and night_<t>.
"""
import argparse, json, os, sys

import numpy as np

CONFIGS = {"vits": dict(encoder="vits", features=64, out_channels=[48, 96, 192, 384]),
           "vitb": dict(encoder="vitb", features=128, out_channels=[96, 192, 384, 768]),
           "vitl": dict(encoder="vitl", features=256, out_channels=[256, 512, 1024, 1024])}


def frame(trace, t):
    import cv2
    ts = np.fromfile(os.path.join(trace, "camera", "ts"), "<f8"); k = int(np.searchsorted(ts, ts[0] + t))
    cap = cv2.VideoCapture(os.path.join(trace, "camera", "video.avi")); cap.set(cv2.CAP_PROP_POS_FRAMES, k); ok, bgr = cap.read(); cap.release()
    assert ok, f"no frame {k} in {trace}"
    return bgr


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--json", required=True); ap.add_argument("--raw", default="data/raw")
    ap.add_argument("--code", required=True, help="the metric_depth folder of the Depth Anything V2 repository"); ap.add_argument("--weights", required=True)
    ap.add_argument("--encoder", default="vitl", choices=list(CONFIGS)); ap.add_argument("--max-depth", type=float, default=80.0, help="80 for the outdoor model, 20 for the indoor one")
    ap.add_argument("--input-size", type=int, default=518); ap.add_argument("--out", required=True)
    ap.add_argument("--all", action="store_true", help="every scored frame of the walks, not only the two that are drawn")
    a = ap.parse_args(); J = json.load(open(a.json)); scale = J["params"]["scale"]
    import cv2, torch
    sys.path.insert(0, os.path.abspath(a.code)); from depth_anything_v2.dpt import DepthAnythingV2
    model = DepthAnythingV2(**CONFIGS[a.encoder], max_depth=a.max_depth)
    model.load_state_dict(torch.load(a.weights, map_location="cpu", weights_only=True)); model = model.to("cuda" if torch.cuda.is_available() else "cpu").eval()
    out = {}
    for label in ("day", "night"):
        bgr = frame(os.path.join(a.raw, J[label]["trace"]), J[label]["shown"]["t"])
        with torch.no_grad():
            d = model.infer_image(bgr, a.input_size).astype(np.float32)   # meters, at the frame's own size
        out[label] = cv2.resize(d, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA); out[label + "_bgr"] = cv2.resize(bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        print(f"{label}: frame {bgr.shape}, depth {d.min():.2f} to {d.max():.2f} m, median {np.median(d):.2f} m")
        for t in (J[label]["frames"] if a.all else []):
            with torch.no_grad():
                d = model.infer_image(frame(os.path.join(a.raw, J[label]["trace"]), float(t)), a.input_size).astype(np.float32)
            out[f"{label}_{t}"] = cv2.resize(d, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True); np.savez_compressed(a.out, **out); print("saved", a.out)


if __name__ == "__main__":
    main()
