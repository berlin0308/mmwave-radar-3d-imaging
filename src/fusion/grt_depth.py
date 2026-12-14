"""GRT's 3D occupancy as a depth map in the camera image.

GRT (Huang et al., ICCV 2025) is a network that takes the raw radar frame and returns occupancy on a grid of
64 elevations x 128 azimuths x 64 ranges in the LiDAR frame (src/grt/occupancy.py has the geometry, and
src/grt/infer.py writes the dumps this reads). The depth of a direction is the first cell along the range
whose probability is above the threshold, the way the GRT paper scores itself. Each such cell is put in the
camera with the LiDAR-to-camera calibration, like a LiDAR point, and the nearest one wins per pixel.
It uses the radar only: no photo, and the LiDAR only through the calibration.
"""
import json, os

import numpy as np

from ..calib.board_image import project_fisheye
from ..calib.transform import joint_path
from ..grt.occupancy import GridGeometry


def grt_depth_image(trace, dump, t_unix, scale=0.25, threshold=0.9, sub=5, fill=2, max_angle=np.radians(80)):
    """Depth (H, W) at `scale`, NaN where GRT has no occupied cell, and the time offset of the GRT frame used (s)."""
    ts = np.load(os.path.join(dump, "ts.npy")); k = int(np.abs(ts - t_unix).argmin())
    logit = np.asarray(np.load(os.path.join(dump, "occ3d_logit.npy"), mmap_mode="r")[k], np.float32); G = GridGeometry(trace)
    occ = logit > np.log(threshold / (1 - threshold)); first = occ.argmax(axis=-1); has = occ.any(axis=-1)
    f = (np.arange(sub) + 0.5) / sub - 0.5                                # each cell is drawn as sub x sub rays across its own width
    d_el = np.gradient(G.el)[:, None, None, None] * f[None, None, :, None]; d_az = np.gradient(G.az)[None, :, None, None] * f[None, None, None, :]
    el = G.el[:, None, None, None] + d_el + 0 * d_az; az = G.az[None, :, None, None] + d_az + 0 * d_el
    r = np.broadcast_to(G.rng[first][:, :, None, None], el.shape); m = np.broadcast_to(has[:, :, None, None], el.shape)
    xyz = np.stack([r * np.cos(el) * np.cos(az), r * np.cos(el) * np.sin(az), r * np.sin(el)], axis=-1)[m]
    path = joint_path(trace); j = json.load(open(path)); lc = j["lidar_to_camera"]; R, t = np.array(lc["R"]), np.array(lc["t_m"])
    cam = json.load(open(os.path.join(os.path.dirname(path), os.path.basename(j["radar_to_camera"]["intrinsics"]))))
    xc = xyz @ R.T + t; d = np.linalg.norm(xc, axis=1); ok = (xc[:, 2] > 0.1) & (np.arccos(np.clip(xc[:, 2] / d, -1, 1)) < max_angle)
    uv = np.floor(project_fisheye(xc[ok], cam) * scale).astype(int); d = d[ok]; H, W = int(cam["h"] * scale), int(cam["w"] * scale)
    inb = (uv[:, 0] >= 0) & (uv[:, 0] < W) & (uv[:, 1] >= 0) & (uv[:, 1] < H); uv, d = uv[inb], d[inb]; order = np.argsort(-d)
    depth = np.full((H, W), np.nan); depth[uv[order, 1], uv[order, 0]] = d[order]
    if fill:                                                              # close the pixel-wide seams between neighbouring cells
        from scipy import ndimage as ndi
        dist, (iy, ix) = ndi.distance_transform_edt(~np.isfinite(depth), return_indices=True); depth = np.where(dist <= fill, depth[iy, ix], np.nan)
    return depth, float(ts[k] - t_unix)
