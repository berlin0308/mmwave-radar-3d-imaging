# 3D imaging with a mmWave radar and a camera

Final project for 15-663 Computational Photography at Carnegie Mellon University, by Po-Lin Chen.

A single-chip radar (TI AWR1843Boost) and a fisheye camera sit on a handheld rig from the CMU WiSE Lab, next to an Ouster LiDAR that I use as ground truth. I wrote the radar processing from the raw ADC samples, calibrated the three sensors with a flat board, and made two 3D outputs: a point cloud stacked over a walk, and a dense depth map filled from the radar's few points over one photo.

**[Read the report](REPORT.md)**. It has the same text as the submitted PDF. The LaTeX source is `report/report.tex`.

![Overview of the pipeline](figures/overview.png)

## Results

| What | Result |
|---|---|
| Radar range against a tape measure | within ±1.2 cm |
| Radar to LiDAR calibration | 0.58° in azimuth, 1.6 cm in range (2.89° before the board was treated as a mirror) |
| LiDAR to camera calibration | 6.4 px |
| Stacked radar points within 0.5 m of a LiDAR point | 92% on a daytime walk, 90% at night |
| Dense depth, error on the statue, radar points only | 1.45 m by day, 2.08 m at night |
| Dense depth, radar points and the photo's colors | 2.27 m by day, 2.04 m at night |
| Dense depth, radar points and a pretrained depth network | 0.27 m by day, 0.25 m at night |

The dense depth numbers are medians over 26 frames of each walk around the Scotty statue.

![Depth along one image row through the statue, by day and at night](figures/orbit_dense_profile_families.png)

## Layout

| Path | What |
|---|---|
| `REPORT.md`, `report/report.tex` | the report, as Markdown and as LaTeX |
| `src/radar/` | raw ADC to range, Doppler, angle, CFAR and 3D points |
| `src/calib/`, `calib/` | radar, LiDAR and camera extrinsics from a flat board |
| `src/recon/` | poses from the LiDAR (KISS-ICP), the static-point test, stacking over a walk |
| `src/fusion/`, `src/eval/` | radar seeds in the photo, the fills, scoring against the LiDAR, the pretrained depth network |
| `src/grt/` | running the released GRT model on a recording (notes in `docs/grt.md`) |
| `src/report/` | report figures, and `tex_to_md` that writes `REPORT.md` |
| `experiments/` | one write-up per experiment, with an index in `docs/experiments.md` |
| `docs/` | session logs, the list of recordings, GRT notes |
| `scripts/` | recording on the rig and checking a recording |
| `figures/` | figures, named by scene and date |
| `tests/` | each radar stage against the rig's own library |
| `src/ext/`, `experiments/obj-orbit-360/` | Yining's reconstruction of the statue (see Credits) |
| `data/`, `out/` | recordings and outputs, not in git |

## Setup

```bash
uv venv -p 3.12 && source .venv/bin/activate
uv pip install "roverd[video] @ git+https://github.com/RadarML/red-rover.git#subdirectory=format" xwr tqdm matplotlib scipy pyyaml pytest
```

Without `uv`: `python3 -m venv .venv && .venv/bin/pip install ...` with the same packages.

Put the recordings under `data/raw/` with their original names, for example `data/raw/2026-10-29.15-49-40/`. Symlinks are fine.

```bash
python -m pytest tests/ -q                                                   # each stage against xwr.rsp
python -m src.radar data/raw/2026-10-29.15-49-40 --time 720 --accumulate 20  # point cloud of one second
python -m src.report.tex_to_md                                               # REPORT.md from report/report.tex
```

The command behind each figure is in the README of its experiment under `experiments/`.

## Using the calibration

```python
from src.calib.transform import RadarToLidar, RadarToCamera
T = RadarToLidar.load_joint();  xyz_lidar = T(xyz_radar)     # radar frame to LiDAR frame
C = RadarToCamera.load_joint(); uv = C.pixels(xyz_radar)     # radar frame to pixels in the 1920x1080 fisheye image
```

`calib/extrinsics_joint.json` is the calibration of the rig from 10/29 on. `load_joint(trace=...)` picks the older one for the recordings of 10/21. How it was solved is in `experiments/m4-extrinsics/`.

## Credits

- The rig was lent by the CMU WiSE Lab.
- GRT (Huang et al., ICCV 2025) and Depth Anything V2 (Yang et al., 2024) are released pretrained models. I ran them as they are and did not train them.
- The reconstruction of the statue from radar, LiDAR and camera in `src/ext/` and `experiments/obj-orbit-360/` is by Yining ([write-up](https://claude.ai/artifact/Cc611gCdM8FRype53aoxeC)). It is not part of the course report. `CONTRIBUTING.md` is the guide I wrote for that work.
- I used an AI assistant (Claude) for parts of the code and for editing the text. The instructor approved AI coding tools for this project.
