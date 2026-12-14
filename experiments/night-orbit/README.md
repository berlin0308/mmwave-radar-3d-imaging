# Night orbit: the day chain, after dark

**Status:** done (2026-11-20). Proposal item 4, the night half.

## Question
Does the radar reconstruction of an orbited object change at night? Nothing in the chain uses the camera (poses from the LiDAR, static test from the radar's Doppler), so it should not.

## Data
- Night: `2026-11-19.17-55-35`, 10–143 s: two laps around the Scotty statue after dark, radius 2.2 m, 0.24 m/s.
- Day, for comparison: `2026-11-03.17-01-12`, 30–165 s: two passes around the same statue before dark, radius 2.6 m, 0.34 m/s.

## Method
The same commands and settings as the day orbit (`docs/sessions/2026-11-03.md`): KISS-ICP poses with gyro deskew, the radar's Doppler checked against the odometry, CFAR points accumulated in the world frame, the static-world test, the LiDAR layer 0.3–2.5 m above the ground with the same poses as the reference.

## Results

| | Day, 11/03 | Night, 11/19 |
|---|---|---|
| Odometry | 79 m path (whole trace), yaw −66° vs IMU −52° (whole trace) | 43 m path, two laps close to 0.57 m, yaw +723° vs IMU +731° |
| Doppler vs odometry, moving frames (> 0.3 m/s) | 90 % within 0.15 m/s, heading 8° | 15 frames only: 100 % within 0.15 m/s, heading 7° |
| CFAR detections | 67,106 | 78,868 |
| Kept by the static test | 68 % | 75 % |
| Kept points within 0.5 m of the LiDAR | 92 % | 90 % |
| LiDAR cells covered (all → kept) | 83 → 71 % | 89 → 72 % |

![Day and night orbits of the statue](../../figures/day_night_scotty.png)

*Top: a camera frame from each orbit. Bottom: radar points kept by the static test (colour = SNR) on the LiDAR (grey), with the path (blue), 14 m across, centred on the statue.*

![Night odometry](../../figures/poses_scotty_1119.png)

![Night Doppler check](../../figures/ego_check_scotty_1119.png)

![Night accumulation](../../figures/accum_scotty_1119.png)

## What the camera loses (added 12/12)

The table above only says the radar did not change. These two runs measure the camera on the same two walks.

**The photos alone** (`src.recon.camera_day_night`, one frame every 3 s, 45 frames per walk). A depth step is a place where the LiDAR range in the image jumps by more than 1 m; its color difference is the Lab distance between the near side and the far side.

| | Day, 11/03 | Night, 11/19 |
|---|---|---|
| Median brightness (0 to 255) | 93 | 8 |
| Pixels darker than 16 | 0.7 % | 91 % |
| Color difference across a depth step, median (Lab) | 2.8 | 0.4 |
| Depth steps with a color difference of 15 or more | 8.2 % | 2.2 % |
| Depth steps below 7 | 76 % | 94 % |
| ORB matches to the frame 0.2 s later (median; RANSAC inliers) | 378 (300) | 371 (294) |

![Photos by day and at night](../../figures/camera_day_night.png)

*Top: one frame from each walk with the LiDAR depth steps (orange: color difference of 15 or more, blue: less). Bottom: brightness of all measured frames, and the color difference across the depth steps.*

Feature matching did not drop. The lit windows give ORB enough corners, so this data does not show that a camera loses track at night.

**Dense depth with and without the photo** (`src.fusion.orbit_dense`, one frame every 5 s, 26 frames per walk). `dense_depth` needs a rig that stands still. Here the seeds are the stacked static points of the frames within 1 s, moved into the radar frame of the moment with the poses (8 seeds per frame by day, 9 at night). Joint bilateral without its color term is the Gaussian fill; least squares is run a second time on a blank guide.

| | Day, 11/03 | Night, 11/19 |
|---|---|---|
| Statue outline that has a color edge (15 or more) | 29 % (1,598 of 5,517 px) | 3 % (271 of 9,032 px); none in 17 of 26 frames |
| Depth moved by the photo, joint bilateral (median; quartiles) | 0.99 m (0.76 to 1.31) | 0.22 m (0.07 to 0.50) |
| Depth moved by the photo, least squares | 0.07 m | 0.05 m |
| Error above the ground, Gaussian / joint bilateral | 2.14 / 2.24 m | 2.17 / 2.17 m |
| Error above the ground, least squares blank / with photo | 2.12 / 2.10 m | 2.15 / 2.15 m |
| Error on the statue, Gaussian / joint bilateral | 1.45 / 2.27 m | 2.08 / 2.04 m |
| Outline kept, Gaussian / joint bilateral | 50 / 53 % | 51 / 52 % |

![Dense depth on the walks, with and without the photo](../../figures/orbit_dense_day_night.png)

*One frame per walk, the one on which the photo changes the depth by the walk's median amount. Columns: photo with the radar seeds and the statue's outline (orange where it has a color edge, blue where not), Gaussian fill, joint bilateral fill, the difference between the two, LiDAR. The lit windows in the night photo are blurred.*

**Why the night frame has a lower error with the photo.** On the statue, joint bilateral against Gaussian per frame: by day worse in 19 of 26 frames, better in 5 (median +0.29 m); at night the same within 0.1 m in 17 frames, better in 9, worse in none (median -0.04 m). In the night frame drawn (141 s) the statue's own seed reads 2.27 m (LiDAR 2.30 m). Without the photo it has 50 % of the weight on the statue and a seed on a lit window behind it (5.72 m) has 26 %. The statue is black (lightness 0.02) and that seed is bright (0.30), so with the color term its share falls to 1 % and the statue's own seed rises to 68 %. The statue moves from 3.46 to 2.74 m. The dark wall's seeds (0.04) still leak in, since black on black has no edge. By day the bronze, the windows, the pedestal and the wall share colors, so the color term moves depth between them, more often the wrong way.

At night the photo has little left to give, and the fused depth is nearly the depth without the photo. By day the photo changes the depth by a meter, but on these walks that does not make it more accurate: the error is the same within 0.1 m, and joint bilateral is worse on the statue (the bronze and the dark windows share a color, as on the still take in M6). Least squares hardly uses the photo here. On the still daytime takes of 11/05 it does: the same solve on a blank guide keeps 65 and 64 % of the distinct outline, against 77 and 78 % with the photo (`dense_depth` now writes this fill to its JSON).

![Day against night, four numbers](../../figures/day_night_bars.png)

## Conclusion
The night orbit scores as the day one: 90 % against 92 % within 0.5 m, 72 % against 71 % coverage, the same pedestal ring and curved wall in the top view while the photograph is nearly black. The higher pass rate at night (75 % against 68 %) follows the slower walk: at 0.24 m/s most of the scene lies within one Doppler bin (5.6 cm/s) of zero, so the static test removes less, and the Doppler check has only 15 moving frames to test. The radar's ridge fit reads lower than the odometry at this speed (0.11–0.17 against 0.21–0.24 m/s in the two frames shown).

With the camera measured as well: the photo is twelve times darker at night and 3 % of the statue's outline still has a color edge (29 % by day), so the photo moves the fused depth by 0.2 m instead of 1.0 m. The radar's 90 % and 92 % are from the same two walks.

## Open items
- Done 11/20: GRT on this orbit, scored as on 11/03 and the same way as CFAR, in `docs/grt.md` §12.
- The two orbits differ in radius and speed; a strict day/night pair would need the same path.
- CFAR against GRT on this orbit (proposal item 5).

## Reproduce
```bash
python -m src.recon.poses data/raw/2026-11-19.17-55-35 --out figures/poses_scotty_1119.png
python -m src.recon.ego_check data/raw/2026-11-19.17-55-35 --start 10 --seconds 133 --frames 60 120 --out figures/ego_check_scotty_1119.png
python -m src.recon.accumulate data/raw/2026-11-19.17-55-35 --start 10 --seconds 133 --out figures/accum_scotty_1119.png
python -m src.recon.day_night --day data/raw/2026-11-03.17-01-12 30 165 95 --night data/raw/2026-11-19.17-55-35 10 143 70 \
    --centre-day -13.17 -9.88 --centre-night -2.76 0.08 --out figures/day_night_scotty.png
python -m src.recon.camera_day_night --day data/raw/2026-11-03.17-01-12 30 165 95 --night data/raw/2026-11-19.17-55-35 10 143 70 --out figures/camera_day_night.png
python -m src.fusion.orbit_dense --day data/raw/2026-11-03.17-01-12 30 165 typical --centre-day -13.17 -9.88 \
    --night data/raw/2026-11-19.17-55-35 10 143 typical --centre-night -2.76 0.08 --out figures/orbit_dense_day_night.png
python -m src.report.day_night_bars
```
The day orbit's `data/recon/2026-11-03.17-01-12/` comes from its own `accumulate` run (same settings, 30–165 s).

[Back to all experiments](../../docs/experiments.md)
