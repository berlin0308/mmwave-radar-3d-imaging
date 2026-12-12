# Experiments

What was tried, what came out, what is open. One section per experiment; the linked folder has the full method, every number and the command behind each figure. Written in report voice so the report is assembled from here, not rewritten.

Status: **done** (numbers final) · **preliminary** (runs, numbers will move) · **planned** (method fixed, no data) · **candidate** (may not run).

---

## 1. The rig, and whether it records

*[rig-health](experiments/rig-health/README.md) · done (10/21, 10/29, 11/3)*

All data comes from the WiSE Lab red-rover handheld rig: TI AWR1843Boost radar with a DCA1000 raw-ADC board, Ouster OS-0 LiDAR, 1080p camera, IMU, recorded by a NUC in the roverd format. The chirp (`radarhd-o`) is 256 complex samples at 5 Msps over 1.716 GHz, 64 loops × 3 TX per frame, 20 fps: 8.74 cm range bins to 22.4 m, 5.6 cm/s velocity bins to ±1.79 m/s.

![How the rig is driven](notes/fig/rd2/f00_ops.png)

*Sensors feed the NUC; the Mac starts and stops recordings over Wi-Fi and pulls the data.*

On rig day 1 the LiDAR files were empty. Not the beam count: packets arrived (1,280 UDP/s) and the recorder alone captured 41 scans in 5 s. The LiDAR needs 20 to 30 s to reconfigure after the recorder page starts, and START had been pressed too early. Every trace from 15:04 on 10/21 has all four streams. On 10/29 the OS-0-64 was swapped for an OS-0-128: 128 × 2048 range images at 10 Hz, radar 552 frames with none invalid in the dry run.

![Frame timing](notes/fig/rd2/f02_sync.png)

*Radar 50.0 ms (p99 55.9), LiDAR 100.0 ms, camera 33.3 ms, IMU 10.0 ms. Radar starts 2.3 s after the camera, LiDAR 1.3 s: align by timestamp, never by frame number.*

Sessions so far: rig day 1 (10/19, two traces, no LiDAR); rig day 2 (10/21, 23 indoor traces in a 12 ft room: range, angle, calibration, room scene; 44 GB with day 1); Session 2 (10/29, five handheld campus traces with the 128-beam LiDAR, 61 GB: a parking lot with a full orbit of a Jeep, a crosswalk, two sculptures, a plaza; [log](notes/sessions/2026-10-29.md)); Session 3 (11/3, 13 traces, 24 GB: eight board placements on the current rig, then a double orbit of the Scotty statue, a loop around a lawn, corridors and a spin, all before dark; [log](notes/sessions/2026-11-03.md)). The next session, the last capture before 11/20, is listed in [SESSIONS.md](SESSIONS.md) together with each session's data quality. Data lives on nunga under `/data/christineh/DATASET/radarhd/`.

---

## 2. The radar chain, from raw ADC to a point cloud

*[rd1-pipeline](experiments/rd1-pipeline/README.md) · done — [m2-range-doppler](experiments/m2-range-doppler/README.md) · preliminary (10/31) — [m3-angle-cfar](experiments/m3-angle-cfar/README.md) · preliminary (10/31)*

The chain was first run as a reference analysis on rig day 1 data, then on 10/31 written as the project's own package `src/radar/`, with the lab's `xwr.rsp` kept only as a test oracle. The six stage tests agree to 6–8 × 10⁻⁸ once the same window is used (Hann without its zero end points, scaled to unit mean). The walk-through below is one frame of the 10/29 parking lot (`2026-10-29.15-49-40`, frame 14356, camera t = 720 s): a Jeep 5.6 m away on the left, a row of cars 15 m ahead.

### 2.1 Raw ADC

`radar/iq` is a flat int16 stream, 786,432 bytes per frame, reshaped to [64 chirps, 3 TX, 4 RX, 512]. The last axis is interleaved Q0 Q1 I0 I1 by the DCA1000; two slicing assignments give 256 complex samples. The wrong order mirrors the range axis, which is the check. Amplitudes stay near ±400 counts, so nothing saturates. A single chirp's FFT already shows the Jeep 30 dB above the floor: finding targets is never the problem, resolution and angle are.

![Raw ADC](figures/stage1_raw_adc_15-49-40_14356.png)

*Stage 1. (a) First 32 int16 of a chirp, Q Q I I shaded. (b) The chirp unpacked, 256 samples over 51.2 µs; the beat frequency is 224 kHz per metre. (c) FFT of that one chirp.*

### 2.2 Range

Hann window, FFT along the 256 samples. Averaging magnitude over 64 chirps and 12 channels lowers the floor about 15 dB without moving peaks. Two bands exist in every frame and are masked before detection: below 0.35 m (TX-to-RX leakage) and above 20.5 m (the I/Q mirror of near echoes, about 25 dB down).

![Range profiles](figures/stage2_range_15-49-40_14356.png)

*Stage 2. (a) Camera. (b) Range profile, one chirp in grey, the 64 × 12 mean in black: Jeep at 5.6 m, car row at 13–19 m, masked zones shaded. (c) The static indoor desk of 10/19: near-field only.*

With a tape-measured board at 3, 6, 9 and 12 ft (section 3), radar range = 0.993 × tape + 0.183 m, residuals within ±1.2 cm. The offset is about two bins and must be subtracted before the "±1 bin" acceptance test; that test runs as soon as the 10/21 traces are on nunga.

### 2.3 Doppler

FFT across the 64 loops at each range bin. One loop is 537 µs, so the unambiguous velocity is ±1.79 m/s; a brisk walk toward a wall wraps. Static desk: everything in the zero-velocity column, 30 dB above bins beyond ±0.3 m/s. Walking: the scene moves at −v·cos θ, so later stages sum power over all Doppler bins rather than take v = 0. The parking-lot frame peaks at +0.28 m/s; the 10/19 walk gave about 1.4 m/s.

![Range-Doppler](figures/stage3_doppler_static_vs_walking.png)

*Stage 3. (a) Static: one line at v = 0. (b) Walking: the world spread to about +0.3 m/s. (c) Velocity distribution of both.*

### 2.4 Virtual array and TDM compensation

Three TX into four RX give twelve virtual elements. TX1 and TX3 are two wavelengths apart, the width of the RX row, so their eight elements form one half-wavelength azimuth row; TX2 sits λ/2 higher over positions 2–5 for elevation. The transmitters fire 179 µs apart, so a moving target adds a Doppler-dependent phase to every element of a later TX. On the 10/19 walk the phase jumped −1.59 rad between the TX1 and TX3 halves; a per-Doppler-bin rotation exp(−2πj · k/64 · i/3) brings it to +0.04 rad. `xwr.rsp` does not apply it by default.

![Virtual array and TDM](figures/stage4_virtual_array_tdm_15-49-40_14356.png)

*Stage 4. (a) 3 TX × 4 RX → 2 × 8. (b) Phase across the azimuth row at the strongest cell: the slope is azimuth, the kink at element 3 → 4 is the TDM error. (c) Azimuth spectrum of that cell: one clean lobe at +20° after compensation, the Jeep on the left.*

### 2.5 Angle

An FFT across the eight elements (zero-padded to 64 bins) gives sin θ; the main lobe is 2/N rad, about 14°, so a point at 5.6 m smears into a 1.4 m arc. Positive azimuth is left, settled with the 10/21 angle shots. Beside the LiDAR scan of the same instant, this is the whole reason for the project: the LiDAR draws the Jeep as a line, the radar as an arc.

![Radar and LiDAR top views](figures/stage5_angle_bev_vs_lidar_15-49-40_14356.png)

*Stage 5. (a) Range-azimuth top view, Jeep arc at x ≈ −3 m, y ≈ 5 m. (b) LiDAR scan 80 ms later in its own frame; the rotation to the radar is uncalibrated, so not overlaid. (c) Camera.*

### 2.6 Detection

Cell-averaging CFAR: noise is the mean of 8 training cells either side with 2 guard cells, and the multiplier follows from the false-alarm rate under the exponential noise model of section 5 (N = 16, Pfa = 10⁻³, α ≈ 9.4 dB). Along range alone it keeps every cell of a target's lobe, 227 detections per frame. Requiring a local maximum in azimuth leaves 12.

![CFAR](figures/stage6_cfar_15-49-40_14356.png)

*Stage 6. (a) One azimuth's profile with its threshold. (b) Range-only detections (orange, arcs) and after the azimuth-peak rule (blue). (c) 227 → 12 per frame.*

### 2.7 Points

Each detection carries range, azimuth, the velocity of its strongest Doppler bin, elevation from the phase between the TX2 row and the azimuth row, and SNR over the CFAR noise; x right, y forward, z up. One second of the parking lot (20 frames, no ego-motion correction) gives 259 points, the Jeep at (−4, 5) m and the car row at 14–15 m with the highest SNR, 26–31 dB. The side view is the honest part: z spreads over ±3 m on a flat lot, so the four-element elevation is not usable yet and the output should be read as range plus azimuth.

![Points](figures/stage7_points_15-49-40_1s.png)

*Stage 7. (a) 3D points of one second by frame. (b) Top view by SNR. (c) Side view: elevation not yet usable.*

![Own chain](figures/pc_2026-10-29.15-49-40_t720.png)

*The same second from `python -m src.radar data/raw/2026-10-29.15-49-40 --time 720 --accumulate 20`.*

Open: the ±1 bin and ±7° numbers from the 10/21 shots; the super-resolution decision by 11/2; a radar-to-LiDAR rotation so LiDAR-matched columns can be filled; a per-frame ego-velocity so static points must satisfy v = −v·cos θ, which rejects ghosts, sidelobes and pedestrians at once.

---

## 3. Range and azimuth accuracy with a fixed target

*[m1-range-angle](experiments/m1-range-angle/README.md) · done (10/21)*

Range is the clean result: radar = 0.993 × tape + 0.183 m, residuals +1.1, −1.2, −1.0, +1.0 cm at 3, 6, 9, 12 ft, using the strongest bin near the tape distance refined with a three-point parabola.

![Range](notes/fig/m1_range.png)

*One peak per range shot, and the fit against the tape.*

Azimuth is right in sign and nearly right at the edge but biased in the middle: with the 0° shot's 4.5° right taken as bias, 40° right reads −41.1° (−1.1°), 20° right −26.3° (−6.3°), 20° left +29.2° (+9.2°). The 40° left shot is unusable, 17 dB weaker. Per-element phase errors are about 3° RMS and correcting them moves angles by under 0.2°, so the array is not the cause.

![Angle](notes/fig/m1_angle.png)

*Angle spectra at the target range for the five placements, and radar vs placed angle.*

The target was a ~60 cm flat board, not a corner reflector. At 4 mm wavelength a board is a mirror: it returns energy only when facing the radar, and a small tilt shifts the apparent centre by a few degrees at 8 ft. The failed calibration placements (03, 05) and the dead 40° left shot all fit. On 11/3 this was settled: the radar reads the board's specular point, the foot of the perpendicular from the radar onto the board's plane, which the LiDAR measures. Aimed there, these angle shots are within 1.5° (mean 0.75°, against 4.05° aimed at the board's centre) under a calibration solved on other shots. The bias is the board's geometry, not the array ([m4-extrinsics](experiments/m4-extrinsics/README.md)).

![Board vs corner](notes/fig/rd2/f14_plate_vs_corner.png)

*A flat board must face the radar; a corner reflector returns the wave regardless of tilt.*

---

## 4. Multipath

*[x4-multipath](experiments/x4-multipath/README.md) · side result (10/21); wall test pending*

The range shots show a second peak at exactly twice the target distance (2.18, 3.93, 5.94, 7.86 m for targets at 1.10, 1.99, 2.90, 3.82 m), at −12.5 dB for the nearest and −22 to −24 dB for the rest: radar → target → rig → target → radar, the counterpart of a late bounce in transient imaging. The planned test puts the rig 1.5 m from a wall with a corner reflector at (0.5, 5) m, predicting a mirror ghost at 5.59 m, +26.6°, jumping to 6.40 m, +38.7° at 3 m from the wall; pass is > 90 % of ghosts removed and > 95 % of real points kept by a geometric filter. The Scotty segment of 10/29 showed such a ghost arc at 8–9 m behind a wall and is the first outdoor candidate.

![2× echo](notes/fig/rd2/f07_ghost.png)

*Range profiles rescaled by target distance: the second-bounce echo lines up at 2×.*

---

## 5. Radar noise

*[x10-noise](experiments/x10-noise/README.md) · preliminary (10/21); sky capture pending*

The radar counterpart of the camera noise calibration. A camera counts photons, so its noise is Poisson and grows with brightness; a radar measures a complex field, so its noise is additive thermal, complex Gaussian, with exponential power. In target-free bins (14–19 m of the static room) with the static echo (the 64-chirp mean) removed, the 99th percentile of power over mean is 4.60 against 4.61 for an exponential. This is what the CFAR threshold formula in 2.6 assumes, and it holds only after the static part is removed. Still to do: a 60 s open-sky capture (the radar's dark frame), noise floor vs range, measured vs designed Pfa, counts to watts against kTB·NF.

![I/Q cloud](notes/fig/rd2/f15_iq_cloud.png)

*Samples pushed off the origin by a static echo; after removing it, a circular noise cloud.*

![Histogram and Q-Q](notes/fig/rd2/f13_noise.png)

*Exponential after removing the static part.*

---

## 6. Extrinsics: radar to LiDAR, radar to camera

*[m4-extrinsics](experiments/m4-extrinsics/README.md) · current rig solved 11/3 (radar→LiDAR 1.6 cm, 0.58°; LiDAR→camera 6.4 px); radar height pending a tape measure. The text below down to the figures is the old rig (11/1)*

Eight board placements over 0.5–4 m, ±25° azimuth. The radar sees the board as its strongest CFAR return (range minus the 0.183 m offset); in the LiDAR scan the board is the largest upright cluster near where a prior (LiDAR −x forward) predicts it, re-picked within 0.5 m after a first solve, because a global search in a 12 ft room kept picking furniture at the same range. A 2D rigid fit by Kabsch over seven placements (calib_06 at 0.25 m sits inside the radar leakage zone) gives yaw +94.0° and t = (−0.14, 0.00) m with a mean residual of 8.1 cm, max 14 cm; the residual is the radar's azimuth error on a flat board, not range. Pitch, roll and tz are not estimated, since radar elevation is unusable. On data not used in the fit the transform holds: 11 cm median distance to the nearest LiDAR return in the static 10/21 room scene; 58 cm on the walking Scotty segment of 10/29 after the LiDAR swap, where ten radar frames are overlaid without poses, so that number is a sanity check and not an accuracy figure. (An earlier version of these numbers, 11 and 22 cm, was inflated by a sign error in the LiDAR beam-azimuth offsets that smeared every scan; the geometry was checked against roverd's own lookup table and fixed on 11/1.)

![Before and after the transform](figures/calib_radar_lidar_solve.png)

*Board positions from radar and LiDAR before and after the transform, and the residual per shot.*

![Check on 10/29](figures/calib_overlay_scotty.png)

*Radar points transformed into the LiDAR frame on the Scotty segment: they follow the curved wall.*

Radar to camera uses the same seven placements: the board centre in each camera frame (a grey, smooth, square blob; five of them grown from a hand seed), the radar's x, y with the LiDAR board height as the 3D point, the red-rover OPENCV_FISHEYE intrinsics, and `cv2.solvePnP` from the co-located guess. The reprojection error falls from 125 px to 33 px, which at 3 m is 2°, the radar's own bearing error on a flat board; the rotation (−5°, −3°, +7° Rodrigues in camera axes) is usable, the translation (+0.04, −0.35, +0.57 m) is weakly constrained by seven noisy bearings and should not be read as the physical offset. A LiDAR-to-camera PnP on the same pixels reaches 23 px, so the blob centroids of a flat board are the next limit, and composing radar→LiDAR→camera agrees with the direct solve to 0.9° in rotation. A corner reflector, one physical apex for all three sensors, would fix both.

The principled version was then run: one least-squares problem in the LiDAR frame, ten unknowns (radar yaw and translation, camera pose), 28 residuals weighted by each sensor's noise (range 2 cm, azimuth 2°, pixel 20 px), started from the pairwise answers. The range residual halves to 2.9 cm because the radar's height below the LiDAR becomes observable through range once it is a free parameter (−0.27 ± 0.15 m, within 1σ of the rig's nominal 0.15–0.17 m); azimuth and pixel residuals do not move, since they are what the flat board allows; and radar→camera is composed from the two LiDAR-referenced poses, so the loop closes by construction. The Jacobian gives the honest summary of seven flat-board shots: yaw to ±1.5°, in-plane offsets to a few centimetres, heights to ±15 cm. The IMU is absent because it sees no target; it enters by hand-eye on the orbit segments.

![Residuals, pairwise vs joint](figures/calib_joint_residuals.png)

*Residuals per shot, pairwise start (grey) vs joint solve (blue), with the assumed 1σ band.*

The four calibrations on the same second of the parking-lot frame make the comparison visible: no calibration puts every point on one line; the three real ones agree horizontally to within a degree and differ vertically where the translation is weakly constrained. The method-by-method table with the held-out checks is in the M4 report under "Summary for the report".

![Same Jeep frame, four calibrations](figures/calib_compare_jeep.png)

*The same radar points under (a) no calibration, (b) pairwise PnP, (c) composed Kabsch + PnP, (d) the joint solve.*

![Three scenes, no calibration vs joint](figures/calib_examples_wide.png)

*The clearest cases: a single board 40° to the right (the one radar return moves from the empty desk onto the board), a food truck, Scotty with the wall behind. No calibration above, the joint solve below.*

![Radar detections before and after PnP](figures/calib_radar_camera.png)

*Radar detections projected into the camera before (blue x) and after (green o) PnP, crops around the board.*

![Radar points on the Jeep frame](figures/calib_project_jeep.png)

*What the transform is for: radar points of one second on the parking-lot frame, co-located guess (left) and calibrated (right); points are drawn at radar height because elevation is unusable.*

**The current rig (11/3).** Eight placements of a 0.925 m board, 1.5–3 m, ±41°, two heights. Treating the board as the mirror it is changes the result: the radar reads the specular point, computed from the LiDAR's fit of the board's plane, and the azimuth residual falls from 2.89° to 0.58° (leave-one-out 3.37° to 0.66°), range 1.6 cm, yaw +92.75° ± 0.71°, t = (−0.13, +0.01, −0.27 held) m. Height is held because these shots barely constrain it. LiDAR→camera on the board's corners reaches 6.4 px (leave-one-shot-out 7.9 px), against 52 px for the old solve on the same corners. On 29 frames outside the solve, LiDAR depth edges score best at or next to this solution on all six axes. The swap itself moved little: the same model on the old rig agrees to 1.4 cm along the forward axis, 7 cm sideways and 0.8° of yaw. A corner reflector is no longer needed to make the calibration work; it would only test it beyond 3 m.

![Specular point](figures/calib_specular.png)

*The radar reads the specular point of a flat board, not its centre. `python -m src.calib.plane_solve`.*

---

## 7. Dense depth

*[m6-dense-depth](experiments/m6-dense-depth/README.md) · preliminary (11/11, two static day scenes: the radar seed on the Scotty statue is 0.26 m off, but the joint bilateral fill moves the statue to the wall's depth because the two share a colour; an edge-aware least-squares fill is best overall, not on the statue; night and several heights in 7.1)*

The main deliverable; needs section 6 first. Radar points projected into the image are filled by joint bilateral upsampling (normalized convolution) and an edge-aware weighted least-squares solver from HW3; a scale-aligned monocular depth network is the baseline; the 128-beam LiDAR projected into the camera is ground truth; the metric is MAE by distance bin, day and night. The rig day 1 preview, with no LiDAR and a co-located guess, produced a dense cloud whose shape was mostly the camera's and the ground prior's, because a frame gives only 5–10 radar points; accumulation (section 9) is what will make the radar's share visible.

![Preview](experiments/m6-dense-depth/figures/viewer_preview_2026-10-19.png)

*Radar points (orange) and a camera-coloured dense cloud, 10/19 walk at 800 s.*

---

### 7.1 Night, and several heights at one mark

*[m7-multi-height](experiments/m7-multi-height/README.md) · done (11/20)*

Seven night takes at one mark, 2.5 m from the Scotty statue, the rig raised or lowered between them, each registered to the first with its LiDAR (point-to-plane ICP, 1.8–2.6 cm). The radar's plane crosses the statue between 0.83 and 1.49 m. From the first take alone, at night: 1.22–1.30 m above the ground for the four fills, and none of the outline is distinct in colour, so every fill keeps 48–52 % of it (constant 46 %). With all seven heights (66 seeds): 1.76–2.35 m above the ground. Least squares is better on the statue (1.81 against 2.44 m), but the scene is worse. The power along the statue's azimuth is the same from every height, with the peak at the bronze's range. So a seed's height is the radar's, and the stack adds seeds at the wrong height. The stone shows only from the two lowest heights (14 dB, against 32 for the bronze); the LiDAR sees the stone brighter (reflectivity 23 against 4). The two takes without a statue seed are a CFAR effect: an object 0.6 m beyond the statue's range raises the threshold by 8–10 dB.

![Seven heights](figures/stack_scotty_1119.png)

![Bronze and stone](figures/materials_scotty_1119.png)

---

## 8. Orbits around objects

*[obj-orbit-360](experiments/obj-orbit-360/README.md) · data partly recorded (10/29); poses, static-world filter, accumulation and a first close-up working (11/1); Scotty reconstructed from radar, LiDAR and camera in one object frame, with a viewer (11/7); the per-object table across car / tree / wall still pending*

Session 2 orbited a Jeep (`15-49-40`, min 11–17), the Walking to the Sky sculpture (`16-12-38`, 5:30–9:40, rig often tilted up) and the Scotty statue (`16-22-36`, 2:59–3:45, partial). Session 3 went back to Scotty (`2026-11-03.17-01-12`, 30–165 s): two passes in opposite directions at 2.6 m, on which the pedestal repeats to 2 cm, and a six-turn spin (`17-18-46`) on which the odometry stays within 26° of the IMU. All long traces of that session went through the same chain as the Jeep and Scotty of 10/29, with the numbers per trace in the [log](notes/sessions/2026-11-03.md). Static radar points sit 1 cm from the LiDAR on the new orbit, and in a corridor CFAR points spread well outside the walls, probably multipath. A tree, a GHC wall and a small object with nothing behind it are still to record. Expected: the car bright from every side, the small object smeared by the 14° beam, the tree weak, the wall lit only when faced squarely.

The path from frames to a world frame now exists. Poses come from KISS-ICP on the 128-beam scans, which only held together once three things were right: the LiDAR beam geometry (section 6), the deskew (the built-in constant-velocity deskew feeds its own jitter back on a handheld rig; each scan is now un-skewed with the IMU gyro instead) and the map range (30 m rather than 50 m, so the sparse far returns of an open lot stop steering the registration). The remaining yaw slip against the IMU over the six-minute Jeep window is 155°, accumulated while standing still and spinning, not on the orbit. The static-world filter then uses those poses: a static target at azimuth az must show Doppler −v_sensor · u(az), approaching negative. Checked the other way round, the radar's own Doppler ridge gives the same speed and heading as the odometry (Scotty: 89 % of moving frames within 0.15 m/s, heading to 6°), which tests the Doppler axis, the pose velocity, the calibration yaw and the clocks in one figure. Accumulated with the filter, the Jeep orbit's CFAR points sit on the LiDAR's 0.3–2.5 m layer to 2 cm in the plane (88 % within 0.5 m, up from 77 % unfiltered) and the ghosts inside the orbit are gone; the filter costs coverage (81 → 69 % of LiDAR cells near the path). The object itself is still a 14°-wide ring with no height. Up close, on Scotty, the three sensors line up on the same statue: the LiDAR has 8,864 points on it from 2.2 m and the whole orbit's scans, re-centred on the pedestal, give the plinth, the cylinder and the dog; the radar has two detections on it at 4 m, 36 dB above the floor, and over the orbit a pile of static points the size of the pedestal; the camera frame carries both projections. The reconstruction is Yining's part; the per-frame export now exists (poses per radar frame, static-filtered points, and the dense range–azimuth power map per frame).

![Accumulated radar points next to the LiDAR, Jeep orbit](figures/accum_jeep.png)

*Jeep orbit, 930–1020 s: all CFAR points, after the static-world filter, LiDAR layer with the same poses. Details and the pose and Doppler checks in the experiment page.*

![Scotty up close: camera, LiDAR and radar](figures/closeup_scotty.png)

*Scotty: camera at 4.0 and 2.2 m with the LiDAR scan and the radar detections projected (a, b), one LiDAR scan (c), the orbit's scans re-centred on the pedestal (d), the orbit's radar points from above (e), range–azimuth power at 4 m (f).*

On 11/7 the same object was reconstructed from each sensor into one frame and the three compared
directly. The frame is the object's own: x and y about the pedestal centre that the fixed-radius circle
fit refines per scan, z above that scan's local ground. Nothing is registered between the clouds, so
any gap between them is a disagreement rather than a fit residual. The LiDAR is the reference, 2.19 M
points, 1.79 m tall.

The two radar clouds fail in opposite directions. GRT's occupancy, accumulated over the orbit, covers
the LiDAR completely — 99 % of LiDAR points have a GRT point within 5 cm — but only 22 % of its own
points are that close to the LiDAR, and it fills the cut-out to its 2.6 m ceiling: a fog containing the
object. The CFAR points are the mirror image, 94 % of them within 5 cm of a LiDAR surface and
explaining 27 % of the object, a band at the radar's height with no shape. A score that only measures
coverage of the reference would rank the fog first.

The camera does much better than either, once it is told where it was. Depth Anything 3 run pose-free
needs its similarity resolved against something, and the usual shortcuts all fail (a pedestal-radius
fit degenerates on an accumulated disc; scaled ICP on one-directional fitness collapses to ×0.48 and
reports a fake 1.2 cm); resolved properly against the LiDAR it reaches 1.94 cm symmetric Chamfer and
stops 0.32 m short of the top. But the poses already exist — KISS-ICP composed with the rig's
lidar-to-camera — and DA3 takes them: the result is then metric by construction, needs no fit, and
scores 1.40 cm. The limit after that is coverage, not accuracy: the forward distance stays at 1.0–1.2 cm
in every configuration while the reverse one moves, and the lever is frames, not pixels — 16 → 32 → 96
frames takes the Chamfer 1.82 → 1.40 → 1.01 cm, while doubling the resolution makes it slightly worse.
A splat (splatfacto, the same poses, no COLMAP) trains on the same 96 frames. Checking DA3's own camera
estimate against the calibrated one also settled what the capture actually is: not an orbit at 2.6 m but
two laps in opposite directions with the range wandering 1.9–4.8 m.

![One object from radar, LiDAR and RGB](figures/obj_models_scotty_1103.png)

*Scotty from each sensor in one object frame, no fit between them: GRT, CFAR, LiDAR, DA3 with the
calibrated poses, DA3 pose-free, and the overlays. `src/ext/viewer/` serves the same clouds as a page
that switches between them.*

---

### 8.1 The same orbit at night

*[night-orbit](experiments/night-orbit/README.md) · done (11/20)*

The day chain, unchanged, on two laps around the Scotty statue after dark (`2026-11-19.17-55-35`, 10–143 s). The odometry closes to 0.57 m over 43 m and turns 723° against the IMU's 731°. 75 % of 78,868 detections pass the static test and 90 % of them lie within 0.5 m of the LiDAR, against 68 % and 92 % on the 11/03 day orbit; coverage 72 % against 71 %. The higher pass rate follows the slower walk (0.24 against 0.34 m/s).

GRT on the same orbit ([GRT.md](GRT.md) §12): at p > 0.9 it scores as by day (Chamfer 0.35 / 0.67 m). Scored the same way as CFAR and accumulated with the same poses, it is less precise (71 % within 0.5 m against 90 %) and more complete (84 % coverage against 72 %).

![Day and night orbits of the statue](figures/day_night_scotty.png)

The camera on the same two walks (12/12). Over 45 frames per walk the median brightness falls from 93 to 8 of 255, and the color difference across the LiDAR's depth steps from 2.8 to 0.4 Lab units. ORB matching between frames does not drop (378 against 371 matches), so this is not evidence that a camera loses track at night. The dense fills were then run on 26 frames per walk with and without the photo, with seeds taken from the stacked points. By day 29 % of the statue's outline has a color edge and the photo moves the joint bilateral depth by 0.99 m; at night 3 % and 0.22 m. On the walks the photo does not lower the error even by day (2.24 against 2.14 m above the ground). On the still daytime takes it does help least squares: 77–78 % of the distinct outline kept, against 64–65 % for the same solve on a blank guide.

![Day against night, four numbers](figures/day_night_bars.png)

![Dense depth on the walks, with and without the photo](figures/orbit_dense_day_night.png)

---

## 9. Candidate extensions

Each has a method and a pass criterion; one or two are picked after M3.

- **Smoke** ([x3](experiments/x3-smoke/README.md)): at 3.9 mm wavelength 1 µm particles do not scatter; same scene with and without smoke, three modalities side by side. Needs a fog machine and a venue.
- **Multi-frame accumulation** ([x5](experiments/x5-accumulation/README.md)): N frames should give about N× density at unchanged error. Cheapest, most visible.
- **Doppler colour** ([x6](experiments/x6-doppler-colour/README.md)): velocity per point already exists; pedestrians in the 10/29 traces separate from background above 0.3 m/s.
- **Confidence map** ([x7](experiments/x7-confidence/README.md)): per-pixel confidence as the data weight in the least-squares fill; pass if the top 20 % has 30 % lower error.
- **Radome contamination** ([x8](experiments/x8-radome/README.md)): water or mud on the radome, dB lost on the same reflector.
- **Elevation** ([x9](experiments/x9-elevation/README.md)): a target at three heights against LiDAR; 2.7 already suggests single-frame z is not usable.

---

## B-roll for the video

- [ ] Rig close-up and how it is carried
- [ ] Start-up: recorder page, LiDAR spinning
- [ ] Tape-measure target placement
- [ ] Orbits filmed by a second person
- [ ] Screen recordings: range peak moving, 3D viewer, dense depth vs LiDAR
- [ ] Night or bad-weather shot where the camera fails and the radar does not

New experiment: copy [`experiments/_TEMPLATE.md`](experiments/_TEMPLATE.md) to `experiments/<id>/README.md`, add a section here.
