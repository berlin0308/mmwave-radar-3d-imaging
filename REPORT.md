# 3D Imaging with a mmWave Radar and a Camera

15-663 final project report. Po-Lin Chen, Carnegie Mellon University.

This page has the same text, figures and tables as the submitted PDF. It is written from `report/report.tex` by `python -m src.report.tex_to_md`.

## Abstract

A small radar chip measures distance in the dark, but it is very blurry in angle and has no height. In this project I put a 77 GHz single-chip radar next to a fisheye camera and tried to make a 3D camera out of the two. I wrote the radar processing from the raw samples and calibrated the radar to the camera and to a LiDAR, which I used as ground truth. The first 3D output is a point cloud, made by stacking radar points while walking around an object. About 90% of its points are within 0.5 m of a LiDAR surface, in daylight and at night. The second is a dense depth map, made by filling the radar's few depth points over a photo. With the photo's colors as the guide, this worked only where the object's outline had a clear color edge, and it added almost nothing at night. With the depth map of a pretrained depth network as the guide, the error on a statue went down to about 0.3 m in the daytime and at night.

## 1. Introduction

Cameras are cheap and sharp, but they do not measure distance, and at night they see very little. LiDARs measure distance well, but they are large and expensive. A single-chip millimeter-wave radar is small and cheap, measures distance to a few centimeters, and works the same in daylight and in the dark (Prabhakara et al. 2023; Huang et al. 2025).

Its weak point is angle. The radar I used has a row of only eight virtual antennas, so its beam is about 14° wide, and it has almost no way to measure height. In the radar image, a parked car 5.6 m away shows up as a bright arc several meters long. The distance is right, but along the arc I cannot tell where the car begins and ends.

A camera is the opposite. It is sharp in angle and does not measure depth. In class we learned joint bilateral upsampling (Kopf et al. 2007), which upsamples a low-resolution depth map by following the edges of a high-resolution photo. I wanted to know if the same idea works when the depth comes from a radar.

I borrowed a handheld rig from the CMU WiSE Lab that carries the radar, a fisheye camera and a LiDAR. I used the LiDAR only as ground truth and to get the rig's position while walking. Figure 1 shows the steps. I wrote the code that turns raw radar samples into 3D points (Section 2) and calibrated the three sensors with a flat board (Section 3). Then I made two 3D outputs. The first is a point cloud, made by stacking the radar points of a walk around an object (Section 4). The second is a dense depth map, made by filling the radar's few depth points over one photo (Section 5).

**Related work.** The closest work comes from the lab that built the rig. RadarHD (Prabhakara et al. 2023) trains a network to turn the output of the same radar chip into LiDAR-like point clouds, and GRT (Huang et al. 2025) trains a larger model on 29 hours of radar data to predict 3D occupancy. Both learn from LiDAR data what the radar cannot resolve alone. I did not train anything. I used classical radar processing (Rao 2018; Richards 2005) and the image-guided filters from this course (Kopf et al. 2007; Levin et al. 2004). At the end I ran two released networks on my recordings, GRT for the radar and Depth Anything V2 (Yang et al. 2024) for the camera.

![Figure 1](figures/overview.png)

*Figure 1. Overview of the project. The radar samples go through the classical chain that I wrote, or through the pretrained GRT model. A flat board gives the calibration between the camera, the LiDAR and the radar. On the right are the two outputs: the depth map from the radar and one photo, by day and at night, and the radar point cloud stacked over a walk, next to the LiDAR's.*

## 2. The rig and the radar

**Rig and data.** The rig is the WiSE Lab's handheld data-collection platform, the same kind that was used to collect the GRT dataset (Huang et al. 2025). It carries a TI AWR1843Boost radar with a DCA1000 board that records the raw samples (20 frames per second), a fisheye camera ($`1920 \times 1080`$, 30 fps), an Ouster OS0-128 LiDAR (10 Hz) and an IMU. All streams are recorded on one clock, and I match them by timestamp. I recorded on five days between 10/21 and 11/19: a board at taped distances indoors, eight board positions for the calibration, walks around a parked car and around the Scotty statue, and still takes in front of the statue. All processing is in Python. Figure 2 shows how the radar samples become points. The next paragraphs go through the steps.

![Figure 2](figures/radar_chain.png)

*Figure 2. From one chirp to radar points. Left: the rig with the radar board marked, and the timing of one chirp. Middle: the classical chain. An FFT over the samples of a chirp gives the range spectrum, a second FFT over the chirps gives the range-Doppler map, CFAR picks the detections, and the angle of arrival turns them into points. Right: the learned path. GRT takes the whole cube of range, Doppler, azimuth and elevation and predicts a 3D occupancy grid.*

**Range.** The radar sends a chirp, a signal whose frequency rises linearly with slope $`S`$ over a bandwidth $`B`$. The echo from a target at range $`r`$ comes back after a delay $`\tau = 2r/c`$. Mixing it with the chirp that is still being sent gives a tone with frequency

$$
f_b = S\tau = \frac{2 S r}{c}.
$$

So every range has its own frequency, and an FFT over the samples of one chirp gives a range profile. This is similar to the continuous-wave time-of-flight cameras from class. The range resolution is $`\Delta r = c/2B = 8.74`$ cm for my chirp ($`B = 1.716`$ GHz), and 256 samples cover 22.4 m. A second FFT over the 64 chirps of a frame gives the radial velocity (Doppler).

**Angle.** Angle comes from the phase difference of the same echo at different antennas. With three transmitters fired one after another and four receivers, the radar has twelve virtual antennas: a row of eight for azimuth, and a second row of four that sits half a wavelength higher (Rao 2018). A row of $`N`$ antennas at half-wavelength spacing has a beamwidth of about $`2/N`$ rad, which is 14° for $`N = 8`$, or 0.8 m at the 3.3 m distance to the statue in my tests. Two rows are not enough to resolve height, so every radar point in this report is placed at the height of the radar itself.

**From raw samples to points.** The three transmitters fire 179 µs apart, so when the rig moves, the antennas of the second and third transmitter see an extra phase. While walking, I saw a phase jump of −1.59 rad in the middle of the eight-antenna row. Correcting each Doppler bin by the phase that its velocity predicts brings the jump down to +0.04 rad. An FFT over the eight antennas then gives the angle. For detection I used cell-averaging CFAR (Richards 2005) along range, with a threshold about 9.4 dB above the average of 8 neighbors on each side. CFAR alone detects a strong target at every angle inside its beam. In the parking lot this gives 227 detections per frame, most of them on arcs. Keeping only detections that are also a local peak in azimuth leaves about 12 per frame.

**Checks.** I compared every stage with the rig's own signal-processing library on the same frame, and the outputs agree to a relative error below $`10^{-7}`$. For the range I placed a board at 3, 6, 9 and 12 ft from the radar indoors. The measured range follows the tape distance as $`r_\text{radar} = 0.993\, r_\text{tape} + 0.183`$ m to within ±1.2 cm, which is better than the 8.74 cm range bin because I fit a parabola through the peak. I subtract the 0.18 m offset everywhere after this.

## 3. Calibration with a flat board

The sensors are fixed on the rig, so I need two transforms: radar to LiDAR, and LiDAR to camera. For both I used a flat board, 0.925 m square, at eight positions between 1.5 and 3 m from the rig and up to 41° to each side.

**Radar to LiDAR.** My first fit assumed that the radar's strongest return comes from the center of the board, where the LiDAR and the camera see it. It had an average azimuth error of 2.89°. The reason is that the radar's wavelength is 4 mm, and at this wavelength a smooth flat board is a mirror. It sends energy back only from its specular point, the point on the board's plane that is closest to the radar. When the board is turned, this point can be far from the center (Figure 3a). So I changed the fit. The LiDAR gives the plane of the board, I compute the specular point on that plane, and I solve for the yaw and the two horizontal shifts that best match the radar's range and azimuth. The same eight shots now give 0.58° in azimuth and 1.6 cm in range. Earlier test shots that were not used in the fit went from 4.05° to 0.75°. A radar without elevation cannot measure pitch, roll or its own height from these shots, so I set pitch and roll to zero and kept the height from an earlier solve (0.27 m below the LiDAR).

**LiDAR to camera.** I marked the four corners of the board in each camera image, matched them to the corners of the board's plane in the LiDAR scan, and solved for the camera pose with PnP, using the fisheye intrinsics that came with the rig. The corners reproject with an average error of 6.4 px. Radar to camera is the combination of the two transforms.

![Figure 3](figures/calib_specular.png)

*Figure 3. Calibration with the board as a mirror. (a) The eight board positions seen from above, as measured by the LiDAR, with each board's center, its specular point and the radar's reading. (b) Azimuth error for each shot when the fit assumes the center (orange) or the specular point (blue). (c) Average error for the shots used in the fit and for the earlier shots that were not used.*

## 4. 3D points from a walk

One radar frame has only about a dozen points. To get a 3D picture of a scene I walk around it and add up the points of all frames. This needs the pose of the rig at every frame, and a way to remove points that do not belong to the static scene. For the poses I run KISS-ICP (Vizzo et al. 2023) on the LiDAR scans, with each scan corrected by the IMU's gyro, and interpolate to the radar's timestamps.

**Keeping only static points.** A point that does not move, seen at azimuth $`\phi`$ from a rig moving with velocity $`\mathbf{v}`$, has the radial velocity

$$
v_r = -\,\mathbf{v} \cdot \mathbf{u}(\phi),
$$

where $`\mathbf{u}`$ is the unit vector towards the point. I keep a radar point only if its Doppler is close to the value predicted from the LiDAR poses. The points that fail are people walking by, ghost reflections and sidelobes. Kellner et al. (2013) use the same relation to estimate a vehicle's motion from one radar frame. I use it in the opposite direction, because I already know the motion.

**Results.** Table 1 compares the stacked radar points with LiDAR points stacked with the same poses. On a walk around a parked car, the static test keeps 44% of the detections, and 91% of the kept points are within 0.5 m of a LiDAR surface. I walked around the statue once before sunset (11/03) and once after dark (11/19) and ran exactly the same code (Figure 4). The camera frame at night is almost black, while the radar's top view looks the same. The numbers are close too: 92% of the kept points are within 0.5 m in the daytime and 90% at night. The point cloud is accurate, but it has the radar's limits. The parked car is a thick ring around its real outline, and all points lie in one flat plane.

**A learned radar model.** GRT (Huang et al. 2025) is a transformer trained on 29 hours of radar data from the same kind of rig, with the LiDAR as the training target. It outputs a 3D grid with an occupancy probability $`p`$ for each cell. I ran the released model on the two walks around the statue without any changes and counted a cell as occupied if $`p > 0.9`$. My chain gives 10 to 20 sharp points per frame, on the strongest reflectors. GRT fills the whole field of view and follows the wall, but its output is smeared in range. After stacking, my points are more accurate and GRT covers more of the scene (Table 1).

*Table 1. Radar output stacked over a walk, compared with the LiDAR. Kept: share of my detections that pass the static test. Within 0.5 m: share of the stacked points that are within 0.5 m of a LiDAR point. Covered: share of the 0.5 m LiDAR cells within 15 m of my path that have a radar point within 0.5 m.*

| Walk | Radar output | Kept | Within 0.5 m | Covered |
|---|---|---|---|---|
| Parked car, day | my points | 44% of 23,999 | 91% | 69% |
| Statue, day | my points | 68% of 67,106 | 92% | 71% |
| Statue, night | my points | 75% of 78,868 | 90% | 72% |
| Statue, day | GRT, $`p > 0.9`$ |  | 81% | 82% |
| Statue, night | GRT, $`p > 0.9`$ |  | 71% | 84% |

![Figure 4](figures/day_night_scotty.png)

*Figure 4. Walking around the statue in the daytime and at night. Top: one camera frame from each walk. Bottom: the kept radar points (colored by SNR) on top of the LiDAR points (gray), with my path in blue.*

## 5. Dense depth from radar points and a photo

The second output is a depth for every pixel of one photo. I tested it on the Scotty statue on campus, which is a dark bronze dog on a gray stone pedestal in front of a gray stone wall. I first describe the fills and how I score them, and then four tests.

### 5.1 Seeds, fills and scoring

**Seeds.** With the rig on a stand, a real surface shows up in the same radar cell in every frame, while noise comes and goes. I keep the radar cells that are detected in at least 30% of 500 frames (50 s) with an SNR above 10 dB. Then I remove sidelobes and, in each direction, the cells behind the nearest one, because the camera cannot see them. Each remaining cell is projected into the photo with the calibration and becomes a *seed*, a pixel with a known depth. Because the radar has no elevation, all seeds end up on one image row, at the radar's height.

**Fills.** Table 2 lists the fills that I compared. The joint bilateral fill follows Kopf et al. (2007). Each pixel $`p`$ gets a weighted mean of the seed depths $`d_q`$:

$$
D_p = \frac{\sum_q w_s(p, q)\, w_c(p, q)\, d_q}{\sum_q w_s(p, q)\, w_c(p, q)}.
$$

Here $`w_s`$ is a Gaussian on the distance in the image, and $`w_c`$ is a Gaussian on the color difference between $`p`$ and the seed's pixel, measured in Lab divided by 100. Since all seeds are on one row, I made $`w_s`$ wider vertically ($`\sigma_y = 320`$ px) than horizontally ($`\sigma_x = 100`$ px). The color width is $`\sigma_c = 0.08`$. Without $`w_c`$ this is the Gaussian fill.

The edge-aware least-squares fill is based on the colorization method of Levin et al. (2004). It finds the depth map $`D`$ that minimizes

$$
\sum_{q \in \text{seeds}} (D_q - d_q)^2 + \lambda \sum_{p \sim p'} w_{pp'} (D_p - D_{p'})^2, \qquad w_{pp'} = \exp\!\left(-\frac{\lVert I_p - I_{p'} \rVert^2}{2\sigma^2}\right),
$$

where the second sum goes over neighboring pixels, $`I_p`$ is the color of pixel $`p`$, $`\sigma = 0.05`$ and $`\lambda = 1`$. The first term keeps the depth close to the seeds. The second makes neighboring pixels similar in depth unless there is a color edge between them. With only a few point seeds the solution is almost flat, so I first fill the whole seed row from the nearest seed in each column and use that row as the constraint.

**Scoring.** The reference is the LiDAR projected into the camera. The error is the mean absolute difference to the LiDAR, in meters, over the pixels more than 0.3 m above the ground, because the radar gets no returns from the ground. The wall covers most of the image, so I also report the error on the statue alone (pedestal and dog together).

*Table 2. The ways of making a depth map that I compared. Points: my radar points. GRT: the learned radar model of Section 4. Learned depth: Depth Anything V2. Both networks are pretrained, and I did not train them further.*

| Radar | Camera | Fill |
|---|---|---|
| Points | none | *constant*: the median seed depth everywhere; *nearest column*: each pixel takes the depth of the seed closest to its column; *Gaussian*: weighted mean of the seeds, by distance in the image |
| Points | colors | *joint bilateral*: weighted mean, by distance in the image and by color similarity; *least squares*: depth spreads over the image and stops at color edges |
| Points | learned depth | the camera depth times one scale factor; a joint bilateral fill guided by the camera depth |
| GRT | none | the first occupied cell in each direction |
| GRT | learned depth | GRT's depth filtered with the camera depth as the guide; the camera depth rescaled by GRT |

### 5.2 Four fills in the daytime

The rig stands 3.3 m from the statue, and the curved stone wall behind it is about 7 m from the rig (Figure 5, top left). Nine seeds are left after the tests above. Seven of them are within 0.35 m of the LiDAR depth at their pixel, and the seed on the bronze dog reads 3.22 m, which is 0.26 m short. So the radar's depth is mostly right.

Figure 5 shows four of the fills, with their errors under each panel. A constant depth already has an overall error of 1.29 m, because the wall fills most of the image, and only least squares is better than that. The nearest-column fill has the lowest error on the statue (1.51 m). I think this is mostly luck, because one of its vertical bands happens to sit on the statue, which is about as wide as one radar beam.

The joint bilateral fill gives the depth map that looks best. But it has the largest error on the statue, 3.72 m. The statue comes out at about the depth of the wall (median 7.15 m, where the LiDAR says 3.34 m). The reason is the colors. On a lightness scale from 0 to 1, the bronze dog (0.21) is as dark as the windows behind it, where several of the wall's seeds sit (0.17 to 0.23), and the stone pedestal (0.44) looks like the stone wall (0.43 to 0.60). By color, the statue is closer to the wall's seeds than to its own. The detail in this depth map is texture that the filter copied from the photo.

The least-squares fill has the lowest overall error (1.13 m) and the flattest wall. It cuts out the bronze dog along the part of its outline that stands in front of the light window frames. The pedestal is the same stone as the wall, so there is no color edge and it gets the wall's depth. The error on the whole statue is still 2.28 m.

Two of the nine seeds are wrong by more than 1 m. With only the six seeds that agree best with the LiDAR, joint bilateral is still the worst on the statue (3.24 m). A second take from the same spot ranks the fills in the same order.

![Figure 5](figures/dense_scotty_1105.png)

*Figure 5. Dense depth of the statue in the daytime. The first column shows the photo with the nine radar seeds and the LiDAR reference. The other columns are four of the fills. Top row: the depth map shown as a 3D surface with the photo's colors. Middle row: depth, where near is white. Bottom row: close-up of the statue. The statue's outline is orange where its color differs from the background and blue where it is similar. The errors against the LiDAR are under each panel. MAE (object) is the error on the statue, and MAE (around) is the error on the rest of the close-up box, which is mostly wall.*

### 5.3 Seven radar heights

Since all seeds lie on one row, my next idea was to move the radar up and down. On the night of 11/19 I recorded seven takes from one spot, 2.5 m from the statue, with the radar's horizontal plane crossing the statue between 0.83 and 1.49 m above the ground. The pedestal ends at 1.05 m and the dog at 1.75 m. I aligned the takes with ICP on their LiDAR scans and projected all seeds into the photo of the first take, which gives 66 seeds on seven rows (Figure 6, bottom left).

The result was worse than with one take: the error above the ground is 1.22 to 1.30 m with one take and 1.76 to 2.35 m with all seven. Figure 7 (middle) shows why. It plots the radar's power against range in the direction of the statue, one line per height. The first peak is at the range of the bronze dog in every take, even when the radar is level with the stone pedestal. At 2.5 m the radar's vertical beam covers the whole statue from any of these heights, so the radar always sees the strongest reflector, which is the bronze. When I lower the radar, the seed with the dog's depth moves to a lower image row, where that depth is wrong.

The bronze reflects the radar strongly and the stone weakly. The stone shows up only in the two lowest takes, 18 dB below the bronze. For the LiDAR it is the opposite. Its reflectivity has a median of 23 on the light stone and 4 on the dark bronze. The second peak in the figure is another object, about 1.3 m tall, that stood near the statue in every take but the first. Its echo is 0.6 m behind the statue's range.

![Figure 6](figures/stack3d_scotty_1119.png)

*Figure 6. Dense depth at night from one radar height (top) and from seven heights (bottom), shown as 3D surfaces with the photo's colors. The seeds in the first column are colored by the radar's height at the statue. Two lit windows with people behind them are blurred. The error above the ground is under each panel.*

![Figure 7](figures/materials_scotty_1119.png)

*Figure 7. What the radar sees from each height. Left: LiDAR points on the statue (stone in gray, bronze in brown) with the radar's height in each take. Dotted lines are the takes without a seed on the statue. Middle: radar power above the noise floor against range in the direction of the statue, one line per take. The shaded bands are the ranges of the stone and the bronze. Right: LiDAR reflectivity of the two materials.*

### 5.4 Colors in the daytime and at night

The course staff suggested comparing objects with a clear outline against objects that look like their background. The statue has both. Its upper part is dark bronze in front of light window frames, and its lower part is a stone pedestal in front of a stone wall. I take the statue's outline from the LiDAR and call an outline pixel *distinct* if the color difference across it is at least 15 Lab units, and *similar* if it is below 7. On the two daytime still takes, least squares puts 77 and 78% of the pixels within 4 px of the distinct outline on the correct side of the depth step. A constant depth gets 46 to 47%, and on the similar outline every fill gets about the same (44 to 47%). In the night take of Section 5.3 no outline pixel is distinct any more, and the error above the ground is about the same for all five fills (Figure 6, top row).

**Walks.** I also ran the fills on the two walks of Section 4, on one frame every 5 s (26 frames per walk), with the seeds taken from the stacked points of the frames within one second. In the daytime 29% of the statue's outline is distinct. At night it is 3%, and 17 of the 26 frames have no distinct pixel at all. Adding the color term to the Gaussian fill moves the depth by 0.99 m in the daytime and by 0.22 m at night (medians over the frames, Figure 8). So at night the result with the photo is almost the result without it.

The colors did not make the depth more accurate on the walks, even in the daytime. On the statue the photo made the error larger in 19 of the 26 daytime frames, by 0.29 m in the median, because the bronze and the windows are both dark and the pedestal and the wall are both stone. At night the photo lowered the error in 9 frames and changed it by less than 0.1 m in the other 17. In those 9 frames a seed lies on a lit window behind the statue. The statue is black in the photo and the window is bright, so the color term keeps that seed's depth off the statue (0.73 compared with 1.28 m in the night frame of Figure 8).

![Figure 8](figures/orbit_dense_day_night.png)

*Figure 8. Dense depth on one frame of the daytime walk (top) and of the night walk (bottom). From left to right: the photo with the radar seeds and the statue's outline (orange where it has a color edge, blue where it does not), the Gaussian fill, the joint bilateral fill, the difference between the two, and the LiDAR. Each frame is the one where the photo changes the depth by the median amount for its walk. The lit windows in the night photo are blurred because there may be people behind them.*

### 5.5 Learned depth for the camera and for the radar

As a last test I replaced each input with a learned one (the last three rows of Table 2). For the camera I used Depth Anything V2 (Yang et al. 2024), a network that predicts a depth map from one photo. I ran the released outdoor metric model without training it. Its values are about 2.5 times too large on my fisheye photos, so the scale has to come from the radar. For the radar I used GRT, with the first cell with $`p > 0.9`$ in each direction projected into the camera as a depth map.

With my radar points I tried two ways. The first multiplies the camera depth by one number, the median ratio between the seed depths and the camera depth at the seed pixels. The second is the joint bilateral fill with the camera depth in place of the color, so a seed only counts at pixels that the network puts at a similar depth ($`\sigma = 0.1`$ in log depth). With GRT I also tried two ways. One smooths GRT's depth map with a joint bilateral filter guided by the camera depth. The other keeps the camera's depth map and changes its values: I sort the pixels into 24 groups by camera depth and give each group the median GRT depth of its pixels. Table 3 compares them on the 52 walk frames of Section 5.4, and Figure 9 shows two of these frames.

*Table 3. Mean absolute error (m) against the LiDAR on the two walks around the statue, median over 26 frames per walk. Statue: pixels on the statue. All: every pixel above the ground. The last row uses the LiDAR for the scale and is only a reference. The best value among the other rows is in bold. GRT alone has no depth in some directions and is scored on the pixels it covers, 71% of the pixels above the ground in the daytime and 74% at night.*

| Radar | Camera | How they are combined | Day Statue | Day All | Night Statue | Night All |
|---|---|---|---|---|---|---|
| Points | none | Gaussian fill | 1.45 | 2.14 | 2.08 | 2.17 |
| Points | colors | joint bilateral fill | 2.27 | 2.24 | 2.04 | 2.17 |
| Points | learned depth | one scale factor | 0.57 | **1.02** | 1.63 | 1.55 |
| Points | learned depth | fill guided by camera depth | **0.27** | 1.46 | **0.25** | 1.58 |
| GRT | none | first occupied cell | 0.32 | 1.31 | 0.32 | **1.35** |
| GRT | learned depth | filter guided by camera depth | 0.35 | 1.64 | 0.29 | 1.89 |
| GRT | learned depth | camera depth rescaled by GRT | 0.44 | 1.42 | 0.40 | 1.89 |
| LiDAR | learned depth | one scale factor | 0.76 | 0.91 | 1.77 | 1.43 |

![Figure 9](figures/orbit_dense_profile_families.png)

*Figure 9. Depth along one image row through the statue, on the two frames of Figure 8. Top: the photo with the radar seeds and the rows that are plotted (between the dashed lines). Bottom: the LiDAR (black dots) and four of the methods of Table 3. The light blue line is the camera depth rescaled by GRT. The numbers above each plot are the errors on the statue in the plotted rows.*

**Camera depth in place of colors.** The camera depth helps much more than the colors did. With my radar points guided by the camera depth, the error on the statue is 0.27 m in the daytime and 0.25 m at night, compared with 1.45 and 2.08 m for the Gaussian fill. In the daytime frame of Figure 9 the network separates the statue from the wall, also at the pedestal, where the colors are the same. So the statue's seed spreads over the statue and stops at its edge. The radar also gives the camera depth the right scale. The factor from the seeds is 0.36 in the daytime and 0.40 at night, and the LiDAR gives 0.37 and 0.42. Scaling alone works in the daytime but not at night, where the network puts the statue only 1.1 to 1.5 m in front of the wall and the LiDAR says about 3 m.

**Two learned models.** I expected GRT together with the camera depth to be the best, and it was not. GRT alone already has a low error on the statue (0.32 m in both walks). Adding the camera depth made its error above the ground larger in both walks and left the error on the statue about the same. On the two frames used in Figure 9, GRT alone puts the statue at the right distance but draws it more than twice too wide, and over all frames its depths above the ground are 0.4 to 0.5 m too near in the median. Both ways of adding the camera depth keep these errors.

## 6. Limitations

**One radar.** All results are for one single-chip radar with a 14° beam and no height. A radar with more antennas may give different results, also for the seven-height test.

**The LiDAR is still needed.** I used the LiDAR for the calibration, for the poses on a walk and for the evaluation. On the walks my seeds depend on the LiDAR poses, so the dense depth there does not come from the radar and the camera alone.

**One scene.** The dense depth was tested on one object in one place, with filter parameters that I chose by eye. The daytime and night recordings are from different days, and the still takes are from different spots, so the comparison is not exact. The error on the statue favors methods that have a radar point on the statue. Both networks were trained by other people on far more data than I recorded.

**Calibration.** The calibration was only checked up to 3 m, and the radar's height on the rig comes from an earlier solve with an uncertainty of ±0.15 m.

**Open scenes.** On an open lawn with few objects to reflect the radar, the stacked radar points cover only 23% of what the LiDAR sees.

## 7. Conclusion

I built a small 3D imaging system from a single-chip radar and a fisheye camera, starting from the radar's raw samples. The radar is accurate to about a centimeter in range and to under a degree in angle once the calibration board is treated as a mirror, and its stacked point cloud is about as accurate at night as in the daytime. The photo's colors add shape to the radar's depth only where the object's outline shows as a color edge. Recording from more heights did not help, because the radar sees the bronze from every height. A pretrained depth network for the camera helped more. With its depth map as the guide for my radar points, the error on the statue went down to about 0.3 m on both walks.

The part I learned the most from was the calibration. For about two weeks I had an angle error that I could not explain, and in the end the board was acting as a mirror. I also learned that I cannot judge a depth map by eye. The joint bilateral map looked the best and had the largest error on the statue.

## Acknowledgments

The rig was lent by the CMU WiSE Lab. The authors of GRT released the model that I used in Sections 4 and 5.5, and the authors of Depth Anything V2 released the depth network that I used in Section 5.5. The test with distinct and similar outlines follows a suggestion by the course staff. I used an AI assistant (Claude) for parts of the code and for editing the text. The instructor approved the use of AI coding tools for this project.

## References

- Tianshu Huang, Akarsh Prabhakara, Chuhan Chen, Jay Karhade, Deva Ramanan, Matthew O'Toole, and Anthony Rowe. 2025. Towards Foundational Models for Single-Chip Radar. In *Proceedings of the IEEE/CVF International Conference on Computer Vision (ICCV)*.
- Dominik Kellner, Michael Barjenbruch, Jens Klappstein, Jürgen Dickmann, and Klaus Dietmayer. 2013. Instantaneous Ego-Motion Estimation Using Doppler Radar. In *16th International IEEE Conference on Intelligent Transportation Systems (ITSC)*. 869-874.
- Johannes Kopf, Michael F. Cohen, Dani Lischinski, and Matt Uyttendaele. 2007. Joint Bilateral Upsampling. *ACM Transactions on Graphics (Proceedings of SIGGRAPH)* 26, 3 (2007). https://doi.org/10.1145/1275808.1276497
- Anat Levin, Dani Lischinski, and Yair Weiss. 2004. Colorization Using Optimization. *ACM Transactions on Graphics (Proceedings of SIGGRAPH)* 23, 3 (2004), 689-694. https://doi.org/10.1145/1015706.1015780
- Akarsh Prabhakara, Tao Jin, Arnav Das, Gantavya Bhatt, Lilly Kumari, Elahe Soltanaghai, Jeff Bilmes, Swarun Kumar, and Anthony Rowe. 2023. High Resolution Point Clouds from mmWave Radar. In *IEEE International Conference on Robotics and Automation (ICRA)*. 4135-4142.
- Sandeep Rao. 2018. *MIMO Radar*. Application Report SWRA554A. Texas Instruments.
- Mark A. Richards. 2005. *Fundamentals of Radar Signal Processing*. McGraw-Hill.
- Ignacio Vizzo, Tiziano Guadagnino, Benedikt Mersch, Louis Wiesmann, Jens Behley, and Cyrill Stachniss. 2023. KISS-ICP: In Defense of Point-to-Point ICP - Simple, Accurate, and Robust Registration If Done the Right Way. *IEEE Robotics and Automation Letters* 8, 2 (2023), 1029-1036. https://doi.org/10.1109/LRA.2023.3236571
- Lihe Yang, Bingyi Kang, Zilong Huang, Zhen Zhao, Xiaogang Xu, Jiashi Feng, and Hengshuang Zhao. 2024. Depth Anything V2. *arXiv:2406.09414* (2024).
