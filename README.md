# Driverless trackdrive, from first lap to race pace

**[▶ Run it live in your browser](https://raiyaanlikesbread.tech/driverless-trackdrive/)**

A from-scratch Formula Student Driverless autonomy stack that runs in one HTML file, with no libraries and no build step.
The car starts on a procedurally generated cone track it has never seen. On lap one it maps the track with EKF-SLAM from noisy detections. Then it closes the loop, fits a minimum-curvature racing line with a speed profile, and races nine more laps.

Use the live link above, or open `index.html` in any browser.

## What's inside (about 600 lines of JS)

| Module | What it does | Key ideas |
|---|---|---|
| Perception sim | Lidar/camera-style cone detections | Range-dependent noise, missed detections, colour loss at range, colour swaps, ghost detections |
| EKF-SLAM | Car pose plus every cone in one state vector | Odometry and IMU prediction with gyro bias and wheel-scale error. Symmetric rank-2 updates in O(n²) |
| Data association | Matches detections to map cones | Mahalanobis gating (χ², 2 DoF), colour gating, an ambiguity test, strict loop-closure evidence, ghost pruning |
| Local planner (lap 1) | Path through an unknown track | Pairs blue and yellow cones into gate midpoints, then chains them under a heading constraint |
| Global planner | Racing line on the closed map | Midpoints binned by arclength, a corridor from the mapped cones, and min-curvature via projected Gauss-Seidel on the bending energy |
| Speed profile | Fastest feasible speed along the line | v ≤ √(a_lat/κ), with forward and backward passes for acceleration and braking limits |
| Control | Follows the line | Pure pursuit with speed-scaled lookahead, plus speed tracking with acceleration feedforward and a steering rate limit |
| Vehicle | Plant | Kinematic bicycle with a friction limit (it slides if you plan above the available grip) |

The controller only ever sees the SLAM estimate. Ground truth is used only for scoring: lap timing, cone hits, and the error chart.

## Results (seeded tracks, 270–375 m)

- 1× noise: 18 of 18 tracks finished all 10 laps. Peak pose error was 0.5–2.4 m before loop closure and a few cm after. Most tracks had 0–6 cones hit.
- The optimised line is 1–3% faster than the mapped centreline.
- 2× noise: 5 of 8 tracks finished. The failures are wrong data associations, which is exactly where real SLAM systems break.

## Bugs found while building it (good interview stories)

1. **Covariance blew up after about 14 s.** Asymmetry in P grew exponentially until the diagonal went negative. Fix: write the update as a symmetric rank-2 downdate, computed on the upper triangle and mirrored.
2. **Laps were faster than the speed plan, and the car hit cones.** A pure P speed controller lags 3.6 m/s at 9 m/s² braking. Fix: acceleration feedforward from the profile, a = d(v²)/2ds.
3. **The "optimised" line was slower than the centreline.** The smoother was Laplacian, which minimises length rather than curvature and so hugs apexes. Fix: a biharmonic (bending energy) objective.
4. **The racing line was 14% longer than the track.** Midpoints from overlapping cone pairs interleaved into a zig-zag. Fix: bin midpoints by arclength before smoothing.
5. **Wrong loop closures, 3–4 m jumps.** Along-track drift was about 1 m and cones are 4 m apart. A far, colourless detection of a not-yet-mapped cone matched an old cone one gate away. Fixes: closure needs a close-range, colour-matched detection within half the cone spacing, plus an ambiguity test on the runner-up match.
6. **Pure pursuit cut corners by over 1 m at 20 m/s.** The offset is about L_d²κ/2. Fix: a shorter lookahead at race pace.

## What I'd do next

- Replace EKF-SLAM with GraphSLAM/iSAM2 for proper loop closure and O(n) per step, and estimate gyro bias in the state.
- Use joint compatibility branch and bound (JCBB) for data association.
- Swap pure pursuit for MPC on a dynamic bicycle model with a Pacejka tyre model.
- Learn the cone detector (YOLO on camera, PointPillars on lidar) and fuse them.
- Learn the speed policy with RL against the same simulator, using the min-curvature line as a baseline.
