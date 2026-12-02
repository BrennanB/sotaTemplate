# Localization benchmark

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="position-error-dark.svg">
  <img src="position-error-light.svg" alt="Position error on identical simulated matches">
</picture>

`./gradlew benchmark`, 2026-12-02. Same matches for every estimator, mean of 5 seeds. See [Setup](#setup).

## Position error

RMS / p95, cm.

| Estimator | Clean | Misplaced tag | Nudged tag | 1 noisy camera | Far tags only | 2× LL4, 100 fps |
|---|---|---|---|---|---|---|
| PhotonVision + pose estimator | 16.2 / 13.0 | 16.3 / 14.1 | 16.3 / 13.6 | 30.7 / 47.5 | 122.1 / 295.6 | 16.4 / 27.3 |
| SLAM, tag centers | 3.1 / 6.7 | 3.5 / 7.2 | 3.2 / 6.7 | 13.6 / 26.4 | 7.5 / 14.2 | 5.4 / 11.5 |
| SLAM, corners, fixed map | 0.7 / 1.2 | 1.8 / 4.2 | 1.1 / 2.0 | 2.4 / 5.4 | 7.7 / 14.4 | 1.0 / 1.4 |
| SLAM, corners (default) | 0.8 / 1.4 | 0.8 / 1.4 | 0.8 / 1.5 | 2.6 / 5.5 | 8.1 / 15.6 | 1.1 / 1.7 |
| SLAM, corners, autodiff (previous default) | 1.1 / 1.9 | 1.1 / 1.9 | 1.1 / 2.0 | 2.8 / 5.7 | 9.7 / 17.5 | 1.8 / 2.5 |
| SLAM, corners, autodiff, 40 keyframes | 0.7 / 1.3 | 0.7 / 1.3 | 0.8 / 1.4 | 2.4 / 5.0 | 8.1 / 15.6 | 1.0 / 1.4 |
| SLAM, corners, 25 keyframes | 0.8 / 1.4 | 0.8 / 1.4 | 0.9 / 1.6 | 3.0 / 5.9 | 9.4 / 17.4 | 1.3 / 2.0 |
| SLAM, corners, 60 keyframes | 0.7 / 1.3 | 0.7 / 1.3 | 0.8 / 1.5 | 2.4 / 4.8 | 6.9 / 14.1 | 0.9 / 1.7 |
| SLAM, corners, 100 keyframes | 0.7 / 1.3 | 0.7 / 1.3 | 0.7 / 1.4 | 2.3 / 4.5 | 5.1 / 10.3 | 0.9 / 1.6 |
| SLAM, corners, applied 3 loops later | 1.0 / 1.7 | 1.0 / 1.7 | 1.0 / 1.9 | 2.5 / 5.0 | 8.3 / 15.9 | 1.4 / 2.1 |
| SLAM, corners, far tags dropped | 0.7 / 1.4 | 0.7 / 1.4 | 0.8 / 1.5 | 2.6 / 5.3 | 9.7 / 17.1 | 1.0 / 1.7 |
| SLAM, corners, far corners kept | 0.7 / 1.3 | 0.7 / 1.3 | 0.7 / 1.4 | 2.2 / 4.6 | 7.2 / 13.8 | 0.9 / 1.4 |
| SLAM, tag centers, applied 3 loops later | 3.2 / 6.8 | 3.6 / 7.3 | 3.3 / 6.8 | 12.6 / 24.5 | 7.9 / 14.5 | 4.6 / 10.3 |
| SLAM, tag centers, 25 keyframes | 3.3 / 7.1 | 3.6 / 7.6 | 3.4 / 7.1 | 13.7 / 28.1 | 9.1 / 16.5 | 5.1 / 11.0 |
| SLAM, tag centers, far tags dropped | 3.4 / 7.0 | 3.8 / 7.9 | 3.5 / 7.0 | 14.6 / 28.0 | 9.0 / 15.0 | 5.4 / 11.3 |
| SLAM, tag centers, flat far σ | 3.1 / 6.7 | 3.4 / 7.1 | 3.2 / 6.7 | 13.2 / 25.9 | 6.4 / 12.5 | 5.3 / 11.5 |
| SLAM, tag centers, autodiff (previous default) | 3.4 / 7.2 | 3.7 / 7.7 | 3.5 / 7.3 | 12.0 / 24.3 | 9.5 / 16.3 | 4.3 / 9.6 |

PhotonVision's raw per-frame PnP, before fusion: 54 · 54 · 54 · 89 · 299 · 76 cm RMS.

Moved tag, where the estimator thinks it is at the end (PhotonVision can't learn it):

| Estimator | Misplaced tag | Nudged tag |
|---|---|---|
| PhotonVision + pose estimator | 15.0 cm | 20.0 cm |
| SLAM, tag centers | 14.3 cm | 19.6 cm |
| SLAM, corners (default) | 0.1 cm | 0.2 cm |
| SLAM, corners, fixed map | 15.0 cm | 20.0 cm |

## Frame rate vs window

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="frame-rate-dark.svg">
  <img src="frame-rate-light.svg" alt="More frames don't help; a longer window does">
</picture>

The window is counted in keyframes, about one per frame. At 100 fps, 40 keyframes is only 0.4 s.

## Detection

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="detection-dark.svg">
  <img src="detection-light.svg" alt="What the cameras see matters more than how often">
</picture>

## Solve time

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="solve-time-dark.svg">
  <img src="solve-time-light.svg" alt="Solve time per update">
</picture>

Mean / p95, ms:

| Estimator | Clean | 2× LL4, 100 fps |
|---|---|---|
| SLAM, tag centers | 1.27 / 2.03 | 0.59 / 0.90 |
| SLAM, corners, fixed map | 0.94 / 1.38 | 0.43 / 0.52 |
| SLAM, corners (default) | 1.40 / 2.18 | 0.77 / 1.27 |
| SLAM, corners, autodiff (previous default) | 71.07 / 154.78 | 17.58 / 28.59 |
| SLAM, corners, autodiff, 40 keyframes | 37.29 / 74.63 | 28.92 / 46.83 |
| SLAM, corners, 25 keyframes | 0.37 / 0.54 | 0.34 / 0.51 |
| SLAM, corners, 60 keyframes | 1.73 / 2.22 | 1.61 / 2.14 |
| SLAM, corners, 100 keyframes | 5.68 / 7.18 | 5.08 / 6.19 |
| SLAM, corners, applied 3 loops later | 0.79 / 1.08 | 0.73 / 1.01 |
| SLAM, corners, far tags dropped | 0.71 / 0.99 | 0.71 / 1.04 |
| SLAM, corners, far corners kept | 0.90 / 1.26 | 0.85 / 1.45 |
| SLAM, tag centers, applied 3 loops later | 0.62 / 0.83 | 0.55 / 0.75 |
| SLAM, tag centers, 25 keyframes | 0.27 / 0.40 | 0.24 / 0.38 |
| SLAM, tag centers, far tags dropped | 0.54 / 0.74 | 0.53 / 0.75 |
| SLAM, tag centers, flat far σ | 0.61 / 0.82 | 0.57 / 0.78 |
| SLAM, tag centers, autodiff (previous default) | 5.22 / 7.88 | 4.89 / 7.71 |

## Setup

- A robot laps the 2026 field for 60 s. 200 Hz wheel odometry over-reads by 3%; the gyro has an unknown 0.35 rad offset.
- Two cameras, 15° up, 80°×56°, 35 ms latency, raw corners from a 2D pipeline. Corner noise grows as 1/√(edge length); tags under 20 px are increasingly missed (none under 10 px), and under 25 px are misread 0.2% of the time.
- Errors every loop after a 3 s warm-up. Seeds [4476, 101, 202, 303, 404]. Solve times from one seed, run alone.
- PhotonVision's multi-tag PnP is good with three or more tags in view, but can flip to the mirror-image pose with one; those flips are its long tail.

- **Clean:** Every tag where the layout says; two cameras, 1 px, 30 fps.
- **Misplaced tag:** The most-seen tag is 15 cm off its layout position all match.
- **Nudged tag:** The most-seen tag is knocked 20 cm at t = 20 s.
- **1 noisy camera:** One camera, 3 px corner noise.
- **Far tags only:** Every tag within 8 m of the robot is hidden.
- **2× LL4, 100 fps:** Two cameras at 1280×800 (763 px focal length), 100 fps.
