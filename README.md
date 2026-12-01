# BEPnP 
*Bias-Eliminated PnP for Stereo Visual Odometry*

An OpenGV-style wrapper around the Bias-Eliminated Weighted PnP Estimator, as proposed by Zeng et. al in 'Bias-Eliminated PnP for Stereo Visual Odometry:
Provably Consistent and Large-Scale Localization'. Converted from MATLAB to C++ and still driven offline from OV2SLAM data dumps.

## First Build
```sh
git submodule update --init --recursive
sudo apt install libeigen3-dev
sudo apt install libglfw3-dev libgl-dev   # live plot window 

rm -rf build
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/apps/runSequence kitti_data/ov2_bundles/04_gray
```

## Running The Pipeline
 
```sh
./build/apps/runSequence <sequence_folder> [options]
  --headless          no plot window
  --save-figure <png> save the plot window when the run finishes
  --close-when-done   close the window when the run finishes
  --dark              start the plot window with the dark palette
  --csv <file>        per-frame errors (init / BA / OV2) as CSV
  --no-ba             skip the epipolar-line bundle adjustment
  --quiet             one console line per keyframe instead of per frame
```
 
For each frame the console shows the BEPnP solve and the current ATE,
aligned ATE and RPE of the BA trajectory; each refined keyframe segment
prints a `BA a..b` line. At the end the RMSE table is printed in the layout
of `print_metrics` in `run_kitti_currentfeature.m`
(EIV-Initial / EIV-BA / OV2SLAM).
 
 
## Differences From CurrentFeatureOdometry's Pipeline Implementation
| # | Feature | CurrentFeatureOdometry | BEPnP |
|---|---------|------------------------|-------|
| 1 | Only Use Inliers OV2 | ✅ | ✅ | 
| 2 | Disparity/Depth Band Pass Filter (`0.5m ≤ z ≤ 100.0m`)| ✅ | ✅ |
| 3 | Run PCA PnP for small sets of points (`N < 40`) | ✅ | ⬜ |
| 4 | Weight Correspondaces By Depth (`w = 1/z^1.5`) | ✅ | ✅ | 
| 5 | Correspondace Residual Rejection (`L1 Norm`)| ✅ | ⬜ |
| 6 | Epipolar Line BA | ✅ | ✅ |
| 7 | Reject Large BA Refinements (`Δt > 2.0m`) | ⬜ | ✅ |
| 8 | Covariance-whitened LM refinement | ✅ | ⬜ |