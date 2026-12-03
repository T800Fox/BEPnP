# BEPnP 
*Bias-Eliminated PnP for Stereo Visual Odometry*

An OpenGV-style wrapper around the Bias-Eliminated Weighted PnP Estimator, as proposed by Zeng et. al in 'Bias-Eliminated PnP for Stereo Visual Odometry:
Provably Consistent and Large-Scale Localization'. Converted from MATLAB to C++ and still driven offline from OV2SLAM data dumps.

## First Build
```sh
git submodule update --init --recursive
sudo apt install libeigen3-dev
sudo apt install libglfw3-dev libgl-dev   # live plots 

rm -rf build
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/apps/runSequence kitti_data/ov2_bundles/04_gray --dark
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
| 8 | Covariance-whitened LM refinement | ✅ | ✅ |
| 9 | Reject Large LM Refinements (`Δt > 1.0m`) | ⬜ | ✅ |
 
## Covariance-Whitened LM Refinement
`bepnp::absolute_pose::optimize_nonlinear_whitened` (`uncertainty_gv/WhitenedPoseRefinement`)
ports the "weighted pnp iteration" of `weighted_pose_est_three_views_add_3D_uncertainty11.m`.
Like `opengv::absolute_pose::optimize_nonlinear`, it starts from the pose held by the adapter:
 
```cpp
adapter.setR(eiv.R_wc);
adapter.sett(eiv.t_wc);
const bepnp::WhitenedLMResult lm =
    bepnp::absolute_pose::optimize_nonlinear_whitened(adapter /*, indices, options */);
```
 
- Residual: `d_i = Σ_z,i^(-1/2) (z_i − π(R P_i + t))`, with `Σ_z = J Σ_P Jᵀ` computed once at the
  BEPnP pose and held fixed (as MATLAB). `WhitenedLMOptions::recomputeWhitening` re-evaluates it.
- Loss `min(|d|, δ)/δ`, δ = 1e3 (MATLAB `pnpTlsDelta`). The sign of `d` is kept, which gives the
  same squared cost but a smooth Jacobian.
- Parameters `[log(R)^∨; t]`, Eigen Levenberg-Marquardt with lsqnonlin's defaults: forward
  differences with step `√eps·max(|x|, 1)`, `xtol = ftol = 1e-6`, 400 evaluations.
- Guard (not in MATLAB): if the camera position moves more than `maxTranslationChange` (1 m), or the
  cost rises, or the whitening or result is invalid, the BEPnP pose is kept and `accepted = false`.
- Parity: `tests/data/octave/gen_whitened_reference.m` regenerates `tests/data/whitened_reference.inc`
  from the MATLAB code; the tests check the residuals to 1e-9 and the optimum to 1e-7.