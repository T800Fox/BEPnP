#pragma once

#include "bepnp/core/types.hpp"

namespace bepnp {

/// Stereo-rig intrinsics + extrinsics for a KITTI sequence.
/// Direct port of the `kitti_calibration` sub-function in
/// `run_kitti_currentfeature.m`.
struct Calibration {
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;

  /// Baseline in metres, = |t_l1_r1.x()|.
  double baseline = 0.0;

  /// Rotation of right camera w.r.t. left (identity for rectified KITTI).
  Mat3 R_l1_r1 = Mat3::Identity();
  /// Translation of right camera w.r.t. left (metres).
  Vec3 t_l1_r1 = Vec3::Zero();

  Mat3 K() const {
    Mat3 m = Mat3::Identity();
    m(0, 0) = fx;
    m(1, 1) = fy;
    m(0, 2) = cx;
    m(1, 2) = cy;
    return m;
  }

  /// Pixel -> normalized image plane (z = 1), the representation used by the
  /// MATLAB estimator. Bearing vectors for OpenGV are `normalize(u,v).normalized()`.
  Vec3 normalize(double u, double v) const {
    return Vec3((u - cx) / fx, (v - cy) / fy, 1.0);
  }
};

/// Return calibration for a KITTI sequence. `use_gray` selects the grayscale
/// (cam0/cam1) rig; false selects the colour (cam2/cam3) rig.
/// Throws std::invalid_argument for an unsupported sequence.
Calibration kitti_calibration(int seq, bool use_gray);

}  // namespace bepnp
