#pragma once

#include <vector>

#include "bepnp/core/bearings.hpp"
#include "bepnp/core/types.hpp"

namespace bepnp {

struct Calibration;
struct Frame;

/// One OV2SLAM stereo keyframe: left/right observations of a shared set of
/// landmarks. Mirrors a single block of `ov2slam_stereo_matches.txt` as parsed
/// by `read_stereo_matches.m`.
///
/// All three members are column-aligned: column `i` of `leftPts`, column `i`
/// of `rightPts`, and `pointIds[i]` describe the same landmark.
struct StereoFrame {
  /// Index of the (current-)frame this keyframe corresponds to.
  int frameId = -1;

  /// 2 x N pixel coordinates (u; v) in the left image.
  Matrix2Xd leftPts;

  /// 2 x N pixel coordinates (u; v) in the right image.
  Matrix2Xd rightPts;

  /// N landmark ids, one per column.
  std::vector<LandmarkId> pointIds;

  Eigen::Index size() const {
    return static_cast<Eigen::Index>(pointIds.size());
  }

  bool empty() const { return pointIds.empty(); }

  /// Express the left and right image points as unit bearing vectors, each in
  /// its own camera frame. Both cameras use the intrinsics in `calib`
  /// (rectified KITTI rig: identical K for left and right).
  ///
  /// Column order is kept: `out.left[i]`, `out.right[i]` and `out.pointIds[i]`
  /// describe the same landmark.
  StereoBearingSet toBearingVectors(const Calibration& calib) const;

  /// Bearing vectors for the requested landmarks only, in the order given by
  /// `ids`: `out.left[i]` and `out.right[i]` belong to `ids[i]`.
  ///
  /// If an id occurs more than once in this keyframe, its first column is
  /// used. Throws std::out_of_range if a requested id is not in this keyframe.
  StereoBearingSet toBearingVectors(const Calibration& calib,
                                    const std::vector<LandmarkId>& ids) const;
};

/// Match a current frame against a stereo keyframe by landmark id and return
/// the three id-aligned bearing sets that `NoisyStereoCentralRelativeAdapter`
/// takes. C++ counterpart of the `intersect(current_frame_ids, kf_ids)` step
/// in `run_kitti_currentfeature.m`: common ids come out in ascending order,
/// and with `inliersOnly` the current frame's flagged outliers are dropped
/// before matching.
///
/// Typical use:
///   const StereoTrackBearings tb = associateBearings(kf, frame, calib);
///   NoisyStereoCentralRelativeAdapter adapter(
///       tb.kfLeft, tb.kfRight, tb.cfLeft, calib.t_l1_r1, calib.R_l1_r1);
///   auto pts = triangulation::triangulateAllWithCovariance(adapter);
///   // pts[i] is landmark tb.pointIds[i]
///
/// Returns an empty set if the two views share no landmarks.
StereoTrackBearings associateBearings(const StereoFrame& keyframe,
                                      const Frame& currentFrame,
                                      const Calibration& calib,
                                      bool inliersOnly = true);

}  // namespace bepnp