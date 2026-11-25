#pragma once

#include <cstddef>
#include <vector>

#include <opengv/absolute_pose/AbsoluteAdapterBase.hpp>
#include <opengv/types.hpp>

#include "bepnp/core/stereo_frame.hpp"
#include "bepnp/io/calibration.hpp"

namespace bepnp {

/// Custom OpenGV absolute-pose adapter for the bias-eliminated stereo PnP.
///
/// Each correspondence `i` bundles the three views consumed by
/// `weighted_pose_est_three_views`:
///   * keyframe LEFT  bearing  -- triangulation view `y_h`
///   * keyframe RIGHT bearing  -- triangulation view `x_h`
///   * current  LEFT  bearing  -- the absolute-pose observation `z_h`
/// together with the stereo extrinsic (in `calibration()`), a per-point weight,
/// and slots for the triangulated 3D point + 3x3 covariance.
///
/// Bearings are stored as unit vectors (OpenGV convention). The MATLAB
/// estimator works in z=1 normalized-plane coordinates; recover those from a
/// bearing `b` as `b / b.z()`.
///
/// INCREMENT SCOPE: this version is populated from a StereoFrame only, so just
/// the keyframe left/right bearings, ids and (unit) weights are set. The
/// current-frame bearings and the triangulated points are filled by a later
/// increment (the SAC problem owns triangulation), so getBearingVector() and
/// getPoint() throw until those channels exist.
class BiasElimAbsoluteAdapter
    : public opengv::absolute_pose::AbsoluteAdapterBase {
 public:
  /// Build from a keyframe's stereo matches. Pixel observations are converted
  /// to unit bearings using `calib`.
  BiasElimAbsoluteAdapter(const StereoFrame& kf, const Calibration& calib);

  // --- opengv::absolute_pose::AbsoluteAdapterBase interface ---

  /// The current-left observation for correspondence `index` (absolute-pose
  /// bearing). Throws until current-frame bearings are populated.
  opengv::bearingVector_t getBearingVector(std::size_t index) const override;

  double getWeight(std::size_t index) const override;

  /// Central rig: no per-correspondence camera offset / rotation.
  opengv::translation_t getCamOffset(std::size_t index) const override;
  opengv::rotation_t getCamRotation(std::size_t index) const override;

  /// The triangulated 3D point for correspondence `index`. Throws until points
  /// are populated by the SAC problem.
  opengv::point_t getPoint(std::size_t index) const override;

  std::size_t getNumberCorrespondences() const override;

  // --- bias-eliminated extras ---

  const opengv::bearingVector_t& keyframeLeftBearing(std::size_t i) const;
  const opengv::bearingVector_t& keyframeRightBearing(std::size_t i) const;
  LandmarkId landmarkId(std::size_t i) const;
  const Calibration& calibration() const { return calib_; }

  bool hasCurrentBearings() const { return !current_.empty(); }
  bool hasPoints() const { return !points_.empty(); }

 private:
  void checkIndex(std::size_t i) const;

  Calibration calib_;
  std::vector<opengv::bearingVector_t> kf_left_;
  std::vector<opengv::bearingVector_t> kf_right_;
  std::vector<opengv::bearingVector_t> current_;  // filled in a later increment
  std::vector<opengv::point_t> points_;           // filled by the SAC problem
  std::vector<double> weights_;
  std::vector<LandmarkId> ids_;
};

}  // namespace bepnp
