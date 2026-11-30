#pragma once

#include <cstddef>
#include <vector>

#include "bepnp/core/frame.hpp"
#include "bepnp/core/stereo_frame.hpp"
#include "bepnp/core/types.hpp"
#include "bepnp/io/calibration.hpp"
#include "bepnp/io/sequence_folder.hpp"  // PoseList

namespace bepnp {

/// Options for EpipolarBundleAdjustment. Defaults follow
/// run_kitti_currentfeature.m / lsqnonlin's defaults.
struct EpipolarBAOptions {
  /// Truncation threshold of the robust loss on the point-to-epipolar-line
  /// distance, in normalised image units (opts.baTlsDelta; 0.3e-3 for KITTI,
  /// 0.3e-4 for EuRoC).
  double tlsDelta = 0.3e-3;

  /// Also refine the left->right stereo rotation, as Epipolar_BA_Multi does
  /// (3 extra parameters; the refined value is reported but not fed back).
  bool optimiseStereoRotation = true;

  /// Use only OV2-inlier tracks of the regular frames. MATLAB passes all
  /// tracks to the BA, so this is off by default.
  bool inliersOnly = false;

  /// Levenberg-Marquardt stopping criteria (relative step / relative cost
  /// reduction) and evaluation budget.
  double xtol = 1e-6;
  double ftol = 1e-6;
  int maxFunctionEvals = 400;

  /// Rejection threshold (m). If BA moves any pose's translation by more
  /// than this from its initial value, the refinement is rejected and the
  /// initial poses are returned unchanged (EpipolarBAResult::accepted =
  /// false). The truncated loss can let a segment drift a long way when few
  /// residuals start inside the band. Set <= 0 to accept every refinement,
  /// as Epipolar_BA_Multi.m does.
  double maxTranslationChange = 2.0;
};

/// Outcome of one segment refinement.
struct EpipolarBAResult {
  /// Refined poses, same order and convention as the input: frame i in KF1's
  /// left camera (CF-L in KF1-L); the last one is KF2. Equal to the initial
  /// poses when the refinement was rejected.
  PoseList poses;

  /// False if the refinement was rejected by maxTranslationChange.
  bool accepted = true;
  /// Largest translation change of any pose made by the optimiser (m), whether
  /// or not it was accepted.
  double maxTranslationChange = 0.0;
  /// Refined stereo rotation (left -> right).
  Mat3 R_l1_r1 = Mat3::Identity();

  std::size_t numResiduals = 0;
  std::size_t numParameters = 0;
  /// Sum of squared truncated residuals before / after.
  double initialCost = 0.0;
  double finalCost = 0.0;
  /// Residuals inside the truncation band (|d| < tlsDelta) before / after.
  /// A segment that starts with few in-band residuals has little to pull it
  /// towards the right answer and can drift.
  std::size_t initialInBand = 0;
  std::size_t finalInBand = 0;
  int iterations = 0;
  int status = 0;  ///< Eigen::LevenbergMarquardtSpace::Status
};

/// Epipolar-line bundle adjustment over one keyframe segment.
/// Port of Epipolar_BA_Multi.m.
///
/// A segment runs from keyframe KF1 to the next keyframe KF2. The unknowns
/// are the poses of the regular frames in between and of KF2, all relative to
/// KF1 (the same KF-L -> CF-L relative poses the BEPnP solver produces), plus
/// optionally the stereo rotation. No 3D points are estimated: every residual
/// is the distance of an observation from the epipolar line induced by
/// another observation of the same landmark,
///     l = E' x_a,   d = (l . x_b) / sqrt(l_1^2 + l_2^2),   E = [t]x R,
/// on normalised image coordinates, passed through the truncated loss
///     r = min(|d|, delta) / delta.
/// Constraint groups (as in the MATLAB code):
///   1.1  KF2 left / right  <-> each regular frame
///   1.2  KF2 left / right  <-> KF1 left / right   (4 pairings)
///   2    regular frame i   <-> regular frame j, i < j
///   3    regular frame     <-> KF1 left / right
/// Landmarks are associated by id.
class EpipolarBundleAdjustment {
 public:
  explicit EpipolarBundleAdjustment(const Calibration& calib,
                                    EpipolarBAOptions options = {});

  /// @param kf1, kf2    the keyframes bounding the segment
  /// @param frames      the regular frames strictly between them, in order
  /// @param initPoses   initial poses relative to KF1: frames.size() + 1
  ///                    entries, frames first, then KF2
  /// If the optimiser moves any pose by more than
  /// options().maxTranslationChange, the result has accepted = false and
  /// carries the initial poses.
  /// Throws std::invalid_argument on size mismatch or if there are fewer
  /// residuals than parameters.
  EpipolarBAResult refine(const StereoFrame& kf1, const StereoFrame& kf2,
                          const std::vector<const Frame*>& frames,
                          const PoseList& initPoses) const;

  const EpipolarBAOptions& options() const { return options_; }

 private:
  Calibration calib_;
  EpipolarBAOptions options_;
};

}  // namespace bepnp
