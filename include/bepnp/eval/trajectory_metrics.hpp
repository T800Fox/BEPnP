#pragma once

#include <cstddef>
#include <vector>

#include "bepnp/core/types.hpp"
#include "bepnp/io/sequence_folder.hpp"  // PoseList

namespace bepnp {
namespace eval {

/// Error between two poses, E = inv(gt) * est:
///   trans = ||t_E|| (m), rotDeg = rotation angle of R_E (deg).
/// rotDeg equals MATLAB's rad2deg(norm(logm(R_E)) / sqrt(2)).
struct PoseError {
  double trans = 0.0;
  double rotDeg = 0.0;
};

/// Mean and root-mean-square of a set of PoseErrors, per component.
struct ErrorStats {
  double meanTrans = 0.0;
  double meanRotDeg = 0.0;
  double rmseTrans = 0.0;
  double rmseRotDeg = 0.0;
  std::size_t count = 0;
};

PoseError pose_error(const Mat4& gt, const Mat4& est);
double rotation_angle_deg(const Mat3& R);

ErrorStats summarize(const std::vector<PoseError>& errors);

/// Rigid (no scale) SE(3) fit of the estimated positions onto the ground-truth
/// positions (Umeyama / Kabsch): returns T with T * est_i ~= gt_i.
/// Assumed equivalent of MATLAB's alignTrajectorySE3, which is not in the
/// project; it is applied as est_aligned = T * est, like calculate_ate.m.
Mat4 align_trajectory_se3(const PoseList& gt, const PoseList& est);

// ---- Batch versions (ports of calculate_ate.m / calculate_rpe.m) ----------

/// Per-frame ATE: error_i = pose_error(gt_i, est_i), after aligning est onto
/// gt over the whole trajectory when `align` is true.
std::vector<PoseError> ate_series(const PoseList& gt, const PoseList& est,
                                  bool align);

/// Per-pair RPE over a fixed frame gap: element i compares the motion
/// i -> i+delta. Has gt.size() - delta elements.
std::vector<PoseError> rpe_series(const PoseList& gt, const PoseList& est,
                                  std::size_t delta = 1);

/// calculate_ate.m: [mean_trans, mean_rot, rmse_trans, rmse_rot].
inline ErrorStats calculate_ate(const PoseList& gt, const PoseList& est,
                                bool align) {
  return summarize(ate_series(gt, est, align));
}

/// calculate_rpe.m: [mean_trans, mean_rot, rmse_trans, rmse_rot].
inline ErrorStats calculate_rpe(const PoseList& gt, const PoseList& est,
                                std::size_t delta = 1) {
  return summarize(rpe_series(gt, est, delta));
}

/// The three rows of print_metrics for one method.
struct TrajectoryMetrics {
  ErrorStats ateRaw;
  ErrorStats ateAligned;
  ErrorStats rpe;
};

TrajectoryMetrics evaluate_trajectory(const PoseList& gt, const PoseList& est,
                                      std::size_t rpeDelta = 1);

// ---- Incremental version, for monitoring as a sequence runs ---------------

/// Holds the ground-truth and estimated trajectory as it grows and keeps the
/// per-frame errors current:
///   - push() appends the next frame (gt, est) and updates its raw ATE and the
///     RPE ending at it, in O(1);
///   - update() replaces an earlier estimate (e.g. after bundle adjustment)
///     and refreshes the raw ATE / RPE entries that depend on it;
///   - the aligned ATE is refit over all frames received so far. The fit
///     itself is O(1) from running sums; latestAlignedError() is O(1) and
///     ateAligned() rebuilds the whole series in O(n).
///
/// With all frames pushed, summary() equals evaluate_trajectory(gt, est).
///
/// Frame k is the k-th pushed pose (k = 0 is the first). rpe()[k] is the
/// error of the motion (k - delta) -> k and is only meaningful for
/// k >= delta; hasRpe(k) tells which entries are set.
class TrajectoryEvaluator {
 public:
  explicit TrajectoryEvaluator(std::size_t rpeDelta = 1);

  void push(const Mat4& gt, const Mat4& est);
  void update(std::size_t k, const Mat4& est);

  std::size_t size() const { return gt_.size(); }
  std::size_t rpeDelta() const { return delta_; }
  bool hasRpe(std::size_t k) const { return k >= delta_ && k < size(); }

  const PoseList& groundTruth() const { return gt_; }
  const PoseList& estimate() const { return est_; }

  /// Per-frame errors, index k = frame k.
  const std::vector<PoseError>& ateRaw() const { return ateRaw_; }
  const std::vector<PoseError>& rpe() const { return rpe_; }
  /// Aligned ATE of every frame under the current best fit (refit over all
  /// frames received so far).
  std::vector<PoseError> ateAligned() const;

  /// Current alignment est -> gt.
  Mat4 alignment() const;
  /// Aligned ATE of the newest frame under the current fit.
  PoseError latestAlignedError() const;

  /// Mean / RMSE over all frames so far (RPE over frames k >= delta).
  TrajectoryMetrics summary() const;

 private:
  void accumulate(std::size_t k, double sign);
  void refreshRpe(std::size_t k);

  std::size_t delta_;
  PoseList gt_;
  PoseList est_;
  std::vector<PoseError> ateRaw_;
  std::vector<PoseError> rpe_;

  // Running sums for the rigid fit: sum gt_t, sum est_t, sum gt_t est_t'.
  Vec3 sumGt_ = Vec3::Zero();
  Vec3 sumEst_ = Vec3::Zero();
  Mat3 sumGtEst_ = Mat3::Zero();
};

}  // namespace eval
}  // namespace bepnp