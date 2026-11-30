#include "bepnp/eval/trajectory_metrics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <Eigen/Dense>

namespace bepnp {
namespace eval {
namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

/// Inverse of a rigid transform without a general 4x4 inverse.
Mat4 rigid_inverse(const Mat4& T) {
  Mat4 inv = Mat4::Identity();
  const Mat3 Rt = T.topLeftCorner<3, 3>().transpose();
  inv.topLeftCorner<3, 3>() = Rt;
  inv.topRightCorner<3, 1>() = -Rt * T.topRightCorner<3, 1>();
  return inv;
}

/// Kabsch from centred cross-covariance S = sum (g - g_bar)(e - e_bar)'.
Mat4 rigid_fit(const Mat3& S, const Vec3& gBar, const Vec3& eBar) {
  const Eigen::JacobiSVD<Mat3> svd(S, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const Mat3& U = svd.matrixU();
  const Mat3& V = svd.matrixV();
  Vec3 d(1.0, 1.0, (U * V.transpose()).determinant() < 0.0 ? -1.0 : 1.0);
  const Mat3 R = U * d.asDiagonal() * V.transpose();

  Mat4 T = Mat4::Identity();
  T.topLeftCorner<3, 3>() = R;
  T.topRightCorner<3, 1>() = gBar - R * eBar;
  return T;
}

void check_same_length(const PoseList& gt, const PoseList& est) {
  if (gt.size() != est.size()) {
    throw std::invalid_argument("trajectory metrics: gt has " +
                                std::to_string(gt.size()) +
                                " poses, estimate has " +
                                std::to_string(est.size()));
  }
}

}  // namespace

double rotation_angle_deg(const Mat3& R) {
  // atan2 form stays accurate near 0 and 180 deg, unlike acos((tr - 1) / 2).
  const Vec3 axis(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
  const double s = 0.5 * axis.norm();
  const double c = 0.5 * (R.trace() - 1.0);
  return std::atan2(s, c) * kRadToDeg;
}

PoseError pose_error(const Mat4& gt, const Mat4& est) {
  const Mat4 E = rigid_inverse(gt) * est;
  PoseError e;
  e.trans = E.topRightCorner<3, 1>().norm();
  e.rotDeg = rotation_angle_deg(E.topLeftCorner<3, 3>());
  return e;
}

ErrorStats summarize(const std::vector<PoseError>& errors) {
  ErrorStats s;
  s.count = errors.size();
  if (errors.empty()) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    s.meanTrans = s.meanRotDeg = s.rmseTrans = s.rmseRotDeg = nan;
    return s;
  }
  double st = 0.0, sr = 0.0, st2 = 0.0, sr2 = 0.0;
  for (const PoseError& e : errors) {
    st += e.trans;
    sr += e.rotDeg;
    st2 += e.trans * e.trans;
    sr2 += e.rotDeg * e.rotDeg;
  }
  const double n = static_cast<double>(errors.size());
  s.meanTrans = st / n;
  s.meanRotDeg = sr / n;
  s.rmseTrans = std::sqrt(st2 / n);
  s.rmseRotDeg = std::sqrt(sr2 / n);
  return s;
}

Mat4 align_trajectory_se3(const PoseList& gt, const PoseList& est) {
  check_same_length(gt, est);
  if (gt.empty()) {
    return Mat4::Identity();
  }
  Vec3 gBar = Vec3::Zero();
  Vec3 eBar = Vec3::Zero();
  for (std::size_t i = 0; i < gt.size(); ++i) {
    gBar += gt[i].topRightCorner<3, 1>();
    eBar += est[i].topRightCorner<3, 1>();
  }
  const double n = static_cast<double>(gt.size());
  gBar /= n;
  eBar /= n;

  Mat3 S = Mat3::Zero();
  for (std::size_t i = 0; i < gt.size(); ++i) {
    S += (gt[i].topRightCorner<3, 1>() - gBar) *
         (est[i].topRightCorner<3, 1>() - eBar).transpose();
  }
  return rigid_fit(S, gBar, eBar);
}

std::vector<PoseError> ate_series(const PoseList& gt, const PoseList& est,
                                  bool align) {
  check_same_length(gt, est);
  const Mat4 T = align ? align_trajectory_se3(gt, est) : Mat4::Identity();
  std::vector<PoseError> out(gt.size());
  for (std::size_t i = 0; i < gt.size(); ++i) {
    out[i] = pose_error(gt[i], T * est[i]);
  }
  return out;
}

std::vector<PoseError> rpe_series(const PoseList& gt, const PoseList& est,
                                  std::size_t delta) {
  check_same_length(gt, est);
  if (delta == 0) {
    throw std::invalid_argument("rpe_series: delta must be >= 1");
  }
  std::vector<PoseError> out;
  if (gt.size() <= delta) {
    return out;
  }
  out.reserve(gt.size() - delta);
  for (std::size_t i = 0; i + delta < gt.size(); ++i) {
    const std::size_t j = i + delta;
    out.push_back(pose_error(rigid_inverse(gt[i]) * gt[j],
                             rigid_inverse(est[i]) * est[j]));
  }
  return out;
}

TrajectoryMetrics evaluate_trajectory(const PoseList& gt, const PoseList& est,
                                      std::size_t rpeDelta) {
  TrajectoryMetrics m;
  m.ateRaw = calculate_ate(gt, est, false);
  m.ateAligned = calculate_ate(gt, est, true);
  m.rpe = calculate_rpe(gt, est, rpeDelta);
  return m;
}

// ---------------------------------------------------------------------------
// TrajectoryEvaluator
// ---------------------------------------------------------------------------

TrajectoryEvaluator::TrajectoryEvaluator(std::size_t rpeDelta)
    : delta_(rpeDelta) {
  if (delta_ == 0) {
    throw std::invalid_argument("TrajectoryEvaluator: delta must be >= 1");
  }
}

void TrajectoryEvaluator::accumulate(std::size_t k, double sign) {
  const Vec3 g = gt_[k].topRightCorner<3, 1>();
  const Vec3 e = est_[k].topRightCorner<3, 1>();
  sumGt_ += sign * g;
  sumEst_ += sign * e;
  sumGtEst_ += sign * (g * e.transpose());
}

void TrajectoryEvaluator::refreshRpe(std::size_t k) {
  if (!hasRpe(k)) {
    return;
  }
  const std::size_t i = k - delta_;
  rpe_[k] = pose_error(rigid_inverse(gt_[i]) * gt_[k],
                       rigid_inverse(est_[i]) * est_[k]);
}

void TrajectoryEvaluator::push(const Mat4& gt, const Mat4& est) {
  gt_.push_back(gt);
  est_.push_back(est);
  const std::size_t k = gt_.size() - 1;
  ateRaw_.push_back(pose_error(gt, est));
  rpe_.emplace_back();
  refreshRpe(k);
  accumulate(k, +1.0);
}

void TrajectoryEvaluator::update(std::size_t k, const Mat4& est) {
  if (k >= size()) {
    throw std::out_of_range("TrajectoryEvaluator::update: frame " +
                            std::to_string(k) + " not pushed yet");
  }
  accumulate(k, -1.0);
  est_[k] = est;
  accumulate(k, +1.0);
  ateRaw_[k] = pose_error(gt_[k], est);
  refreshRpe(k);
  refreshRpe(k + delta_);
}

Mat4 TrajectoryEvaluator::alignment() const {
  if (gt_.empty()) {
    return Mat4::Identity();
  }
  const double n = static_cast<double>(size());
  const Vec3 gBar = sumGt_ / n;
  const Vec3 eBar = sumEst_ / n;
  // sum (g - gBar)(e - eBar)' = sum g e' - n gBar eBar'
  const Mat3 S = sumGtEst_ - n * gBar * eBar.transpose();
  return rigid_fit(S, gBar, eBar);
}

PoseError TrajectoryEvaluator::latestAlignedError() const {
  if (gt_.empty()) {
    return {};
  }
  return pose_error(gt_.back(), alignment() * est_.back());
}

std::vector<PoseError> TrajectoryEvaluator::ateAligned() const {
  const Mat4 T = alignment();
  std::vector<PoseError> out(size());
  for (std::size_t k = 0; k < size(); ++k) {
    out[k] = pose_error(gt_[k], T * est_[k]);
  }
  return out;
}

TrajectoryMetrics TrajectoryEvaluator::summary() const {
  TrajectoryMetrics m;
  m.ateRaw = summarize(ateRaw_);
  m.ateAligned = summarize(ateAligned());
  if (size() > delta_) {
    m.rpe = summarize(
        std::vector<PoseError>(rpe_.begin() + static_cast<std::ptrdiff_t>(delta_),
                               rpe_.end()));
  } else {
    m.rpe = summarize({});
  }
  return m;
}

}  // namespace eval
}  // namespace bepnp