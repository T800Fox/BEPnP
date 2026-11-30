#include <cmath>
#include <random>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "bepnp/eval/trajectory_metrics.hpp"

namespace {

using bepnp::Mat3;
using bepnp::Mat4;
using bepnp::PoseList;
using bepnp::Vec3;
namespace ev = bepnp::eval;

Mat4 makePose(const Vec3& rpy, const Vec3& t) {
  Mat4 T = Mat4::Identity();
  T.topLeftCorner<3, 3>() = (Eigen::AngleAxisd(rpy.z(), Vec3::UnitZ()) *
                             Eigen::AngleAxisd(rpy.y(), Vec3::UnitY()) *
                             Eigen::AngleAxisd(rpy.x(), Vec3::UnitX()))
                                .toRotationMatrix();
  T.topRightCorner<3, 1>() = t;
  return T;
}

/// A curving drive, KITTI-like (z forward, slight turning).
PoseList groundTruth(std::size_t n) {
  PoseList gt;
  for (std::size_t i = 0; i < n; ++i) {
    const double s = static_cast<double>(i);
    gt.push_back(makePose(Vec3(0.0, 0.01 * s, 0.0),
                          Vec3(5.0 * std::sin(0.02 * s), 0.1 * std::sin(0.1 * s),
                               1.2 * s)));
  }
  return gt;
}

/// Noisy, drifting estimate of `gt`.
PoseList noisyEstimate(const PoseList& gt, unsigned seed = 3) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> n(0.0, 1.0);
  PoseList est;
  for (std::size_t i = 0; i < gt.size(); ++i) {
    const double s = static_cast<double>(i);
    const Mat4 drift = makePose(Vec3(0.0, 0.0005 * s, 0.0),
                                Vec3(0.01 * s, 0.0, 0.005 * s));
    const Mat4 noise = makePose(Vec3(0.002 * n(rng), 0.002 * n(rng), 0.002 * n(rng)),
                                Vec3(0.05 * n(rng), 0.05 * n(rng), 0.05 * n(rng)));
    est.push_back(drift * gt[i] * noise);
  }
  return est;
}

TEST(TrajectoryMetrics, PoseErrorOfKnownOffset) {
  const Mat4 gt = makePose(Vec3(0.1, -0.2, 0.3), Vec3(1, 2, 3));
  const Mat4 delta = makePose(Vec3(0.0, 0.0, 0.25), Vec3(0.3, 0.0, -0.4));
  const ev::PoseError e = ev::pose_error(gt, gt * delta);
  EXPECT_NEAR(e.trans, 0.5, 1e-12);
  EXPECT_NEAR(e.rotDeg, 0.25 * 180.0 / M_PI, 1e-10);
}

TEST(TrajectoryMetrics, RotationAngleNearZeroAndPi) {
  EXPECT_NEAR(ev::rotation_angle_deg(Mat3::Identity()), 0.0, 1e-15);
  const Mat3 small = Eigen::AngleAxisd(1e-9, Vec3::UnitX()).toRotationMatrix();
  EXPECT_NEAR(ev::rotation_angle_deg(small), 1e-9 * 180.0 / M_PI, 1e-18);
  const Mat3 half = Eigen::AngleAxisd(M_PI, Vec3(1, 1, 0).normalized()).toRotationMatrix();
  EXPECT_NEAR(ev::rotation_angle_deg(half), 180.0, 1e-6);
}

TEST(TrajectoryMetrics, IdenticalTrajectoriesHaveZeroError) {
  const PoseList gt = groundTruth(50);
  const ev::TrajectoryMetrics m = ev::evaluate_trajectory(gt, gt);
  EXPECT_NEAR(m.ateRaw.rmseTrans, 0.0, 1e-12);
  EXPECT_NEAR(m.ateAligned.rmseTrans, 0.0, 1e-9);
  EXPECT_NEAR(m.rpe.rmseTrans, 0.0, 1e-12);
  EXPECT_EQ(m.rpe.count, 49u);
}

TEST(TrajectoryMetrics, AlignmentUndoesARigidOffset) {
  const PoseList gt = groundTruth(80);
  const Mat4 offset = makePose(Vec3(0.02, -0.4, 0.1), Vec3(3.0, -1.0, 7.0));
  PoseList est;
  for (const Mat4& T : gt) {
    est.push_back(offset * T);
  }
  const Mat4 A = ev::align_trajectory_se3(gt, est);
  EXPECT_TRUE((A * offset).isApprox(Mat4::Identity(), 1e-9));

  EXPECT_GT(ev::calculate_ate(gt, est, false).rmseTrans, 1.0);
  EXPECT_NEAR(ev::calculate_ate(gt, est, true).rmseTrans, 0.0, 1e-8);
  EXPECT_NEAR(ev::calculate_ate(gt, est, true).rmseRotDeg, 0.0, 1e-6);
  // RPE is invariant to a global rigid offset.
  EXPECT_NEAR(ev::calculate_rpe(gt, est).rmseTrans, 0.0, 1e-9);
}

TEST(TrajectoryMetrics, RmseAndMeanOfKnownSeries) {
  std::vector<ev::PoseError> e = {{3.0, 1.0}, {4.0, 2.0}};
  const ev::ErrorStats s = ev::summarize(e);
  EXPECT_DOUBLE_EQ(s.meanTrans, 3.5);
  EXPECT_DOUBLE_EQ(s.rmseTrans, std::sqrt(12.5));
  EXPECT_DOUBLE_EQ(s.meanRotDeg, 1.5);
  EXPECT_DOUBLE_EQ(s.rmseRotDeg, std::sqrt(2.5));
}

TEST(TrajectoryEvaluator, MatchesBatchAtEveryPrefix) {
  const PoseList gt = groundTruth(120);
  const PoseList est = noisyEstimate(gt);

  ev::TrajectoryEvaluator live;
  for (std::size_t k = 0; k < gt.size(); ++k) {
    live.push(gt[k], est[k]);

    const PoseList g(gt.begin(), gt.begin() + static_cast<long>(k + 1));
    const PoseList e(est.begin(), est.begin() + static_cast<long>(k + 1));

    // Raw ATE of the newest frame.
    EXPECT_NEAR(live.ateRaw()[k].trans, ev::pose_error(gt[k], est[k]).trans, 1e-12);
    // Aligned ATE of the newest frame = last element of the batch series.
    if (k >= 2) {
      const auto batch = ev::ate_series(g, e, true);
      EXPECT_NEAR(live.latestAlignedError().trans, batch.back().trans, 1e-7) << k;
      EXPECT_NEAR(live.latestAlignedError().rotDeg, batch.back().rotDeg, 1e-6) << k;
    }
    // RPE ending at the newest frame.
    if (k >= 1) {
      EXPECT_NEAR(live.rpe()[k].trans, ev::rpe_series(g, e).back().trans, 1e-12);
    }
  }

  const ev::TrajectoryMetrics a = live.summary();
  const ev::TrajectoryMetrics b = ev::evaluate_trajectory(gt, est);
  EXPECT_NEAR(a.ateRaw.rmseTrans, b.ateRaw.rmseTrans, 1e-12);
  EXPECT_NEAR(a.ateRaw.rmseRotDeg, b.ateRaw.rmseRotDeg, 1e-12);
  EXPECT_NEAR(a.ateAligned.rmseTrans, b.ateAligned.rmseTrans, 1e-7);
  EXPECT_NEAR(a.ateAligned.rmseRotDeg, b.ateAligned.rmseRotDeg, 1e-6);
  EXPECT_NEAR(a.rpe.rmseTrans, b.rpe.rmseTrans, 1e-12);
  EXPECT_NEAR(a.rpe.rmseRotDeg, b.rpe.rmseRotDeg, 1e-12);
  EXPECT_EQ(a.rpe.count, b.rpe.count);
}

TEST(TrajectoryEvaluator, UpdateMatchesBatchOnTheEditedTrajectory) {
  const PoseList gt = groundTruth(60);
  PoseList est = noisyEstimate(gt);

  ev::TrajectoryEvaluator live;
  for (std::size_t k = 0; k < gt.size(); ++k) {
    live.push(gt[k], est[k]);
  }
  // Replace a segment, as bundle adjustment does.
  for (std::size_t k = 20; k < 30; ++k) {
    est[k] = gt[k] * makePose(Vec3(0.001, 0, 0), Vec3(0.01, 0, 0));
    live.update(k, est[k]);
  }

  const ev::TrajectoryMetrics a = live.summary();
  const ev::TrajectoryMetrics b = ev::evaluate_trajectory(gt, est);
  EXPECT_NEAR(a.ateRaw.rmseTrans, b.ateRaw.rmseTrans, 1e-12);
  EXPECT_NEAR(a.ateAligned.rmseTrans, b.ateAligned.rmseTrans, 1e-7);
  EXPECT_NEAR(a.rpe.rmseTrans, b.rpe.rmseTrans, 1e-12);
  EXPECT_NEAR(a.rpe.rmseRotDeg, b.rpe.rmseRotDeg, 1e-12);
}

}  // namespace