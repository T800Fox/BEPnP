#include <cmath>
#include <random>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "bepnp/ba/EpipolarBundleAdjustment.hpp"
#include "bepnp/eval/trajectory_metrics.hpp"

namespace {

using namespace bepnp;

Mat4 makePose(double yaw, const Vec3& t) {
  Mat4 T = Mat4::Identity();
  T.topLeftCorner<3, 3>() =
      Eigen::AngleAxisd(yaw, Vec3::UnitY()).toRotationMatrix();
  T.topRightCorner<3, 1>() = t;
  return T;
}

/// KF1 at the origin, `numFrames` regular frames driving forward, then KF2.
/// Every landmark is seen by every view; observations get pixel noise.
struct Segment {
  Calibration calib = kitti_calibration(4, KittiCamera::Gray);
  StereoFrame kf1, kf2;
  std::vector<Frame> frames;
  PoseList truth;  // frames..., KF2; relative to KF1

  Segment(int numFrames, double pixelNoise, unsigned seed = 7) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> ux(-12.0, 12.0), uy(-2.0, 2.0),
        uz(8.0, 50.0);
    std::normal_distribution<double> noise(0.0, pixelNoise);

    for (int k = 1; k <= numFrames + 1; ++k) {
      truth.push_back(makePose(0.004 * k, Vec3(0.02 * k, 0.0, 0.9 * k)));
    }

    const int n = 150;
    std::vector<Vec3> P;
    std::vector<LandmarkId> ids;
    for (int i = 0; i < n; ++i) {
      P.emplace_back(ux(rng), uy(rng), uz(rng));
      ids.push_back(1000 + i);
    }

    auto project = [&](const Mat4& T_kf1_c, const Vec3& X, const Vec3& offset) {
      const Vec3 Pc = T_kf1_c.topLeftCorner<3, 3>().transpose() *
                          (X - T_kf1_c.topRightCorner<3, 1>()) - offset;
      return Vec2(calib.fx * Pc.x() / Pc.z() + calib.cx + noise(rng),
                  calib.fy * Pc.y() / Pc.z() + calib.cy + noise(rng));
    };
    auto stereo = [&](const Mat4& T, int frameId) {
      StereoFrame s;
      s.frameId = frameId;
      s.leftPts.resize(2, n);
      s.rightPts.resize(2, n);
      for (int i = 0; i < n; ++i) {
        s.leftPts.col(i) = project(T, P[static_cast<std::size_t>(i)], Vec3::Zero());
        s.rightPts.col(i) = project(T, P[static_cast<std::size_t>(i)], calib.t_l1_r1);
      }
      s.pointIds = ids;
      return s;
    };

    kf1 = stereo(Mat4::Identity(), 0);
    kf2 = stereo(truth.back(), numFrames + 1);
    for (int k = 0; k < numFrames; ++k) {
      Frame f;
      f.frameId = k + 1;
      f.imagePts.resize(2, n);
      for (int i = 0; i < n; ++i) {
        f.imagePts.col(i) = project(truth[static_cast<std::size_t>(k)],
                                    P[static_cast<std::size_t>(i)], Vec3::Zero());
      }
      f.pointIds = ids;
      f.outliers.assign(static_cast<std::size_t>(n), 0);
      frames.push_back(f);
    }
  }

  std::vector<const Frame*> framePtrs() const {
    std::vector<const Frame*> out;
    for (const Frame& f : frames) out.push_back(&f);
    return out;
  }
};

double meanTranslationError(const PoseList& a, const PoseList& b) {
  double s = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    s += eval::pose_error(a[i], b[i]).trans;
  }
  return s / static_cast<double>(a.size());
}

TEST(EpipolarBA, TruthIsAFixedPointWithoutNoise) {
  const Segment seg(4, 0.0);
  const EpipolarBundleAdjustment ba(seg.calib);
  const EpipolarBAResult r = ba.refine(seg.kf1, seg.kf2, seg.framePtrs(), seg.truth);

  EXPECT_LT(r.initialCost, 1e-12);
  EXPECT_LT(meanTranslationError(r.poses, seg.truth), 1e-9);
  // 4 frames: 1.1 -> 2*4 blocks, 1.2 -> 4, 2 -> 6, 3 -> 2*4 = 26 blocks of 150.
  EXPECT_EQ(r.numResiduals, 26u * 150u);
  EXPECT_EQ(r.numParameters, 6u * 5u + 3u);
}

PoseList perturb(const PoseList& truth, unsigned seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> n(0.0, 1.0);
  PoseList out = truth;
  for (Mat4& T : out) {
    // Small enough that most residuals start inside the truncation band
    // (delta = 0.3e-3 in normalised units, about 0.2 px).
    T = T * makePose(1e-4 * n(rng),
                     Vec3(0.004 * n(rng), 0.002 * n(rng), 0.004 * n(rng)));
  }
  return out;
}

TEST(EpipolarBA, ConvergesToTruthFromPerturbedPoses) {
  const Segment seg(4, 0.0);
  const PoseList init = perturb(seg.truth, 11);
  const EpipolarBundleAdjustment ba(seg.calib);
  const EpipolarBAResult r = ba.refine(seg.kf1, seg.kf2, seg.framePtrs(), init);

  EXPECT_GT(meanTranslationError(init, seg.truth), 1e-3);
  EXPECT_LT(meanTranslationError(r.poses, seg.truth), 1e-5);
  EXPECT_LT(r.finalCost, 1e-6 * r.initialCost);
  EXPECT_TRUE(r.R_l1_r1.isApprox(Mat3::Identity(), 1e-6));
}

TEST(EpipolarBA, ReducesErrorWithNoisyObservations) {
  const Segment seg(4, 0.05);
  const PoseList init = perturb(seg.truth, 11);
  const EpipolarBundleAdjustment ba(seg.calib);
  const EpipolarBAResult r = ba.refine(seg.kf1, seg.kf2, seg.framePtrs(), init);

  // With 0.05 px noise the epipolar-only constraints leave a few mm of
  // ambiguity, so only require a clear improvement.
  EXPECT_LT(r.finalCost, 0.5 * r.initialCost);
  EXPECT_LT(meanTranslationError(r.poses, seg.truth),
            0.8 * meanTranslationError(init, seg.truth));
}

TEST(EpipolarBA, RejectsRefinementBeyondThreshold) {
  const Segment seg(4, 0.0);
  const PoseList init = perturb(seg.truth, 11);

  // Default 2 m threshold: a few-mm correction is accepted.
  const EpipolarBAResult ok =
      EpipolarBundleAdjustment(seg.calib).refine(seg.kf1, seg.kf2, seg.framePtrs(), init);
  EXPECT_TRUE(ok.accepted);
  EXPECT_GT(ok.maxTranslationChange, 0.0);

  // A threshold below the needed correction rejects it and returns the
  // initial poses untouched.
  EpipolarBAOptions tight;
  tight.maxTranslationChange = 1e-4;
  const EpipolarBAResult rej =
      EpipolarBundleAdjustment(seg.calib, tight)
          .refine(seg.kf1, seg.kf2, seg.framePtrs(), init);
  EXPECT_FALSE(rej.accepted);
  EXPECT_DOUBLE_EQ(rej.maxTranslationChange, ok.maxTranslationChange);
  for (std::size_t i = 0; i < init.size(); ++i) {
    EXPECT_TRUE(rej.poses[i].isApprox(init[i]));
  }

  // <= 0 disables the check (MATLAB behaviour).
  EpipolarBAOptions off;
  off.maxTranslationChange = 0.0;
  EXPECT_TRUE(EpipolarBundleAdjustment(seg.calib, off)
                  .refine(seg.kf1, seg.kf2, seg.framePtrs(), init)
                  .accepted);
}

TEST(EpipolarBA, AdjacentKeyframesUseOnlyStereoConstraints) {
  const Segment seg(0, 0.0);
  const EpipolarBundleAdjustment ba(seg.calib);
  const EpipolarBAResult r = ba.refine(seg.kf1, seg.kf2, {}, seg.truth);
  EXPECT_EQ(r.numResiduals, 4u * 150u);
  EXPECT_EQ(r.poses.size(), 1u);
}

TEST(EpipolarBA, RejectsPoseCountMismatch) {
  const Segment seg(2, 0.0);
  const EpipolarBundleAdjustment ba(seg.calib);
  EXPECT_THROW(ba.refine(seg.kf1, seg.kf2, seg.framePtrs(), PoseList(2)),
               std::invalid_argument);
}

}  // namespace