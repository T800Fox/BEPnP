#include <algorithm>
#include <cmath>
#include <cstddef>
#include <random>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <opengv/absolute_pose/methods.hpp>

#include "bepnp/core/bearings.hpp"
#include "bepnp/core/types.hpp"
#include "bepnp/uncertainty_gv/BiasElimAbsolutePoseProblem.hpp"
#include "bepnp/uncertainty_gv/NoisyStereoTriangulation.hpp"
#include "bepnp/uncertainty_gv/adapters/BiasElimAbsoluteAdapter.hpp"

namespace {

using bepnp::BiasElimAbsoluteAdapter;
using bepnp::BiasElimAbsolutePoseProblem;
using bepnp::BiasElimPoseResult;
using bepnp::Mat3;
using bepnp::Vec3;
using bepnp::covariances_t;

double rotationErrorDeg(const Mat3& A, const Mat3& B) {
  const double c = std::clamp(((A.transpose() * B).trace() - 1.0) / 2.0, -1.0, 1.0);
  return std::acos(c) * 180.0 / M_PI;
}

/// Synthetic scene: points in KF-L, CF-L related by P_c = R_cw P_w + t_cw.
struct Scene {
  Mat3 R_cw = (Eigen::AngleAxisd(0.03, Vec3::UnitY()) *
               Eigen::AngleAxisd(-0.02, Vec3::UnitX()))
                  .toRotationMatrix();
  Vec3 t_cw = Vec3(0.05, -0.02, -0.9);

  opengv::points_t points;          // true points, KF-L
  opengv::bearingVectors_t bearings;  // exact CF-L bearings
  covariances_t covariances;

  explicit Scene(std::size_t n, unsigned seed = 1) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> ux(-8.0, 8.0);
    std::uniform_real_distribution<double> uy(-2.0, 2.0);
    std::uniform_real_distribution<double> uz(5.0, 40.0);
    for (std::size_t i = 0; i < n; ++i) {
      const Vec3 P(ux(rng), uy(rng), uz(rng));
      points.push_back(P);
      bearings.push_back((R_cw * P + t_cw).normalized());
      covariances.push_back(Mat3::Zero());
    }
  }
};

// ---------------------------------------------------------------------------
// Parity with EIV_PnP2.m: inputs and outputs generated once with Octave.
// ---------------------------------------------------------------------------
namespace ref {
#include "data/eiv_pnp2_reference.inc"
}  // namespace ref

TEST(BiasElimPnP, MatchesMatlabEIV_PnP2) {
  constexpr int n = 10;
  opengv::points_t points;
  opengv::bearingVectors_t bearings;
  covariances_t covs;
  for (int i = 0; i < n; ++i) {
    points.emplace_back(ref::kP[0][i], ref::kP[1][i], ref::kP[2][i]);
    bearings.push_back(Vec3(ref::kZ[0][i], ref::kZ[1][i], 1.0).normalized());
    Mat3 S;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        S(r, c) = ref::kCov[r][3 * i + c];
      }
    }
    covs.push_back(S);
  }

  const BiasElimAbsoluteAdapter adapter(bearings, points, covs);
  const BiasElimPoseResult res = BiasElimAbsolutePoseProblem(adapter).solve();

  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      EXPECT_NEAR(res.R_cw(r, c), ref::kR[3 * r + c], 1e-9) << r << "," << c;
    }
    EXPECT_NEAR(res.t_cw(r), ref::kT[r], 1e-9) << r;
  }
  EXPECT_NEAR(res.biasRatioPercent, ref::kRatio, 1e-9 * std::abs(ref::kRatio));
  EXPECT_EQ(res.numCorrespondences, static_cast<std::size_t>(n));
}

// ---------------------------------------------------------------------------
// Geometry and conventions
// ---------------------------------------------------------------------------
TEST(BiasElimPnP, RecoversExactPoseWithoutNoise) {
  const Scene s(50);
  const BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
  const BiasElimPoseResult res = BiasElimAbsolutePoseProblem(adapter).solve();

  EXPECT_LT(rotationErrorDeg(res.R_cw, s.R_cw), 1e-7);
  EXPECT_LT((res.t_cw - s.t_cw).norm(), 1e-9);
  EXPECT_DOUBLE_EQ(res.biasRatioPercent, 0.0);
}

TEST(BiasElimPnP, WorldAndCameraPosesAreInverses) {
  const Scene s(50);
  const BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
  const BiasElimPoseResult res = BiasElimAbsolutePoseProblem(adapter).solve();

  EXPECT_TRUE(res.R_wc.isApprox(res.R_cw.transpose(), 1e-12));
  EXPECT_TRUE(res.t_wc.isApprox(-res.R_cw.transpose() * res.t_cw, 1e-12));

  // A point in KF-L -> CF-L -> KF-L comes back unchanged.
  const Vec3 Pw(1.0, -0.5, 12.0);
  const Vec3 Pc = res.R_cw * Pw + res.t_cw;
  EXPECT_TRUE((res.R_wc * Pc + res.t_wc).isApprox(Pw, 1e-12));

  const opengv::transformation_t T = res.transformation();
  EXPECT_TRUE(T.leftCols<3>().isApprox(res.R_wc));
  EXPECT_TRUE(T.col(3).isApprox(res.t_wc));
}

TEST(BiasElimPnP, TransformationMatchesOpenGVConvention) {
  // OpenGV's own solver on the same adapter must agree with ours: proves
  // R_wc / t_wc are in OpenGV's absolute-pose convention.
  const Scene s(50);
  const BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
  const opengv::transformation_t ours =
      BiasElimAbsolutePoseProblem(adapter).solve().transformation();
  const opengv::transformation_t epnp = opengv::absolute_pose::epnp(adapter);

  EXPECT_TRUE(ours.isApprox(epnp, 1e-6)) << "ours:\n" << ours << "\nepnp:\n" << epnp;
}

TEST(BiasElimPnP, IndicesSelectSubset) {
  Scene s(40);
  // Append gross outliers; solving on the clean indices must ignore them.
  std::vector<int> clean(s.points.size());
  for (std::size_t i = 0; i < clean.size(); ++i) {
    clean[i] = static_cast<int>(i);
  }
  for (int k = 0; k < 10; ++k) {
    s.points.emplace_back(0.3 * k - 1.0, 0.1 * k, 10.0 + k);
    s.bearings.push_back(Vec3(0.2 - 0.05 * k, -0.1, 1.0).normalized());
    s.covariances.push_back(Mat3::Zero());
  }

  const BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
  const BiasElimAbsolutePoseProblem problem(adapter);

  const BiasElimPoseResult subset = problem.solve(clean);
  EXPECT_LT((subset.t_cw - s.t_cw).norm(), 1e-9);
  EXPECT_EQ(subset.numCorrespondences, clean.size());

  const BiasElimPoseResult all = problem.solve();
  EXPECT_GT((all.t_cw - s.t_cw).norm(), 1e-3);
}

// ---------------------------------------------------------------------------
// The point of the method: removing the bias caused by noisy 3D points.
//
// Run with uniform weights (exponent 0). With the MATLAB default
// w = 1 / z^1.5 the weights are computed from the same noisy depths, which
// correlates them with the noise; delta_ATA does not model that, so a residual
// t_z bias remains (about -0.06 m here at 1 px). That is inherited behaviour,
// not a porting error: MatchesMatlabEIV_PnP2 covers parity.
// ---------------------------------------------------------------------------
TEST(BiasElimPnP, BiasCorrectionRemovesTranslationBias) {
  const Scene s(300, /*seed=*/3);

  // Stereo-like uncertainty: depth error grows with z^2.
  constexpr double f = 707.0, b = 0.537, sigmaPx = 1.0;
  covariances_t covs;
  for (const Vec3& P : s.points) {
    const double sz = P.z() * P.z() / (f * b) * sigmaPx;
    const double sxy = P.z() / f * sigmaPx;
    covs.push_back(Vec3(sxy * sxy, sxy * sxy, sz * sz).asDiagonal());
  }
  const covariances_t zeroCovs(covs.size(), Mat3::Zero());

  bepnp::BiasElimOptions uniform;
  uniform.depthWeightExponent = 0.0;

  std::mt19937 rng(11);
  std::normal_distribution<double> N(0.0, 1.0);
  Vec3 meanEiv = Vec3::Zero();
  Vec3 meanPlain = Vec3::Zero();
  constexpr int kTrials = 300;
  for (int trial = 0; trial < kTrials; ++trial) {
    opengv::points_t noisy;
    for (std::size_t i = 0; i < s.points.size(); ++i) {
      const Vec3 e(N(rng), N(rng), N(rng));
      noisy.push_back(s.points[i] +
                      covs[i].diagonal().cwiseSqrt().cwiseProduct(e));
    }
    const BiasElimAbsoluteAdapter eiv(s.bearings, noisy, covs);
    const BiasElimAbsoluteAdapter plain(s.bearings, noisy, zeroCovs);
    meanEiv += BiasElimAbsolutePoseProblem(eiv, uniform).solve().t_cw;
    meanPlain += BiasElimAbsolutePoseProblem(plain, uniform).solve().t_cw;
  }
  meanEiv /= kTrials;
  meanPlain /= kTrials;

  const double biasEiv = (meanEiv - s.t_cw).norm();
  const double biasPlain = (meanPlain - s.t_cw).norm();
  EXPECT_LT(biasEiv, 0.25 * biasPlain)
      << "EIV bias " << biasEiv << " vs uncorrected " << biasPlain;
}

// ---------------------------------------------------------------------------
// Input validation
// ---------------------------------------------------------------------------
TEST(BiasElimPnP, AdapterRejectsSizeMismatch) {
  const Scene s(10);
  const covariances_t shortCovs(5, Mat3::Zero());
  EXPECT_THROW(BiasElimAbsoluteAdapter(s.bearings, s.points, shortCovs),
               std::invalid_argument);
}

TEST(BiasElimPnP, AdapterReturnsCovariance) {
  Scene s(10);
  s.covariances[3] = 2.0 * Mat3::Identity();
  const BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
  EXPECT_TRUE(adapter.getCovariance(3).isApprox(2.0 * Mat3::Identity()));
  EXPECT_DOUBLE_EQ(adapter.getWeight(3), 1.0);
  EXPECT_EQ(adapter.getNumberCorrespondences(), 10u);
}

TEST(BiasElimPnP, RejectsTooFewOrBadIndices) {
  const Scene s(10);
  const BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
  const BiasElimAbsolutePoseProblem problem(adapter);
  EXPECT_THROW(problem.solve({0, 1, 2, 3, 4}), std::invalid_argument);
  EXPECT_THROW(problem.solve({0, 1, 2, 3, 4, 10}), std::invalid_argument);
  EXPECT_THROW(problem.solve({0, 1, 2, 3, 4, -1}), std::invalid_argument);
}

TEST(BiasElimPnP, RejectsPointBehindKeyframe) {
  Scene s(10);
  s.points[2].z() = -1.0;
  const BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
  EXPECT_THROW(BiasElimAbsolutePoseProblem(adapter).solve(), std::domain_error);
}

TEST(BiasElimPnP, SplitPointsAndCovariancesKeepsOrder) {
  std::vector<bepnp::triangulation::PointWithCovariance> pts(3);
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const double d = static_cast<double>(i);
    pts[i].point = Vec3(d, 2.0 * d, 10.0 + d);
    pts[i].covariance = (d + 1.0) * Mat3::Identity();
  }
  const auto split = bepnp::triangulation::splitPointsAndCovariances(pts);
  ASSERT_EQ(split.size(), 3u);
  for (std::size_t i = 0; i < pts.size(); ++i) {
    EXPECT_TRUE(split.points[i].isApprox(pts[i].point));
    EXPECT_TRUE(split.covariances[i].isApprox(pts[i].covariance));
  }
}

}  // namespace