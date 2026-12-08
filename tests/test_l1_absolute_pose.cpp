#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <random>
#include <set>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include <opengv/absolute_pose/CentralAbsoluteAdapter.hpp>

#include "bepnp/core/types.hpp"
#include "bepnp/uncertainty_gv/L1AbsolutePose.hpp"
#include "bepnp/uncertainty_gv/adapters/BiasElimAbsoluteAdapter.hpp"

namespace {

using bepnp::Mat3;
using bepnp::Vec3;
using bepnp::absolute_pose::L1Options;
using bepnp::absolute_pose::L1Pnp;
using bepnp::absolute_pose::L1PnPResult;
using bepnp::absolute_pose::reprojectionErrors;
using bepnp::absolute_pose::trimByL1Fit;
using opengv::absolute_pose::CentralAbsoluteAdapter;

namespace ref {
#include "data/eiv_pnp2_reference.inc"
#include "data/l1_reference.inc"
}  // namespace ref

std::vector<int> iota(std::size_t n) {
  std::vector<int> v(n);
  for (std::size_t i = 0; i < n; ++i) v[i] = static_cast<int>(i);
  return v;
}

double rotationErrorDeg(const Mat3& A, const Mat3& B) {
  const double c = std::clamp(((A.transpose() * B).trace() - 1.0) / 2.0, -1.0, 1.0);
  return std::acos(c) * 180.0 / M_PI;
}

opengv::transformation_t toT(const Mat3& R_wc, const Vec3& t_wc) {
  opengv::transformation_t T;
  T.leftCols<3>() = R_wc;
  T.col(3) = t_wc;
  return T;
}

/// Points (KF-L) and bearings (CF-L) from row-major/point-major reference arrays.
struct Data {
  opengv::points_t points;
  opengv::bearingVectors_t bearings;
};

Data caseA() {
  Data d;
  for (int i = 0; i < 10; ++i) {
    d.points.emplace_back(ref::kP[0][i], ref::kP[1][i], ref::kP[2][i]);
    d.bearings.push_back(Vec3(ref::kZ[0][i], ref::kZ[1][i], 1.0).normalized());
  }
  return d;
}

Data caseB() {
  Data d;
  for (int i = 0; i < 80; ++i) {
    d.points.emplace_back(ref::kBP[3 * i], ref::kBP[3 * i + 1], ref::kBP[3 * i + 2]);
    d.bearings.push_back(Vec3(ref::kBZ[2 * i], ref::kBZ[2 * i + 1], 1.0).normalized());
  }
  return d;
}

void expectPoseNear(const L1PnPResult& r, const double* Rref, const double* tref,
                    double tolR, double tolT) {
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      EXPECT_NEAR(r.R_cw(i, j), Rref[3 * i + j], tolR) << i << "," << j;
    }
    EXPECT_NEAR(r.t_cw(i), tref[i], tolT) << i;
  }
}

/// Exact synthetic scene, KF-L -> CF-L.
struct Scene {
  Mat3 R_cw = (Eigen::AngleAxisd(0.03, Vec3::UnitY()) *
               Eigen::AngleAxisd(-0.01, Vec3::UnitX())).toRotationMatrix();
  Vec3 t_cw = Vec3(0.05, -0.02, -0.9);
  opengv::points_t points;
  opengv::bearingVectors_t bearings;

  Scene(std::size_t n, double pixelNoise, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> ux(-8.0, 8.0), uy(-2.0, 2.0), uz(5.0, 40.0);
    std::normal_distribution<double> g(0.0, pixelNoise / 718.0);
    for (std::size_t i = 0; i < n; ++i) {
      const Vec3 P(ux(rng), uy(rng), uz(rng));
      const Vec3 X = R_cw * P + t_cw;
      const Vec3 z(X.x() / X.z() + g(rng), X.y() / X.z() + g(rng), 1.0);
      points.push_back(P);
      bearings.push_back(z.normalized());
    }
  }
};

// ---------------------------------------------------------------------------
// Parity with L1_norm_PnP (Octave, glpk in place of linprog)
// ---------------------------------------------------------------------------
TEST(L1AbsolutePose, MatchesMatlabOnEivReferenceCase) {
  const Data d = caseA();
  const CentralAbsoluteAdapter adapter(d.bearings, d.points);
  const L1PnPResult r = L1Pnp(adapter, iota(10));

  EXPECT_TRUE(r.converged);
  EXPECT_NEAR(r.l1Cost, ref::kACost[0], 1e-9 * ref::kACost[0]);
  expectPoseNear(r, ref::kAR, ref::kAT, 1e-9, 1e-9);

  const std::vector<double> err = reprojectionErrors(adapter, toT(r.R_wc, r.t_wc), iota(10));
  for (int k = 0; k < 10; ++k) {
    const auto i = static_cast<std::size_t>(ref::kAOrder[k]);
    EXPECT_NEAR(err[i], ref::kAErr[k], 1e-9) << "rank " << k;
  }
}

TEST(L1AbsolutePose, MatchesMatlabWithOutliers) {
  const Data d = caseB();
  const CentralAbsoluteAdapter adapter(d.bearings, d.points);
  const L1PnPResult r = L1Pnp(adapter, iota(80));

  EXPECT_TRUE(r.converged);
  EXPECT_NEAR(r.l1Cost, ref::kBCost[0], 1e-9 * ref::kBCost[0]);
  expectPoseNear(r, ref::kBR, ref::kBT, 1e-9, 1e-9);

  // MATLAB drops the last ceil(0.1 * 80) = 8 of its ranking.
  std::set<int> matlabKept;
  for (int k = 0; k < 72; ++k) matlabKept.insert(static_cast<int>(ref::kBOrder[k]));
  const std::vector<int> kept = trimByL1Fit(adapter, 0.1);
  ASSERT_EQ(kept.size(), 72U);
  EXPECT_EQ(std::set<int>(kept.begin(), kept.end()), matlabKept);
  EXPECT_TRUE(std::is_sorted(kept.begin(), kept.end()));

  // The three planted outliers (phantom near point 4, random 16 and 41) are gone.
  for (const int bad : {4, 16, 41}) {
    EXPECT_EQ(std::count(kept.begin(), kept.end(), bad), 0) << bad;
  }
}

// ---------------------------------------------------------------------------
// Behaviour
// ---------------------------------------------------------------------------
TEST(L1AbsolutePose, RecoversExactPose) {
  const Scene s(50, 0.0, 1);
  const CentralAbsoluteAdapter adapter(s.bearings, s.points);
  const L1PnPResult r = L1Pnp(adapter, iota(50));
  EXPECT_LT(rotationErrorDeg(r.R_cw, s.R_cw), 1e-7);
  EXPECT_LT((r.t_cw - s.t_cw).norm(), 1e-8);
  EXPECT_TRUE((r.R_wc - r.R_cw.transpose()).isZero(1e-12));
  EXPECT_TRUE((r.t_wc + r.R_cw.transpose() * r.t_cw).isZero(1e-12));
}

TEST(L1AbsolutePose, RobustToOutliers) {
  Scene s(100, 0.5, 2);
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> u(-0.1, 0.1);
  for (std::size_t i = 0; i < 100; i += 10) {  // 10% gross outliers
    s.bearings[i] = Vec3(u(rng), u(rng), 1.0).normalized();
  }
  const CentralAbsoluteAdapter adapter(s.bearings, s.points);
  const L1PnPResult l1 = L1Pnp(adapter, iota(100));
  EXPECT_TRUE(l1.converged);
  EXPECT_LT((l1.t_cw - s.t_cw).norm(), 0.02);
  EXPECT_LT(rotationErrorDeg(l1.R_cw, s.R_cw), 0.3);  // algebraic, unweighted: only used to rank

  const std::vector<int> kept = trimByL1Fit(adapter, 0.1);
  ASSERT_EQ(kept.size(), 90U);
  for (std::size_t i = 0; i < 100; i += 10) {
    EXPECT_EQ(std::count(kept.begin(), kept.end(), static_cast<int>(i)), 0) << i;
  }
}

TEST(L1AbsolutePose, IrlsIterationsOnlyChangeTheStart) {
  // The vertex descent finishes at the exact optimum from any IRLS start,
  // including plain least squares (maxIterations = 0).
  const Data d = caseB();
  const CentralAbsoluteAdapter adapter(d.bearings, d.points);
  L1Options lsStart;
  lsStart.maxIterations = 0;
  const L1PnPResult a = L1Pnp(adapter, iota(80), lsStart);
  const L1PnPResult b = L1Pnp(adapter, iota(80));
  EXPECT_TRUE(a.converged);
  EXPECT_EQ(a.iterations, 0);
  EXPECT_NEAR(a.l1Cost, b.l1Cost, 1e-12);
  EXPECT_TRUE((a.R_cw - b.R_cw).isZero(1e-9));
  EXPECT_TRUE((a.t_cw - b.t_cw).isZero(1e-9));
}

TEST(L1AbsolutePose, ReprojectionErrorsMatchDefinition) {
  const Scene s(12, 0.0, 4);
  const CentralAbsoluteAdapter adapter(s.bearings, s.points);
  const opengv::transformation_t T_true =
      toT(s.R_cw.transpose(), -s.R_cw.transpose() * s.t_cw);

  for (const double e : reprojectionErrors(adapter, T_true, iota(12))) {
    EXPECT_LT(e, 1e-12);
  }

  // Shift CF-L sideways by 0.1 m: the error is |0.1 / depth| in x.
  opengv::transformation_t T = T_true;
  T.col(3) += s.R_cw.transpose() * Vec3(0.1, 0.0, 0.0);
  const std::vector<double> err = reprojectionErrors(adapter, T, std::vector<int>{3});
  const Vec3 X = s.R_cw * s.points[3] + s.t_cw;
  EXPECT_NEAR(err[0], 0.1 / X.z(), 1e-12);

  // A point behind the camera ranks last.
  opengv::points_t pts = s.points;
  pts[5] = Vec3(0.0, 0.0, -10.0);
  const CentralAbsoluteAdapter behind(s.bearings, pts);
  EXPECT_EQ(reprojectionErrors(behind, T_true, std::vector<int>{5})[0],
            std::numeric_limits<double>::infinity());
}

TEST(L1AbsolutePose, TrimRatioZeroKeepsEverything) {
  const Scene s(5, 0.0, 5);  // fewer points than the solver needs: no solve is made
  const CentralAbsoluteAdapter adapter(s.bearings, s.points);
  EXPECT_EQ(trimByL1Fit(adapter, 0.0), iota(5));
  EXPECT_THROW(trimByL1Fit(adapter, -0.1), std::invalid_argument);
  EXPECT_THROW(trimByL1Fit(adapter, 1.0), std::invalid_argument);
}

TEST(L1AbsolutePose, UsesTheDepthFilteredViewOfBiasElimAdapter) {
  Scene s(30, 0.0, 6);
  s.points[0] = Vec3(0.0, 0.0, 200.0);  // removed by the 0.5-100 m depth filter
  s.bearings[0] = Vec3(0.3, 0.3, 1.0).normalized();
  bepnp::covariances_t covs(30, Mat3::Identity() * 1e-4);
  bepnp::BiasElimAbsoluteAdapter adapter(s.bearings, s.points, covs);
  ASSERT_EQ(adapter.runDepthFilter(), 29U);

  const std::vector<int> kept = trimByL1Fit(adapter, 0.1);  // drops ceil(2.9) = 3
  EXPECT_EQ(kept.size(), 26U);
  EXPECT_LT(*std::max_element(kept.begin(), kept.end()), 29);

  const L1PnPResult r = L1Pnp(adapter, kept);
  EXPECT_LT((r.t_cw - s.t_cw).norm(), 1e-8);
}

TEST(L1AbsolutePose, RejectsBadInput) {
  const Scene s(10, 0.0, 7);
  const CentralAbsoluteAdapter adapter(s.bearings, s.points);
  EXPECT_THROW(L1Pnp(adapter, std::vector<int>{0, 1, 2, 3, 4}), std::invalid_argument);
  EXPECT_THROW(L1Pnp(adapter, std::vector<int>{0, 1, 2, 3, 4, 10}), std::invalid_argument);
  EXPECT_THROW(reprojectionErrors(adapter, opengv::transformation_t::Identity(),
                                  std::vector<int>{-1}),
               std::invalid_argument);
  L1Options bad;
  bad.epsilon = 0.0;
  EXPECT_THROW(L1Pnp(adapter, iota(10), bad), std::invalid_argument);
}

}  // namespace