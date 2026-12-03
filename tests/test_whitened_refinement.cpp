#include <algorithm>
#include <cmath>
#include <cstddef>
#include <random>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "bepnp/core/types.hpp"
#include "bepnp/uncertainty_gv/BiasElimAbsolutePoseProblem.hpp"
#include "bepnp/uncertainty_gv/WhitenedPoseRefinement.hpp"
#include "bepnp/uncertainty_gv/adapters/BiasElimAbsoluteAdapter.hpp"

namespace {

using bepnp::BiasElimAbsoluteAdapter;
using bepnp::BiasElimAbsolutePoseProblem;
using bepnp::BiasElimPoseResult;
using bepnp::Mat3;
using bepnp::Vec2;
using bepnp::Vec3;
using bepnp::WhitenedLMOptions;
using bepnp::WhitenedLMResult;
using bepnp::covariances_t;
using bepnp::absolute_pose::optimize_nonlinear_whitened;

double rotationErrorDeg(const Mat3& A, const Mat3& B) {
  const double c = std::clamp(((A.transpose() * B).trace() - 1.0) / 2.0, -1.0, 1.0);
  return std::acos(c) * 180.0 / M_PI;
}

Mat3 expSO3(const Vec3& w) {
  const double a = w.norm();
  return a < 1e-15 ? Mat3::Identity()
                   : Mat3(Eigen::AngleAxisd(a, w / a).toRotationMatrix());
}

/// Start the adapter at a pose given as KF-L -> CF-L (R_cw, t_cw).
void setStart(BiasElimAbsoluteAdapter& a, const Mat3& R_cw, const Vec3& t_cw) {
  a.setR(R_cw.transpose());
  a.sett(-R_cw.transpose() * t_cw);
}

WhitenedLMOptions noGuard() {
  WhitenedLMOptions o;
  o.maxTranslationChange = 0.0;
  return o;
}

/// Synthetic scene: points in KF-L, CF-L related by P_c = R_cw P_w + t_cw.
/// Covariances grow with depth like a stereo triangulation (mostly along z).
struct Scene {
  Mat3 R_cw = (Eigen::AngleAxisd(0.03, Vec3::UnitY()) *
               Eigen::AngleAxisd(-0.02, Vec3::UnitX()))
                  .toRotationMatrix();
  Vec3 t_cw = Vec3(0.05, -0.02, -0.9);

  opengv::points_t truePoints;
  opengv::points_t points;            // possibly noisy, KF-L
  opengv::bearingVectors_t bearings;  // exact CF-L bearings of the true points
  covariances_t covariances;

  Scene(std::size_t n, double noiseScale, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> ux(-8.0, 8.0);
    std::uniform_real_distribution<double> uy(-2.0, 2.0);
    std::uniform_real_distribution<double> uz(5.0, 40.0);
    std::normal_distribution<double> g(0.0, 1.0);
    for (std::size_t i = 0; i < n; ++i) {
      const Vec3 P(ux(rng), uy(rng), uz(rng));
      // sigma_xy ~ z * 1e-3, sigma_z ~ z^2 * 2e-3 (stereo-like), with some tilt
      const double z = P.z();
      const Vec3 dir = P.normalized();
      const Mat3 S = std::pow(z * 1e-3, 2) * Mat3::Identity() +
                     std::pow(z * z * 2e-3, 2) * dir * dir.transpose();
      const Eigen::LLT<Mat3> llt(S);
      const Vec3 noise = llt.matrixL() * Vec3(g(rng), g(rng), g(rng));
      truePoints.push_back(P);
      points.push_back(P + noiseScale * noise);
      bearings.push_back((R_cw * P + t_cw).normalized());
      covariances.push_back(S);
    }
  }
};

// ---------------------------------------------------------------------------
// Parity with weighted_pose_est_three_views_add_3D_uncertainty11.m (Octave)
// ---------------------------------------------------------------------------
namespace ref {
#include "data/eiv_pnp2_reference.inc"
#include "data/whitened_reference.inc"
}  // namespace ref

struct RefCase {
  opengv::points_t points;
  opengv::bearingVectors_t bearings;
  covariances_t covs;
  std::vector<Vec3> P;
  std::vector<Vec2> z;
  Mat3 R;
  Vec3 t;

  RefCase() {
    for (int i = 0; i < 10; ++i) {
      const Vec3 p(ref::kP[0][i], ref::kP[1][i], ref::kP[2][i]);
      points.push_back(p);
      P.push_back(p);
      z.emplace_back(ref::kZ[0][i], ref::kZ[1][i]);
      bearings.push_back(Vec3(ref::kZ[0][i], ref::kZ[1][i], 1.0).normalized());
      Mat3 S;
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
          S(r, c) = ref::kCov[r][3 * i + c];
        }
      }
      covs.push_back(S);
    }
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        R(r, c) = ref::kR[3 * r + c];
      }
      t(r) = ref::kT[r];
    }
  }
};

TEST(WhitenedRefinement, WhitenedResidualsMatchMatlab) {
  const RefCase rc;
  std::vector<bepnp::detail::Mat2, Eigen::aligned_allocator<bepnp::detail::Mat2>> W(10);
  for (std::size_t i = 0; i < 10; ++i) {
    ASSERT_TRUE(bepnp::detail::whiteningMatrix(rc.R, rc.t, rc.P[i], rc.covs[i], W[i]));
  }

  const Eigen::VectorXd d0 = bepnp::detail::whitenedResiduals(rc.P, rc.z, W, rc.R, rc.t);
  const Vec3 w1(ref::kKexi1[0], ref::kKexi1[1], ref::kKexi1[2]);
  const Vec3 t1(ref::kKexi1[3], ref::kKexi1[4], ref::kKexi1[5]);
  const Eigen::VectorXd d1 = bepnp::detail::whitenedResiduals(rc.P, rc.z, W, expSO3(w1), t1);
  for (Eigen::Index k = 0; k < 20; ++k) {
    EXPECT_NEAR(d0(k), ref::kD0[k], 1e-9 * (1.0 + std::abs(ref::kD0[k]))) << k;
    EXPECT_NEAR(d1(k), ref::kD1[k], 1e-9 * (1.0 + std::abs(ref::kD1[k]))) << k;
  }
}

TEST(WhitenedRefinement, ReachesMatlabOptimum) {
  const RefCase rc;
  BiasElimAbsoluteAdapter adapter(rc.bearings, rc.points, rc.covs);
  setStart(adapter, rc.R, rc.t);

  WhitenedLMOptions o = noGuard();
  o.xtol = 1e-12;
  o.ftol = 1e-12;
  const WhitenedLMResult r = optimize_nonlinear_whitened(adapter, o);
  ASSERT_TRUE(r.accepted) << r.rejectReason;
  EXPECT_LT(r.finalCost, r.initialCost);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      EXPECT_NEAR(r.R_cw(i, j), ref::kRopt[3 * i + j], 1e-7) << i << "," << j;
    }
    EXPECT_NEAR(r.t_cw(i), ref::kTopt[i], 1e-6) << i;
  }

  // Default (lsqnonlin) tolerances land close to the same optimum.
  setStart(adapter, rc.R, rc.t);
  const WhitenedLMResult rd = optimize_nonlinear_whitened(adapter, noGuard());
  EXPECT_NEAR(rd.t_cw(2), ref::kTopt[2], 1e-3);
}

// ---------------------------------------------------------------------------
// Geometry and conventions
// ---------------------------------------------------------------------------
TEST(WhitenedRefinement, RecoversExactPoseFromPerturbedStart) {
  const Scene s(60, 0.0, 3);
  BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
  const Mat3 R0 = expSO3(Vec3(0.01, -0.008, 0.005)) * s.R_cw;
  setStart(adapter, R0, s.t_cw + Vec3(0.05, -0.04, 0.1));

  const WhitenedLMResult r = optimize_nonlinear_whitened(adapter, noGuard());
  ASSERT_TRUE(r.accepted) << r.rejectReason;
  EXPECT_LT(rotationErrorDeg(r.R_cw, s.R_cw), 1e-6);
  EXPECT_LT((r.t_cw - s.t_cw).norm(), 1e-6);
  EXPECT_NEAR(r.finalCost, 0.0, 1e-20);
}

TEST(WhitenedRefinement, StaysAtTruthWithoutNoise) {
  const Scene s(40, 0.0, 4);
  BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
  setStart(adapter, s.R_cw, s.t_cw);
  const WhitenedLMResult r = optimize_nonlinear_whitened(adapter);
  ASSERT_TRUE(r.accepted) << r.rejectReason;
  EXPECT_LT((r.t_cw - s.t_cw).norm(), 1e-9);
  EXPECT_LT(r.translationChange, 1e-9);
}

TEST(WhitenedRefinement, PoseConventionsAreInverses) {
  const Scene s(40, 1.0, 5);
  BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
  setStart(adapter, s.R_cw, s.t_cw);
  const WhitenedLMResult r = optimize_nonlinear_whitened(adapter, noGuard());
  EXPECT_TRUE((r.R_wc - r.R_cw.transpose()).isZero(1e-12));
  EXPECT_TRUE((r.t_wc + r.R_cw.transpose() * r.t_cw).isZero(1e-12));
  EXPECT_TRUE((r.transformation().leftCols<3>() - r.R_wc).isZero(0.0));
  EXPECT_TRUE((r.transformation().col(3) - r.t_wc).isZero(0.0));
}

TEST(WhitenedRefinement, RecomputedWhiteningAlsoConverges) {
  const Scene s(60, 0.0, 6);
  BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
  setStart(adapter, expSO3(Vec3(0.005, 0.004, -0.006)) * s.R_cw,
           s.t_cw + Vec3(-0.03, 0.02, 0.05));
  WhitenedLMOptions o = noGuard();
  o.recomputeWhitening = true;
  const WhitenedLMResult r = optimize_nonlinear_whitened(adapter, o);
  ASSERT_TRUE(r.accepted) << r.rejectReason;
  EXPECT_LT((r.t_cw - s.t_cw).norm(), 1e-6);
}

// ---------------------------------------------------------------------------
// Statistics: with noise drawn from the point covariances (the model the
// whitening assumes), the refinement improves on the EIV start on average.
// ---------------------------------------------------------------------------
TEST(WhitenedRefinement, ImprovesOnEIVWithPointNoise) {
  constexpr int kTrials = 60;
  double eivT = 0.0, lmT = 0.0, eivR = 0.0, lmR = 0.0;
  for (int k = 0; k < kTrials; ++k) {
    const Scene s(150, 1.0, 100U + static_cast<unsigned>(k));
    BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
    const BiasElimPoseResult eiv = BiasElimAbsolutePoseProblem(adapter).solve();
    adapter.setR(eiv.R_wc);
    adapter.sett(eiv.t_wc);
    const WhitenedLMResult r = optimize_nonlinear_whitened(adapter, noGuard());
    ASSERT_TRUE(r.accepted) << r.rejectReason;
    eivT += (eiv.t_cw - s.t_cw).squaredNorm();
    lmT += (r.t_cw - s.t_cw).squaredNorm();
    eivR += std::pow(rotationErrorDeg(eiv.R_cw, s.R_cw), 2);
    lmR += std::pow(rotationErrorDeg(r.R_cw, s.R_cw), 2);
  }
  EXPECT_LT(lmT, eivT) << "RMSE t: EIV " << std::sqrt(eivT / kTrials) << " m, LM "
                       << std::sqrt(lmT / kTrials) << " m";
  EXPECT_LT(lmR, eivR) << "RMSE R: EIV " << std::sqrt(eivR / kTrials) << " deg, LM "
                       << std::sqrt(lmR / kTrials) << " deg";
}

// ---------------------------------------------------------------------------
// Guard and input checks
// ---------------------------------------------------------------------------
TEST(WhitenedRefinement, GuardKeepsStartPoseWhenStepTooLarge) {
  const Scene s(40, 0.0, 7);
  BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
  const Mat3 R0 = s.R_cw;
  const Vec3 t0 = s.t_cw + Vec3(0.3, 0.0, 0.0);
  setStart(adapter, R0, t0);

  WhitenedLMOptions o;
  o.maxTranslationChange = 0.1;
  const WhitenedLMResult r = optimize_nonlinear_whitened(adapter, o);
  EXPECT_FALSE(r.accepted);
  EXPECT_NE(r.rejectReason.find("moved"), std::string::npos) << r.rejectReason;
  EXPECT_GT(r.translationChange, 0.1);
  EXPECT_TRUE((r.R_cw - R0).isZero(1e-12));
  EXPECT_TRUE((r.t_cw - t0).isZero(1e-12));
}

TEST(WhitenedRefinement, DegenerateCovarianceIsRejectedNotThrown) {
  Scene s(20, 0.0, 8);
  s.covariances[3] = Mat3::Zero();
  BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
  setStart(adapter, s.R_cw, s.t_cw);
  WhitenedLMResult r;
  ASSERT_NO_THROW(r = optimize_nonlinear_whitened(adapter));
  EXPECT_FALSE(r.accepted);
  EXPECT_NE(r.rejectReason.find("positive definite"), std::string::npos);
}

TEST(WhitenedRefinement, IndicesSelectSubset) {
  Scene s(30, 0.0, 9);
  // Make the first ten points garbage; refining on the rest must ignore them.
  for (std::size_t i = 0; i < 10; ++i) {
    s.points[i] += Vec3(3.0, -2.0, 5.0);
  }
  BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
  setStart(adapter, s.R_cw, s.t_cw + Vec3(0.02, 0.01, -0.03));
  std::vector<int> idx;
  for (int i = 10; i < 30; ++i) idx.push_back(i);
  const WhitenedLMResult r = optimize_nonlinear_whitened(adapter, idx, noGuard());
  ASSERT_TRUE(r.accepted) << r.rejectReason;
  EXPECT_EQ(r.numCorrespondences, 20U);
  EXPECT_LT((r.t_cw - s.t_cw).norm(), 1e-6);
}

TEST(WhitenedRefinement, RejectsTooFewOrBadIndices) {
  const Scene s(10, 0.0, 10);
  BiasElimAbsoluteAdapter adapter(s.bearings, s.points, s.covariances);
  setStart(adapter, s.R_cw, s.t_cw);
  EXPECT_THROW(optimize_nonlinear_whitened(adapter, std::vector<int>{0, 1, 2}),
               std::invalid_argument);
  EXPECT_THROW(optimize_nonlinear_whitened(adapter, std::vector<int>{0, 1, 2, 3, 4, 10}),
               std::invalid_argument);
}

TEST(BiasElimAdapter, PriorConstructorsKeepAllCorrespondences) {
  const Scene s(12, 0.0, 11);
  const BiasElimAbsoluteAdapter a(s.bearings, s.points, s.covariances, s.R_cw);
  const BiasElimAbsoluteAdapter b(s.bearings, s.points, s.covariances, s.t_cw, s.R_cw);
  EXPECT_EQ(a.getNumberCorrespondences(), 12U);
  EXPECT_EQ(b.getNumberCorrespondences(), 12U);
}

}  // namespace
