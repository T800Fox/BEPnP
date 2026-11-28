#include <cstddef>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "bepnp/core/frame.hpp"
#include "bepnp/core/stereo_frame.hpp"
#include "bepnp/io/calibration.hpp"
#include "bepnp/uncertainty_gv/adapters/NoisyStereoCentralRelativeAdapter.hpp"

namespace {

using bepnp::LandmarkId;
using bepnp::Vec3;

constexpr double kTol = 1e-12;

Vec3 project(const bepnp::Calibration& c, const Vec3& Pc) {
  // pixel (u, v) of a point given in the camera frame
  return Vec3(c.fx * Pc.x() / Pc.z() + c.cx, c.fy * Pc.y() / Pc.z() + c.cy, 1.0);
}

/// Synthetic scene: landmarks expressed in the keyframe-left camera frame.
struct Scene {
  bepnp::Calibration calib = bepnp::kitti_calibration(4, true);
  std::map<LandmarkId, Vec3> landmarks = {
      {101, Vec3(-2.0, 0.5, 12.0)},
      {7, Vec3(1.5, -0.3, 8.0)},
      {55, Vec3(0.2, 1.1, 25.0)},
      {300, Vec3(-4.0, -1.0, 30.0)},
  };
  // current-frame left camera: P_cf = R_cf * P_kf + t_cf
  bepnp::Mat3 R_cf =
      Eigen::AngleAxisd(0.05, Vec3::UnitY()).toRotationMatrix();
  Vec3 t_cf = Vec3(0.1, 0.0, -1.0);

  Vec3 inRight(const Vec3& P) const {
    return calib.R_l1_r1.transpose() * (P - calib.t_l1_r1);
  }
  Vec3 inCurrent(const Vec3& P) const { return R_cf * P + t_cf; }

  bepnp::StereoFrame keyframe(const std::vector<LandmarkId>& order) const {
    bepnp::StereoFrame kf;
    kf.frameId = 0;
    const auto n = static_cast<Eigen::Index>(order.size());
    kf.leftPts.resize(2, n);
    kf.rightPts.resize(2, n);
    for (Eigen::Index i = 0; i < n; ++i) {
      const Vec3& P = landmarks.at(order[static_cast<std::size_t>(i)]);
      kf.leftPts.col(i) = project(calib, P).head<2>();
      kf.rightPts.col(i) = project(calib, inRight(P)).head<2>();
    }
    kf.pointIds = order;
    return kf;
  }

  bepnp::Frame current(const std::vector<LandmarkId>& order,
                       const std::vector<std::uint8_t>& outliers) const {
    bepnp::Frame f;
    f.frameId = 3;
    const auto n = static_cast<Eigen::Index>(order.size());
    f.imagePts.resize(2, n);
    for (Eigen::Index i = 0; i < n; ++i) {
      const Vec3& P = landmarks.at(order[static_cast<std::size_t>(i)]);
      f.imagePts.col(i) = project(calib, inCurrent(P)).head<2>();
    }
    f.pointIds = order;
    f.outliers = outliers;
    return f;
  }
};

void expectBearing(const Vec3& got, const Vec3& pointInCam) {
  EXPECT_NEAR(got.norm(), 1.0, kTol);
  EXPECT_LT((got - pointInCam.normalized()).norm(), 1e-9);
}

TEST(BearingVectors, FrameKeepsColumnOrderAndIds) {
  Scene s;
  const std::vector<LandmarkId> order = {55, 7, 300};
  const bepnp::Frame f = s.current(order, {0, 0, 0});

  const bepnp::BearingSet b = f.toBearingVectors(s.calib);
  ASSERT_EQ(b.size(), 3u);
  ASSERT_EQ(b.bearings.size(), b.pointIds.size());
  EXPECT_EQ(b.pointIds, order);
  for (std::size_t i = 0; i < b.size(); ++i) {
    expectBearing(b.bearings[i], s.inCurrent(s.landmarks.at(b.pointIds[i])));
  }
}

TEST(BearingVectors, FrameInliersOnlyDropsBearingAndIdTogether) {
  Scene s;
  const bepnp::Frame f = s.current({55, 7, 300, 101}, {0, 1, 0, 1});

  const bepnp::BearingSet b = f.toBearingVectors(s.calib, /*inliersOnly=*/true);
  EXPECT_EQ(b.pointIds, (std::vector<LandmarkId>{55, 300}));
  ASSERT_EQ(b.bearings.size(), 2u);
  for (std::size_t i = 0; i < b.size(); ++i) {
    expectBearing(b.bearings[i], s.inCurrent(s.landmarks.at(b.pointIds[i])));
  }
}

TEST(BearingVectors, FrameSelectByIdsFollowsRequestedOrder) {
  Scene s;
  const bepnp::Frame f = s.current({55, 7, 300, 101}, {0, 0, 0, 0});
  const std::vector<LandmarkId> want = {300, 101, 7};

  const bepnp::BearingSet b = f.toBearingVectors(s.calib, want);
  EXPECT_EQ(b.pointIds, want);
  for (std::size_t i = 0; i < b.size(); ++i) {
    expectBearing(b.bearings[i], s.inCurrent(s.landmarks.at(want[i])));
  }
  EXPECT_THROW(f.toBearingVectors(s.calib, std::vector<LandmarkId>{999}),
               std::out_of_range);
}

TEST(BearingVectors, StereoFrameLeftRightShareIds) {
  Scene s;
  const std::vector<LandmarkId> order = {300, 101, 7, 55};
  const bepnp::StereoFrame kf = s.keyframe(order);

  const bepnp::StereoBearingSet b = kf.toBearingVectors(s.calib);
  EXPECT_EQ(b.pointIds, order);
  ASSERT_EQ(b.left.size(), 4u);
  ASSERT_EQ(b.right.size(), 4u);
  for (std::size_t i = 0; i < b.size(); ++i) {
    const Vec3& P = s.landmarks.at(b.pointIds[i]);
    expectBearing(b.left[i], P);
    expectBearing(b.right[i], s.inRight(P));
  }

  const bepnp::StereoBearingSet sub =
      kf.toBearingVectors(s.calib, std::vector<LandmarkId>{55, 300});
  EXPECT_EQ(sub.pointIds, (std::vector<LandmarkId>{55, 300}));
  expectBearing(sub.left[0], s.landmarks.at(55));
  expectBearing(sub.right[1], s.inRight(s.landmarks.at(300)));
}

TEST(BearingVectors, AssociateMatchesByIdSortedAndSkipsOutliers) {
  Scene s;
  // Different column orders in the two views; 999 only in KF, 101 is an
  // outlier in the current frame.
  s.landmarks[999] = Vec3(0.0, 0.0, 10.0);
  const bepnp::StereoFrame kf = s.keyframe({999, 300, 101, 7, 55});
  const bepnp::Frame f = s.current({55, 101, 7, 300}, {0, 1, 0, 0});

  const bepnp::StereoTrackBearings tb = bepnp::associateBearings(kf, f, s.calib);
  EXPECT_EQ(tb.pointIds, (std::vector<LandmarkId>{7, 55, 300}));
  ASSERT_EQ(tb.kfLeft.size(), 3u);
  ASSERT_EQ(tb.kfRight.size(), 3u);
  ASSERT_EQ(tb.cfLeft.size(), 3u);
  for (std::size_t i = 0; i < tb.size(); ++i) {
    const Vec3& P = s.landmarks.at(tb.pointIds[i]);
    expectBearing(tb.kfLeft[i], P);
    expectBearing(tb.kfRight[i], s.inRight(P));
    expectBearing(tb.cfLeft[i], s.inCurrent(P));
  }

  const bepnp::StereoTrackBearings all =
      bepnp::associateBearings(kf, f, s.calib, /*inliersOnly=*/false);
  EXPECT_EQ(all.pointIds, (std::vector<LandmarkId>{7, 55, 101, 300}));
}

TEST(BearingVectors, AssociateWithNoOverlapIsEmpty) {
  Scene s;
  const bepnp::StereoFrame kf = s.keyframe({7, 55});
  const bepnp::Frame f = s.current({300, 101}, {0, 0});
  EXPECT_TRUE(bepnp::associateBearings(kf, f, s.calib).empty());
}

TEST(BearingVectors, FeedsNoisyStereoCentralRelativeAdapter) {
  Scene s;
  const bepnp::StereoFrame kf = s.keyframe({300, 101, 7, 55});
  const bepnp::Frame f = s.current({7, 55, 101, 300}, {0, 0, 0, 0});
  const bepnp::StereoTrackBearings tb = bepnp::associateBearings(kf, f, s.calib);

  bepnp::NoisyStereoCentralRelativeAdapter adapter(
      tb.kfLeft, tb.kfRight, tb.cfLeft, s.calib.t_l1_r1, s.calib.R_l1_r1);

  ASSERT_EQ(adapter.getNumberCorrespondences(), tb.size());
  for (std::size_t i = 0; i < adapter.getNumberCorrespondences(); ++i) {
    // adapter index i <-> landmark tb.pointIds[i]
    const Vec3& P = s.landmarks.at(tb.pointIds[i]);
    expectBearing(adapter.getBearingVector1(i), P);
    expectBearing(adapter.getBearingVector2(i), s.inRight(P));
    expectBearing(adapter.getBearingVector3(i), s.inCurrent(P));
  }
  // Stereo extrinsics reach the adapter unchanged.
  EXPECT_TRUE(adapter.gett12().isApprox(s.calib.t_l1_r1));
  EXPECT_TRUE(adapter.getR12().isApprox(s.calib.R_l1_r1));
}

TEST(BearingVectors, MisalignedInputThrows) {
  Scene s;
  bepnp::Frame f = s.current({7, 55}, {0, 0});
  f.pointIds.push_back(300);  // 3 ids, 2 columns
  EXPECT_THROW(f.toBearingVectors(s.calib), std::invalid_argument);

  bepnp::Frame g = s.current({7, 55}, {});
  EXPECT_THROW(g.toBearingVectors(s.calib, /*inliersOnly=*/true),
               std::invalid_argument);
}

}  // namespace