#include "bepnp/io/calibration.hpp"

#include <sstream>
#include <stdexcept>

#include <gtest/gtest.h>

namespace {

using bepnp::KittiCamera;
using bepnp::KittiSequence;

TEST(Calibration, SequenceFromPath) {
  const auto a =
      bepnp::kitti_sequence_from_path("kitti_data/ov2slam_stereo_data/04_gray.txt");
  ASSERT_TRUE(a);
  EXPECT_EQ(a->seq, 4);
  EXPECT_EQ(a->camera, KittiCamera::Gray);

  const auto b = bepnp::kitti_sequence_from_path("/x/y/10_Colour.txt");
  ASSERT_TRUE(b);
  EXPECT_EQ(*b, (KittiSequence{10, KittiCamera::Color}));

  const auto c = bepnp::kitti_sequence_from_path("03.txt");
  ASSERT_TRUE(c);
  EXPECT_EQ(*c, (KittiSequence{3, KittiCamera::Gray}));

  // Directory names are ignored; only the file name counts.
  EXPECT_FALSE(bepnp::kitti_sequence_from_path("04_gray/matches.txt"));
  EXPECT_FALSE(bepnp::kitti_sequence_from_path("seq04_gray.txt"));
  EXPECT_FALSE(bepnp::kitti_sequence_from_path("04_infrared.txt"));
  EXPECT_FALSE(bepnp::kitti_sequence_from_path("123_gray.txt"));
}

TEST(Calibration, ToStringRoundTrips) {
  const KittiSequence s{4, KittiCamera::Color};
  EXPECT_EQ(bepnp::to_string(s), "04_color");
  EXPECT_EQ(bepnp::kitti_sequence_from_path(bepnp::to_string(s) + ".txt"), s);
}

TEST(Calibration, GrayAndColorRigs) {
  const bepnp::Calibration gray = bepnp::kitti_calibration(4, KittiCamera::Gray);
  EXPECT_TRUE(gray.isValid());
  EXPECT_DOUBLE_EQ(gray.fx, 7.070912000000e+02);
  EXPECT_DOUBLE_EQ(gray.baseline, 0.537150653267924);
  EXPECT_TRUE(gray.T_20.isIdentity());

  const bepnp::Calibration color =
      bepnp::kitti_calibration(KittiSequence{4, KittiCamera::Color});
  EXPECT_DOUBLE_EQ(color.baseline, 0.5433);
  EXPECT_DOUBLE_EQ(color.T_20(0, 3), 0.0663);

  // Legacy bool overload matches the enum overload.
  EXPECT_DOUBLE_EQ(bepnp::kitti_calibration(4, true).baseline, gray.baseline);
  EXPECT_DOUBLE_EQ(bepnp::kitti_calibration(4, false).baseline, color.baseline);

  EXPECT_FALSE(bepnp::Calibration{}.isValid());
  EXPECT_THROW(bepnp::kitti_calibration(11, KittiCamera::Gray),
               std::invalid_argument);
}

TEST(Calibration, BearingIsUnitNormalisedPoint) {
  const bepnp::Calibration c = bepnp::kitti_calibration(0, KittiCamera::Gray);
  const bepnp::Vec3 f = c.bearing(c.cx, c.cy);
  EXPECT_TRUE(f.isApprox(bepnp::Vec3::UnitZ()));
  const bepnp::Vec3 g = c.bearing(100.0, 50.0);
  EXPECT_NEAR(g.norm(), 1.0, 1e-12);
  EXPECT_TRUE(g.isApprox(c.normalize(100.0, 50.0).normalized()));
}

TEST(Calibration, StreamsSummary) {
  std::ostringstream os;
  os << bepnp::kitti_calibration(3, KittiCamera::Gray);
  EXPECT_NE(os.str().find("fx=721.5377"), std::string::npos);
  EXPECT_NE(os.str().find("baseline=0.5372"), std::string::npos);
}

}  // namespace
