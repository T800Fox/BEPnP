#include "bepnp/io/stereo_matches_reader.hpp"

#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace {

std::string fixture(const std::string& name) {
  return std::string(BEPNP_TEST_DATA_DIR) + "/" + name;
}

TEST(StereoMatchesReader, ParsesTwoKeyframes) {
  const std::vector<bepnp::StereoFrame> kfs =
      bepnp::read_stereo_matches(fixture("mini_stereo.txt"));

  ASSERT_EQ(kfs.size(), 2u);

  EXPECT_EQ(kfs[0].frameId, 0);
  EXPECT_EQ(kfs[0].size(), 3);
  EXPECT_EQ(kfs[1].frameId, 5);
  EXPECT_EQ(kfs[1].size(), 2);
}

TEST(StereoMatchesReader, ColumnsAreAligned) {
  const std::vector<bepnp::StereoFrame> kfs =
      bepnp::read_stereo_matches(fixture("mini_stereo.txt"));

  const bepnp::StereoFrame& kf = kfs[0];
  EXPECT_DOUBLE_EQ(kf.leftPts(0, 0), 100.0);
  EXPECT_DOUBLE_EQ(kf.leftPts(1, 0), 50.0);
  EXPECT_DOUBLE_EQ(kf.rightPts(0, 2), 290.0);
  EXPECT_DOUBLE_EQ(kf.rightPts(1, 2), 70.0);

  const std::vector<bepnp::LandmarkId> expect_ids = {11, 22, 33};
  EXPECT_EQ(kf.pointIds, expect_ids);
}

TEST(StereoMatchesReader, ThrowsOnMissingFile) {
  EXPECT_THROW(bepnp::read_stereo_matches(fixture("does_not_exist.txt")),
               std::runtime_error);
}

}  // namespace
