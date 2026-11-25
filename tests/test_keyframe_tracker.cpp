#include "bepnp/pipeline/keyframe_tracker.hpp"

#include <vector>

#include <gtest/gtest.h>

#include "bepnp/core/stereo_frame.hpp"

namespace {

bepnp::StereoFrame makeKf(int frame_id, int n) {
  bepnp::StereoFrame kf;
  kf.frame_id = frame_id;
  kf.left_pts.setZero(2, n);
  kf.right_pts.setZero(2, n);
  kf.point_ids.assign(static_cast<std::size_t>(n), 0);
  return kf;
}

TEST(KeyframeTracker, AdvancesAtAnchors) {
  const std::vector<bepnp::StereoFrame> kfs = {makeKf(0, 3), makeKf(5, 2),
                                               makeKf(9, 4)};
  bepnp::KeyframeTracker tracker(kfs);

  ASSERT_TRUE(tracker.hasActiveKeyframe());
  EXPECT_EQ(tracker.activeIndex(), 0u);
  EXPECT_TRUE(tracker.isKeyframe(0));
  EXPECT_FALSE(tracker.isKeyframe(1));

  // Frames 0..4 all resolve to keyframe 0; advance happens at anchor 0.
  EXPECT_TRUE(tracker.advanceIfKeyframe(0));
  EXPECT_EQ(tracker.activeIndex(), 1u);

  for (int f = 1; f < 5; ++f) {
    EXPECT_FALSE(tracker.advanceIfKeyframe(f));
  }
  EXPECT_TRUE(tracker.advanceIfKeyframe(5));
  EXPECT_EQ(tracker.activeIndex(), 2u);
}

TEST(KeyframeTracker, DoesNotAdvancePastLastKeyframe) {
  const std::vector<bepnp::StereoFrame> kfs = {makeKf(0, 1), makeKf(5, 1)};
  bepnp::KeyframeTracker tracker(kfs);

  EXPECT_TRUE(tracker.advanceIfKeyframe(0));
  EXPECT_EQ(tracker.activeIndex(), 1u);
  // On the last keyframe, hitting its anchor must not advance out of range.
  EXPECT_FALSE(tracker.advanceIfKeyframe(5));
  EXPECT_TRUE(tracker.hasActiveKeyframe());
  EXPECT_EQ(tracker.activeIndex(), 1u);
}

}  // namespace
