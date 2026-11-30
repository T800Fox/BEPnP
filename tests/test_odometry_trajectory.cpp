#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "bepnp/pipeline/odometry_trajectory.hpp"

namespace {

using bepnp::Mat4;
using bepnp::OdometryTrajectory;
using bepnp::PoseList;

Mat4 forward(double z) {
  Mat4 T = Mat4::Identity();
  T(2, 3) = z;
  return T;
}

TEST(OdometryTrajectory, ChainsThroughKeyframes) {
  OdometryTrajectory traj;  // frame 0 = origin, keyframe
  // Frames 1, 2 relative to frame 0; frame 2 is a keyframe.
  traj.add(forward(1.0), false);
  traj.add(forward(2.0), true);
  // Frames 3, 4 relative to frame 2.
  traj.add(forward(1.0), false);
  traj.add(forward(2.0), true);

  EXPECT_DOUBLE_EQ(traj.pose(1)(2, 3), 1.0);
  EXPECT_DOUBLE_EQ(traj.pose(2)(2, 3), 2.0);
  EXPECT_DOUBLE_EQ(traj.pose(3)(2, 3), 3.0);
  EXPECT_DOUBLE_EQ(traj.pose(4)(2, 3), 4.0);
}

TEST(OdometryTrajectory, ReplacingASegmentMovesLaterFrames) {
  OdometryTrajectory traj;
  traj.add(forward(1.0), false);
  traj.add(forward(2.0), true);   // KF at frame 2
  traj.add(forward(1.0), false);  // frame 3 anchored on frame 2

  // BA refines frames 1..2 (KF2 now 2.5 m ahead).
  traj.replaceRelative(1, PoseList{forward(1.2), forward(2.5)});
  EXPECT_DOUBLE_EQ(traj.pose(1)(2, 3), 1.2);
  EXPECT_DOUBLE_EQ(traj.pose(2)(2, 3), 2.5);
  EXPECT_DOUBLE_EQ(traj.pose(3)(2, 3), 3.5);
}

}  // namespace