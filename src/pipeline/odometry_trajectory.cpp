#include "bepnp/pipeline/odometry_trajectory.hpp"

#include <stdexcept>

namespace bepnp {

OdometryTrajectory::OdometryTrajectory() {
  // Frame 0: the origin, and the first anchor.
  rel_.push_back(Mat4::Identity());
  abs_.push_back(Mat4::Identity());
  kf_.push_back(true);
  anchor_.push_back(0);
}

std::size_t OdometryTrajectory::add(const Mat4& relToKf, bool isKeyframe) {
  const std::size_t k = abs_.size();
  // Anchor = the latest keyframe before k (frame 0 counts as one).
  std::size_t anchor = k - 1;
  while (!kf_[anchor]) {
    anchor = anchor_[anchor];
  }
  rel_.push_back(relToKf);
  kf_.push_back(isKeyframe);
  anchor_.push_back(anchor);
  abs_.push_back(abs_[anchor] * relToKf);
  return k;
}

std::size_t OdometryTrajectory::replaceRelative(std::size_t first,
                                                const PoseList& rels) {
  if (first == 0 || first + rels.size() > rel_.size()) {
    throw std::out_of_range("OdometryTrajectory::replaceRelative: frames " +
                            std::to_string(first) + ".." +
                            std::to_string(first + rels.size()) +
                            " outside 1.." + std::to_string(rel_.size() - 1));
  }
  for (std::size_t i = 0; i < rels.size(); ++i) {
    rel_[first + i] = rels[i];
  }
  recompose(first);
  return first;
}

void OdometryTrajectory::recompose(std::size_t from) {
  for (std::size_t k = from; k < abs_.size(); ++k) {
    abs_[k] = abs_[anchor_[k]] * rel_[k];
  }
}

}  // namespace bepnp