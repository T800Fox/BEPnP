#pragma once

#include <cstddef>
#include <vector>

#include "bepnp/core/types.hpp"
#include "bepnp/io/sequence_folder.hpp"  // PoseList

namespace bepnp {

/// Chains per-frame keyframe-relative poses into poses relative to frame 0.
/// Port of compose_trajectories in run_kitti_currentfeature.m:
///   pose_k = pose_anchor * rel_k, and a keyframe becomes the next anchor.
///
/// Frame 0 is the origin (identity) and is never added. add() appends frame
/// 1, 2, ... in order. replaceRelative() swaps in refined relative poses (the
/// output of bundle adjustment) and recomposes every frame from the first
/// changed one onwards, so later frames follow a moved keyframe anchor.
class OdometryTrajectory {
 public:
  OdometryTrajectory();

  /// Append the next frame. `relToKf` is its pose in the frame of its active
  /// keyframe (CF-L in KF-L). Returns the new frame's index.
  std::size_t add(const Mat4& relToKf, bool isKeyframe);

  /// Replace the relative poses of frames first .. first + rels.size() - 1
  /// and recompose. Returns the index of the first changed frame.
  std::size_t replaceRelative(std::size_t first, const PoseList& rels);

  std::size_t size() const { return abs_.size(); }
  const PoseList& poses() const { return abs_; }
  const Mat4& pose(std::size_t k) const { return abs_.at(k); }
  const Mat4& relative(std::size_t k) const { return rel_.at(k); }
  bool isKeyframe(std::size_t k) const { return kf_.at(k); }

 private:
  void recompose(std::size_t from);

  PoseList rel_;
  PoseList abs_;
  std::vector<bool> kf_;
  std::vector<std::size_t> anchor_;  // frame whose pose rel_[k] is relative to
};

}  // namespace bepnp