#pragma once

#include <cstddef>
#include <set>
#include <vector>

#include "bepnp/core/stereo_frame.hpp"

namespace bepnp {

/// Tracks which stereo keyframe is "active" as the current-frame index marches
/// forward. Mirrors the `current_kf_idx` advancement and `check_if_keyframe`
/// logic in `run_kitti_currentfeature.m`.
///
/// Usage per current frame:
///   if (!tracker.hasActiveKeyframe()) break;
///   const StereoFrame& kf = tracker.activeKeyframe();
///   ... build adapter / solve for frame_idx against kf ...
///   tracker.advanceIfKeyframe(frame_idx);
///
/// Holds a non-owning reference to the keyframe vector; that vector must
/// outlive the tracker.
class KeyframeTracker {
 public:
  explicit KeyframeTracker(const std::vector<StereoFrame>& keyframes);

  /// False once the active index has run past the last keyframe.
  bool hasActiveKeyframe() const { return kf_idx_ < keyframes_->size(); }

  /// The currently active keyframe. Precondition: hasActiveKeyframe().
  const StereoFrame& activeKeyframe() const;

  std::size_t activeIndex() const { return kf_idx_; }
  std::size_t numKeyframes() const { return keyframes_->size(); }

  /// True if any keyframe is anchored at this frame index.
  bool isKeyframe(int frame_idx) const;

  /// If `frame_idx` is a keyframe and keyframes remain, advance the active
  /// keyframe by one. Returns true iff it advanced.
  bool advanceIfKeyframe(int frame_idx);

 private:
  const std::vector<StereoFrame>* keyframes_;
  std::set<int> frame_ids_;  // all keyframe anchor indices, for isKeyframe()
  std::size_t kf_idx_ = 0;
};

}  // namespace bepnp
