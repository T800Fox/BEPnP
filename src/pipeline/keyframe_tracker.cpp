#include "bepnp/pipeline/keyframe_tracker.hpp"

#include <stdexcept>

namespace bepnp {

KeyframeTracker::KeyframeTracker(const std::vector<StereoFrame>& keyframes)
    : keyframes_(&keyframes) {
  for (const StereoFrame& kf : keyframes) {
    frame_ids_.insert(kf.frame_id);
  }
}

const StereoFrame& KeyframeTracker::activeKeyframe() const {
  if (!hasActiveKeyframe()) {
    throw std::out_of_range("KeyframeTracker: no active keyframe remaining");
  }
  return (*keyframes_)[kf_idx_];
}

bool KeyframeTracker::isKeyframe(int frame_idx) const {
  return frame_ids_.count(frame_idx) != 0;
}

bool KeyframeTracker::advanceIfKeyframe(int frame_idx) {
  if (isKeyframe(frame_idx) && kf_idx_ + 1 < keyframes_->size()) {
    ++kf_idx_;
    return true;
  }
  return false;
}

}  // namespace bepnp
