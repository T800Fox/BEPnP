#pragma once

#include <vector>

#include "bepnp/core/types.hpp"

namespace bepnp {

/// One OV2SLAM stereo keyframe: left/right observations of a shared set of
/// landmarks. Mirrors a single block of `ov2slam_stereo_matches.txt` as parsed
/// by `read_stereo_matches.m`.
///
/// All three members are column-aligned: column `i` of `left_pts`, column `i`
/// of `right_pts`, and `point_ids[i]` describe the same landmark.
struct StereoFrame {
  /// Index of the (current-)frame this keyframe corresponds to.
  int frame_id = -1;

  /// 2 x N pixel coordinates (u; v) in the left image.
  Matrix2Xd left_pts;

  /// 2 x N pixel coordinates (u; v) in the right image.
  Matrix2Xd right_pts;

  /// N landmark ids, one per column.
  std::vector<LandmarkId> point_ids;

  Eigen::Index size() const {
    return static_cast<Eigen::Index>(point_ids.size());
  }

  bool empty() const { return point_ids.empty(); }
};

}  // namespace bepnp
