#pragma once

#include <vector>

#include "bepnp/core/types.hpp"

namespace bepnp {

/// One OV2SLAM stereo keyframe: left/right observations of a shared set of
/// landmarks. Mirrors a single block of `ov2slam_stereo_matches.txt` as parsed
/// by `read_stereo_matches.m`.
///
/// All three members are column-aligned: column `i` of `leftPts`, column `i`
/// of `rightPts`, and `pointIds[i]` describe the same landmark.
struct StereoFrame {
  /// Index of the (current-)frame this keyframe corresponds to.
  int frameId = -1;

  /// 2 x N pixel coordinates (u; v) in the left image.
  Matrix2Xd leftPts;

  /// 2 x N pixel coordinates (u; v) in the right image.
  Matrix2Xd rightPts;

  /// N landmark ids, one per column.
  std::vector<LandmarkId> pointIds;

  Eigen::Index size() const {
    return static_cast<Eigen::Index>(pointIds.size());
  }

  bool empty() const { return pointIds.empty(); }
};

}  // namespace bepnp
