#include "bepnp/core/stereo_frame.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>

#include "bepnp/core/frame.hpp"
#include "bepnp/io/calibration.hpp"
#include "bepnp/core/bearing_utils.hpp"

namespace bepnp {
namespace {

void requireStereoAligned(const StereoFrame& kf, const char* what) {
  detail::requireAligned(kf.leftPts, kf.pointIds, what);
  detail::requireAligned(kf.rightPts, kf.pointIds, what);
}

}  // namespace

StereoBearingSet StereoFrame::toBearingVectors(const Calibration& calib) const {
  requireStereoAligned(*this, "StereoFrame::toBearingVectors");
  const std::size_t n = pointIds.size();

  StereoBearingSet out;
  out.left.reserve(n);
  out.right.reserve(n);
  out.pointIds = pointIds;
  for (std::size_t i = 0; i < n; ++i) {
    out.left.push_back(detail::columnToBearing(calib, leftPts, i));
    out.right.push_back(detail::columnToBearing(calib, rightPts, i));
  }
  return out;
}

StereoBearingSet StereoFrame::toBearingVectors(
    const Calibration& calib, const std::vector<LandmarkId>& ids) const {
  requireStereoAligned(*this, "StereoFrame::toBearingVectors");
  const auto column = detail::firstColumnById(pointIds);

  StereoBearingSet out;
  out.left.reserve(ids.size());
  out.right.reserve(ids.size());
  out.pointIds = ids;
  for (const LandmarkId id : ids) {
    const auto it = column.find(id);
    if (it == column.end()) {
      throw std::out_of_range("StereoFrame " + std::to_string(frameId) +
                              ": landmark id " + std::to_string(id) +
                              " not observed");
    }
    out.left.push_back(detail::columnToBearing(calib, leftPts, it->second));
    out.right.push_back(detail::columnToBearing(calib, rightPts, it->second));
  }
  return out;
}

StereoTrackBearings associateBearings(const StereoFrame& keyframe,
                                      const Frame& currentFrame,
                                      const Calibration& calib,
                                      bool inliersOnly) {
  requireStereoAligned(keyframe, "associateBearings (keyframe)");
  detail::requireAligned(currentFrame.imagePts, currentFrame.pointIds,
                         "associateBearings (current frame)");
  const std::size_t nCf = currentFrame.pointIds.size();
  if (inliersOnly && currentFrame.outliers.size() != nCf) {
    throw std::invalid_argument(
        "associateBearings: inliersOnly requested but current frame has " +
        std::to_string(currentFrame.outliers.size()) + " outlier flags for " +
        std::to_string(nCf) + " points");
  }

  // Same semantics as MATLAB `intersect`: one entry per common id (first
  // occurrence in each view), sorted ascending by id.
  struct Match {
    LandmarkId id;
    std::size_t kfCol;
    std::size_t cfCol;
  };
  const auto kfColumn = detail::firstColumnById(keyframe.pointIds);
  std::vector<Match> matches;
  std::unordered_set<LandmarkId> seen;
  for (std::size_t c = 0; c < nCf; ++c) {
    if (inliersOnly && currentFrame.outliers[c] != 0) {
      continue;
    }
    const LandmarkId id = currentFrame.pointIds[c];
    const auto it = kfColumn.find(id);
    if (it == kfColumn.end() || !seen.insert(id).second) {
      continue;
    }
    matches.push_back({id, it->second, c});
  }
  std::sort(matches.begin(), matches.end(),
            [](const Match& a, const Match& b) { return a.id < b.id; });

  StereoTrackBearings out;
  out.kfLeft.reserve(matches.size());
  out.kfRight.reserve(matches.size());
  out.cfLeft.reserve(matches.size());
  out.pointIds.reserve(matches.size());
  for (const Match& m : matches) {
    out.kfLeft.push_back(
        detail::columnToBearing(calib, keyframe.leftPts, m.kfCol));
    out.kfRight.push_back(
        detail::columnToBearing(calib, keyframe.rightPts, m.kfCol));
    out.cfLeft.push_back(
        detail::columnToBearing(calib, currentFrame.imagePts, m.cfCol));
    out.pointIds.push_back(m.id);
  }
  return out;
}

}  // namespace bepnp