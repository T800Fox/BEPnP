#include "bepnp/core/frame.hpp"

#include <stdexcept>
#include <string>

#include "bepnp/io/calibration.hpp"
#include "bepnp/core/bearing_utils.hpp"

namespace bepnp {

BearingSet Frame::toBearingVectors(const Calibration& calib,
                                   bool inliersOnly) const {
  detail::requireAligned(imagePts, pointIds, "Frame::toBearingVectors");
  const std::size_t n = pointIds.size();
  if (inliersOnly && outliers.size() != n) {
    throw std::invalid_argument(
        "Frame::toBearingVectors: inliersOnly requested but frame has " +
        std::to_string(outliers.size()) + " outlier flags for " +
        std::to_string(n) + " points");
  }

  BearingSet out;
  out.bearings.reserve(n);
  out.pointIds.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    if (inliersOnly && outliers[i] != 0) {
      continue;
    }
    out.bearings.push_back(detail::columnToBearing(calib, imagePts, i));
    out.pointIds.push_back(pointIds[i]);
  }
  return out;
}

BearingSet Frame::toBearingVectors(const Calibration& calib,
                                   const std::vector<LandmarkId>& ids) const {
  detail::requireAligned(imagePts, pointIds, "Frame::toBearingVectors");
  const auto column = detail::firstColumnById(pointIds);

  BearingSet out;
  out.bearings.reserve(ids.size());
  out.pointIds = ids;
  for (const LandmarkId id : ids) {
    const auto it = column.find(id);
    if (it == column.end()) {
      throw std::out_of_range("Frame " + std::to_string(frameId) +
                              ": landmark id " + std::to_string(id) +
                              " not observed");
    }
    out.bearings.push_back(detail::columnToBearing(calib, imagePts, it->second));
  }
  return out;
}

}  // namespace bepnp