#pragma once

// Private helpers shared by frame.cpp and stereo_frame.cpp. Not installed.

#include <cstddef>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <opengv/types.hpp>

#include "bepnp/core/types.hpp"
#include "bepnp/io/calibration.hpp"

namespace bepnp {
namespace detail {

/// Pixel (u, v) -> unit bearing vector: normalize(K^-1 [u v 1]^T).
inline opengv::bearingVector_t pixelToBearing(const Calibration& calib,
                                              double u, double v) {
  return calib.bearing(u, v);
}

/// Column `col` of a 2 x N pixel matrix as a unit bearing vector.
inline opengv::bearingVector_t columnToBearing(const Calibration& calib,
                                               const Matrix2Xd& pts,
                                               std::size_t col) {
  const auto c = static_cast<Eigen::Index>(col);
  return pixelToBearing(calib, pts(0, c), pts(1, c));
}

/// Map landmark id -> first column it appears in.
inline std::unordered_map<LandmarkId, std::size_t> firstColumnById(
    const std::vector<LandmarkId>& ids) {
  std::unordered_map<LandmarkId, std::size_t> index;
  index.reserve(ids.size());
  for (std::size_t i = 0; i < ids.size(); ++i) {
    index.emplace(ids[i], i);  // emplace keeps the first occurrence
  }
  return index;
}

/// Throw if a 2 x N pixel matrix and its id vector disagree on N.
inline void requireAligned(const Matrix2Xd& pts,
                           const std::vector<LandmarkId>& ids,
                           const char* what) {
  if (static_cast<std::size_t>(pts.cols()) != ids.size()) {
    throw std::invalid_argument(
        std::string(what) + ": " + std::to_string(pts.cols()) +
        " image points but " + std::to_string(ids.size()) + " point ids");
  }
}

}  // namespace detail
}  // namespace bepnp