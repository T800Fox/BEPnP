#pragma once

#include <cstddef>
#include <vector>
#include <stdexcept>

#include <opengv/types.hpp>

#include "bepnp/core/types.hpp"
#include "bepnp/uncertainty_gv/adapters/NoisyStereoCentralRelativeAdapter.hpp"

namespace bepnp {

namespace triangulation {

struct PointWithCovariance {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    // NOTE: should this also include the point identifier?

    // 3d point in wrt. KF-left
    opengv::point_t point = opengv::point_t::Zero();
    // covar. for point
    Mat3 covariance = Mat3::Zero();
};

/// @brief Structure-of-arrays form of a triangulation result
///        points[i] and covariances[i] belong to the same landmark.
struct PointsWithCovariances {
    opengv::points_t points;
    covariances_t covariances;

    std::size_t size() const { return points.size(); }
    bool empty() const { return points.empty(); }
};

/// @brief Split triangulation output into index-aligned points / covariances.
///        The returned struct owns the data, so it must outlive any adapter built
///        from it.
PointsWithCovariances splitPointsAndCovariances(
    const std::vector<PointWithCovariance>& pts
);

/// @brief Uncertainty-aware stereo triangulation for correspondance at an index
/// @param adapter custom 3 view adapter for uncertainty aware stereo
/// @param index  correspondance to triangulate
/// @return point with covariance wrt. KF-Left
PointWithCovariance triangulateIndexWithCovariance(
    const NoisyStereoCentralRelativeAdapter& adapter,
    std::size_t index
);

/// @brief Uncertainty-aware stereo triangulation on entire adapter
/// @param adapter custom 3 view adapter for uncertainty aware stereo
/// @return vector of points with covariance wrt. KF-Left
std::vector<PointWithCovariance> triangulateAllWithCovariance(
    const NoisyStereoCentralRelativeAdapter& adapter
);

} // namespace triangulation
} // namespace bepnp