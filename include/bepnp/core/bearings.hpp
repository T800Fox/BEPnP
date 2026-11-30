#pragma once

#include <cstddef>
#include <vector>

#include <opengv/types.hpp>

#include "bepnp/core/types.hpp"


namespace bepnp {

/// @brief Unit bearing vectors for monovular aligned with landmark id's
struct BearingSet
{
    opengv::bearingVectors_t bearings;
    std::vector<LandmarkId> pointIds;

    std::size_t size() const { return pointIds.size(); }
    bool empty() const { return pointIds.empty(); }
};

/// @brief Unit bearing vectors for stereo aligned with landmark id's
struct StereoBearingSet {
    opengv::bearingVectors_t left;
    opengv::bearingVectors_t right;
    std::vector<LandmarkId> pointIds;

    std::size_t size() const { return pointIds.size(); }
    bool empty() const { return pointIds.empty(); }
};

/// @brief Unit bearing vectors for KF-LR + CF-L aligned with landmark id's 
struct StereoTrackBearings {
    opengv::bearingVectors_t kfLeft;
    opengv::bearingVectors_t kfRight;
    opengv::bearingVectors_t cfLeft;
    std::vector<LandmarkId> pointIds;

    std::size_t size() const { return pointIds.size(); }
    bool empty() const { return pointIds.empty(); }
};

/// @brief Bearing vector to normalisedm point on image plane
/// @paragraph A bearing is f = n / ||n|| with n = K^-1 [u v 1]^T = [x y 1]^T 
///            Rescaling f so its z component is 1 gives n back exactly
inline Vec3 toNormalised(const opengv::bearingVector_t& bearing) {
    const double z = bearing.z();

    constexpr double kMinZ = 1e-12;
    if (!(z > kMinZ) || !bearing.allFinite()) {
        throw std::domain_error(
            "bepnp::toNormalised: bearing has no image-plane intersection "
            "(z = " + std::to_string(z) + ")");
    }
    return Vec3(bearing.x() / z, bearing.y() / z, 1.0);
}

} // namespace bepnp