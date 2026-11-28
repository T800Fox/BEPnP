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

}