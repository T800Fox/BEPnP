#pragma once

#include <cstdint>
#include<vector>

#include "bepnp/core/types.hpp"

namespace bepnp {

struct Frame {
    int frameId = -1;

    Matrix2Xd imagePts;

    Matrix3Xd worldPts;

    // N per-point
    std::vector<double> scales;

    // landmark ids
    std::vector<LandmarkId> pointIds;

    std::vector<std::uint8_t> outliers;

    Eigen::Index size() const {
        return static_cast<Eigen::Index>(pointIds.size());
    }

    bool empty() const { return pointIds.empty(); }
};

}