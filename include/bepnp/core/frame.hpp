#pragma once

#include <cstdint>
#include <vector>

#include "bepnp/core/bearings.hpp"
#include "bepnp/core/types.hpp"

namespace bepnp {

struct Calibration;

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

    /// Express every image point as a unit bearing vector in the camera frame,
    /// f = K^-1 [u v 1]^T / ||K^-1 [u v 1]^T||.
    ///
    /// The result keeps the frame's column order: `out.bearings[i]` belongs
    /// to `out.pointIds[i]`. With `inliersOnly`, points flagged in `outliers`
    /// are dropped (both bearing and id), mirroring `opts.useInliers` in
    /// `run_kitti_currentfeature.m`.
    BearingSet toBearingVectors(const Calibration& calib,
                                bool inliersOnly = false) const;

    /// Bearing vectors for the requested landmarks only, in the order given
    /// by `ids`: `out.bearings[i]` belongs to `ids[i]`. Use this to line the
    /// frame up against another view's id list.
    ///
    /// If an id occurs more than once in this frame, its first column is used.
    /// Throws std::out_of_range if a requested id is not in this frame.
    BearingSet toBearingVectors(const Calibration& calib,
                                const std::vector<LandmarkId>& ids) const;
};

}  // namespace bepnp