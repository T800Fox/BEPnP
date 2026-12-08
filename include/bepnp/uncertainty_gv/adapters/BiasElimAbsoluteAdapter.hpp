#pragma once

#include <cstddef>
#include <cassert>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include <numeric>

#include <opengv/absolute_pose/CentralAbsoluteAdapter.hpp>
#include <opengv/types.hpp>

#include "bepnp/core/types.hpp"

namespace bepnp {

/// @brief Central Absolute Pose adapter that also carries a 3x3 covariance for each point
/// @paragraph Triangulated points are in the frame of KF-L while being observed from CF-L.
/// @paragraph Currently getWeight is inherited and returns 1.0 as the weighting is handled in the solver,
/// @paragraph though in future it could be cleaner to handle it in here...
class BiasElimAbsoluteAdapter : public opengv::absolute_pose::CentralAbsoluteAdapter {
    protected:
        using AbsoluteAdapterBase::_R;
        using AbsoluteAdapterBase::_t;

    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        /// @param bearingVectors unit bearings as observed from CF-L
        /// @param points 3D points triangulated in the frame of KF-L
        /// @param covariances 3x3 covariance of each point in frame of KF-L
        BiasElimAbsoluteAdapter(
            const opengv::bearingVectors_t& bearingVectors,
            const opengv::points_t& points,
            const covariances_t& covariances
        );

        // As above, w/ prior rotation (viewpoint -> world)
        BiasElimAbsoluteAdapter(
            const opengv::bearingVectors_t& bearingVectors,
            const opengv::points_t& points,
            const covariances_t& covariances,
            const opengv::rotation_t& R
        );

        // As above, with a prior known pose
        BiasElimAbsoluteAdapter(const opengv::bearingVectors_t& bearingVectors,
                                const opengv::points_t& points,
                                const covariances_t& covariances,
                                const opengv::translation_t& t,
                                const opengv::rotation_t& R);

        ~BiasElimAbsoluteAdapter() override;

        // --- Covariance Extension ---
        covariance_t getCovariance(std::size_t index) const;

        // --- Index-mapped accessors (respect an active depth filter) ---
        opengv::bearingVector_t getBearingVector(std::size_t index) const override;
        opengv::point_t getPoint(std::size_t index) const override;
        std::size_t getNumberCorrespondences() const override;

        // --- Depth Filtering ---
        /// @brief Band-Pass Depth filter on points for correspondences
        std::size_t runDepthFilter(double minDepth, double maxDepth);
        // As above, using the stored vals
        std::size_t runDepthFilter();
        // Restore all correspondences.
        void resetDepthFilter();
        // Debug info
        double minDepth() const { return _minDepth; }
        double maxDepth() const { return _maxDepth; }
        std::size_t getNumberOriginalCorrespondences() const { return _points.size(); }

    private:
        void requireSameSize(
            const opengv::bearingVectors_t& bearings,
            const opengv::points_t& points,
            const covariances_t covariances
        );

        std::size_t originalIndex(std::size_t index) const;

        // default values match MATLAB
        double _minDepth = 0.5;
        double _maxDepth = 100.0;

        // indexes accepted by disparity/depth filter
        std::vector<std::size_t> _active;

    protected:
            const covariances_t& _covariances;
};
}  // namespace bepnp
