#pragma once

#include <cstddef>
#include <cassert>
#include <stdexcept>
#include <string>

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


    protected:
            const covariances_t& _covariances;
};
}  // namespace bepnp
