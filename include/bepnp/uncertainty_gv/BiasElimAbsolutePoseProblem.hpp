#pragma once

#include <cstddef>
#include <vector>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <string>

#include <Eigen/Dense>

#include <opengv/types.hpp>

#include "bepnp/core/bearings.hpp"
#include "bepnp/uncertainty_gv/adapters/BiasElimAbsoluteAdapter.hpp"

namespace bepnp
{

/// @brief Wraps outputs from EIV bias elim pnp solve
/// NOTE: Full disclosure, bit confused by what the difference/value of the two 
///       R,t pairs are. Ideally will wait for the solver to be implemented and 
///       make a call then... make a call
struct BiasElimPoseResult {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    // pose of CF-L in frame of KF-L, follows openGV pose convention
    opengv::rotation_t R_wc = opengv::rotation_t::Identity();
    opengv::translation_t t_wc = opengv::translation_t::Zero();

    // mapping to bring points from KF-L to frame of CF-L, MATLAB EIV native output
    opengv::rotation_t R_cw = opengv::rotation_t::Identity();
    opengv::translation_t t_cw = opengv::translation_t::Zero();
    
    // how 'big' has the bias correction been : 100 * trace(delta_ATA) / trace(ATA)
    double biasRatioPercent = 0.0;

    // number of points used in the solve
    std::size_t numCorrespondences = 0;

    // [R_wc | t_wc] as an OpenGV 3x4 transformation.
    opengv::transformation_t transformation() const;
};

struct BiasElimOptions
{
    // Per-point weight w_i = 1 / z_i^exponent, with z_i the point's depth in KF-L frame
    double depthWeightExponent = 1.5;
};

class BiasElimAbsolutePoseProblem {
    public:
        // 11 unknowns, 2 equations per correspondance
        static constexpr std::size_t kMinCorrespondances = 6;

        explicit BiasElimAbsolutePoseProblem(
            const BiasElimAbsoluteAdapter& adapter,
            const BiasElimOptions& options = {}
        );

        /// @brief Solves with every correspondance in given adapter
        BiasElimPoseResult solve() const;

        /// @brief Solve with selected correpondances in given adapter
        BiasElimPoseResult solve(const std::vector<int>& indices) const;
        
        const BiasElimOptions& options() const { return _options; }

    private:
        const BiasElimAbsoluteAdapter& _adapter;
        BiasElimOptions _options;
};

} // namespace bepnp
