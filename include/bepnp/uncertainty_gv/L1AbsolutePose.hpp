#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <string>
#include <cstddef>
#include <vector>

#include <Eigen/Dense>

#include <opengv/absolute_pose/CentralAbsoluteAdapter.hpp>
#include <opengv/types.hpp>

#include "bepnp/core/bearings.hpp"
#include "bepnp/core/types.hpp"

namespace bepnp {

namespace absolute_pose {

struct L1Options 
{
    int maxIterations = 50; // IRLS
    double epsilon = 1e-9;
    double tolerance = 1e-10;
};

struct L1PnPResult {
    opengv::rotation_t R_wc, R_cw;
    opengv::translation_t t_wc, t_cw;
    int iterations = 0;
    bool converged = false;

    // sum_i |A theta - b|_i @ returned theta
    double l1Cost = 0.0;
    std::size_t numCorrespondances = 0;
};

/// @brief Iterative PnP solver using L1 Norm for fit 
/// @para unweighted 2n x 11 linear system, L1 fit by IRLS (L1_norm_PnP + L1_norm_opt_lp)
/// @para 'Vibe-Transcribed' 
L1PnPResult L1Pnp(
    const opengv::absolute_pose::AbsoluteAdapterBase& adapter,
    const std::vector<int>& indices,
    const L1Options& = {}
);

/// @brief Per Correspondance reproj. error given pose
/// @para 'Vibe-Transcribed'
/// @returns reprojection errors in index aligned vector 
std::vector<double> reprojectionErrors(
    const opengv::absolute_pose::AbsoluteAdapterBase& adapter,
    const opengv::transformation_t& T_wc,
    const std::vector<int>& indices
);

/// @brief Run L1 Norm PnP then carve out indexes that suit hypothesis w/ ratio
/// @para 'Vibe-Transcribed' 
std::vector<int> trimByL1Fit(
    const opengv::absolute_pose::AbsoluteAdapterBase& adapter,
    double ratio = 0.1,
    const L1Options& = {}
);


} // namespace absolute_pose



} // namespace bepnp