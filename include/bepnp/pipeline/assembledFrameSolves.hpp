#pragma once

#include <string>
#include <>

#include <opengv/relative_pose/CentralRelativeAdapter.hpp>
#include <opengv/central_pose/CentralAbsoluteAdapter.hpp>

#include <opengv/triangulation/methods.hpp>

#include <opengv/sac/Ransac.hpp>
#include <opengv/sac_problems/absolute_pose/AbsolutePoseSacProblem.hpp>

#include "bepnp/core/bearings.hpp"
#include "bepnp/core/frame.hpp"
#include "bepnp/core/stereo_frame.hpp"

#include "bepnp/uncertainty_gv/BiasElimAbsolutePoseProblem.hpp"
#include "bepnp/uncertainty_gv/NoisyStereoTriangulation.hpp"
#include "bepnp/uncertainty_gv/WhitenedPoseRefinement.hpp"
#include "bepnp/uncertainty_gv/L1AbsolutePose.hpp"
#include "bepnp/uncertainty_gv/adapters/BiasElimAbsoluteAdapter.hpp"
#include "bepnp/uncertainty_gv/adapters/NoisyStereoCentralRelativeAdapter.hpp"

namespace bepnp {

namespace pipeline {

/// @brief KF CF Solve Using OV2 inlier data
/// @param frameId 
/// @param kf Stereo pair object for Key Frame
/// @param frame Current Frame object
/// @param rel pointer for SE(3) pose between Key and Current Left
/// @param info solve diagnostics
/// @param numTracked pointer for tracked point count
/// @param numUsed pointer for count used in solve after filtering
/// @return successful?
bool kittiOv2InlierSolve(
    int frameId, 
    const bepnp::StereoFrame& kf,
    const bepnp::Frame& frame, Mat4& rel, 
    bepnp::Calibration calib,
    std::string& info,
    std::size_t& numTracked, 
    std::size_t& numUsed
);

/// @brief KF CF Solve Purely from corres
bool kittiScratchSolve(
    int frameId,
    const bepnp::StereoFrame& kf,
    const bepnp::Frame& frame, Mat4& rel, 
    bepnp::Calibration calib,
    std::string& info,
    std::size_t& numTracked, 
    std::size_t& numUsed
)

} // namespace pipepline

} // namespace bepnp