#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Core>

#include <opengv/types.hpp>

#include "bepnp/core/types.hpp"
#include "bepnp/uncertainty_gv/adapters/BiasElimAbsoluteAdapter.hpp"

namespace bepnp
{

/// @brief Which residual the whitened refinement minimises.
/// NOTE: Only the image-plane residual of weighted_pose_est_three_views_add_3D_uncertainty11.m
///       is implemented. The enum leaves room for an MLPnP-style tangent-space
///       residual (Urban et al. 2016) later on.
enum class WhitenedResidual {
    ImagePlane,  // d_i = Sigma_z,i^(-1/2) (z_i - pi(R P_i + t)), MATLAB step 8h
};

struct WhitenedLMOptions
{
    WhitenedResidual residual = WhitenedResidual::ImagePlane;

    // Truncation of the whitened residual, min(|d|, delta) / delta.
    // MATLAB opts.pnpTlsDelta = 1e3, which effectively never truncates.
    double tlsDelta = 1e3;

    // MATLAB computes Sigma_z = J Sigma_P J' once, at the starting (EIV) pose,
    // and keeps it fixed. true re-evaluates J at every cost evaluation.
    bool recomputeWhitening = false;

    // Eigen LevenbergMarquardt settings, set to lsqnonlin's defaults
    // (StepTolerance = FunctionTolerance = 1e-6, MaxIterations = 400).
    double xtol = 1e-6;
    double ftol = 1e-6;
    int maxfev = 400;

    // --- Guard (not in MATLAB) ---
    // If the refined camera position moves further than this from the start,
    // the start pose is kept and the result is marked not accepted.
    // <= 0 turns the check off (MATLAB accepts every refinement).
    double maxTranslationChange = 1.0;  // m
};

/// @brief Output of the whitened refinement. Same pose conventions as BiasElimPoseResult.
struct WhitenedLMResult {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    // pose of CF-L in frame of KF-L, OpenGV convention (what gets chained)
    opengv::rotation_t R_wc = opengv::rotation_t::Identity();
    opengv::translation_t t_wc = opengv::translation_t::Zero();

    // maps KF-L points into CF-L (MATLAB R_GN, t_GN)
    opengv::rotation_t R_cw = opengv::rotation_t::Identity();
    opengv::translation_t t_cw = opengv::translation_t::Zero();

    // sum of squared truncated, scaled residuals (lsqnonlin's resnorm)
    double initialCost = 0.0;
    double finalCost = 0.0;

    // how far the refinement moved the pose from the start
    double translationChange = 0.0;  // m, CF-L position in KF-L
    double rotationChangeDeg = 0.0;

    int iterations = 0;
    int status = 0;  // Eigen::LevenbergMarquardtSpace::Status
    std::size_t numCorrespondences = 0;

    // false: the guard fired and the pose above is the start pose
    bool accepted = true;
    std::string rejectReason;

    opengv::transformation_t transformation() const;
};

namespace absolute_pose
{

/// @brief Covariance-whitened Levenberg-Marquardt refinement of an absolute pose,
///        port of the "weighted pnp iteration" in
///        weighted_pose_est_three_views_add_3D_uncertainty11.m (step 8h).
/// @paragraph Follows opengv::absolute_pose::optimize_nonlinear: the start pose is
///            read from adapter.getR() / adapter.gett() (pose of CF-L in KF-L), so
///            set them from the BEPnP result first.
/// @paragraph Never throws for numerical trouble: a refinement that fails or trips
///            the guard returns the start pose with accepted = false. Throws
///            std::invalid_argument for bad indices or fewer than 6 of them.
WhitenedLMResult optimize_nonlinear_whitened(
    const BiasElimAbsoluteAdapter& adapter,
    const std::vector<int>& indices,
    const WhitenedLMOptions& options = {}
);

/// @brief As above, with every correspondence in the adapter.
WhitenedLMResult optimize_nonlinear_whitened(
    const BiasElimAbsoluteAdapter& adapter,
    const WhitenedLMOptions& options = {}
);

} // namespace absolute_pose

namespace detail
{

using Mat2 = Eigen::Matrix2d;
using Mat23 = Eigen::Matrix<double, 2, 3>;

/// @brief Jacobian of pi(R P + t) w.r.t. P, with pi([x y z]) = [x/z, y/z] (MATLAB "J").
Mat23 projectionJacobian(const Mat3& R_cw, const Vec3& t_cw, const Vec3& P);

/// @brief Sigma_z^(-1/2) for Sigma_z = J Sigma_P J' (symmetric inverse square root,
///        MATLAB cov_PP(:, 2i-1:2i)^(-0.5)). Returns false if Sigma_z is not
///        positive definite or not finite.
bool whiteningMatrix(const Mat3& R_cw, const Vec3& t_cw, const Vec3& P,
                     const Mat3& Sigma_P, Mat2& W);

/// @brief Stacked whitened residuals [d_1; d_2; ...], d_i = W_i (z_i - pi(R P_i + t)),
///        before truncation (MATLAB myfun2 without truncate_loss).
Eigen::VectorXd whitenedResiduals(
    const std::vector<Vec3>& points,
    const std::vector<Vec2>& observations,
    const std::vector<Mat2, Eigen::aligned_allocator<Mat2>>& whitening,
    const Mat3& R_cw, const Vec3& t_cw
);

} // namespace detail

} // namespace bepnp