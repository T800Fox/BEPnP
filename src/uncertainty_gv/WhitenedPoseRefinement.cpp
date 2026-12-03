#include "bepnp/uncertainty_gv/WhitenedPoseRefinement.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <unsupported/Eigen/LevenbergMarquardt>

#include "bepnp/core/bearings.hpp"

namespace bepnp
{
namespace
{

using detail::Mat2;
using detail::Mat23;
using Whitening = std::vector<Mat2, Eigen::aligned_allocator<Mat2>>;

constexpr std::size_t kMinCorrespondences = 6;

// NOTE: same helpers as in EpipolarBundleAdjustment.cpp. MATLAB uses expm/logm
//       on the skew matrix, which is the same map.
Mat3 skew(const Vec3& s) {
    Mat3 S;
    S << 0.0, -s.z(), s.y(),
         s.z(), 0.0, -s.x(),
         -s.y(), s.x(), 0.0;
    return S;
}

Mat3 so3_exp(const Vec3& w) {
    const double angle = w.norm();
    if (angle < 1e-12) {
        return Mat3::Identity() + skew(w);
    }
    return Eigen::AngleAxisd(angle, w / angle).toRotationMatrix();
}

Vec3 so3_log(const Mat3& R) {
    const Eigen::AngleAxisd aa(R);
    return aa.angle() * aa.axis();
}

double rotationAngleDeg(const Mat3& A, const Mat3& B) {
    const double c = std::clamp(((A.transpose() * B).trace() - 1.0) / 2.0, -1.0, 1.0);
    return std::acos(c) * 180.0 / M_PI;
}

/// Least-squares functor for Eigen's Levenberg-Marquardt (MATLAB myfun2).
/// Parameters x = [w; t], R_cw = exp([w]x), t_cw = t (MATLAB kexi).
struct WhitenedCost : Eigen::DenseFunctor<double> {
    WhitenedCost(const std::vector<Vec3>* points,
                 const std::vector<Vec2>* observations,
                 const std::vector<Mat3, Eigen::aligned_allocator<Mat3>>* covariances,
                 const Whitening* fixedWhitening,
                 const WhitenedLMOptions* options)
        : Eigen::DenseFunctor<double>(6, static_cast<int>(2 * points->size())),
          points_(points),
          observations_(observations),
          covariances_(covariances),
          fixed_(fixedWhitening),
          options_(options) {}

    int operator()(const InputType& x, ValueType& fvec) const {
        const Mat3 R = so3_exp(x.head<3>());
        const Vec3 t = x.tail<3>();
        const double delta = options_->tlsDelta;
        for (std::size_t i = 0; i < points_->size(); ++i) {
            const Vec3& P = (*points_)[i];
            Mat2 W = (*fixed_)[i];
            if (options_->recomputeWhitening) {
                Mat2 Wi;
                if (detail::whiteningMatrix(R, t, P, (*covariances_)[i], Wi)) {
                    W = Wi;
                }
            }
            const Vec3 X = R * P + t;
            const Vec2 d = W * ((*observations_)[i] - X.head<2>() / X.z());
            // MATLAB truncate_loss returns min(|d|, delta) / delta. Keeping the
            // sign of d gives the same squared cost, but stays differentiable
            // at d = 0 for the finite-difference Jacobian.
            const auto row = static_cast<Eigen::Index>(2 * i);
            fvec(row) = std::clamp(d.x(), -delta, delta) / delta;
            fvec(row + 1) = std::clamp(d.y(), -delta, delta) / delta;
        }
        return 0;
    }

    /// Forward-difference Jacobian with lsqnonlin's default step,
    /// h_j = sqrt(eps) * max(|x_j|, 1) (FiniteDifferenceStepSize, TypicalX = 1).
    /// NOTE: Eigen's NumericalDiff uses h_j = sqrt(eps) * |x_j|. For the small
    ///       rotation parameters that step is ~1e-10 and round-off swamps the
    ///       derivative; LM then stalls in the rotation/translation valley.
    int df(const InputType& x, JacobianType& fjac) const {
        const double sqrtEps = std::sqrt(std::numeric_limits<double>::epsilon());
        ValueType f0(values());
        ValueType f1(values());
        operator()(x, f0);
        InputType xh = x;
        for (Eigen::Index j = 0; j < x.size(); ++j) {
            const double h = sqrtEps * std::max(std::abs(x(j)), 1.0);
            xh(j) = x(j) + h;
            operator()(xh, f1);
            fjac.col(j) = (f1 - f0) / h;
            xh(j) = x(j);
        }
        return 0;
    }

    const std::vector<Vec3>* points_;
    const std::vector<Vec2>* observations_;
    const std::vector<Mat3, Eigen::aligned_allocator<Mat3>>* covariances_;
    const Whitening* fixed_;
    const WhitenedLMOptions* options_;
};

WhitenedLMResult rejected(WhitenedLMResult r, const Mat3& R0, const Vec3& t0,
                          const std::string& reason) {
    r.R_cw = R0;
    r.t_cw = t0;
    r.R_wc = R0.transpose();
    r.t_wc = -R0.transpose() * t0;
    r.accepted = false;
    r.rejectReason = reason;
    return r;
}

} // namespace

opengv::transformation_t WhitenedLMResult::transformation() const {
    opengv::transformation_t T;
    T.leftCols<3>() = R_wc;
    T.col(3) = t_wc;
    return T;
}

namespace detail
{

Mat23 projectionJacobian(const Mat3& R_cw, const Vec3& t_cw, const Vec3& P) {
    // J = (e3' X H R - H X e3' R) / (e3' X)^2, X = R P + t, H = [I2 0]
    const Vec3 X = R_cw * P + t_cw;
    const double z = X.z();
    Mat23 J;
    J.row(0) = (z * R_cw.row(0) - X.x() * R_cw.row(2)) / (z * z);
    J.row(1) = (z * R_cw.row(1) - X.y() * R_cw.row(2)) / (z * z);
    return J;
}

bool whiteningMatrix(const Mat3& R_cw, const Vec3& t_cw, const Vec3& P,
                     const Mat3& Sigma_P, Mat2& W) {
    const Mat23 J = projectionJacobian(R_cw, t_cw, P);
    Mat2 S = J * Sigma_P * J.transpose();
    S = 0.5 * (S + S.transpose());
    if (!S.allFinite()) {
        return false;
    }
    const Eigen::SelfAdjointEigenSolver<Mat2> es(S);
    const Eigen::Vector2d lambda = es.eigenvalues();
    if (!(lambda.minCoeff() > 0.0)) {
        return false;
    }
    W = es.eigenvectors() * lambda.cwiseSqrt().cwiseInverse().asDiagonal() *
        es.eigenvectors().transpose();
    return W.allFinite();
}

Eigen::VectorXd whitenedResiduals(
    const std::vector<Vec3>& points,
    const std::vector<Vec2>& observations,
    const std::vector<Mat2, Eigen::aligned_allocator<Mat2>>& whitening,
    const Mat3& R_cw, const Vec3& t_cw
) {
    Eigen::VectorXd d(static_cast<Eigen::Index>(2 * points.size()));
    for (std::size_t i = 0; i < points.size(); ++i) {
        const Vec3 X = R_cw * points[i] + t_cw;
        d.segment<2>(static_cast<Eigen::Index>(2 * i)) =
            whitening[i] * (observations[i] - X.head<2>() / X.z());
    }
    return d;
}

} // namespace detail

namespace absolute_pose
{

WhitenedLMResult optimize_nonlinear_whitened(
    const BiasElimAbsoluteAdapter& adapter,
    const WhitenedLMOptions& options
) {
    std::vector<int> all(adapter.getNumberCorrespondences());
    std::iota(all.begin(), all.end(), 0);
    return optimize_nonlinear_whitened(adapter, all, options);
}

WhitenedLMResult optimize_nonlinear_whitened(
    const BiasElimAbsoluteAdapter& adapter,
    const std::vector<int>& indices,
    const WhitenedLMOptions& options
) {
    const std::size_t n = indices.size();
    if (n < kMinCorrespondences) {
        throw std::invalid_argument(
            "optimize_nonlinear_whitened: need at least " +
            std::to_string(kMinCorrespondences) + " correspondences, got " +
            std::to_string(n));
    }
    const std::size_t total = adapter.getNumberCorrespondences();
    for (const int idx : indices) {
        if (idx < 0 || static_cast<std::size_t>(idx) >= total) {
            throw std::invalid_argument(
                "optimize_nonlinear_whitened: index " + std::to_string(idx) +
                " out of range [0, " + std::to_string(total) + ")");
        }
    }
    if (!(options.tlsDelta > 0.0)) {
        throw std::invalid_argument("optimize_nonlinear_whitened: tlsDelta must be > 0");
    }

    // Start pose: adapter holds CF-L in KF-L (OpenGV); MATLAB works with KF-L -> CF-L.
    const Mat3 R0 = adapter.getR().transpose();
    const Vec3 t0 = -R0 * adapter.gett();

    WhitenedLMResult result;
    result.numCorrespondences = n;

    // --- Gather points (KF-L), normalised observations (CF-L) and covariances ---
    std::vector<Vec3> P(n);
    std::vector<Vec2> z(n);
    std::vector<Mat3, Eigen::aligned_allocator<Mat3>> S(n);
    try {
        for (std::size_t i = 0; i < n; ++i) {
            const auto idx = static_cast<std::size_t>(indices[i]);
            P[i] = adapter.getPoint(idx);
            z[i] = toNormalised(adapter.getBearingVector(idx)).head<2>();
            S[i] = adapter.getCovariance(idx);
        }
    } catch (const std::domain_error& e) {
        return rejected(result, R0, t0, e.what());
    }

    // --- Whitening at the start pose (MATLAB cov_PP_inv, fixed during LM) ---
    Whitening W(n);
    for (std::size_t i = 0; i < n; ++i) {
        if ((R0 * P[i] + t0).z() <= 0.0) {
            return rejected(result, R0, t0,
                            "point " + std::to_string(indices[i]) +
                                " is behind CF-L at the start pose");
        }
        if (!detail::whiteningMatrix(R0, t0, P[i], S[i], W[i])) {
            return rejected(result, R0, t0,
                            "projected covariance of point " +
                                std::to_string(indices[i]) +
                                " is not positive definite");
        }
    }

    // --- Levenberg-Marquardt over [log(R)^v; t] (MATLAB lsqnonlin, 'levenberg-marquardt') ---
    WhitenedCost cost(&P, &z, &S, &W, &options);
    Eigen::VectorXd x(6);
    x.head<3>() = so3_log(R0);
    x.tail<3>() = t0;

    Eigen::VectorXd f(cost.values());
    cost(x, f);
    result.initialCost = f.squaredNorm();

    Eigen::LevenbergMarquardt<WhitenedCost> lm(cost);
    lm.setXtol(options.xtol);
    lm.setFtol(options.ftol);
    lm.setMaxfev(options.maxfev);
    result.status = static_cast<int>(lm.minimize(x));
    result.iterations = static_cast<int>(lm.iterations());

    cost(x, f);
    result.finalCost = f.squaredNorm();

    const Mat3 R = so3_exp(x.head<3>());
    const Vec3 t = x.tail<3>();
    result.R_cw = R;
    result.t_cw = t;
    result.R_wc = R.transpose();
    result.t_wc = -R.transpose() * t;
    result.translationChange = (result.t_wc - adapter.gett()).norm();
    result.rotationChangeDeg = rotationAngleDeg(R0, R);

    // --- Guard ---
    if (!x.allFinite() || !std::isfinite(result.finalCost)) {
        return rejected(result, R0, t0, "non-finite result");
    }
    if (result.finalCost > result.initialCost) {
        return rejected(result, R0, t0, "cost increased");
    }
    if (options.maxTranslationChange > 0.0 &&
        result.translationChange > options.maxTranslationChange) {
        return rejected(result, R0, t0,
                        "pose moved " + std::to_string(result.translationChange) +
                            " m (limit " +
                            std::to_string(options.maxTranslationChange) + " m)");
    }
    return result;
}

} // namespace absolute_pose
} // namespace bepnp