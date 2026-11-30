#include "bepnp/uncertainty_gv/BiasElimAbsolutePoseProblem.hpp"

namespace bepnp
{
namespace 
{

using Mat11 = Eigen::Matrix<double, 11, 11>;
using Vec11 = Eigen::Matrix<double, 11, 1>;
using Row11 = Eigen::Matrix<double, 1, 11>;

/*
verbatim claude -> 
    Unknown vector layout (0-based; EIV_PnP2 is 1-based):
    theta[0..2]  third row of R   (scaled, centred on P_bar)
    theta[3..5]  first row of R
    theta[6]     t_x
    theta[7..9]  second row of R
    theta[10]    t_y
    t_z is recovered afterwards from the centroid: t_z = 1 - theta[0..2] . P_bar
*/
constexpr Eigen::Index kR3 = 0;
constexpr Eigen::Index kR1 = 3;
constexpr Eigen::Index kTx = 6;
constexpr Eigen::Index kR2 = 7;
constexpr Eigen::Index kTy = 10;

} // namespace 

opengv::transformation_t BiasElimPoseResult::transformation() const {
    opengv::transformation_t T;
    T.leftCols<3>() = R_wc;
    T.col(3) = t_wc;
    return T;
}

BiasElimAbsolutePoseProblem::BiasElimAbsolutePoseProblem(
    const BiasElimAbsoluteAdapter& adapter, 
    const BiasElimOptions& options
) : _adapter(adapter), _options(options) {}

BiasElimPoseResult BiasElimAbsolutePoseProblem::solve() const {
  std::vector<int> all(_adapter.getNumberCorrespondences());
  std::iota(all.begin(), all.end(), 0);
  return solve(all);
}

BiasElimPoseResult BiasElimAbsolutePoseProblem::solve(
    const std::vector<int>& indices
) const {
    const std::size_t n = indices.size();
    if (n < kMinCorrespondances) {
        throw std::invalid_argument(
            "BiasElimAbsolutePoseProblem::solve: need at least " +
            std::to_string(kMinCorrespondances) + " correspondences, got " +
            std::to_string(n)
        );
    }

    const std::size_t total = _adapter.getNumberCorrespondences();
    for (const int idx : indices) {
        if (idx < 0 || static_cast<std::size_t>(idx) >= total) {
            throw std::invalid_argument(
                "BiasElimAbsolutePoseProblem::solve: index " + std::to_string(idx) +
                " out of range [0, " + std::to_string(total) + ")"
            );
        }
    }

    // --- Gather world points (P), normalised image coords (z) and weights (w) ---
    // (MATLAB: P = pt_3d, z = z_h(1:2,:), w = 1 ./ z_depth.^1.5)
    std::vector<Vec3> P(n);
    std::vector<Vec2> z(n);
    std::vector<double> w(n);
    Vec3 P_bar = Vec3::Zero();
    for (std::size_t i = 0; i < n; ++i) {
        const auto idx = static_cast<std::size_t>(indices[i]);
        P[i] = _adapter.getPoint(idx);
        z[i] = toNormalised(_adapter.getBearingVector(idx)).head<2>();

        const double depth = P[i].z();
        if (depth <= 0.0 || !P[i].allFinite()) {
            throw std::domain_error(
                "BiasElimAbsolutePoseProblem::solve: point " + std::to_string(idx) +
                " has non-positive depth (z = " + std::to_string(depth) + ")"
            );
        }

        w[i] = 1.0 / std::pow(depth, _options.depthWeightExponent);
        P_bar += P[i];
    }
    const double inv_n = 1.0 / static_cast<double>(n);
    P_bar *= inv_n;

    // --- Normal equations: ATA = A'A / n, ATb = A'b / n ---
    // Each correspondence contributes two rows of A (never formed explicitly):
    //   [-w u (P - P_bar)',  w P',  w,  0 0 0 0      ]   b = w u
    //   [-w v (P - P_bar)',  0 0 0 0,   w P',  w     ]   b = w v
    Mat11 ATA = Mat11::Zero();
    Vec11 ATb = Vec11::Zero();
    for (std::size_t i = 0; i < n; ++i)
    {
        const Vec3 Pc = P[i] - P_bar;
        const double wi = w[i];

        Row11 a1 = Row11::Zero();
        a1.segment<3>(kR3) = -wi * z[i].x() * Pc.transpose();
        a1.segment<3>(kR1) = wi * P[i].transpose();
        a1(kTx) = wi;

        Row11 a2 = Row11::Zero();
        a2.segment<3>(kR3) = -wi * z[i].y() * Pc.transpose();
        a2.segment<3>(kR2) = wi * P[i].transpose();
        a2(kTx) = wi;

        ATA.noalias() += a1.transpose() * a1 + a2.transpose() * a2;
        ATb.noalias() += a1.transpose() * (wi * z[i].x()) +
                         a2.transpose() * (wi * z[i].y());
    }
    ATA *= inv_n;
    ATb *= inv_n;

    // --- Setup delta_ATA ---
    Mat11 D = Mat11::Zero();
    for (std::size_t i = 0; i < n; ++i)
    {
        const Mat3 Sigma = _adapter.getCovariance(static_cast<std::size_t>(indices[i]));
        const double w2 = w[i] * w[i];
        const double u = z[i].x();
        const double v = z[i].y();

        D.block<3, 3>(kR3, kR3) += w2 * z[i].squaredNorm() * Sigma / 2.0;
        D.block<3, 3>(kR3, kR1) -= w2 * u * Sigma;
        D.block<3, 3>(kR3, kR2) -= w2 * v * Sigma;
        D.block<3, 3>(kR1, kR1) += w2 * Sigma / 2.0;
        D.block<3, 3>(kR2, kR2) += w2 * Sigma / 2.0;
    }
    D *= inv_n;
    const Mat11 delta_ATA = D + D.transpose();

    // --- Bias Eliminated solve: theta = (ATA - delta_ATA) / ATb ---
    const Mat11 M = ATA - delta_ATA;
    const Vec11 theta = M.colPivHouseholderQr().solve(ATb);
    if (!theta.allFinite()) {
        throw std::runtime_error(
            "BiasElimAbsolutePoseProblem::solve: degenerate system (non-finite "
            "solution)"
        );
    }

    BiasElimPoseResult out;
    out.numCorrespondences = n;
    out.biasRatioPercent = 100.0 * delta_ATA.trace() / ATA.trace();

    // --- Recover R, t (scaled), fix sign and scale, then project into SO(3) ---
    Mat3 R_tilde;
    R_tilde.row(0) = theta.segment<3>(kR1).transpose();
    R_tilde.row(1) = theta.segment<3>(kR2).transpose();
    R_tilde.row(2) = theta.segment<3>(kR3).transpose();
    Vec3 t_tilde(theta(kTx), theta(kTy),
                1.0 - theta.segment<3>(kR3).dot(P_bar));

    const double det = R_tilde.determinant();
    if (std::abs(det) <= 0.0 || !std::isfinite(det)) {
        throw std::runtime_error(
            "BiasElimAbsolutePoseProblem::solve: degenerate configuration "
            "(singular rotation estimate)"
        );
    }
    const double sign = det > 0.0 ? 1.0 : -1.0;
    R_tilde *= sign;
    t_tilde *= sign;

    // det(R_tilde) is now positive, remove the unknown scale.
    const double scale = std::cbrt(R_tilde.determinant());
    R_tilde /= scale;
    const Vec3 t_cw = t_tilde / scale;

    // Nearest rotation: U diag(1, 1, det(U V')) V'
    const Eigen::JacobiSVD<Mat3> svd(
        R_tilde,
        Eigen::ComputeFullU | Eigen::ComputeFullV
    );
    const Mat3& U = svd.matrixU();
    const Mat3& V = svd.matrixV();
    Vec3 s(1.0, 1.0, (U * V.transpose()).determinant());
    const Mat3 R_cw = U * s.asDiagonal() * V.transpose();

    out.R_cw = R_cw;
    out.t_cw = t_cw;
    out.R_wc = R_cw.transpose();
    out.t_wc = -R_cw.transpose() * t_cw;
    return out;
}

} // namespace bepnp
