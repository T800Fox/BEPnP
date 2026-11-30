#include "bepnp/uncertainty_gv/NoisyStereoTriangulation.hpp"

#include <stdexcept>

#include "bepnp/core/bearings.hpp"

namespace bepnp {
namespace triangulation {
namespace {

constexpr std::size_t kMinPointsForVariance = 40;

Mat3 skew(const Vec3& v) {
    Mat3 S;
    S << 0.0, -v.z(), v.y(),
         v.z(), 0.0, -v.x(),
         -v.y(), v.x(), 0.0;
    return S;
}

double estimateVariance(const NoisyStereoCentralRelativeAdapter& adapter) {
    
    const std::size_t m = adapter.getNumberCorrespondences();
    if (m < kMinPointsForVariance) {
        throw std::invalid_argument("estimateVariance: Insufficient Samples for Estimate");
    }

    using Mat9 = Eigen::Matrix<double, 9, 9>;
    using Row9 = Eigen::Matrix<double, 1, 9>;

    Mat9 Q = Mat9::Zero();      
    Mat3 barY = Mat3::Zero();
    for (std::size_t i = 0; i < m; ++i) {
        const Vec3 y = toNormalised(
            adapter.getBearingVector1(i)
        );
        const Vec3 z = toNormalised(
            adapter.getBearingVector3(i)
        );

        // compute Kronecker prod. -> kron(z', y') = [z1*y', z2*y', z3*y']
        Row9 a;
        a << z.x() * y.transpose(), z.y() * y.transpose(), z.z() * y.transpose();
        Q.noalias() += a.transpose() * a;
        barY.noalias() += z * z.transpose();
    }

    const double inv_m = 1.0 / static_cast<double>(m);
    Q *= inv_m;
    barY *= inv_m;

    // Kronecker(barY, diag(1,1,0)) -> Only noise for 1st 2 entries of y
    Mat9 S = Mat9::Zero();
    for (Eigen::Index r = 0; r < 3; ++r) {
        for (Eigen::Index c = 0; c < 3; ++c) {
            S(3*r + 0, 3*c + 0) = barY(r,c);
            S(3*r + 1, 3*c + 1) = barY(r,c);
        }
    }

    const Mat9 QinvS = Q.colPivHouseholderQr().solve(S);
    const Eigen::EigenSolver<Mat9> es(QinvS, /*computeEigenvectors=*/false);
    const double lambda_max = es.eigenvalues().real().maxCoeff();
    if (lambda_max <= 0.0) {
        throw std::runtime_error(
            "estimateVariance: degenerative configuration"
        );
    }

    return 1.0 / lambda_max;
}

PointWithCovariance triangulateIndexAtVariance(
    const NoisyStereoCentralRelativeAdapter& adapter,
    std::size_t index,
    double variance
) {
    const Mat3 R = adapter.getR12().transpose();
    const Vec3 t = -R * adapter.gett12();
    const Vec3 y = toNormalised(
        adapter.getBearingVector1(index)
    );
    const Vec3 x = toNormalised(
        adapter.getBearingVector2(index)
    );

    const Mat3 Sy = skew(y);
    const Mat3 Sx = skew(x);

    // A = [Sy; Sx*R],  b = [0; -x × t],  P = (A'A)^-1 A'b
    // Expanded in 3x3 blocks (skew^T = -skew), so the 6x3 A is never formed:
    //   A'A = Sy'Sy + R'Sx'Sx R,   A'b = R' Sx' (-Sx t) = R' Sx Sx t
    const Mat3 SxR = Sx * R;
    const Mat3 AtA = Sy.transpose() * Sy + SxR.transpose() * SxR;
    const Vec3 Atb = R.transpose() * (Sx * (Sx * t));

    const Eigen::LDLT<Mat3> AtA_solver(AtA);
    if (AtA_solver.info() != Eigen::Success) {
        throw std::runtime_error(
            "triangulateIndexAtVariance: A'A not factorisable"
        );
    }

    PointWithCovariance out;
    out.point = AtA_solver.solve(Atb);
    const Vec3& P = out.point;

    // First-order uncertainty
    // d[v]_x / dv_k = [e_k]_x  -> MATLAB's M1, M2 (only 2 noisy coords).
    // For each noisy coordinate u, implicit differentiation of (A'A)P = A'b:
    //   dP/du = (A'A)^-1 ( d(A'b)/du - d(A'A)/du * P )
    Eigen::Matrix<double, 3, 2> Jx;  // dP / d(x_1, x_2)
    Eigen::Matrix<double, 3, 2> Jy;  // dP / d(y_1, y_2)
    for (Eigen::Index k = 0; k < 2; ++k) {
        const Mat3 Mk = skew(Vec3::Unit(k));

        const Mat3 dSxSx = Mk * Sx + Sx * Mk; // d(Sx Sx)/dx_k
        const Mat3 dSySy = Mk * Sy + Sy * Mk; // d(Sy Sy)/dy_k

        const Mat3 dAtA_x = -R.transpose() * dSxSx * R; // partial_ATA_x{k}
        const Vec3 dAtb_x = R.transpose() * dSxSx * t;  // partial_ATb_x{k}
        const Mat3 dAtA_y = -dSySy;                     // partial_ATA_y{k}

        Jx.col(k) = AtA_solver.solve(dAtb_x - dAtA_x * P);
        Jy.col(k) = AtA_solver.solve(-dAtA_y * P);
    }

    // Sigma_P = J diag(var I2, var I2) J' where J = [Jx Jy]
    out.covariance = variance * (Jx * Jx.transpose() + Jy * Jy.transpose());
    return out;
}

} // namespace

PointWithCovariance triangulateIndexWithCovariance(
    const NoisyStereoCentralRelativeAdapter& adapter,
    std::size_t index
) {
    return triangulateIndexAtVariance(
        adapter, 
        index, 
        estimateVariance(adapter)
    );
}


PointsWithCovariances splitPointsAndCovariances(
    const std::vector<PointWithCovariance>& pts
) {
    PointsWithCovariances out;
    out.points.reserve(pts.size());
    out.covariances.reserve(pts.size());
    for (const PointWithCovariance& p : pts) {
        out.points.push_back(p.point);
        out.covariances.push_back(p.covariance);
    }
    return out;
}


std::vector<PointWithCovariance> triangulateAllWithCovariance(
    const NoisyStereoCentralRelativeAdapter& adapter
) {
    const double variance = estimateVariance(adapter);

    std::vector<PointWithCovariance> out;
    out.reserve(adapter.getNumberCorrespondences());
    for (std::size_t i = 0; i < adapter.getNumberCorrespondences(); ++i) {
        out.push_back(triangulateIndexAtVariance(adapter, i, variance));
    }

    return out;
}

} // namespace triangulation
} // namespace bepnp