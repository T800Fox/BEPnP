#include "bepnp/uncertainty_gv/L1AbsolutePose.hpp"

namespace bepnp {

namespace absolute_pose {

namespace {

// Same 11 unknowns and ordering as EIV_PnP2 / BiasElimAbsolutePoseProblem:
//   theta = [r3 (3); r1 (3); t1; r2 (3); t2],  t3 = 1 - r3 . P_bar
constexpr Eigen::Index kR3 = 0;
constexpr Eigen::Index kR1 = 3;
constexpr Eigen::Index kTx = 6;
constexpr Eigen::Index kR2 = 7;
constexpr Eigen::Index kTy = 10;
constexpr Eigen::Index kUnknowns = 11;

constexpr std::size_t kMinCorrespondances = 6;

using Vec11 = Eigen::Matrix<double, 11,1>;
using RowsX11 = Eigen::Matrix<double, Eigen::Dynamic, 11>;
using Mat11 = Eigen::Matrix<double, 11, 11>;

void checkIndices(
    const opengv::absolute_pose::AbsoluteAdapterBase& adapter,
    const std::vector<int>& indices,
    const char* who
) {
    const std::size_t total = adapter.getNumberCorrespondences();
    for (const int idx : indices) {
        if (idx < 0 || static_cast<std::size_t>(idx) >= total) {
            throw std::invalid_argument(
                std::string(who) + ": index " + std::to_string(idx) +
                " out of range [0, " + std::to_string(total) + ")"
            );
        }
    }
}

/// @brief Sign, Scale and SO(3) from theta
/// @paragraph NOTE - Also implemented in 
///                   bepnp::BiasElimAbsolutePoseProblem::solve
///                   Ideally move to a helper module
void recoverPose(
    const Vec11& theta,
    const Vec3& P_bar, 
    L1PnPResult& out
) {
    Mat3 R_tilde;
    R_tilde.row(0) = theta.segment<3>(kR1).transpose();
    R_tilde.row(1) = theta.segment<3>(kR2).transpose();
    R_tilde.row(2) = theta.segment<3>(kR3).transpose();
    Vec3 t_tilde(theta(kTx), theta(kTy), 1.0 - theta.segment<3>(kR3).dot(P_bar));

    const double det = R_tilde.determinant();
    if (!(std::abs(det) > 0.0) || !std::isfinite(det)) {
        throw std::runtime_error(
            "L1PnP: degenerate configuration (singular rotation estimate)"
        );
    }

    const double sign = det > 0.0 ? 1.0 : -1.0;
    R_tilde *= sign;
    t_tilde *= sign;

    const double scale = std::cbrt(R_tilde.determinant());
    R_tilde /= scale;
    const Vec3 t_cw = t_tilde / scale;

    const Eigen::JacobiSVD<Mat3> svd(R_tilde, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const Mat3& U = svd.matrixU();
    const Mat3& V = svd.matrixV();
    const Vec3 s(1.0, 1.0, (U * V.transpose()).determinant());
    const Mat3 R_cw = U * s.asDiagonal() * V.transpose();
    
    out.R_cw = R_cw;
    out.t_cw = t_cw;
    out.R_wc = R_cw.transpose();
    out.t_wc = -R_cw.transpose() * t_cw;
}

// Verbatim Claude --> 
/// Weighted least squares min sum_i w_i (A theta - b)_i^2, solved by QR on
/// sqrt(w) A (the weights reach 1/epsilon near the L1 optimum, so the normal
/// equations would be badly conditioned).
Vec11 weightedSolve(
    const RowsX11& A,
    const Eigen::VectorXd& b,
    const Eigen::VectorXd& w
) {
    const Eigen::VectorXd sw = w.cwiseSqrt();
    const RowsX11 Aw = sw.asDiagonal() * A;
    const Eigen::VectorXd bw = sw.cwiseProduct(b);

    return Aw.colPivHouseholderQr().solve(bw);
}

// Verbatim Claude --> 
/// Exact L1 regression min_theta sum_i |a_i' theta - b_i| by vertex descent
/// (the simplex method specialised to L1, as in Barrodale & Roberts 1973).
///
/// A vertex is 11 "basis" rows B with zero residual: A_B theta = b_B.
/// Moving off basis row k in direction d = A_B^-1 (s e_k) changes the cost at
/// rate 1 + s * lambda_k, with lambda = A_B^-T g and g = sum_{i not in B} sign(r_i) a_i.
/// So the vertex is optimal iff |lambda_k| <= 1 for all k (the LP dual
/// certificate). Otherwise move along the best edge to the cost minimum on it
/// (a weighted-median breakpoint), where a new row joins the basis.
///
/// Starts from the 11 smallest residuals of `start`. Returns false if that
/// basis is singular or the step limit is reached.
bool l1VertexDescent(
    const RowsX11& A,
    const Eigen::VectorXd& b,
    const Vec11& start,
    Vec11& theta
) {
    const Eigen::Index m = A.rows();
    
    // initial basis, rows w/ smallest |r|
    const Eigen::VectorXd r0 = (A * start - b).cwiseAbs();
    std::vector<Eigen::Index> order(static_cast<std::size_t>(m));
    std::iota(order.begin(), order.end(), Eigen::Index{0});
    std::partial_sort(
        order.begin(),
        order.begin() + kUnknowns,
        order.end(),
        [&r0](Eigen::Index a, Eigen::Index c) { return r0(a) < r0(c); }
    );
    std::vector<Eigen::Index> basis(order.begin(), order.begin() + kUnknowns);
    std::vector<bool> inBasis(static_cast<std::size_t>(m), false);
    for (const Eigen::Index i : basis) inBasis[static_cast<std::size_t>(i)] = true;

    const auto scale = std::max(1.0, A.cwiseAbs().maxCoeff());
    const double zeroTol = 1e-12 * scale;
    const int maxSteps = static_cast<int>(10 * m);

    for (int step = 0; step < maxSteps; ++step) {
        Mat11 AB;
        Vec11 bB;
        for (Eigen::Index k = 0; k < kUnknowns; ++k) {
            AB.row(k) = A.row(basis[static_cast<std::size_t>(k)]);
            bB(k) = b(basis[static_cast<std::size_t>(k)]);
        }
        
        const Eigen::PartialPivLU<Mat11> lu(AB);
        if (!(std::abs(lu.determinant()) > 0.0)) return false;
        theta = lu.solve(bB);
        const Eigen::VectorXd r = A * theta - b;

        // dual certificate.
        Vec11 g = Vec11::Zero();
        for (Eigen::Index i = 0; i < m; i++) {
            if (inBasis[static_cast<std::size_t>(i)]) continue;
            if (r(i) > zeroTol) g += A.row(i).transpose();
            else if (r(i) < -zeroTol) g -= A.row(i).transpose();            
        }
        const Vec11 lambda = lu.transpose().solve(g);
        Eigen::Index k = 0;
        if (lambda.cwiseAbs().maxCoeff(&k) <= 1.0 + 1e-10) {
            return theta.allFinite();
        }

        // Edge leaving basis row k: A_B d = s e_k with s = -sign(lambda_k).
        Vec11 ek  = Vec11::Zero();
        ek(k) = lambda(k) > 0.0 ? -1.0 : 1.0;
        const Vec11 d = lu.solve(ek);
        const Eigen::VectorXd ad = A * d;

        // Cost along theta + t d: slope starts at 1 - |lambda_k| < 0 and rises by
        // 2|a_i' d| at each breakpoint t_i = -r_i / (a_i' d) > 0.
        std::vector<std::pair<double, Eigen::Index>> breaks;
        for (Eigen::Index i = 0; i < m; ++i) {
            if (inBasis[static_cast<std::size_t>(i)] || std::abs(ad(i)) <= zeroTol) continue;
            const double t = -r(i) / ad(i);
            if (t > 0.0) breaks.emplace_back(t, i);            
        }

        if (breaks.empty()) return false;  // unbounded edge: cannot happen for a full-rank fit
        std::sort(breaks.begin(), breaks.end());
        double slope = 1.0 - std::abs(lambda(k));
        Eigen::Index entering = breaks.back().second;
        for (const auto& [t, i] : breaks) {
            slope += 2.0 * std::abs(ad(i));
            if (slope >= 0.0) {
                entering = i;
                break;
            }
        }
        inBasis[static_cast<std::size_t>(basis[static_cast<std::size_t>(k)])] = false;
        basis[static_cast<std::size_t>(k)] = entering;
        inBasis[static_cast<std::size_t>(entering)] = true;
    }

    return false;
}

} // namespace

L1PnPResult L1Pnp(
    const opengv::absolute_pose::AbsoluteAdapterBase& adapter,
    const std::vector<int>& indices,
    const L1Options& options
) {
    const std::size_t n = indices.size();
    if (n < kMinCorrespondances) {
        throw std::invalid_argument(
            "L1Pnp: need at least " + std::to_string(kMinCorrespondances) +
            " correspondances, got " + std::to_string(n)
        );
    }
    checkIndices(adapter, indices, "L1Pnp");
    if (!(options.epsilon > 0.0) || options.maxIterations < 0) {
        throw std::invalid_argument("L1Pnp: epsilon must be > 0 and maxIterations >= 0");
    }

    // --- Gather points (P) and normalised observations (z) ---
    std::vector<Vec3> P(n);
    std::vector<Vec2> z(n);
    Vec3 P_bar = Vec3::Zero();
    for (std::size_t i = 0 ; i < n; ++i) {
        const auto idx = static_cast<std::size_t>(indices[i]);
        P[i] = adapter.getPoint(idx);
        z[i] = toNormalised(adapter.getBearingVector(idx)).head<2>();
        P_bar += P[i];
    }
    P_bar /= static_cast<double>(n);

    // --- 2n x 11 system, unweighted and without bias correction ---
    //   [-u (P - P_bar)',  P',  1,  0 0 0 0 ]  b = u
    //   [-v (P - P_bar)',  0 0 0 0,  P',  1 ]  b = v
    const auto rows = static_cast<Eigen::Index>(2 * n);
    RowsX11 A = RowsX11::Zero(rows, kUnknowns);
    Eigen::VectorXd b(rows);
    for (std::size_t i = 0; i < n; ++i) {
        const auto r = static_cast<Eigen::Index>(2 * i);
        const Vec3 Pc = P[i] - P_bar;
        A.block<1, 3>(r, kR3) = -z[i].x() * Pc.transpose();
        A.block<1, 3>(r, kR1) = P[i].transpose();
        A(r, kTx) = 1.0;
        A.block<1, 3>(r + 1, kR3) = -z[i].y() * Pc.transpose();
        A.block<1, 3>(r + 1, kR2) = P[i].transpose();
        A(r + 1, kTy) = 1.0;
        b(r) = z[i].x();
        b(r + 1) = z[i].y();
    }

    // --- min sum_i |A theta - b|_i (replaces the linprog LP) ---

    L1PnPResult out;
    out.numCorrespondances = n;

    // --- IRLS: Stage 1 ---
    // verbatim Claude --> 
    //  start from least squares, then w_i = 1 / max(|r_i|, epsilon).
    //  Each step minimises a quadratic upper bound of the (epsilon-smoothed)
    //  L1 cost. The lowest-cost iterate is kept.
    Vec11 theta = weightedSolve(A, b, Eigen::VectorXd::Ones(rows));
    Vec11 best = theta;
    double bestCost = (A * theta - b).lpNorm<1>();
    for (int it = 1; it <= options.maxIterations; ++it) {
        const Eigen::VectorXd w = (A * theta - b).cwiseAbs().cwiseMax(options.epsilon).cwiseInverse();
        const Vec11 next = weightedSolve(A, b, w);
        if (!next.allFinite()) break;

        const double step = (next - theta).lpNorm<Eigen::Infinity>();
        theta = next;
        out.iterations = it;

        const double c = (A * theta - b).lpNorm<1>();
        if (c < bestCost) {
            bestCost = c;
            best = theta;
        }

        if (step <= options.tolerance * std::max(1.0, theta.lpNorm<Eigen::Infinity>())) {
            break;
        }
    }

    // --- IRLS: Stage 2 ---
    // verbatim Claude --> 
    //  IRLS converges only linearly, while linprog returns the
    //  exact optimum: a vertex where 11 residuals are zero. Starting from the
    //  11 rows with the smallest |r| under the IRLS fit, walk vertex to vertex
    //  (simplex for L1 regression, Barrodale-Roberts style) until the
    //  optimality certificate holds. From the IRLS start this takes a few steps.
    Vec11 vertex;
    if (l1VertexDescent(A, b, best, vertex) && (A * vertex - b).lpNorm<1>() <= bestCost) {
        best = vertex;
        bestCost = (A * vertex - b).lpNorm<1>();
        out.converged = true;
    }
    out.l1Cost = bestCost;

    recoverPose(best, P_bar, out);
    return out;
}

/// @brief Per Correspondance reproj. error given pose
std::vector<double> reprojectionErrors(
    const opengv::absolute_pose::AbsoluteAdapterBase& adapter,
    const opengv::transformation_t& T_wc,
    const std::vector<int>& indices
) {
    checkIndices(adapter, indices, "reprojectionErrors");
    const Mat3 R_cw = T_wc.leftCols<3>().transpose();
    const Vec3 t_cw = -R_cw * T_wc.col(3);

    // verbatim -> Claude
    // MATLAB: repro_err(i) = norm(z(:,i) - P_z_est(1:2,i) / P_z_est(3,i)),
    // in normalised image coordinates. OpenGV's SAC problem uses 1 - cos(angle)
    // instead; this keeps the MATLAB metric for parity.
    std::vector<double> err(indices.size());
    for (std::size_t i = 0; i < indices.size(); ++i) {
        const auto idx = static_cast<std::size_t>(indices[i]);
        const Vec3 X = R_cw * adapter.getPoint(idx) + t_cw;
        if (!(X.z() > 0.0)) {
            // Behind CF-L: rank it last. (MATLAB would still divide by z.)
            err[i] = std::numeric_limits<double>::infinity();
            continue;
        }
        const Vec2 zi = toNormalised(adapter.getBearingVector(idx)).head<2>();
        err[i] = (zi - X.head<2>() / X.z()).norm();
    }
    return err;
}

/// @brief Run L1 Norm PnP then carve out indexes that suit hypothesis w/ ratio
std::vector<int> trimByL1Fit(
    const opengv::absolute_pose::AbsoluteAdapterBase& adapter,
    double ratio,
    const L1Options& options
) {
    if (!(ratio >= 0.0 && ratio < 1.0)) {
        throw std::invalid_argument("trimByL1Fit: ratio must be in [0, 1)");
    }
    const std::size_t n = adapter.getNumberCorrespondences();
    std::vector<int> all(n);
    std::iota(all.begin(), all.end(), 0);

    // MATLAB: removal_num1 = ceil(removal_ratio1 * m)
    const auto drop = static_cast<std::size_t>(std::ceil(ratio * static_cast<double>(n)));
    if (drop == 0) {
        return all;  // nothing to remove; skip solve
    }

    const L1PnPResult fit = L1Pnp(adapter, all, options);
    opengv::transformation_t T_wc;
    T_wc.leftCols<3>() = fit.R_wc;
    T_wc.col(3) = fit.t_wc;
    const std::vector<double> err = reprojectionErrors(adapter, T_wc, all);

    // MATLAB: [~, index] = sort(repro_err) (stable, ascending); keep the first m - drop
    std::vector<int> order = all;
    std::stable_sort(order.begin(), order.end(), [&err](int a, int b) {
        return err[static_cast<std::size_t>(a)] < err[static_cast<std::size_t>(b)];
    });
    order.resize(n - drop);

    std::sort(order.begin(), order.end());
    return order;
}

} // namespace absolute_pose

} // namespace bepnp