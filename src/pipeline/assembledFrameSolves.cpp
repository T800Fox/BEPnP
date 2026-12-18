#include "bepnp/pipeline/assembledFrameSolves.hpp"

namespace {

template <typename PoseResult>
Mat4 toHomogeneous(const PoseResult& r) {
    Mat4 T = Mat4::Identity();
    T.topLeftCorner<3, 3>() = r.R_wc;
    T.topRightCorner<3, 1>() = r.t_wc;
    return T;
}

} // namespace


bool bepnp::pipeline::kittiOv2InlierSolve(
    int frameId, 
    const bepnp::StereoFrame& kf,
    const bepnp::Frame& frame, Mat4& rel, 
    bepnp::Calibration calib,
    std::string& info,
    std::size_t& numTracked, 
    std::size_t& numUsed
) {
    return false
}

bool bepnp::pipeline::kittiScratchSolve(
    int frameId, 
    const bepnp::StereoFrame& kf,
    const bepnp::Frame& frame, Mat4& rel, 
    bepnp::Calibration calib,
    std::string& info,
    std::size_t& numTracked, 
    std::size_t& numUsed
) {
    const bepnp::StereoTrackBearings tb = bepnp::associateBearings(kf, frame, 
        calib,
        useInliersOnly=false);
    info = std::to_string(tb.size()) + " initial";
    numTracked = tb.size();
    numUsed = 0;

    // triangulate uses linear method, faster non-linear available? 
    opengv::relative_pose::CentralRelativeAdapter naiveTriAdapter(
        tb.kfLeft, tb.kfRight
    )
    point_t naivePoints[tb.size()];
    for ( size_t i = 0; i < tb.size(); ++i ) {
        naivePoints[i] = opengv::triangulation::triangulate(naiveTriAdapter, i);
    }

    // RANSAC w/ P3P Kneip for SE(3) estimate to indentify inlier corres
    opengv::absolute_pose::CentralAbsoluteAdapter kneipRansacAdapter(
        tb.cfLeft,
        naivePoints&
    )
    opengv::sac::Ransac<opengv::sac_problems::absolute_pose::AbsolutePoseSacProblem> ransac;
    std::shared_ptr<opengv::sac_problems::absolute_pose::AbsolutePoseSacProblem>
        absposeproblem_ptr(
            new opengv::sac_problems::absolute_pose::AbsolutePoseSacProblem(
                kneipRansacAdapter,
                opengv::sac_problems::absolute_pose::AbsolutePoseSacProblem::KNEIP
            )
        );
    
    ransac.sac_model = absposeproblem_ptr;
    // placeholder values; feed a settings struct in?
    ransac.threshold = threshold;
    randsac.max_iterations_ = max_iterations_;

    ransac.computeModel();
    transformation_t bestNaiveTransform = ransasc.model_coefficients;
    std::vector<int> ransacInlierIdx = ransac.inliers_;
    info = info + ", " + std::to_string(ransacInlierIdx.size()) + "ransac inliers";

    // build index aligned ransac inlier correspondances
    const opengv::bearingVectors_t ransac_inlier_kfLeft;
    const opengv::bearingVectors_t ransac_inlier_kfRight;
    const opengv::bearingVectors_t ransac_inlier_cfLeft;
    for (size_t i = 0; i < ransacInlierIdx.size(); ++i) {
        ransac_inlier_kfLeft[i] = tb.kfLeft[ransacInlierIdx[i]];
        ransac_inlier_kfRight[i] = tb.kfRight[ransacInlierIdx[i]];
        ransac_inlier_cfLeft[i] = tb.cfLeft[ransacInlierIdx[i]];
    }

    // Unc. Aware Triangulate, then L1 Norm solve to further refine correspondances
    const bepnp::NoisyStereoCentralRelativeAdapter ransacNoisyStereoAdapter(
        ransac_inlier_kfLeft,
        ransac_inlier_kfRight,
        ransac_inlier_cfLeft,
        calib.t_l1_r1, calib.R_l1_r1
    );
    const auto ransacPts = bepnp::triangulation::triangulateAllWithCovariance(ransacNoisyStereoAdapter);
    const bepnp::triangulation::PointsWithCovariances ransacSplit = bepnp::triangulation::splitPointsAndCovariances(ransacPts);
    bepnp::BiasElimAbsoluteAdapter ransacAdapter(ransac_inlier_cfLeft, ransacSplit.points, ransacSplit.covariances);
    ransacAdapter.runDepthFilter();
    const std::vector<int> l1InlierIdx = bepnp::absolute_pose::trimByL1Fit(ransacAdapter); 
    info = info + ", " + std::to_string(l1InlierIdx.size()) + "L1 solve inliers";

    // build index aligned ransac/L1 inlier correspondances
    const opengv::bearingVectors_t l1_inlier_kfLeft;
    const opengv::bearingVectors_t l1_inlier_kfRight;
    const opengv::bearingVectors_t l1_inlier_cfLeft;
    for (size_t i = 0; i < l1InlierIdx.size(); ++i) {
        l1_inlier_kfLeft[i] = ransac_inlier_kfLeft[l1InlierIdx[i]];
        l1_inlier_kfRight[i] = ransac_inlier_kfRight[l1InlierIdx[i]];
        l1_inlier_cfLeft[i] = ransac_inlier_cfLeft[l1InlierIdx[i]];
    }

    // Re-triangulate, then run final solve
    const bepnp::NoisyStereoCentralRelativeAdapter l1NoisyStereoAdapter(
        l1_inlier_kfLeft,
        l1_inlier_kfRight,
        l1_inlier_cfLeft,
        calib.t_l1_r1, calib.R_l1_r1
    );
    const auto l1Pts = bepnp::triangulation::triangulateAllWithCovariance(l1NoisyStereoAdapter);
    const bepnp::triangulation::PointsWithCovariances l1Split = bepnp::triangulation::splitPointsAndCovariances(l1Pts);
    bepnp::BiasElimAbsoluteAdapter l1Adapter(l1_inlier_cfLeft, l1Split.points, l1Split.covariances);
    l1Adapter.runDepthFilter();
    const bepnp::BiasElimPoseResult r = bepnp::BiasElimAbsolutePoseProblem(l1Adapter).solve();

    rel = toHomogeneous(r);
    numUsed = r.numCorrespondences();
    return true;




}