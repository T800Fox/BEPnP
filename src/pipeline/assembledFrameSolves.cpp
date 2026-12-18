#include "bepnp/pipeline/assembledFrameSolves.hpp"


bepnp::pipeline::kittiOv2InlierSolve(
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

bepnp::pipeline::kittiScratchSolve(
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
    info = std::to_string(tb.size()) + " pts";
    numTracked = tb.size();
    numUsed = 0;

    // triangulate uses linear method, faster non-linear available? 
    opengv::relative_pose::CentralRelativeAdapter naiveTriAdapter(
        tb.kfLeft, tb.kfRight
    )
    point_t naivePoints[tb.size()];
    for ( size_t i = 0; i < tb.size(); ++i ) {
        naive[i] = opengv::triangulation::triangulate(naiveTriAdapter, i);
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

    // sort indexes by reprojection error w/ naiveTransform
    std::vector<int> all(kniepRansacAdapter.getCorrespndences());
    std::iota(all.begin(), all.end(), 0);

    const std::vector<double> errNaive =  bepnp::absolute_pose::reprojectionErrors(
        kneipRansacAdapter&,
        bestNaiveTransform,
        all
    );


}