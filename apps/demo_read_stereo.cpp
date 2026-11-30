// demo_read_stereo <stereo_matches.txt> <pnp_stream.txt> [seq] [gray|color]
//
// Loads the keyframe stereo matches and the per-frame pnp stream, then walks
// the current-frame stream, pairing each frame with its active keyframe,
// reporting the shared-landmark overlap (id intersection), running the
// uncertainty-aware stereo triangulation on the id-aligned bearing vectors,
// and solving the bias-eliminated PnP for the KF-L -> CF-L relative pose.
// Relative poses are chained into an odometry trajectory as they arrive.
//
// Calibration: if [seq] / [gray|color] are not given they are read from the
// file names, which follow the kitti_data/ naming ("04_gray.txt" -> seq 4,
// grayscale rig). Explicit arguments always win.

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

#include "bepnp/core/bearings.hpp"
#include "bepnp/core/frame.hpp"
#include "bepnp/core/stereo_frame.hpp"
#include "bepnp/io/calibration.hpp"
#include "bepnp/io/pnp_stream_reader.hpp"
#include "bepnp/io/stereo_matches_reader.hpp"
#include "bepnp/pipeline/keyframe_tracker.hpp"
#include "bepnp/uncertainty_gv/BiasElimAbsolutePoseProblem.hpp"
#include "bepnp/uncertainty_gv/NoisyStereoTriangulation.hpp"
#include "bepnp/uncertainty_gv/adapters/BiasElimAbsoluteAdapter.hpp"
#include "bepnp/uncertainty_gv/adapters/NoisyStereoCentralRelativeAdapter.hpp"

namespace {

void printUsage(const char* prog) {
  std::cerr << "usage: " << prog
            << " <stereo_matches.txt> <pnp_stream.txt> [seq] [gray|color]\n"
            << "  seq and rig default to what the file names say, e.g. "
               "04_gray.txt -> seq 4, gray.\n";
}

/// Decide which KITTI sequence/rig to calibrate for.
///   1. explicit [seq] [gray|color] arguments,
///   2. otherwise the stereo file name, cross-checked against the pnp file
///      name when that one is parseable too.
/// Throws std::invalid_argument with a readable message if neither works.
bepnp::KittiSequence resolveSequence(int argc, char** argv) {
  const std::string stereoPath = argv[1];
  const std::string pnpPath = argv[2];
  const std::optional<bepnp::KittiSequence> fromStereo =
      bepnp::kitti_sequence_from_path(stereoPath);
  const std::optional<bepnp::KittiSequence> fromPnp =
      bepnp::kitti_sequence_from_path(pnpPath);

  bepnp::KittiSequence s;
  if (argc >= 4) {
    try {
      std::size_t used = 0;
      s.seq = std::stoi(argv[3], &used);
      if (used != std::string(argv[3]).size()) {
        throw std::invalid_argument("trailing characters");
      }
    } catch (const std::exception&) {
      throw std::invalid_argument(std::string("sequence must be an integer, "
                                              "got '") + argv[3] + "'");
    }

    if (argc >= 5) {
      const std::optional<bepnp::KittiCamera> cam =
          bepnp::parse_kitti_camera(argv[4]);
      if (!cam) {
        throw std::invalid_argument(std::string("rig must be gray or color, "
                                                "got '") + argv[4] + "'");
      }
      s.camera = *cam;
    } else if (fromStereo) {
      s.camera = fromStereo->camera;
    }
    return s;
  }

  const std::optional<bepnp::KittiSequence>& inferred =
      fromStereo ? fromStereo : fromPnp;
  if (!inferred) {
    throw std::invalid_argument(
        "cannot tell the KITTI sequence from the file names; pass it "
        "explicitly: <stereo> <pnp> <seq> [gray|color]");
  }
  if (fromStereo && fromPnp && *fromStereo != *fromPnp) {
    throw std::invalid_argument(
        "file names disagree on the sequence: stereo file says " +
        bepnp::to_string(*fromStereo) + ", pnp file says " +
        bepnp::to_string(*fromPnp) +
        "; pass <seq> [gray|color] explicitly to override");
  }
  return *inferred;
}

/// 4x4 homogeneous pose from an OpenGV-convention result:
/// CF-L expressed in KF-L (MATLAB: est_T = [R21', -R21' * t21; 0 0 0 1]).
bepnp::Mat4 toHomogeneous(const bepnp::BiasElimPoseResult& r) {
  bepnp::Mat4 T = bepnp::Mat4::Identity();
  T.topLeftCorner<3, 3>() = r.R_wc;
  T.topRightCorner<3, 1>() = r.t_wc;
  return T;
}

/// Chains per-frame KF -> CF relative poses into poses relative to the start
/// of the sequence. Mirrors compose_trajectories in run_kitti_currentfeature.m:
/// pose_cf = pose_kf * rel, and when the frame is the next keyframe its pose
/// becomes the new anchor.
class OdometryComposer {
 public:
  /// Pose of frame i relative to frame 0. A frame without a solve gets the
  /// identity relative pose, as fill_missing_pose_cells does in MATLAB.
  const bepnp::Mat4& add(const bepnp::Mat4& relKfToCf, bool isKeyframe) {
    poses_.push_back(poseKf_ * relKfToCf);
    if (isKeyframe) {
      poseKf_ = poses_.back();
    }
    return poses_.back();
  }

  const std::vector<bepnp::Mat4, Eigen::aligned_allocator<bepnp::Mat4>>&
  poses() const {
    return poses_;
  }

 private:
  bepnp::Mat4 poseKf_ = bepnp::Mat4::Identity();
  std::vector<bepnp::Mat4, Eigen::aligned_allocator<bepnp::Mat4>> poses_;
};

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3 || argc > 5) {
    printUsage(argv[0]);
    return EXIT_FAILURE;
  }

  try {
    const bepnp::KittiSequence sequence = resolveSequence(argc, argv);
    const bepnp::Calibration calib = bepnp::kitti_calibration(sequence);
    std::cout << "Calibration KITTI " << bepnp::to_string(sequence) << ": "
              << calib << "\n";

    const std::vector<bepnp::StereoFrame> keyframes =
        bepnp::read_stereo_matches(argv[1]);
    const std::vector<bepnp::Frame> frames = bepnp::read_pnp_stream(argv[2]);

    std::cout << "Read " << keyframes.size() << " keyframes and "
              << frames.size() << " current frames.\n";

    bepnp::KeyframeTracker tracker(keyframes);
    OdometryComposer odometry;

    std::size_t cached_kf = SIZE_MAX;
    std::unordered_set<bepnp::LandmarkId> kfIds;
    long total_common = 0;
    std::size_t total_triangulated = 0;
    std::size_t solved = 0;
    std::size_t failed = 0;

    std::cout << std::fixed << std::setprecision(3);

    for (const bepnp::Frame& frame : frames) {
      if (!tracker.hasActiveKeyframe()) {
        break;
      }
      const bepnp::StereoFrame& kf = tracker.activeKeyframe();
      const bool isKeyframe = tracker.isKeyframe(frame.frameId);

      // Rebuild the keyframe id lookup only when the active keyframe changes.
      if (tracker.activeIndex() != cached_kf) {
        cached_kf = tracker.activeIndex();
        kfIds.clear();
        kfIds.insert(kf.pointIds.begin(), kf.pointIds.end());
      }

      // Pair = the landmarks this current frame shares with the keyframe.
      int common = 0;
      int inliers = 0;
      for (std::size_t k = 0; k < frame.pointIds.size(); ++k) {
        if (kfIds.count(frame.pointIds[k]) != 0) {
          ++common;
          if (frame.outliers[k] == 0) {
            ++inliers;
          }
        }
      }
      total_common += common;

      // Id-aligned bearings for the three views, OV2 inliers only. `tb` owns
      // the vectors the adapters reference, so it must outlive them.
      const bepnp::StereoTrackBearings tb =
          bepnp::associateBearings(kf, frame, calib);

      std::cout << "frame " << frame.frameId << " -> KF#"
                << tracker.activeIndex() << " (anchor " << kf.frameId << "): "
                << frame.size() << " pts, " << common << " common, " << inliers
                << " inliers, " << tb.size() << " bearings";

      // Relative pose KF-L -> CF-L for this frame (identity if not solved).
      bepnp::Mat4 relKfToCf = bepnp::Mat4::Identity();
      try {
        const bepnp::NoisyStereoCentralRelativeAdapter noisyStereoAdapter(
            tb.kfLeft, tb.kfRight, tb.cfLeft, calib.t_l1_r1, calib.R_l1_r1);

        // pts[i] is landmark tb.pointIds[i], expressed in KF-left.
        const auto pts = bepnp::triangulation::triangulateAllWithCovariance(
            noisyStereoAdapter);
        total_triangulated += pts.size();

        /*
          Future: when OV2 inliers are not available, find them with a Kneip
          P3P RANSAC on an absolute adapter over the same data, then pass the
          inlier indices to problem.solve(inliers) below. Not implemented until
          good results are achieved with OV2's inliers.

          bepnp::BiasElimAbsoluteAdapter inlierAdapter(
              tb.cfLeft, split.points, split.covariances);
          opengv::sac::Ransac<
              opengv::sac_problems::absolute_pose::AbsolutePoseSacProblem>
              ransac;
          ransac.sac_model_ = std::make_shared<
              opengv::sac_problems::absolute_pose::AbsolutePoseSacProblem>(
              inlierAdapter, opengv::sac_problems::absolute_pose::
                                 AbsolutePoseSacProblem::KNEIP);
          ransac.threshold_ = ...;       // 1 - cos(angle) on bearings
          ransac.max_iterations_ = ...;
          ransac.computeModel();
          // -> problem.solve(ransac.inliers_)
        */

        // Structure-of-arrays copy the adapter references; must outlive it.
        const bepnp::triangulation::PointsWithCovariances split =
            bepnp::triangulation::splitPointsAndCovariances(pts);

        const bepnp::BiasElimAbsoluteAdapter bepnpAdapter(
            tb.cfLeft, split.points, split.covariances);
        const bepnp::BiasElimAbsolutePoseProblem problem(bepnpAdapter);
        const bepnp::BiasElimPoseResult result = problem.solve();

        relKfToCf = toHomogeneous(result);
        ++solved;
        std::cout << ", " << pts.size() << " triangulated"
                  << ", t_kf->cf = [" << result.t_wc.transpose() << "]"
                  << ", bias " << result.biasRatioPercent << "%";
      } catch (const std::exception& e) {
        // Too few points for the variance estimate, degenerate geometry, ...
        // Keep going with an identity relative pose, as MATLAB does for
        // missing frames.
        ++failed;
        std::cout << ", solve skipped (" << e.what() << ")";
      }

      // Odometry relative to the first frame.
      const bepnp::Mat4& pose = odometry.add(relKfToCf, isKeyframe);
      std::cout << ", pos = [" << pose.topRightCorner<3, 1>().transpose()
                << "]" << (isKeyframe ? "  [keyframe]" : "") << "\n";

      /* TODO: compute ATE (aligned and unaligned) and RPE against ground
         truth (kitti_data/gt_poses, brought into this rig with
         calib.T_20 * gt * calib.T_20^-1) -- port of calculate_ate.m /
         calculate_rpe.m. Running values per frame, final values after the
         loop. */

      /* TODO: hand pose / errors to the over-time 'live' plotting. */

      tracker.advanceIfKeyframe(frame.frameId);
    }

    if (!frames.empty()) {
      std::cout << "mean shared landmarks per pair = "
                << static_cast<double>(total_common) /
                       static_cast<double>(frames.size())
                << "\n";
    }
    std::cout << "total triangulated points = " << total_triangulated << "\n"
              << "frames solved = " << solved << ", skipped = " << failed
              << "\n";
    if (!odometry.poses().empty()) {
      std::cout << "final position = ["
                << odometry.poses().back().topRightCorner<3, 1>().transpose()
                << "]\n";
    }

    /* TODO: final ATE / RPE report (aligned and unaligned), cf.
       print_metrics in run_kitti_currentfeature.m. */
    return EXIT_SUCCESS;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return EXIT_FAILURE;
  }
}