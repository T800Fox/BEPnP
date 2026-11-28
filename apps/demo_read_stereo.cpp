// demo_read_stereo <stereo_matches.txt> <pnp_stream.txt> [seq] [gray|color]
//
// Loads the keyframe stereo matches and the per-frame pnp stream, then walks
// the current-frame stream, pairing each frame with its active keyframe,
// reporting the shared-landmark overlap (id intersection) and running the
// uncertainty-aware stereo triangulation on the id-aligned bearing vectors.
//
// Calibration: if [seq] / [gray|color] are not given they are read from the
// file names, which follow the kitti_data/ naming ("04_gray.txt" -> seq 4,
// grayscale rig). Explicit arguments always win.

#include <cstddef>
#include <cstdint>
#include <cstdlib>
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
#include "bepnp/uncertainty_gv/NoisyStereoTriangulation.hpp"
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

    std::size_t cached_kf = SIZE_MAX;
    std::unordered_set<bepnp::LandmarkId> kfIds;
    long total_common = 0;

    // The triangulation back-end may still be a stub; if it throws
    // std::logic_error, report once and stop calling it.
    bool triangulationAvailable = true;
    std::size_t total_triangulated = 0;

    for (const bepnp::Frame& frame : frames) {
      if (!tracker.hasActiveKeyframe()) {
        break;
      }
      const bepnp::StereoFrame& kf = tracker.activeKeyframe();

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

      // Id-aligned bearings for the three views (inliers only). `tb` owns the
      // vectors the adapter references, so it must outlive the adapter.
      const bepnp::StereoTrackBearings tb =
          bepnp::associateBearings(kf, frame, calib);

      std::size_t triangulated = 0;
      if (triangulationAvailable && !tb.empty()) {
        const bepnp::NoisyStereoCentralRelativeAdapter adapter(
            tb.kfLeft, tb.kfRight, tb.cfLeft, calib.t_l1_r1, calib.R_l1_r1);
        try {
          // pts[i] is landmark tb.pointIds[i], expressed in KF-left.
          const auto pts =
              bepnp::triangulation::triangulateAllWithCovariance(adapter);
          triangulated = pts.size();
          total_triangulated += triangulated;
        } catch (const std::logic_error& e) {
          std::cerr << "note: triangulation unavailable (" << e.what()
                    << "); continuing without it.\n";
          triangulationAvailable = false;
        }
      }

      std::cout << "frame " << frame.frameId << " -> KF#"
                << tracker.activeIndex() << " (anchor " << kf.frameId << "): "
                << frame.size() << " pts, " << common << " common, " << inliers
                << " inliers, " << tb.size() << " bearings";
      if (triangulationAvailable) {
        std::cout << ", " << triangulated << " triangulated";
      }
      std::cout << (tracker.isKeyframe(frame.frameId) ? "  [keyframe]" : "")
                << "\n";

      tracker.advanceIfKeyframe(frame.frameId);
    }

    if (!frames.empty()) {
      std::cout << "mean shared landmarks per pair = "
                << static_cast<double>(total_common) /
                       static_cast<double>(frames.size())
                << "\n";
    }
    if (triangulationAvailable) {
      std::cout << "total triangulated points = " << total_triangulated << "\n";
    }
    return EXIT_SUCCESS;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return EXIT_FAILURE;
  }
}
