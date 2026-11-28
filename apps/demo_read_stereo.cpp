// demo_read_stereo <stereo_matches.txt> <pnp_stream.txt>
//
// Loads the keyframe stereo matches and the per-frame pnp stream, then walks
// the current-frame stream, pairing each frame with its active keyframe and
// reporting the shared-landmark overlap (id intersection).

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <unordered_set>
#include <vector>

#include "bepnp/io/pnp_stream_reader.hpp"
#include "bepnp/io/stereo_matches_reader.hpp"
#include "bepnp/pipeline/keyframe_tracker.hpp"

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: " << argv[0]
              << " <stereo_matches.txt> <pnp_stream.txt>\n";
    return EXIT_FAILURE;
  }

  try {
    const std::vector<bepnp::StereoFrame> keyframes =
        bepnp::read_stereo_matches(argv[1]);
    const std::vector<bepnp::Frame> frames = bepnp::read_pnp_stream(argv[2]);

    std::cout << "Read " << keyframes.size() << " keyframes and "
              << frames.size() << " current frames.\n";

    bepnp::KeyframeTracker tracker(keyframes);

    std::size_t cached_kf = SIZE_MAX;
    std::unordered_set<bepnp::LandmarkId> kfIds;
    long total_common = 0;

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

      std::cout << "frame " << frame.frameId << " -> KF#"
                << tracker.activeIndex() << " (anchor " << kf.frameId << "): "
                << frame.size() << " pts, " << common << " common, " << inliers
                << " inliers"
                << (tracker.isKeyframe(frame.frameId) ? "  [keyframe]" : "")
                << "\n";

      tracker.advanceIfKeyframe(frame.frameId);
    }

    if (!frames.empty()) {
      std::cout << "mean shared landmarks per pair = "
                << static_cast<double>(total_common) /
                       static_cast<double>(frames.size())
                << "\n";
    }
    return EXIT_SUCCESS;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return EXIT_FAILURE;
  }
}