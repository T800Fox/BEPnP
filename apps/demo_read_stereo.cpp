
//   demo_read_stereo <stereo_matches.txt> [seq] [use_gray 0|1]

#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "bepnp/io/calibration.hpp"
#include "bepnp/io/stereo_matches_reader.hpp"
#include "bepnp/pipeline/keyframe_tracker.hpp"


int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: " << argv[0]
              << " <stereo_matches.txt> [seq=3] [use_gray=1]\n";
    return EXIT_FAILURE;
  }
  const std::string path = argv[1];
  const int seq = (argc > 2) ? std::atoi(argv[2]) : 3;
  const bool use_gray = (argc > 3) ? (std::atoi(argv[3]) != 0) : true;

  try {
    const bepnp::Calibration calib = bepnp::kitti_calibration(seq, use_gray);
    const std::vector<bepnp::StereoFrame> keyframes = bepnp::read_stereo_matches(path);

    std::cout << "Read " << keyframes.size() << " keyframes from " << path
              << "\n";
    bepnp::KeyframeTracker tracker(keyframes);


    // Walk current-frame indices up to the last keyframe's anchor.
    const int last_anchor = keyframes.back().frame_id;
    for (int frame_idx = 0; frame_idx <= last_anchor; ++frame_idx) {
      if (!tracker.hasActiveKeyframe()) {
        break;
      }
      if (tracker.isKeyframe(frame_idx)) {
        const bepnp::StereoFrame& kf = tracker.activeKeyframe();
        std::cout << "frame " << frame_idx << " -> keyframe #"
                  << tracker.activeIndex() << " (anchor " << kf.frame_id
                  << ", " << kf.size() << " matches)";
        std::cout << "\n";
      }
      tracker.advanceIfKeyframe(frame_idx);
    }
    return EXIT_SUCCESS;


  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return EXIT_FAILURE;
  }
}
