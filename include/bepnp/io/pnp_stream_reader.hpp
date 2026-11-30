#pragma once

#include <string>
#include <vector>

#include "bepnp/core/frame.hpp"

namespace bepnp
{

// Parse an OV2SLAM pnp-stream dump (per-frame feature tracks) into Frames.
//
// File format (repeating 8-line blocks), matching `read_ov2slam_data.m`:
//   line 1: image u        -- N doubles
//   line 2: image v        -- N doubles
//   line 3: world X        -- N doubles
//   line 4: world Y        -- N doubles
//   line 5: world Z        -- N doubles
//   line 6: scale          -- N doubles
//   line 7: landmark ids   -- N integers
//   line 8: outlier flags  -- N integers (0/1)
//
// There is no per-block frame id; frames are positional. The i-th block
// (0-based) is KITTI frame i + 1 -- OV2SLAM initialises on frame 0 and dumps
// tracking from frame 1 -- so it is assigned frame_id = i + 1, on the same
// scale as the keyframe anchors in the stereo-matches file and the KITTI
// ground-truth rows. This matches run_kitti_currentfeature.m, where block
// frame_idx (1-based) is compared against keyframe frame_id and paired with
// gt_poses(:, :, frame_idx + 1). A block whose rows are not all the same length is
// skipped with a warning on std::cerr (the block index still advances, so
// later frame_ids stay aligned with the stream).
//
// Throws std::runtime_error if the file cannot be opened or yields no frames.

std::vector<Frame> read_pnp_stream(const std::string& path);

};