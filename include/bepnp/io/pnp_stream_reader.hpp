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
// There is no per-block frame id; frames are positional, so the i-th block is
// assigned frame_id = i (0-based), matching the keyframe anchors in the
// stereo-matches file. A block whose rows are not all the same length is
// skipped with a warning on std::cerr (the block index still advances, so
// later frame_ids stay aligned with the stream).
//
// Throws std::runtime_error if the file cannot be opened or yields no frames.

std::vector<Frame> read_pnp_stream(const std::string& path);

};