#pragma once

#include <string>
#include <vector>

#include "bepnp/core/stereo_frame.hpp"

namespace bepnp {

/// Parse an OV2SLAM stereo-matches dump into a list of keyframes.
///
/// File format (repeating 6-line blocks), matching `read_stereo_matches.m`:
///   line 1: frame_id            -- single integer
///   line 2: left u              -- N whitespace-separated doubles
///   line 3: left v              -- N doubles
///   line 4: right u             -- N doubles
///   line 5: right v             -- N doubles
///   line 6: landmark ids        -- N integers
///
/// A block whose five data rows do not all have the same length is skipped
/// with a warning on std::cerr (same policy as the MATLAB reader). Blank lines
/// between blocks are tolerated.
///
/// Throws std::runtime_error if the file cannot be opened or yields no frames.
std::vector<StereoFrame> read_stereo_matches(const std::string& path);

}  // namespace bepnp
