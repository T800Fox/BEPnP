#pragma once

#include <optional>
#include <string>
#include <vector>

#include <Eigen/StdVector>

#include "bepnp/core/types.hpp"
#include "bepnp/io/calibration.hpp"

namespace bepnp {

/// 4x4 poses, one per KITTI frame (row i of the file = frame i).
using PoseList = std::vector<Mat4, Eigen::aligned_allocator<Mat4>>;

/// Everything the demo needs for one sequence, found from the folder alone.
///
/// Expected layout (folder name "NN_<rig>", e.g. kitti_data/ov2_bundles/04_gray):
///   04_gray/
///     04_gray_pnp_stream.txt        per-frame tracks      (required)
///     04_gray_stereo_data.txt       keyframe stereo matches (required)
///     04_gt_pose.txt                KITTI ground truth    (optional)
///     04_ov2_frontend_pose.txt      OV2SLAM front-end poses (optional)
///
/// The two pose files are optional so the solver can still be run on a folder
/// that has not been completed yet; metrics and the GT / OV2 plot lines are
/// skipped when they are missing.
struct SequenceFolder {
  std::string folder;
  KittiSequence sequence;
  std::string pnpStreamPath;
  std::string stereoDataPath;
  std::optional<std::string> gtPosePath;
  std::optional<std::string> ov2PosePath;
};

/// Resolve the files of a sequence folder. The sequence number and rig come
/// from the folder name ("04_gray" -> seq 4, gray). Each file is looked for
/// under its exact name first; if that is absent, the single file in the
/// folder ending in the same suffix ("_pnp_stream.txt", "_stereo_data.txt",
/// "_gt_pose.txt", "_ov2_frontend_pose.txt") is accepted instead.
///
/// Throws std::invalid_argument if the folder does not exist, its name does
/// not start with a sequence number, or a required file is missing or
/// ambiguous.
SequenceFolder resolve_sequence_folder(const std::string& folder);

/// Read a KITTI-format pose file: one row of 12 numbers per frame, the top
/// 3x4 of the camera-to-world pose, row-major. Port of `read_kitti_pose.m`.
/// Throws std::runtime_error if the file cannot be read or a row is malformed.
PoseList read_kitti_poses(const std::string& path);

}  // namespace bepnp