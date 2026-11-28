#pragma once

#include <iosfwd>
#include <optional>
#include <string>

#include "bepnp/core/types.hpp"

namespace bepnp {

/// Stereo-rig intrinsics + extrinsics for a KITTI sequence.
/// Direct port of the `kitti_calibration` sub-function in
/// `run_kitti_currentfeature.m`.
struct Calibration {
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;

  /// Baseline in metres, = |t_l1_r1.x()|.
  double baseline = 0.0;

  /// Rotation of right camera w.r.t. left (identity for rectified KITTI).
  Mat3 R_l1_r1 = Mat3::Identity();
  /// Translation of right camera w.r.t. left (metres). This is OpenGV's t12
  /// for a left(1)/right(2) pair, i.e. the right camera centre seen from the
  /// left camera.
  Vec3 t_l1_r1 = Vec3::Zero();

  /// Offset from the KITTI ground-truth camera (cam0) to the left camera of
  /// this rig: identity for the grayscale rig, a small x-shift for colour.
  /// Used to bring ground-truth poses into this rig's frame:
  /// pose = T_20 * gt_pose * T_20^-1.
  Mat4 T_20 = Mat4::Identity();

  Mat3 K() const {
    Mat3 m = Mat3::Identity();
    m(0, 0) = fx;
    m(1, 1) = fy;
    m(0, 2) = cx;
    m(1, 2) = cy;
    return m;
  }

  /// Pixel -> normalized image plane (z = 1), the representation used by the
  /// MATLAB estimator.
  Vec3 normalize(double u, double v) const {
    return Vec3((u - cx) / fx, (v - cy) / fy, 1.0);
  }

  /// Pixel -> unit bearing vector (OpenGV convention), normalize(u, v) / norm.
  Vec3 bearing(double u, double v) const { return normalize(u, v).normalized(); }

  /// True once the intrinsics are filled in (focal lengths > 0, baseline > 0).
  /// A default-constructed Calibration is not valid.
  bool isValid() const { return fx > 0.0 && fy > 0.0 && baseline > 0.0; }
};

/// Which KITTI stereo rig the data was recorded with.
enum class KittiCamera {
  Gray,   ///< cam0 / cam1
  Color,  ///< cam2 / cam3
};

/// A KITTI sequence number plus the rig it uses, e.g. {4, Gray} for "04_gray".
struct KittiSequence {
  int seq = -1;
  KittiCamera camera = KittiCamera::Gray;

  bool operator==(const KittiSequence& o) const {
    return seq == o.seq && camera == o.camera;
  }
  bool operator!=(const KittiSequence& o) const { return !(*this == o); }
};

/// Return calibration for a KITTI sequence and rig.
/// Throws std::invalid_argument for an unsupported sequence (valid: 0..10).
Calibration kitti_calibration(int seq, KittiCamera camera);

/// Convenience overload of the above.
Calibration kitti_calibration(const KittiSequence& s);

/// Legacy overload kept for existing callers: `use_gray` true selects the
/// grayscale (cam0/cam1) rig, false the colour (cam2/cam3) rig.
Calibration kitti_calibration(int seq, bool use_gray);

/// Parse "gray"/"grey"/"color"/"colour" (case-insensitive).
std::optional<KittiCamera> parse_kitti_camera(const std::string& name);

/// Work out the sequence and rig from a data file name following the
/// OV2SLAM dump naming used in `kitti_data/`, e.g. ".../04_gray.txt" ->
/// {4, Gray}, "03_color.txt" -> {3, Color}. Only the file name is inspected,
/// not the directories. A name with no rig suffix ("04.txt") is taken as Gray.
/// Returns std::nullopt if the name does not start with a sequence number.
std::optional<KittiSequence> kitti_sequence_from_path(const std::string& path);

std::string to_string(KittiCamera camera);
std::string to_string(const KittiSequence& s);  // e.g. "04_gray"

/// One-line human-readable summary of intrinsics and baseline.
std::ostream& operator<<(std::ostream& os, const Calibration& c);

}  // namespace bepnp
