#include "bepnp/io/calibration.hpp"

#include <cctype>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <ostream>
#include <stdexcept>
#include <string>

namespace bepnp {
namespace {

std::string lower(std::string s) {
  for (char& ch : s) {
    ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  }
  return s;
}

/// File name without directories and without the last extension.
std::string stem(const std::string& path) {
  const std::size_t slash = path.find_last_of("/\\");
  std::string name =
      slash == std::string::npos ? path : path.substr(slash + 1);
  const std::size_t dot = name.find_last_of('.');
  if (dot != std::string::npos && dot != 0) {
    name.erase(dot);
  }
  return name;
}

}  // namespace

Calibration kitti_calibration(int seq, KittiCamera camera) {
  const bool gray = camera == KittiCamera::Gray;

  Calibration c;
  c.R_l1_r1 = Mat3::Identity();
  double colorOffset = 0.0;  // x-offset of cam2 from cam0, for T_20

  if (seq >= 0 && seq <= 2) {
    c.fx = 7.188560000000e+02;
    c.fy = 7.188560000000e+02;
    c.cx = 6.071928000000e+02;
    c.cy = 1.852157000000e+02;
    c.t_l1_r1 = gray ? Vec3(0.537165718864418, 0.0, 0.0)
                     : Vec3(0.5323, 0.0, 0.0);
    colorOffset = 0.0631;
  } else if (seq == 3) {
    c.fx = 7.215377000000e+02;
    c.fy = 7.215377000000e+02;
    c.cx = 6.095593000000e+02;
    c.cy = 1.728540000000e+02;
    c.t_l1_r1 = gray ? Vec3(0.537150588250621, 0.0, 0.0)
                     : Vec3(0.5327, 0.0, 0.0);
    colorOffset = 0.0622;
  } else if (seq >= 4 && seq <= 10) {
    c.fx = 7.070912000000e+02;
    c.fy = 7.070912000000e+02;
    c.cx = 6.018873000000e+02;
    c.cy = 1.831104000000e+02;
    c.t_l1_r1 = gray ? Vec3(0.537150653267924, 0.0, 0.0)
                     : Vec3(0.5433, 0.0, 0.0);
    colorOffset = 0.0663;
  } else {
    throw std::invalid_argument("Unsupported KITTI sequence: " +
                                std::to_string(seq) + " (expected 0..10)");
  }

  c.T_20 = Mat4::Identity();
  if (!gray) {
    c.T_20(0, 3) = colorOffset;
  }
  c.baseline = std::abs(c.t_l1_r1.x());
  return c;
}

Calibration kitti_calibration(const KittiSequence& s) {
  return kitti_calibration(s.seq, s.camera);
}

Calibration kitti_calibration(int seq, bool use_gray) {
  return kitti_calibration(seq,
                           use_gray ? KittiCamera::Gray : KittiCamera::Color);
}

std::optional<KittiCamera> parse_kitti_camera(const std::string& name) {
  const std::string n = lower(name);
  if (n == "gray" || n == "grey") {
    return KittiCamera::Gray;
  }
  if (n == "color" || n == "colour") {
    return KittiCamera::Color;
  }
  return std::nullopt;
}

std::optional<KittiSequence> kitti_sequence_from_path(const std::string& path) {
  const std::string name = stem(path);

  std::size_t digits = 0;
  while (digits < name.size() &&
         std::isdigit(static_cast<unsigned char>(name[digits])) != 0) {
    ++digits;
  }
  if (digits == 0 || digits > 2) {
    return std::nullopt;
  }

  KittiSequence s;
  s.seq = std::stoi(name.substr(0, digits));

  // Remainder: "" or "_gray" / "_color" (also accepts '-' as separator).
  std::string rest = name.substr(digits);
  if (rest.empty()) {
    s.camera = KittiCamera::Gray;
    return s;
  }
  if (rest[0] != '_' && rest[0] != '-') {
    return std::nullopt;
  }
  const std::optional<KittiCamera> cam = parse_kitti_camera(rest.substr(1));
  if (!cam) {
    return std::nullopt;
  }
  s.camera = *cam;
  return s;
}

std::string to_string(KittiCamera camera) {
  return camera == KittiCamera::Gray ? "gray" : "color";
}

std::string to_string(const KittiSequence& s) {
  std::string num = std::to_string(s.seq);
  if (num.size() < 2) {
    num.insert(0, 2 - num.size(), '0');
  }
  return num + "_" + to_string(s.camera);
}

std::ostream& operator<<(std::ostream& os, const Calibration& c) {
  const std::ios_base::fmtflags flags = os.flags();
  const std::streamsize prec = os.precision();
  os << std::fixed << std::setprecision(4) << "fx=" << c.fx << " fy=" << c.fy
     << " cx=" << c.cx << " cy=" << c.cy << " baseline=" << c.baseline
     << " m";
  os.flags(flags);
  os.precision(prec);
  return os;
}

}  // namespace bepnp
