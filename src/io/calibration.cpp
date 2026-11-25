#include "bepnp/io/calibration.hpp"

#include <stdexcept>

namespace bepnp {

Calibration kitti_calibration(int seq, bool use_gray) {
  Calibration c;
  c.R_l1_r1 = Mat3::Identity();

  if (seq >= 0 && seq <= 2) {
    c.fx = 7.188560000000e+02;
    c.fy = 7.188560000000e+02;
    c.cx = 6.071928000000e+02;
    c.cy = 1.852157000000e+02;
    c.t_l1_r1 = use_gray ? Vec3(0.537165718864418, 0.0, 0.0)
                         : Vec3(0.5323, 0.0, 0.0);
  } else if (seq == 3) {
    c.fx = 7.215377000000e+02;
    c.fy = 7.215377000000e+02;
    c.cx = 6.095593000000e+02;
    c.cy = 1.728540000000e+02;
    c.t_l1_r1 = use_gray ? Vec3(0.537150588250621, 0.0, 0.0)
                         : Vec3(0.5327, 0.0, 0.0);
  } else if (seq >= 4 && seq <= 10) {
    c.fx = 7.070912000000e+02;
    c.fy = 7.070912000000e+02;
    c.cx = 6.018873000000e+02;
    c.cy = 1.831104000000e+02;
    c.t_l1_r1 = use_gray ? Vec3(0.537150653267924, 0.0, 0.0)
                         : Vec3(0.5433, 0.0, 0.0);
  } else {
    throw std::invalid_argument("Unsupported KITTI sequence: " +
                                std::to_string(seq));
  }

  c.baseline = std::abs(c.t_l1_r1.x());
  return c;
}

}  // namespace bepnp
