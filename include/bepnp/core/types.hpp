#pragma once

#include <cstdint>

#include <Eigen/Core>

namespace bepnp {

/// OV2SLAM landmark identifier (kept wide: OV2 ids can exceed 32-bit range).
using LandmarkId = std::int64_t;

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Mat4 = Eigen::Matrix4d;

/// 2 x N stack of pixel observations, columns are (u; v).
using Matrix2Xd = Eigen::Matrix<double, 2, Eigen::Dynamic>;
/// 3 x N stack of 3D points / bearings, columns are (x; y; z).
using Matrix3Xd = Eigen::Matrix<double, 3, Eigen::Dynamic>;

}  // namespace bepnp
