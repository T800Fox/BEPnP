#include "bepnp/uncertainty_gv/adapters/BiasElimAbsoluteAdapter.hpp"

#include <stdexcept>
#include <string>

namespace bepnp {

BiasElimAbsoluteAdapter::BiasElimAbsoluteAdapter(const StereoFrame& kf,
                                                 const Calibration& calib)
    : calib_(calib) {
  const auto n = static_cast<std::size_t>(kf.size());
  kf_left_.reserve(n);
  kf_right_.reserve(n);
  ids_.reserve(n);
  weights_.assign(n, 1.0);

  for (Eigen::Index i = 0; i < kf.size(); ++i) {
    const opengv::bearingVector_t bl =
        calib_.normalize(kf.left_pts(0, i), kf.left_pts(1, i)).normalized();
    const opengv::bearingVector_t br =
        calib_.normalize(kf.right_pts(0, i), kf.right_pts(1, i)).normalized();
    kf_left_.push_back(bl);
    kf_right_.push_back(br);
    ids_.push_back(kf.point_ids[static_cast<std::size_t>(i)]);
  }
}

void BiasElimAbsoluteAdapter::checkIndex(std::size_t i) const {
  if (i >= ids_.size()) {
    throw std::out_of_range("BiasElimAbsoluteAdapter: index " +
                            std::to_string(i) + " out of range (" +
                            std::to_string(ids_.size()) + ")");
  }
}

opengv::bearingVector_t BiasElimAbsoluteAdapter::getBearingVector(
    std::size_t index) const {
  checkIndex(index);
  if (current_.empty()) {
    throw std::logic_error(
        "BiasElimAbsoluteAdapter: current-frame bearings not populated yet "
        "(added in a later increment)");
  }
  return current_[index];
}

double BiasElimAbsoluteAdapter::getWeight(std::size_t index) const {
  checkIndex(index);
  return weights_[index];
}

opengv::translation_t BiasElimAbsoluteAdapter::getCamOffset(
    std::size_t /*index*/) const {
  return opengv::translation_t::Zero();
}

opengv::rotation_t BiasElimAbsoluteAdapter::getCamRotation(
    std::size_t /*index*/) const {
  return opengv::rotation_t::Identity();
}

opengv::point_t BiasElimAbsoluteAdapter::getPoint(std::size_t index) const {
  checkIndex(index);
  if (points_.empty()) {
    throw std::logic_error(
        "BiasElimAbsoluteAdapter: 3D points not populated yet (triangulated by "
        "the SAC problem in a later increment)");
  }
  return points_[index];
}

std::size_t BiasElimAbsoluteAdapter::getNumberCorrespondences() const {
  return ids_.size();
}

const opengv::bearingVector_t& BiasElimAbsoluteAdapter::keyframeLeftBearing(
    std::size_t i) const {
  checkIndex(i);
  return kf_left_[i];
}

const opengv::bearingVector_t& BiasElimAbsoluteAdapter::keyframeRightBearing(
    std::size_t i) const {
  checkIndex(i);
  return kf_right_[i];
}

LandmarkId BiasElimAbsoluteAdapter::landmarkId(std::size_t i) const {
  checkIndex(i);
  return ids_[i];
}

}  // namespace bepnp
