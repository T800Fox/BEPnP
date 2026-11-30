#include "bepnp/uncertainty_gv/adapters/NoisyStereoCentralRelativeAdapter.hpp"

#include <cassert>
#include <stdexcept>

namespace bepnp {

NoisyStereoCentralRelativeAdapter::NoisyStereoCentralRelativeAdapter(
            const opengv::bearingVectors_t& bearingVectors1,
            const opengv::bearingVectors_t& bearingVectors2,
            const opengv::bearingVectors_t& bearingVectors3,
            const opengv::translation_t& t12,
            const opengv::rotation_t& R12)
            : RelativeAdapterBase(t12, R12),
            _bearingVectors1(bearingVectors1),
            _bearingVectors2(bearingVectors2),
            _bearingVectors3(bearingVectors3) {
    assert(_bearingVectors1.size() == _bearingVectors2.size());
    assert(_bearingVectors2.size() == _bearingVectors3.size());
}


NoisyStereoCentralRelativeAdapter::~NoisyStereoCentralRelativeAdapter() =
    default;


Eigen::Vector3d NoisyStereoCentralRelativeAdapter::toNormalised(
    const opengv::bearingVector_t& bearing
) {
  // Kept for existing callers; the helper now lives in core/bearings.hpp so
  // the absolute-pose code can use it without depending on this adapter.
  return bepnp::toNormalised(bearing);
}



opengv::bearingVector_t NoisyStereoCentralRelativeAdapter::getBearingVector1(
    std::size_t index) const {
  assert(index < _bearingVectors1.size());
  return _bearingVectors1[index];
}

opengv::bearingVector_t NoisyStereoCentralRelativeAdapter::getBearingVector2(
    std::size_t index) const {
  assert(index < _bearingVectors2.size());
  return _bearingVectors2[index];
}

opengv::bearingVector_t NoisyStereoCentralRelativeAdapter::getBearingVector3(
    std::size_t index) const {
  assert(index < _bearingVectors3.size());
  return _bearingVectors3[index];
}

double NoisyStereoCentralRelativeAdapter::getWeight(
    std::size_t /*index*/) const {
  throw std::logic_error(
      "NoisyStereoCentralRelativeAdapter::getWeight: per-point weights are not "
      "defined for this adapter");
}

opengv::translation_t NoisyStereoCentralRelativeAdapter::getCamOffset1(
    std::size_t /*index*/) const {
  return opengv::translation_t::Zero();
}

opengv::rotation_t NoisyStereoCentralRelativeAdapter::getCamRotation1(
    std::size_t /*index*/) const {
  return opengv::rotation_t::Identity();
}

opengv::translation_t NoisyStereoCentralRelativeAdapter::getCamOffset2(
    std::size_t /*index*/) const {
  return opengv::translation_t::Zero();
}

opengv::rotation_t NoisyStereoCentralRelativeAdapter::getCamRotation2(
    std::size_t /*index*/) const {
  return opengv::rotation_t::Identity();
}

std::size_t NoisyStereoCentralRelativeAdapter::getNumberCorrespondences()
    const {
  return _bearingVectors1.size();
}

}