#include "bepnp/uncertainty_gv/adapters/BiasElimAbsoluteAdapter.hpp"

namespace bepnp {
namespace {

void requireSameSize(
    const opengv::bearingVectors_t& bearings,
    const opengv::points_t& points,
    const covariances_t covariances
) {
    if (bearings.size() != points.size() || points.size() != covariances.size()) {
        throw std::invalid_argument(
            "BiasElimAbsoluteAdapter: size mismatch (" +
            std::to_string(bearings.size()) + " bearings, " +
            std::to_string(points.size()) + " points, " + 
            std::to_string(covariances.size()) + " covariances)"
        );
    }
}

} // namespace

BiasElimAbsoluteAdapter::BiasElimAbsoluteAdapter(
    const opengv::bearingVectors_t& bearingVectors,
    const opengv::points_t& points,
    const covariances_t& covariances
) : CentralAbsoluteAdapter(bearingVectors, points),
    _covariances(covariances) {
    requireSameSize(bearingVectors, points, covariances);
}

BiasElimAbsoluteAdapter::BiasElimAbsoluteAdapter(
    const opengv::bearingVectors_t& bearingVectors,
    const opengv::points_t& points, 
    const covariances_t& covariances,
    const opengv::rotation_t& R
) : CentralAbsoluteAdapter(bearingVectors, points, R),
    _covariances(covariances) {
    requireSameSize(bearingVectors, points, covariances);
}

BiasElimAbsoluteAdapter::BiasElimAbsoluteAdapter(
    const opengv::bearingVectors_t& bearingVectors,
    const opengv::points_t& points, 
    const covariances_t& covariances,
    const opengv::translation_t& t, 
    const opengv::rotation_t& R
) : CentralAbsoluteAdapter(bearingVectors, points, t, R),
    _covariances(covariances) {
    requireSameSize(bearingVectors, points, covariances);
}

BiasElimAbsoluteAdapter::~BiasElimAbsoluteAdapter() = default;

covariance_t BiasElimAbsoluteAdapter::getCovariance(std::size_t index) const {
  assert(index < _covariances.size());
  return _covariances[index];
}

} // namespace bepnp