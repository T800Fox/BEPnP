#include "bepnp/uncertainty_gv/adapters/BiasElimAbsoluteAdapter.hpp"

namespace bepnp {

BiasElimAbsoluteAdapter::BiasElimAbsoluteAdapter(
    const opengv::bearingVectors_t& bearingVectors,
    const opengv::points_t& points,
    const covariances_t& covariances
) : CentralAbsoluteAdapter(bearingVectors, points),
    _covariances(covariances) {
    requireSameSize(bearingVectors, points, covariances);
    resetDepthFilter();
}

BiasElimAbsoluteAdapter::BiasElimAbsoluteAdapter(
    const opengv::bearingVectors_t& bearingVectors,
    const opengv::points_t& points, 
    const covariances_t& covariances,
    const opengv::rotation_t& R
) : CentralAbsoluteAdapter(bearingVectors, points, R),
    _covariances(covariances) {
    requireSameSize(bearingVectors, points, covariances);
    resetDepthFilter();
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
    resetDepthFilter();
}

BiasElimAbsoluteAdapter::~BiasElimAbsoluteAdapter() = default;



void BiasElimAbsoluteAdapter::requireSameSize(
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

void BiasElimAbsoluteAdapter::resetDepthFilter() {
    _active.resize(_points.size());
    std::iota(_active.begin(), _active.end(), std::size_t{0});
}

std::size_t BiasElimAbsoluteAdapter::runDepthFilter(double minDepth, double maxDepth) {
    if (minDepth < 0.0 || maxDepth < minDepth) {
        throw std::invalid_argument(
            "BiasEliminAbsoluteAdapter::runDepthFilter: require 0 <= minDepth <= maxDepth (got " +
            std::to_string(minDepth) + ", " + std::to_string(maxDepth) + ")"
        );
    }

    _minDepth = minDepth;
    _maxDepth = maxDepth;

    const double lo2 = _minDepth * _minDepth;
    const double hi2 = _maxDepth * _maxDepth;

    _active.clear();
    _active.reserve(_points.size());
    for (std::size_t i = 0; i < _points.size(); ++i) {
        const double z = _points[i].z();
        const double d2 = _points[i].squaredNorm();
        if (d2 >= lo2 && d2 <= hi2 && z > 0.0) {
            _active.push_back(i);
        }
    }

    return _active.size();
}

std::size_t BiasElimAbsoluteAdapter::runDepthFilter() {
    return runDepthFilter(_minDepth, _maxDepth);
}

std::size_t BiasElimAbsoluteAdapter::originalIndex(std::size_t index) const {
    assert(index < _active.size());
    return _active[index];
}


// --- Index-mapped accessors ---

opengv::bearingVector_t BiasElimAbsoluteAdapter::getBearingVector(std::size_t index) const {
    return _bearingVectors[originalIndex(index)];
}

opengv::point_t BiasElimAbsoluteAdapter::getPoint(std::size_t index) const {
    return _points[originalIndex(index)];
}

std::size_t BiasElimAbsoluteAdapter::getNumberCorrespondences() const {
    return _active.size();
}

covariance_t BiasElimAbsoluteAdapter::getCovariance(std::size_t index) const {
    return _covariances[originalIndex(index)];
}

} // namespace bepnp