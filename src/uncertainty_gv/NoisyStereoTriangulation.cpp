#include "bepnp/uncertainty_gv/NoisyStereoTriangulation.hpp"

#include <stdexcept>

namespace bepnp {
namespace triangulation {
namespace {

double estimateVariance(const NoisyStereoCentralRelativeAdapter& adapter) {
    throw std::logic_error("STUB: estimateVariance");
}

PointWithCovariance triangulateIndexAtVariance(
    const NoisyStereoCentralRelativeAdapter& adapter,
    std::size_t index,
    double variance
) {
    throw std::logic_error("STUB: triangulateIndexAtVariance");
}

} // namespace

PointWithCovariance triangulateIndexWithCovariance(
    const NoisyStereoCentralRelativeAdapter& adapter,
    std::size_t index
) {
    return triangulateIndexAtVariance(
        adapter, 
        index, 
        estimateVariance(adapter)
    );
}


std::vector<PointWithCovariance> triangulateAllWithCovariance(
    const NoisyStereoCentralRelativeAdapter& adapter
) {
    const double variance = estimateVariance(adapter);

    std::vector<PointWithCovariance> out;
    out.reserve(adapter.getNumberCorrespondences());
    for (std::size_t i = 0; i < adapter.getNumberCorrespondences(); ++i) {
        out.push_back(triangulateIndexAtVariance(adapter, i, variance));
    }

    return out;
}

} // namespace triangulation
} // namespace bepnp