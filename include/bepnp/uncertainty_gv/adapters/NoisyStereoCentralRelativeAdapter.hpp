#pragma once

#include <cstddef> 
#include <string>

#include <opengv/relative_pose/RelativeAdapterBase.hpp>
#include <opengv/types.hpp>

#include "bepnp/core/bearings.hpp"

namespace bepnp
{

class NoisyStereoCentralRelativeAdapter : public opengv::relative_pose::RelativeAdapterBase {
    protected:
        using RelativeAdapterBase::_R12;
        using RelativeAdapterBase::_t12;

    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        NoisyStereoCentralRelativeAdapter(
            const opengv::bearingVectors_t& bearingVectors1,
            const opengv::bearingVectors_t& bearingVectors2,
            const opengv::bearingVectors_t& bearingVectors3,
            const opengv::translation_t& t12,
            const opengv::rotation_t& R12
        );

        ~NoisyStereoCentralRelativeAdapter() override;

        // --- opengv::relative_pose::RelativeAdapterBase interface ---
        // bearings for left keyframe
        opengv::bearingVector_t getBearingVector1(std::size_t index) const override;
        // bearings for right keyframe
        opengv::bearingVector_t getBearingVector2(std::size_t index) const override;

        // Pure virtual, weighting for bepnp method done by triangulated pos
        double getWeight(std::size_t index) const override;

        // zero
        opengv::translation_t getCamOffset1(std::size_t index) const override;
        // identity
        opengv::rotation_t getCamRotation1(std::size_t index) const override;
        // zero
        opengv::translation_t getCamOffset2(std::size_t index) const override;
        // identity
        opengv::rotation_t getCamRotation2(std::size_t index) const override;
        // size of bearing set
        std::size_t getNumberCorrespondences() const override;

        // --- third view extension ---
        // bearings for left currentframe
        opengv::bearingVector_t getBearingVector3(std::size_t index) const;
        // bepnp lit. does triangulation in normalised image coords
        // Forwards to bepnp::toNormalised (core/bearings.hpp).
        static Eigen::Vector3d toNormalised(const opengv::bearingVector_t& bearing);

    protected:
        const opengv::bearingVectors_t& _bearingVectors1; // KF - left
        const opengv::bearingVectors_t& _bearingVectors2; // KF - right
        const opengv::bearingVectors_t& _bearingVectors3; // CF - left
};

} // namespace bepnp

