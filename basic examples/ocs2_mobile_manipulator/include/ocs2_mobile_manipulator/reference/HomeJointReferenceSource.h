/******************************************************************************
 * Abstract source for HOME joint soft-reference (q_home + runtime enable).
 ******************************************************************************/

#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <ocs2_core/Types.h>

namespace ocs2::mobile_manipulator {

// Publish both arm scales in one atomic snapshot, including during resets.
struct HomeJointReferenceScales {
    float left = 1.f;
    float right = 1.f;

    static float clamp(scalar_t value) {
        return std::isfinite(value) ? static_cast<float>(std::clamp(value, 0.0, 1.0)) : 1.f;
    }

    HomeJointReferenceScales() = default;
    HomeJointReferenceScales(scalar_t l, scalar_t r) : left(clamp(l)), right(clamp(r)) {}
    scalar_t shared() const { return std::max(left, right); }
};

/**
 * Read-only view used by HomeJointReferenceConstraint.
 * Controllers mutate state via the concrete ReferenceManager subclass.
 */
class HomeJointReferenceSource {
public:
    virtual ~HomeJointReferenceSource() = default;

    [[nodiscard]] virtual bool isHomeJointReferenceEnabled() const = 0;
    [[nodiscard]] virtual const vector_t& getHomeJointReference() const = 0;
    void setHomeJointReferenceScale(scalar_t scale) { setHomeJointReferenceScales({scale, scale}); }
    void setHomeJointReferenceScales(HomeJointReferenceScales scales) {
        scales_.store(scales, std::memory_order_release);
    }
    [[nodiscard]] HomeJointReferenceScales getHomeJointReferenceScales() const {
        return scales_.load(std::memory_order_acquire);
    }
    [[nodiscard]] scalar_t getHomeJointReferenceScale() const { return getHomeJointReferenceScales().shared(); }

    // Indices refer to q_home, before filtering excluded joints. Non-arm joints use the shared scale.
    void setHomeArmLayout(size_t start, size_t leftDof, size_t rightDof) {
        leftStart_ = start;
        rightStart_ = start + leftDof;
        end_ = rightStart_ + rightDof;
    }
    scalar_t scaleForJoint(size_t index, HomeJointReferenceScales scales) const {
        if (index < leftStart_ || index >= end_) return scales.shared();
        return index < rightStart_ ? scales.left : scales.right;
    }

private:
    std::atomic<HomeJointReferenceScales> scales_{HomeJointReferenceScales{}};
    size_t leftStart_ = 0, rightStart_ = 0, end_ = 0;
};

}  // namespace ocs2::mobile_manipulator
