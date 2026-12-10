/******************************************************************************
 * ReferenceManager with switchable HOME joint soft-reference state.
 ******************************************************************************/

#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <utility>

#include <ocs2_oc/synchronized_module/ReferenceManager.h>

#include "ocs2_mobile_manipulator/constraint/BimanualCouplingConstraint.h"
#include "ocs2_mobile_manipulator/reference/HomeJointReferenceSource.h"

namespace ocs2::mobile_manipulator {

/**
 * Same TargetTrajectories API as ReferenceManager, plus arm-local q_home
 * used by HomeJointReferenceConstraint.
 */
class MobileManipulatorReferenceManager : public ReferenceManager,
                                          public HomeJointReferenceSource {
public:
    MobileManipulatorReferenceManager() = default;

    void setHomeJointReferenceEnabled(bool enabled) {
        homeJointReferenceEnabled_.store(enabled, std::memory_order_relaxed);
    }

    [[nodiscard]] bool isHomeJointReferenceEnabled() const override {
        return homeJointReferenceEnabled_.load(std::memory_order_relaxed);
    }

    void setHomeJointReference(const vector_t& armJoints) { homeJointReference_ = armJoints; }

    [[nodiscard]] const vector_t& getHomeJointReference() const override {
        return homeJointReference_;
    }

    void setHomeJointReferenceScale(scalar_t scale) {
        const scalar_t clamped = std::isfinite(scale)
            ? std::clamp(scale, scalar_t(0.0), scalar_t(1.0))
            : scalar_t(1.0);
        homeJointReferenceScale_.store(clamped, std::memory_order_release);
    }

    [[nodiscard]] scalar_t getHomeJointReferenceScale() const override {
        return homeJointReferenceScale_.load(std::memory_order_acquire);
    }

    /** Publish both fields together at the start of the next solver run. */
    void setBimanualCouplingReference(BimanualCouplingReference reference) {
        bimanualCouplingReference_.setBuffer(std::move(reference));
    }

    /** Solver-side read. The active reference is fixed between solver boundaries. */
    [[nodiscard]] const BimanualCouplingReference& getBimanualCouplingReference() const {
        return bimanualCouplingReference_.get();
    }

protected:
    void modifyReferences(scalar_t, scalar_t, const vector_t&, TargetTrajectories&, ModeSchedule&) override {
        bimanualCouplingReference_.updateFromBuffer();
    }

private:
    BufferedValue<BimanualCouplingReference> bimanualCouplingReference_{BimanualCouplingReference{}};
    std::atomic<bool> homeJointReferenceEnabled_{false};
    std::atomic<scalar_t> homeJointReferenceScale_{1.0};
    vector_t homeJointReference_;
};

}  // namespace ocs2::mobile_manipulator
