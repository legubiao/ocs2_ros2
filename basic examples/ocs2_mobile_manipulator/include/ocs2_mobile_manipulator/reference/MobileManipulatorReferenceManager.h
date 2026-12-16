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
#include "ocs2_mobile_manipulator/reference/HomeNullSpaceVelocity.h"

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

    void setHomeJointReference(const vector_t& armJoints) {
        homeJointReference_ = armJoints;
        if (nullSpace_) nullSpace_->setHome(armJoints);
    }

    // Configure before constructing the cost clones.
    void configureNullSpace(std::shared_ptr<HomeNullSpaceVelocity> projection) {
        nullSpace_ = std::move(projection);
        nullSpace_->setHome(homeJointReference_);
    }

    std::shared_ptr<const HomeNullSpaceVelocity> nullSpace() const { return nullSpace_; }

    [[nodiscard]] const vector_t& getHomeJointReference() const override {
        return homeJointReference_;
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
    void modifyReferences(scalar_t, scalar_t, const vector_t& state, TargetTrajectories&, ModeSchedule&) override {
        bimanualCouplingReference_.updateFromBuffer();
        if (nullSpace_) nullSpace_->update(state, isHomeJointReferenceEnabled(), getHomeJointReferenceScales());
    }

private:
    BufferedValue<BimanualCouplingReference> bimanualCouplingReference_{BimanualCouplingReference{}};
    std::atomic<bool> homeJointReferenceEnabled_{false};
    vector_t homeJointReference_;
    std::shared_ptr<HomeNullSpaceVelocity> nullSpace_;
};

}  // namespace ocs2::mobile_manipulator
