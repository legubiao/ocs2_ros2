#pragma once

#include <functional>
#include <memory>

#include <ocs2_core/constraint/StateConstraint.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>

namespace ocs2::mobile_manipulator {

struct BimanualCouplingReference {
    bool enabled = false;
    Eigen::Vector3d relativePosition = Eigen::Vector3d::Zero();
    Eigen::Quaterniond relativeOrientation = Eigen::Quaterniond::Identity();
};

/** Keeps the right end effector at a fixed pose relative to the left end effector. */
class BimanualCouplingConstraint final : public StateConstraint {
public:
    using ReferenceReader = std::function<BimanualCouplingReference(scalar_t)>;

    /** Kinematics must be ordered [left, right]. The reader must support parallel solver calls. */
    BimanualCouplingConstraint(const PinocchioEndEffectorKinematics& kinematics, ReferenceReader readReference);
    BimanualCouplingConstraint* clone() const override;
    bool isActive(scalar_t time) const override;
    size_t getNumConstraints(scalar_t time) const override;
    vector_t getValue(scalar_t time, const vector_t& state, const PreComputation& preComputation) const override;
    VectorFunctionLinearApproximation getLinearApproximation(
        scalar_t time, const vector_t& state, const PreComputation& preComputation) const override;

private:
    std::unique_ptr<PinocchioEndEffectorKinematics> kinematics_;
    ReferenceReader readReference_;
};

}  // namespace ocs2::mobile_manipulator
