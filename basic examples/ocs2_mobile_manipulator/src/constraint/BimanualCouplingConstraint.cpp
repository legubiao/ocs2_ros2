#include "ocs2_mobile_manipulator/constraint/BimanualCouplingConstraint.h"

#include <cmath>
#include <stdexcept>
#include <utility>

#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <ocs2_robotic_tools/common/SkewSymmetricMatrix.h>

#include "ocs2_mobile_manipulator/MobileManipulatorPreComputation.h"

namespace ocs2::mobile_manipulator {
namespace {

struct CouplingError {
    Eigen::Matrix<scalar_t, 6, 1> residual;
    Eigen::Vector3d targetOffset;
    Eigen::Quaterniond rightOrientation;
};

/** Principal SO(3) logarithm, with the small-angle limit at the identity. */
Eigen::Vector3d rotationLog(Eigen::Quaterniond rotation) {
    rotation.normalize();
    if (rotation.w() < 0.0) {
        rotation.coeffs() *= -1.0;
    }
    const auto squaredSinHalfAngle = rotation.vec().squaredNorm();
    if (squaredSinHalfAngle < 1e-8) {
        return (2.0 + squaredSinHalfAngle / 3.0 +
                3.0 * squaredSinHalfAngle * squaredSinHalfAngle / 20.0) * rotation.vec();
    }
    const auto sinHalfAngle = std::sqrt(squaredSinHalfAngle);
    return (2.0 * std::atan2(sinHalfAngle, rotation.w()) / sinHalfAngle) * rotation.vec();
}

/** Derivative of Log(R Exp(dtheta)) with respect to dtheta at zero. */
Eigen::Matrix3d rightJacobianInverse(const Eigen::Vector3d& rotationVector) {
    const auto theta = rotationVector.norm();
    const auto skew = skewSymmetricMatrix(rotationVector);
    const auto coefficient = theta < 1e-3
        ? 1.0 / 12.0 + theta * theta / 720.0
        : 1.0 / (theta * theta) - 0.5 / (theta * std::tan(0.5 * theta));
    return Eigen::Matrix3d::Identity() + 0.5 * skew + coefficient * skew * skew;
}

CouplingError computeError(const PinocchioEndEffectorKinematics& kinematics, const PinocchioInterface& pinocchio,
                           const vector_t& state, const BimanualCouplingReference& reference) {
    const auto& ids = kinematics.getIds();
    const auto& model = pinocchio.getModel();
    const auto& frames = pinocchio.getData().oMf;
    const auto leftOrientation = matrixToQuaternion(frames[model.getBodyId(ids[0])].rotation()).normalized();
    const auto rightOrientation = matrixToQuaternion(frames[model.getBodyId(ids[1])].rotation()).normalized();
    const auto positions = kinematics.getPosition(state);
    const auto targetOrientation = leftOrientation * reference.relativeOrientation;

    CouplingError error;
    error.targetOffset = leftOrientation * reference.relativePosition;
    error.rightOrientation = rightOrientation;
    error.residual.head<3>() = positions[1] - positions[0] - error.targetOffset;
    error.residual.tail<3>() = rotationLog(targetOrientation.conjugate() * rightOrientation);
    return error;
}

}  // namespace

BimanualCouplingConstraint::BimanualCouplingConstraint(
    const PinocchioEndEffectorKinematics& kinematics, ReferenceReader readReference)
    : StateConstraint(ConstraintOrder::Linear),
      kinematics_(kinematics.clone()),
      readReference_(std::move(readReference)) {
    if (kinematics.getIds().size() != 2 || !readReference_) {
        throw std::invalid_argument("Bimanual coupling requires two end effectors and a reference reader");
    }
}

BimanualCouplingConstraint* BimanualCouplingConstraint::clone() const {
    return new BimanualCouplingConstraint(*kinematics_, readReference_);
}

bool BimanualCouplingConstraint::isActive(scalar_t time) const {
    return readReference_(time).enabled;
}

size_t BimanualCouplingConstraint::getNumConstraints(scalar_t time) const {
    return isActive(time) ? 6 : 0;
}

vector_t BimanualCouplingConstraint::getValue(
    scalar_t time, const vector_t& state, const PreComputation& preComputation) const {
    const auto reference = readReference_(time);
    if (!reference.enabled) {
        return vector_t::Zero(0);
    }
    const auto& pinocchio = cast<MobileManipulatorPreComputation>(preComputation).getPinocchioInterface();
    kinematics_->setPinocchioInterface(pinocchio);
    return computeError(*kinematics_, pinocchio, state, reference).residual;
}

VectorFunctionLinearApproximation BimanualCouplingConstraint::getLinearApproximation(
    scalar_t time, const vector_t& state, const PreComputation& preComputation) const {
    const auto reference = readReference_(time);
    if (!reference.enabled) {
        return VectorFunctionLinearApproximation(0, state.size(), 0);
    }
    const auto& pinocchio = cast<MobileManipulatorPreComputation>(preComputation).getPinocchioInterface();
    kinematics_->setPinocchioInterface(pinocchio);
    const auto error = computeError(*kinematics_, pinocchio, state, reference);
    const auto jacobians = kinematics_->getSpatialJacobian(state);
    const auto leftAngular = jacobians[0].bottomRows<3>();
    const auto rightAngular = jacobians[1].bottomRows<3>();

    VectorFunctionLinearApproximation approximation(6, state.size(), 0);
    approximation.f = error.residual;
    // Rotating the left end effector also moves the offset target point.
    approximation.dfdx.topRows<3>() = jacobians[1].topRows<3>() - jacobians[0].topRows<3>() +
                                      skewSymmetricMatrix(error.targetOffset) * leftAngular;
    approximation.dfdx.bottomRows<3>() = rightJacobianInverse(error.residual.tail<3>()) *
                                         error.rightOrientation.toRotationMatrix().transpose() *
                                         (rightAngular - leftAngular);
    return approximation;
}

}  // namespace ocs2::mobile_manipulator
