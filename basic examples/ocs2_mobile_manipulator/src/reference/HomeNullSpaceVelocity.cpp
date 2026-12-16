#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "ocs2_mobile_manipulator/reference/HomeNullSpaceVelocity.h"

namespace ocs2::mobile_manipulator {

HomeNullSpaceSettings HomeNullSpaceSettings::load(const boost::property_tree::ptree& home) {
    HomeNullSpaceSettings s;
    auto read = [&home](const char* key, scalar_t fallback) {
        const auto value = home.get_child_optional(key);
        return value ? value->get_value<scalar_t>() : fallback;
    };
    s.gain = read("nullSpaceGain", s.gain);
    s.maxVelocity = read("maxNullSpaceVelocity", s.maxVelocity);
    s.deadband = read("nullSpaceDeadband", s.deadband);
    s.minFadeScale = read("minFadeScale", s.minFadeScale);
    s.singularityThreshold = read("singularityThreshold", s.singularityThreshold);
    if (!std::isfinite(s.gain) || s.gain < 0 || !std::isfinite(s.maxVelocity) || s.maxVelocity <= 0 ||
        !std::isfinite(s.deadband) || s.deadband < 0 || !std::isfinite(s.minFadeScale) ||
        s.minFadeScale < 0 || s.minFadeScale > 1 || !std::isfinite(s.singularityThreshold) ||
        s.singularityThreshold <= 0) {
        throw std::invalid_argument("Invalid homeJointReference null-space velocity settings");
    }
    return s;
}

ArmVector projectHomeVelocity(const ArmJacobian& jacobian, const ArmVector& homeError,
                              scalar_t fade, const HomeNullSpaceSettings& s) {
    if (!jacobian.allFinite() || !homeError.allFinite() || !std::isfinite(fade)) return ArmVector::Zero();
    const Eigen::JacobiSVD<ArmJacobian> svd(jacobian, Eigen::ComputeFullV);
    if (svd.info() != Eigen::Success) return ArmVector::Zero();

    // At rank loss there is no unique 1-D direction. Fade out before it can switch.
    const scalar_t t = std::clamp(svd.singularValues()(5) / s.singularityThreshold, 0.0, 1.0);
    const scalar_t conditioning = t * t * (3.0 - 2.0 * t);
    const auto z = svd.matrixV().col(6);
    const scalar_t error = z.dot(homeError);
    const scalar_t distance = std::max(0.0, std::abs(error) - s.deadband);
    // z*z^T is invariant to the SVD sign. Bound the whole arm, never individual joints.
    const scalar_t speed = std::min(s.gain * distance, s.maxVelocity / z.cwiseAbs().maxCoeff());
    const scalar_t scale = s.minFadeScale + (1.0 - s.minFadeScale) * std::clamp(fade, 0.0, 1.0);
    return z * (std::copysign(speed, error) * scale * conditioning);
}

HomeNullSpaceVelocity::HomeNullSpaceVelocity(const PinocchioInterface& pinocchio, const ManipulatorModelInfo& info,
                                             bool dualArm, const std::vector<size_t>& excluded,
                                             HomeNullSpaceSettings settings)
    : pinocchio_(pinocchio), settings_(settings), mask_(vector_t::Ones(info.armDim)),
      velocity_(vector_t::Zero(info.inputDim)), jacobian_(6, info.armDim) {
    const auto& model = pinocchio_.getModel();
    const size_t dim = dualArm ? 14 : 7;
    if (info.manipulatorModelType != ManipulatorModelType::DefaultManipulator ||
        info.armDim != dim || info.inputDim != dim || info.stateDim != dim ||
        model.nq != static_cast<int>(dim) || model.nv != static_cast<int>(dim)) {
        throw std::invalid_argument("nullSpaceVelocity requires fixed-base seven-axis arms");
    }
    for (size_t i = 0; i < dim / 7; ++i) {
        frames_[i] = model.getFrameId(i == 0 ? info.eeFrame : info.eeFrame1);
        if (frames_[i] >= model.frames.size()) throw std::invalid_argument("Unknown HOME projection frame");
        // Reject coupled or reordered chains instead of projecting through the wrong columns.
        auto joint = model.frames[frames_[i]].parentJoint;
        for (int j = 6; j >= 0; --j) {
            if (!joint || model.joints[joint].nv() != 1 || model.joints[joint].idx_v() != int(7 * i) + j) {
                throw std::invalid_argument("nullSpaceVelocity expects contiguous seven-axis chains in EE order");
            }
            joint = model.parents[joint];
        }
        if (joint) throw std::invalid_argument("nullSpaceVelocity requires independent arm chains");
    }
    for (const auto index : excluded) {
        if (index >= dim) throw std::invalid_argument("Invalid HOME exclusion index");
        mask_(index) = 0;
    }
}

void HomeNullSpaceVelocity::update(const vector_t& state, bool enabled, HomeJointReferenceScales scales) {
    velocity_.setZero();
    home_.updateFromBuffer();
    const auto& home = home_.get();
    if (!enabled || home.size() != velocity_.size() || state.size() != velocity_.size() ||
        !home.allFinite() || !state.allFinite()) return;

    const auto& model = pinocchio_.getModel();
    auto& data = pinocchio_.getData();
    pinocchio::computeJointJacobians(model, data, state);
    pinocchio::updateFramePlacements(model, data);
    for (int offset = 0; offset < state.size(); offset += 7) {
        jacobian_.setZero();
        pinocchio::getFrameJacobian(model, data, frames_[offset / 7], pinocchio::LOCAL_WORLD_ALIGNED, jacobian_);
        // Exclusions remove HOME attraction, not the joint's contribution to the task Jacobian.
        const ArmVector error = mask_.segment<7>(offset).cwiseProduct(home.segment<7>(offset) - state.segment<7>(offset));
        velocity_.segment<7>(offset) = projectHomeVelocity(
            jacobian_.middleCols<7>(offset), error, offset == 0 ? scales.left : scales.right, settings_);
    }
}

}  // namespace ocs2::mobile_manipulator
