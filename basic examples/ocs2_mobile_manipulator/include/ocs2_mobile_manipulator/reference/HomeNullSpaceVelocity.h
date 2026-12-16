#pragma once

#include <array>
#include <vector>

#include <boost/property_tree/ptree.hpp>
#include <ocs2_core/thread_support/BufferedValue.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "ocs2_mobile_manipulator/ManipulatorModelInfo.h"
#include "ocs2_mobile_manipulator/reference/HomeJointReferenceSource.h"

namespace ocs2::mobile_manipulator {

struct HomeNullSpaceSettings {
    scalar_t gain = 0.3;
    scalar_t maxVelocity = 0.15;
    scalar_t deadband = 0.02;
    scalar_t minFadeScale = 0.2;
    scalar_t singularityThreshold = 0.02;

    static HomeNullSpaceSettings load(const boost::property_tree::ptree& home);
};

using ArmJacobian = Eigen::Matrix<scalar_t, 6, 7>;
using ArmVector = Eigen::Matrix<scalar_t, 7, 1>;

ArmVector projectHomeVelocity(const ArmJacobian& jacobian, const ArmVector& homeError,
                              scalar_t fade, const HomeNullSpaceSettings& settings);

// One writer at the solver boundary. All cost clones read the same frozen offset.
class HomeNullSpaceVelocity {
public:
    HomeNullSpaceVelocity(const PinocchioInterface& pinocchio, const ManipulatorModelInfo& info,
                          bool dualArm, const std::vector<size_t>& excluded, HomeNullSpaceSettings settings);

    void setHome(const vector_t& home) { home_.setBuffer(home); }
    void update(const vector_t& state, bool enabled, HomeJointReferenceScales scales);
    const vector_t& velocity() const { return velocity_; }

private:
    PinocchioInterface pinocchio_;
    HomeNullSpaceSettings settings_;
    std::array<size_t, 2> frames_{};
    BufferedValue<vector_t> home_{vector_t{}};
    vector_t mask_;
    vector_t velocity_;
    Eigen::Matrix<scalar_t, 6, Eigen::Dynamic> jacobian_;
};

}  // namespace ocs2::mobile_manipulator
