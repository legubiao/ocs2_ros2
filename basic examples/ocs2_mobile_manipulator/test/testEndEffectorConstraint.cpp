/******************************************************************************
Copyright (c) 2017, Farbod Farshidian. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

#include <pinocchio/fwd.hpp>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <ocs2_core/PreComputation.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/misc/LoadStdVectorOfPair.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <ocs2_robotic_assets/package_path.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <ocs2_robotic_tools/end_effector/EndEffectorKinematics.h>

#include "ocs2_mobile_manipulator/FactoryFunctions.h"
#include "ocs2_mobile_manipulator/ManipulatorModelInfo.h"
#include "ocs2_mobile_manipulator/MobileManipulatorPinocchioMapping.h"
#include "ocs2_mobile_manipulator/MobileManipulatorPreComputation.h"
#include "ocs2_mobile_manipulator/constraint/EndEffectorConstraint.h"
#include "ocs2_mobile_manipulator/package_path.h"
#include "ocs2_mobile_manipulator/reference/MobileManipulatorReferenceManager.h"

using namespace ocs2;
using namespace mobile_manipulator;

class testEndEffectorConstraint : public ::testing::Test
{
public:
    using quaternion_t = EndEffectorConstraint::quaternion_t;
    using vector3_t = EndEffectorConstraint::vector3_t;

    testEndEffectorConstraint()
        : pinocchioInterface(createMobileManipulatorPinocchioInterface()),
          modelInfo(loadManipulatorModelInfo()),
          pinocchioMapping(modelInfo)
    {
        // initialize reference manager
        const vector_t positionOrientation = (vector_t(7) << vector3_t::Zero(), quaternion_t(1, 0, 0, 0).coeffs()).
            finished();
        referenceManagerPtr.reset(new ReferenceManager(TargetTrajectories({0.0}, {positionOrientation})));

        // initialize kinematics
        eeKinematicsPtr.reset(
            new PinocchioEndEffectorKinematics(pinocchioInterface, pinocchioMapping, {modelInfo.eeFrame}));
        preComputationPtr.reset(new MobileManipulatorPreComputation(pinocchioInterface, modelInfo));

        x.resize(modelInfo.stateDim);
        x << 1.0, 1.0, 0.5, 2.5, -1.0, 1.5, 0.0, 1.0, 0.0;
    }

    vector_t x;
    PinocchioInterface pinocchioInterface;
    std::unique_ptr<PinocchioEndEffectorKinematics> eeKinematicsPtr;
    std::unique_ptr<MobileManipulatorPreComputation> preComputationPtr;
    std::shared_ptr<ReferenceManager> referenceManagerPtr;
    MobileManipulatorPinocchioMapping pinocchioMapping;
    ManipulatorModelInfo modelInfo;

protected:
    ManipulatorModelInfo loadManipulatorModelInfo()
    {
        // files
        const std::string taskFile = ocs2::mobile_manipulator::getPath() + "/config/mabi_mobile/task.info";
        // read the task file
        boost::property_tree::ptree pt;
        boost::property_tree::read_info(taskFile, pt);
        // resolve meta-information about the model
        // read manipulator type
        ManipulatorModelType modelType = mobile_manipulator::loadManipulatorType(
            taskFile, "model_information.manipulatorModelType");
        // read the frame names
        std::string baseFrame, eeFrame;
        loadData::loadPtreeValue<std::string>(pt, baseFrame, "model_information.baseFrame", false);
        loadData::loadPtreeValue<std::string>(pt, eeFrame, "model_information.eeFrame", false);
        // return model
        return mobile_manipulator::createManipulatorModelInfo(pinocchioInterface, modelType, baseFrame, eeFrame);
    }

    PinocchioInterface createMobileManipulatorPinocchioInterface()
    {
        // files
        const std::string urdfPath = ocs2::robotic_assets::getPath() +
            "/resources/mobile_manipulator/mabi_mobile/urdf/mabi_mobile.urdf";
        const std::string taskFile = ocs2::mobile_manipulator::getPath() + "/config/mabi_mobile/task.info";
        // read manipulator type
        ManipulatorModelType modelType = mobile_manipulator::loadManipulatorType(
            taskFile, "model_information.manipulatorModelType");
        // read the joints to make fixed
        std::vector<std::string> removeJointNames;
        loadData::loadStdVector<std::string>(taskFile, "model_information.removeJoints", removeJointNames, false);
        // initialize pinocchio interface
        return createPinocchioInterface(urdfPath, modelType, removeJointNames);
    }
};

TEST_F(testEndEffectorConstraint, testConstraintEvaluation)
{
    EndEffectorConstraint eeConstraint(*eeKinematicsPtr, *referenceManagerPtr);

    auto& pinocchioInterface = preComputationPtr->getPinocchioInterface();
    const auto& model = pinocchioInterface.getModel();
    auto& data = pinocchioInterface.getData();
    const auto q = pinocchioMapping.getPinocchioJointPosition(x);
    pinocchio::forwardKinematics(model, data, q);
    pinocchio::updateFramePlacements(model, data);
    pinocchio::computeJointJacobians(model, data);

    std::cerr << "constraint:\n" << eeConstraint.getValue(0.0, x, *preComputationPtr) << '\n';
    std::cerr << "approximation:\n" << eeConstraint.getLinearApproximation(0.0, x, *preComputationPtr);
}

namespace
{
    /**
     * Minimal 12D dual-arm kinematics for unit-testing EndEffectorConstraint without external URDF assets:
     * state = [left_pos(3), left_rotvec(3), right_pos(3), right_rotvec(3)].
     */
    class MockDualArmKinematics final : public EndEffectorKinematics<scalar_t>
    {
    public:
        MockDualArmKinematics() : ids_{"left_ee", "right_ee"} {}
        MockDualArmKinematics* clone() const override { return new MockDualArmKinematics(*this); }
        const std::vector<std::string>& getIds() const override { return ids_; }

        std::vector<vector3_t> getPosition(const vector_t& state) const override
        {
            return {state.segment<3>(0), state.segment<3>(6)};
        }

        std::vector<vector3_t> getVelocity(const vector_t& /*state*/, const vector_t& /*input*/) const override
        {
            return {vector3_t::Zero(), vector3_t::Zero()};
        }

        std::vector<vector3_t> getOrientationError(
            const vector_t& state, const std::vector<quaternion_t>& referenceOrientations) const override
        {
            return {
                quaternionDistance(rotVecToQuat(state.segment<3>(3)), referenceOrientations[0]),
                quaternionDistance(rotVecToQuat(state.segment<3>(9)), referenceOrientations[1]),
            };
        }

        std::vector<VectorFunctionLinearApproximation> getPositionLinearApproximation(
            const vector_t& state) const override
        {
            VectorFunctionLinearApproximation left(3, state.size(), 0);
            left.f = state.segment<3>(0);
            left.dfdx.setZero();
            left.dfdx.block<3, 3>(0, 0).setIdentity();

            VectorFunctionLinearApproximation right(3, state.size(), 0);
            right.f = state.segment<3>(6);
            right.dfdx.setZero();
            right.dfdx.block<3, 3>(0, 6).setIdentity();
            return {left, right};
        }

        std::vector<VectorFunctionLinearApproximation> getVelocityLinearApproximation(
            const vector_t& state, const vector_t& input) const override
        {
            return {VectorFunctionLinearApproximation::Zero(3, state.size(), input.size()),
                    VectorFunctionLinearApproximation::Zero(3, state.size(), input.size())};
        }

        std::vector<VectorFunctionLinearApproximation> getOrientationErrorLinearApproximation(
            const vector_t& state, const std::vector<quaternion_t>& referenceOrientations) const override
        {
            const auto errors = getOrientationError(state, referenceOrientations);
            VectorFunctionLinearApproximation left(3, state.size(), 0);
            left.f = errors[0];
            left.dfdx.setZero();
            left.dfdx.block<3, 3>(0, 3).setIdentity();

            VectorFunctionLinearApproximation right(3, state.size(), 0);
            right.f = errors[1];
            right.dfdx.setZero();
            right.dfdx.block<3, 3>(0, 9).setIdentity();
            return {left, right};
        }

    private:
        static quaternion_t rotVecToQuat(const vector3_t& rotVec)
        {
            const scalar_t angle = rotVec.norm();
            if (angle < 1e-12)
            {
                return quaternion_t::Identity();
            }
            return quaternion_t(Eigen::AngleAxis<scalar_t>(angle, rotVec / angle));
        }

        std::vector<std::string> ids_;
    };

    vector_t makeDualTarget(const Eigen::Vector3d& leftPos, const Eigen::Quaterniond& leftQuat,
                            const Eigen::Vector3d& rightPos, const Eigen::Quaterniond& rightQuat)
    {
        vector_t target(14);
        target.segment<3>(0) = leftPos;
        target.segment<4>(3) = leftQuat.normalized().coeffs();
        target.segment<3>(7) = rightPos;
        target.segment<4>(10) = rightQuat.normalized().coeffs();
        return target;
    }
}  // namespace

TEST(EndEffectorConstraintCoupledTest, TracksRightArmOnCouplingManifoldAcrossRotation)
{
    constexpr scalar_t kHalfPi = 1.5707963267948966;
    const Eigen::Vector3d leftPos(0.4, 0.2, 0.8);
    const Eigen::Quaterniond qStart = Eigen::Quaterniond::Identity();
    const Eigen::Quaterniond qEnd(Eigen::AngleAxisd(kHalfPi, Eigen::Vector3d::UnitZ()));

    BimanualCouplingReference coupling;
    coupling.enabled = true;
    coupling.relativePosition = Eigen::Vector3d(0.0, -0.6, 0.0);
    coupling.relativeOrientation = Eigen::Quaterniond(Eigen::AngleAxisd(0.25, Eigen::Vector3d::UnitX()));

    // Endpoint poses on the coupling manifold; linear interpolation of rightPos between t=0 and t=1
    // intentionally cuts across the chord instead of following the circular arc.
    const Eigen::Vector3d rightStart = leftPos + qStart * coupling.relativePosition;
    const Eigen::Vector3d rightEnd = leftPos + qEnd * coupling.relativePosition;
    const Eigen::Quaterniond rightQuatStart = (qStart * coupling.relativeOrientation).normalized();
    const Eigen::Quaterniond rightQuatEnd = (qEnd * coupling.relativeOrientation).normalized();

    MobileManipulatorReferenceManager refManager;
    refManager.setTargetTrajectories(TargetTrajectories(
        {0.0, 1.0},
        {makeDualTarget(leftPos, qStart, rightStart, rightQuatStart),
         makeDualTarget(leftPos, qEnd, rightEnd, rightQuatEnd)},
        {vector_t::Zero(1), vector_t::Zero(1)}));
    refManager.setBimanualCouplingReference(coupling);
    refManager.preSolverRun(0.0, 1.0, vector_t::Zero(12));

    MockDualArmKinematics kinematics;
    EndEffectorConstraint constraint(kinematics, refManager, /*dualArmMode=*/true);
    const PreComputation preComputation;

    // At t = 0.5, left SLERP is at 45 deg around Z; right desired target must lie on the 45 deg arc.
    const Eigen::Quaterniond qMid = qStart.slerp(0.5, qEnd).normalized();
    const Eigen::Vector3d expectedRightMid = leftPos + qMid * coupling.relativePosition;
    const Eigen::Quaterniond expectedRightQuatMid = (qMid * coupling.relativeOrientation).normalized();
    const Eigen::AngleAxisd rightMidAxis(expectedRightQuatMid);

    vector_t stateOnManifold = vector_t::Zero(12);
    stateOnManifold.segment<3>(0) = leftPos;
    stateOnManifold.segment<3>(3) = Eigen::Vector3d(0.0, 0.0, 0.5 * kHalfPi);
    stateOnManifold.segment<3>(6) = expectedRightMid;
    stateOnManifold.segment<3>(9) = rightMidAxis.angle() * rightMidAxis.axis();

    const vector_t residualOnManifold = constraint.getValue(0.5, stateOnManifold, preComputation);
    ASSERT_EQ(residualOnManifold.size(), 12);
    EXPECT_LT(residualOnManifold.norm(), 1e-10);

    const auto approxOnManifold = constraint.getLinearApproximation(0.5, stateOnManifold, preComputation);
    ASSERT_EQ(approxOnManifold.f.size(), 12);
    EXPECT_LT(approxOnManifold.f.norm(), 1e-10);
    // Both left and right arms keep active 1x Jacobian blocks (right arm is NOT zeroed out).
    EXPECT_TRUE(approxOnManifold.dfdx.block(0, 0, 3, 3).isApprox(Eigen::Matrix3d::Identity(), 1e-12));
    EXPECT_TRUE(approxOnManifold.dfdx.block(6, 6, 3, 3).isApprox(Eigen::Matrix3d::Identity(), 1e-12));
    EXPECT_TRUE(approxOnManifold.dfdx.block(9, 9, 3, 3).isApprox(Eigen::Matrix3d::Identity(), 1e-12));

    // Perturb right arm onto the straight-line chord midpoint: residual must reflect arc-vs-chord error.
    vector_t stateOffManifold = stateOnManifold;
    const Eigen::Vector3d chordMid = 0.5 * (rightStart + rightEnd);
    stateOffManifold.segment<3>(6) = chordMid;
    const vector_t residualOffManifold = constraint.getValue(0.5, stateOffManifold, preComputation);
    EXPECT_TRUE(residualOffManifold.head<6>().isZero(1e-10));
    EXPECT_TRUE(residualOffManifold.segment<3>(6).isApprox(chordMid - expectedRightMid, 1e-10));
    EXPECT_GT(residualOffManifold.segment<3>(6).norm(), 0.1);
}
