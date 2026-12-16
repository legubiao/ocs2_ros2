#include <pinocchio/fwd.hpp>
#include <pinocchio/multibody/model.hpp>
#include <gtest/gtest.h>
#include <limits>
#include <ocs2_core/PreComputation.h>
#include <ocs2_mobile_manipulator/cost/QuadraticInputCost.h>
#include <ocs2_mobile_manipulator/reference/MobileManipulatorReferenceManager.h>

namespace ocs2::mobile_manipulator {
namespace {

TEST(HomeNullSpace, ProjectionPreservesTaskAndDirectionUnderSaturation) {
    ArmJacobian J = ArmJacobian::Identity();
    J(0, 6) = 2.0;
    const ArmVector e = ArmVector::Unit(6) * 10;
    HomeNullSpaceSettings s;
    const auto v = projectHomeVelocity(J, e, 1, s);
    EXPECT_LT((J * v).norm(), 1e-12);
    EXPECT_GT(v.dot(e), 0);
    EXPECT_NEAR(v.cwiseAbs().maxCoeff(), s.maxVelocity, 1e-12);
    EXPECT_TRUE(projectHomeVelocity(J, e, 0, s).isApprox(s.minFadeScale * v));
    J.row(0) *= -1;
    EXPECT_TRUE(projectHomeVelocity(J, e, 1, s).isApprox(v));
    EXPECT_TRUE(projectHomeVelocity(J, -e, 1, s).isApprox(-v));
}

TEST(HomeNullSpace, DeadbandRankLossAndInvalidInput) {
    ArmJacobian J = ArmJacobian::Identity();
    const ArmVector e = ArmVector::Unit(6);
    HomeNullSpaceSettings s;
    EXPECT_TRUE(projectHomeVelocity(J, e * 0.01, 1, s).isZero());
    EXPECT_TRUE(projectHomeVelocity(J, ArmVector::Unit(0), 1, s).isZero());
    const auto full = projectHomeVelocity(J, e, 1, s);
    J(5, 5) = s.singularityThreshold * 0.5;
    EXPECT_TRUE(projectHomeVelocity(J, e, 1, s).isApprox(full * 0.5));
    J(5, 5) = 0;
    EXPECT_TRUE(projectHomeVelocity(J, e, 1, s).isZero());
    J(5, 5) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_TRUE(projectHomeVelocity(J, e, 1, s).isZero());
    boost::property_tree::ptree home;
    home.put("minFadeScale", 1.1);
    EXPECT_THROW(HomeNullSpaceSettings::load(home), std::invalid_argument);
}

// At zero configuration the two final coaxial joints span one redundant direction.
pinocchio::Model dualModel() {
    pinocchio::Model model;
    for (const std::string side : {"left", "right"}) {
        pinocchio::JointIndex parent = 0;
        int index = 0;
        auto add = [&](const auto& joint) {
            parent = model.addJoint(parent, joint, pinocchio::SE3::Identity(), side + std::to_string(++index));
        };
        add(pinocchio::JointModelPX());
        add(pinocchio::JointModelPY());
        add(pinocchio::JointModelPZ());
        add(pinocchio::JointModelRX());
        add(pinocchio::JointModelRY());
        add(pinocchio::JointModelRZ());
        add(pinocchio::JointModelRZ());
        model.addFrame(pinocchio::Frame(side, parent, 0, pinocchio::SE3::Identity(), pinocchio::OP_FRAME));
    }
    return model;
}

TEST(HomeNullSpace, FrozenPerSolveAndSharedWithClones) {
    const PinocchioInterface pin(dualModel());
    const ManipulatorModelInfo info{ManipulatorModelType::DefaultManipulator, 14, 14, 14, "", "left", "right", {}};
    MobileManipulatorReferenceManager manager;
    manager.configureNullSpace(std::make_shared<HomeNullSpaceVelocity>(
        pin, info, true, std::vector<size_t>{}, HomeNullSpaceSettings{}));
    const vector_t state = vector_t::Zero(14);
    const vector_t desired = vector_t::Constant(14, 0.1);
    const TargetTrajectories target({0.}, {state}, {desired});
    const matrix_t R = 0.001 * matrix_t::Identity(14, 14);
    QuadraticInputCost cost(R, 14, manager.nullSpace());
    std::unique_ptr<QuadraticInputCost> copy(cost.clone());
    vector_t home = state;
    home(6) = home(13) = 1;
    manager.setHomeJointReference(home);
    manager.setHomeJointReferenceScales({0, 1});
    manager.setHomeJointReferenceEnabled(true);
    manager.preSolverRun(0, 1, state);
    const vector_t offset = manager.nullSpace()->velocity();
    EXPECT_GT(offset(13), 0);
    EXPECT_NEAR(offset(6), 0.2 * offset(13), 1e-12);
    EXPECT_NEAR(offset(12) + offset(13), 0, 1e-12);

    manager.setHomeJointReference(-home);
    const auto approx = copy->getQuadraticApproximation(0, state, desired, target, PreComputation{});
    EXPECT_TRUE(approx.dfduu.isApprox(R));
    EXPECT_TRUE(approx.dfdu.isApprox(-R * offset));
    EXPECT_NEAR(cost.getValue(0, state, desired + offset, target, PreComputation{}), 0, 1e-14);
    manager.preSolverRun(1, 2, state);
    EXPECT_TRUE(manager.nullSpace()->velocity().isApprox(-offset));
    manager.setHomeJointReferenceEnabled(false);
    manager.preSolverRun(2, 3, state);
    EXPECT_TRUE(manager.nullSpace()->velocity().isZero());
    EXPECT_DOUBLE_EQ(copy->getValue(0, state, desired, target, PreComputation{}), 0);
}

TEST(HomeNullSpace, ExclusionsAndLayoutValidation) {
    const PinocchioInterface pin(dualModel());
    ManipulatorModelInfo info{ManipulatorModelType::DefaultManipulator, 14, 14, 14, "", "left", "right", {}};
    HomeNullSpaceVelocity projection(pin, info, true, {6}, {});
    vector_t home = vector_t::Zero(14);
    home(6) = 1;
    projection.setHome(home);
    projection.update(vector_t::Zero(14), true, {});
    EXPECT_TRUE(projection.velocity().isZero());
    std::swap(info.eeFrame, info.eeFrame1);
    EXPECT_THROW(HomeNullSpaceVelocity(pin, info, true, {}, {}), std::invalid_argument);
}

}  // namespace
}  // namespace ocs2::mobile_manipulator
