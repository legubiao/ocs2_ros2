#include <gtest/gtest.h>
#include <ocs2_core/PreComputation.h>
#include <ocs2_mobile_manipulator/constraint/HomeJointReferenceConstraint.h>
#include <ocs2_mobile_manipulator/constraint/JointPositionPenalty.h>
#include <ocs2_mobile_manipulator/reference/HomeJointReferenceFade.h>

namespace ocs2::mobile_manipulator {
namespace {

TEST(PositionTracking, BarrierDerivativesAndCutoff) {
    SmoothThresholdBarrier p(1e-3, 1e-3, 0.2);
    std::unique_ptr<PenaltyBase> copy(p.clone());
    for (double h : {0.2, 0.36, 1.34}) {
        EXPECT_DOUBLE_EQ(copy->getValue(0, h), 0);
        EXPECT_DOUBLE_EQ(copy->getDerivative(0, h), 0);
        EXPECT_DOUBLE_EQ(copy->getSecondDerivative(0, h), 0);
    }
    constexpr double eps = 1e-7;
    for (double h : {-0.01, 0., 0.0009, 0.0011, 0.05, 0.19, 0.1999}) {
        EXPECT_GT(p.getValue(0, h), 0);
        EXPECT_LT(p.getDerivative(0, h), 0);
        EXPECT_GT(p.getSecondDerivative(0, h), 0);
        EXPECT_NEAR(p.getDerivative(0, h),
                    (p.getValue(0, h + eps) - p.getValue(0, h - eps)) / (2 * eps), 1e-7);
        EXPECT_NEAR(p.getSecondDerivative(0, h),
                    (p.getDerivative(0, h + eps) - p.getDerivative(0, h - eps)) / (2 * eps), 1e-5);
    }
    for (double h : {0.001, 0.2}) {
        EXPECT_NEAR(p.getValue(0, h - 1e-12), p.getValue(0, h + 1e-12), 1e-10);
        EXPECT_NEAR(p.getDerivative(0, h - 1e-12), p.getDerivative(0, h + 1e-12), 1e-8);
        EXPECT_NEAR(p.getSecondDerivative(0, h - 1e-12), p.getSecondDerivative(0, h + 1e-12), 1e-5);
    }
}

TEST(PositionTracking, LegacyDefaultsAndValidation) {
    boost::property_tree::ptree pt;
    EXPECT_FALSE(loadHomeJointReferenceFadeConfig(pt).perArm);
    EXPECT_LT(makeJointPositionPenalty(pt, 0.001, 0.001)->getDerivative(0, 0.36), 0);
    pt.put("jointPositionLimits.penaltyType", "smoothThresholdBarrier");
    pt.put("jointPositionLimits.activationDistance", 0.2);
    EXPECT_DOUBLE_EQ(makeJointPositionPenalty(pt, 0.001, 0.001)->getDerivative(0, 0.36), 0);
    EXPECT_THROW(makeJointPositionPenalty(pt, 0.001, 0.2), std::invalid_argument);
    pt.put("homeJointReference.fadeMode", "invalid");
    EXPECT_THROW(loadHomeJointReferenceFadeConfig(pt), std::invalid_argument);
}

TEST(VelocityLimits, ArmThresholdScalesWithSpeedAndLeavesNormalInputsUnpenalized) {
    boost::property_tree::ptree pt;
    pt.put("jointVelocityLimits.penaltyType", "smoothThresholdBarrier");
    pt.put("jointVelocityLimits.activationRatio", 0.8);
    for (double limit : {1.07, 2.57}) {
        const auto p = makeArmVelocityPenalty(pt, 0.01563305, 1e-3, -limit, limit);
        for (double fraction : {-0.8, -0.4, 0., 0.4, 0.8}) {
            const auto distance = limit * (1 - fraction);
            EXPECT_DOUBLE_EQ(p->getValue(0, distance), 0);
            EXPECT_DOUBLE_EQ(p->getDerivative(0, distance), 0);
            EXPECT_DOUBLE_EQ(p->getSecondDerivative(0, distance), 0);
        }
        for (double fraction : {0.81, 0.95, 1., 1.01}) {
            const auto distance = limit * (1 - fraction);
            EXPECT_GT(p->getValue(0, distance), 0);
            EXPECT_LT(p->getDerivative(0, distance), 0);
            EXPECT_GT(p->getSecondDerivative(0, distance), 0);
        }
    }
}

TEST(VelocityLimits, LegacyDefaultAndValidation) {
    boost::property_tree::ptree pt;
    pt.put("jointPositionLimits.penaltyType", "smoothThresholdBarrier");
    const auto make = [&]() { return makeArmVelocityPenalty(pt, 0.01, 0.001, -1., 1.); };
    EXPECT_DOUBLE_EQ(make()->getSecondDerivative(0, 1.), 0.01);
    pt.put("jointVelocityLimits.penaltyType", "unknown");
    EXPECT_THROW(make(), std::invalid_argument);
    pt.put("jointVelocityLimits.penaltyType", "smoothThresholdBarrier");
    EXPECT_THROW(make(), boost::property_tree::ptree_bad_path);
    for (double ratio : {-0.1, 0., 0.9999, 1., 1.1}) {
        pt.put("jointVelocityLimits.activationRatio", ratio);
        EXPECT_THROW(make(), std::invalid_argument);
    }
    pt.put("jointVelocityLimits.activationRatio", 0.8);
    EXPECT_THROW(makeArmVelocityPenalty(pt, 0.01, 0.001, -1., 2.), std::invalid_argument);
}

TEST(PositionTracking, IndependentAndCoupledArms) {
    HomeJointReferenceFadeConfig cfg{0.03, 0.15, 3., 15., true};
    const double goal[] = {0, 0, 0, 0, 0, 0, 1};
    const double moving[] = {0.20, 0, 0, 0, 0, 0, 1};
    const double rotated[] = {0, 0, 0, 0, 0, 0.5, std::sqrt(0.75)};
    auto scales = computeHomeJointReferenceScales(cfg, false, true, goal, goal, true, moving, goal);
    EXPECT_EQ(scales.left, 0);
    EXPECT_EQ(scales.right, 1);
    scales = computeHomeJointReferenceScales(cfg, false, true, rotated, goal, true, goal, goal);
    EXPECT_EQ(scales.left, 1);
    EXPECT_EQ(scales.right, 0);
    scales = computeHomeJointReferenceScales(cfg, true, true, goal, goal, true, moving, goal);
    EXPECT_EQ(scales.left, 1);
    EXPECT_EQ(scales.right, 1);
    cfg.perArm = false;
    scales = computeHomeJointReferenceScales(cfg, false, true, goal, goal, true, moving, goal);
    EXPECT_EQ(scales.left, 1);
    EXPECT_EQ(scales.right, 1);
}

struct HomeSource final : HomeJointReferenceSource {
    bool isHomeJointReferenceEnabled() const override { return true; }
    const vector_t& getHomeJointReference() const override { return q; }
    vector_t q = vector_t::Zero(20);
};

TEST(PositionTracking, HomeResidualAndJacobianUseOriginalIndices) {
    HomeSource source;
    source.setHomeArmLayout(4, 7, 7);
    source.setHomeJointReferenceScales({0, 0.5});
    HomeJointReferenceConstraint cost(source, 3, {2, 4, 10, 11, 17, 19});
    const vector_t state = vector_t::Ones(23);
    const auto approx = cost.getLinearApproximation(0, state, PreComputation{});
    const auto f = cost.getValue(0, state, PreComputation{});
    vector_t expected(6);
    expected << 0.5, 0, 0, 0.5, 0.5, 0.5;
    EXPECT_TRUE(f.isApprox(expected));
    EXPECT_TRUE(approx.f.isApprox(expected));
    EXPECT_TRUE((approx.dfdx * state).isApprox(expected));
    EXPECT_DOUBLE_EQ(approx.dfdx(3, 14), 0.5);
    source.setHomeJointReferenceScale(0);
    EXPECT_EQ(cost.getNumConstraints(0), 0u);
    source.setHomeJointReferenceScale(1);
    EXPECT_TRUE(cost.getValue(0, state, PreComputation{}).isOnes());
}

}  // namespace
}  // namespace ocs2::mobile_manipulator
