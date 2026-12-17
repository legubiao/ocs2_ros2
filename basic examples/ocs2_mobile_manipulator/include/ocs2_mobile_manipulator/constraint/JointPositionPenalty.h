#pragma once

#include <cmath>
#include <memory>
#include <stdexcept>
#include <boost/property_tree/ptree.hpp>
#include <ocs2_core/penalties/penalties/RelaxedBarrierPenalty.h>

namespace ocs2::mobile_manipulator {

// Subtract the second-order Taylor polynomial at activation from the relaxed
// log barrier. Value, slope and curvature all reach zero at the cutoff.
class SmoothThresholdBarrier final : public PenaltyBase {
public:
    SmoothThresholdBarrier(scalar_t mu, scalar_t delta, scalar_t activation)
        : mu_(mu), delta_(delta), activation_(activation), barrier_({mu, delta}) {
        if (!std::isfinite(mu) || !std::isfinite(delta) || !std::isfinite(activation) ||
            mu < 0 || delta <= 0 || activation <= delta) {
            throw std::invalid_argument("SmoothThresholdBarrier requires finite mu >= 0 and activationDistance > delta > 0");
        }
    }

    SmoothThresholdBarrier* clone() const override { return new SmoothThresholdBarrier(mu_, delta_, activation_); }
    std::string name() const override { return "SmoothThresholdBarrier"; }

    scalar_t getValue(scalar_t t, scalar_t h) const override {
        if (h >= activation_) return 0;
        const auto x = (h - activation_) / activation_;
        if (h > delta_) return mu_ * (-std::log1p(x) + x - 0.5 * x * x);
        return barrier_.getValue(t, h) + mu_ * (std::log(activation_) + x - 0.5 * x * x);
    }

    scalar_t getDerivative(scalar_t t, scalar_t h) const override {
        if (h >= activation_) return 0;
        const auto x = (h - activation_) / activation_;
        if (h > delta_) return -mu_ * x * x / h;
        return barrier_.getDerivative(t, h) + mu_ * (1 - x) / activation_;
    }

    scalar_t getSecondDerivative(scalar_t t, scalar_t h) const override {
        if (h >= activation_) return 0;
        return barrier_.getSecondDerivative(t, h) - mu_ / (activation_ * activation_);
    }

private:
    scalar_t mu_, delta_, activation_;
    RelaxedBarrierPenalty barrier_;
};

inline std::unique_ptr<PenaltyBase> makeJointPositionPenalty(
    const boost::property_tree::ptree& pt, scalar_t mu, scalar_t delta) {
    const auto type = pt.get<std::string>("jointPositionLimits.penaltyType", "relaxedBarrier");
    if (type == "relaxedBarrier") {
        return std::make_unique<RelaxedBarrierPenalty>(RelaxedBarrierPenalty::Config{mu, delta});
    }
    if (type == "smoothThresholdBarrier") {
        return std::make_unique<SmoothThresholdBarrier>(
            mu, delta, pt.get<scalar_t>("jointPositionLimits.activationDistance"));
    }
    throw std::invalid_argument("Unknown jointPositionLimits.penaltyType: " + type);
}

// The box constraint uses one penalty for both bounds. Symmetric speed limits
// give the same activation fraction in both directions, even across different joints.
inline std::unique_ptr<PenaltyBase> makeArmVelocityPenalty(
    const boost::property_tree::ptree& pt, scalar_t mu, scalar_t delta, scalar_t lower, scalar_t upper) {
    const auto type = pt.get<std::string>("jointVelocityLimits.penaltyType", "relaxedBarrier");
    if (type == "relaxedBarrier") {
        return std::make_unique<RelaxedBarrierPenalty>(RelaxedBarrierPenalty::Config{mu, delta});
    }
    if (type != "smoothThresholdBarrier") {
        throw std::invalid_argument("Unknown jointVelocityLimits.penaltyType: " + type);
    }
    if (!std::isfinite(upper) || upper <= 0 || lower != -upper) {
        throw std::invalid_argument("jointVelocityLimits smoothThresholdBarrier requires symmetric finite arm limits");
    }
    const auto ratio = pt.get<scalar_t>("jointVelocityLimits.activationRatio");
    if (!(ratio > 0 && ratio < 1)) {
        throw std::invalid_argument("jointVelocityLimits.activationRatio must be between 0 and 1 (exclusive)");
    }
    return std::make_unique<SmoothThresholdBarrier>(mu, delta, (1 - ratio) * upper);
}

}  // namespace ocs2::mobile_manipulator
