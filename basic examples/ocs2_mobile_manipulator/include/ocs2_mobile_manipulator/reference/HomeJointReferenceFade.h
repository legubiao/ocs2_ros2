#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

#include <Eigen/Geometry>
#include <boost/property_tree/ptree.hpp>
#include <ocs2_core/Types.h>
#include "ocs2_mobile_manipulator/reference/HomeJointReferenceSource.h"
#include <ocs2_core/misc/LoadData.h>

namespace ocs2::mobile_manipulator {

struct HomeJointReferenceFadeConfig {
    scalar_t fadeDistanceOff{0.0};
    scalar_t fadeDistanceOn{0.0};
    scalar_t fadeAngleOffDeg{0.0};
    scalar_t fadeAngleOnDeg{0.0};

    bool perArm{false};

    [[nodiscard]] bool distanceEnabled() const { return fadeDistanceOn > 0.0; }
    [[nodiscard]] bool angleEnabled() const { return fadeAngleOnDeg > 0.0; }
    [[nodiscard]] bool enabled() const { return distanceEnabled() || angleEnabled(); }
};

inline HomeJointReferenceFadeConfig loadHomeJointReferenceFadeConfig(
    const boost::property_tree::ptree& pt,
    const std::string& prefix = "homeJointReference") {
    HomeJointReferenceFadeConfig cfg;
    const auto mode = pt.get<std::string>(prefix + ".fadeMode", "shared");
    if (mode != "shared" && mode != "perArm") {
        throw std::invalid_argument("homeJointReference.fadeMode must be shared or perArm");
    }
    cfg.perArm = mode == "perArm";
    loadData::loadPtreeValue(pt, cfg.fadeDistanceOff, prefix + ".fadeDistanceOff", false);
    loadData::loadPtreeValue(pt, cfg.fadeDistanceOn, prefix + ".fadeDistanceOn", false);
    loadData::loadPtreeValue(pt, cfg.fadeAngleOffDeg, prefix + ".fadeAngleOffDeg", false);
    loadData::loadPtreeValue(pt, cfg.fadeAngleOnDeg, prefix + ".fadeAngleOnDeg", false);

    if (!std::isfinite(cfg.fadeDistanceOff) || cfg.fadeDistanceOff < 0.0 ||
        !std::isfinite(cfg.fadeDistanceOn) || cfg.fadeDistanceOn < 0.0 ||
        !std::isfinite(cfg.fadeAngleOffDeg) || cfg.fadeAngleOffDeg < 0.0 ||
        !std::isfinite(cfg.fadeAngleOnDeg) || cfg.fadeAngleOnDeg < 0.0) {
        throw std::invalid_argument(
            "homeJointReference fade parameters must be finite and non-negative");
    }
    if ((cfg.fadeDistanceOn > 0.0 && cfg.fadeDistanceOff >= cfg.fadeDistanceOn) ||
        (cfg.fadeDistanceOn == 0.0 && cfg.fadeDistanceOff > 0.0)) {
        throw std::invalid_argument(
            "homeJointReference fadeDistanceOff must be strictly less than fadeDistanceOn");
    }
    if ((cfg.fadeAngleOnDeg > 0.0 && cfg.fadeAngleOffDeg >= cfg.fadeAngleOnDeg) ||
        (cfg.fadeAngleOnDeg == 0.0 && cfg.fadeAngleOffDeg > 0.0)) {
        throw std::invalid_argument(
            "homeJointReference fadeAngleOffDeg must be strictly less than fadeAngleOnDeg");
    }
    return cfg;
}

inline scalar_t smoothstepCubic(scalar_t u) {
    const scalar_t t = std::clamp(u, scalar_t(0.0), scalar_t(1.0));
    return t * t * (scalar_t(3.0) - scalar_t(2.0) * t);
}

inline scalar_t computePoseFadeRatio(
    const scalar_t* actualPose7,
    const scalar_t* goalPose7,
    const HomeJointReferenceFadeConfig& cfg) {
    scalar_t uPos = 0.0;
    if (cfg.distanceEnabled()) {
        const scalar_t dx = actualPose7[0] - goalPose7[0];
        const scalar_t dy = actualPose7[1] - goalPose7[1];
        const scalar_t dz = actualPose7[2] - goalPose7[2];
        const scalar_t posErr = std::sqrt(dx * dx + dy * dy + dz * dz);
        uPos = std::clamp(
            (posErr - cfg.fadeDistanceOff) / (cfg.fadeDistanceOn - cfg.fadeDistanceOff),
            scalar_t(0.0), scalar_t(1.0));
    }

    scalar_t uAng = 0.0;
    if (cfg.angleEnabled()) {
        constexpr scalar_t kDegToRad = 3.14159265358979323846 / 180.0;
        Eigen::Quaternion<scalar_t> qa(actualPose7[6], actualPose7[3], actualPose7[4], actualPose7[5]);
        Eigen::Quaternion<scalar_t> qg(goalPose7[6], goalPose7[3], goalPose7[4], goalPose7[5]);
        const scalar_t qaNorm = qa.norm();
        const scalar_t qgNorm = qg.norm();
        if (qaNorm > scalar_t(1e-9)) {
            qa.coeffs() /= qaNorm;
        } else {
            qa = Eigen::Quaternion<scalar_t>::Identity();
        }
        if (qgNorm > scalar_t(1e-9)) {
            qg.coeffs() /= qgNorm;
        } else {
            qg = Eigen::Quaternion<scalar_t>::Identity();
        }
        const scalar_t angRad = scalar_t(2.0) *
            std::acos(std::clamp(std::abs(qa.dot(qg)), scalar_t(0.0), scalar_t(1.0)));
        const scalar_t offRad = cfg.fadeAngleOffDeg * kDegToRad;
        const scalar_t onRad = cfg.fadeAngleOnDeg * kDegToRad;
        uAng = std::clamp((angRad - offRad) / (onRad - offRad), scalar_t(0.0), scalar_t(1.0));
    }

    return std::max(uPos, uAng);
}

inline scalar_t computeHomeJointReferenceScale(
    const HomeJointReferenceFadeConfig& cfg,
    bool leftActive,
    const scalar_t* leftActual7,
    const scalar_t* leftGoal7,
    bool rightActive,
    const scalar_t* rightActual7,
    const scalar_t* rightGoal7) {
    if (!cfg.enabled()) {
        return 1.0;
    }
    scalar_t uMax = 0.0;
    bool any = false;
    if (leftActive && leftActual7 != nullptr && leftGoal7 != nullptr) {
        uMax = std::max(uMax, computePoseFadeRatio(leftActual7, leftGoal7, cfg));
        any = true;
    }
    if (rightActive && rightActual7 != nullptr && rightGoal7 != nullptr) {
        uMax = std::max(uMax, computePoseFadeRatio(rightActual7, rightGoal7, cfg));
        any = true;
    }
    if (!any) {
        return 1.0;
    }
    return smoothstepCubic(uMax);
}

inline HomeJointReferenceScales computeHomeJointReferenceScales(
    const HomeJointReferenceFadeConfig& cfg, bool coupled,
    bool leftActive, const scalar_t* leftActual, const scalar_t* leftGoal,
    bool rightActive, const scalar_t* rightActual, const scalar_t* rightGoal) {
    if (cfg.perArm && !coupled && leftActive && rightActive && leftActual && leftGoal && rightActual && rightGoal) {
        if (!cfg.enabled()) return {};
        return {smoothstepCubic(computePoseFadeRatio(leftActual, leftGoal, cfg)),
                smoothstepCubic(computePoseFadeRatio(rightActual, rightGoal, cfg))};
    }
    const auto shared = computeHomeJointReferenceScale(
        cfg, leftActive, leftActual, leftGoal, rightActive, rightActual, rightGoal);
    return {shared, shared};
}

class LatestEePoseBuffer {
public:
    struct Snapshot {
        std::array<double, 7> left{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0};
        std::array<double, 7> right{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0};
        bool left_active{false};
        bool right_active{false};
        bool has_coupling{false};
        std::array<double, 3> coupling_pos{0.0, 0.0, 0.0};
        std::array<double, 4> coupling_quat{0.0, 0.0, 0.0, 1.0};
    };

    void write(const Snapshot& snap) {
        const uint64_t s = seq_.load(std::memory_order_relaxed);
        seq_.store(s + 1, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        for (size_t i = 0; i < 7; ++i) {
            left_[i].store(snap.left[i], std::memory_order_relaxed);
            right_[i].store(snap.right[i], std::memory_order_relaxed);
        }
        left_active_.store(snap.left_active, std::memory_order_relaxed);
        right_active_.store(snap.right_active, std::memory_order_relaxed);
        has_coupling_.store(snap.has_coupling, std::memory_order_relaxed);
        for (size_t i = 0; i < 3; ++i) {
            coupling_pos_[i].store(snap.coupling_pos[i], std::memory_order_relaxed);
        }
        for (size_t i = 0; i < 4; ++i) {
            coupling_quat_[i].store(snap.coupling_quat[i], std::memory_order_relaxed);
        }
        valid_.store(true, std::memory_order_relaxed);
        seq_.store(s + 2, std::memory_order_release);
    }

    void reset() {
        const uint64_t s = seq_.load(std::memory_order_relaxed);
        seq_.store(s + 1, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        valid_.store(false, std::memory_order_relaxed);
        left_active_.store(false, std::memory_order_relaxed);
        right_active_.store(false, std::memory_order_relaxed);
        has_coupling_.store(false, std::memory_order_relaxed);
        seq_.store(s + 2, std::memory_order_release);
    }

    [[nodiscard]] bool read(Snapshot& out) const {
        for (int attempt = 0; attempt < 64; ++attempt) {
            const uint64_t s1 = seq_.load(std::memory_order_acquire);
            if ((s1 & 1U) != 0U) {
                continue;
            }
            Snapshot local;
            for (size_t i = 0; i < 7; ++i) {
                local.left[i] = left_[i].load(std::memory_order_relaxed);
                local.right[i] = right_[i].load(std::memory_order_relaxed);
            }
            local.left_active = left_active_.load(std::memory_order_relaxed);
            local.right_active = right_active_.load(std::memory_order_relaxed);
            local.has_coupling = has_coupling_.load(std::memory_order_relaxed);
            for (size_t i = 0; i < 3; ++i) {
                local.coupling_pos[i] = coupling_pos_[i].load(std::memory_order_relaxed);
            }
            for (size_t i = 0; i < 4; ++i) {
                local.coupling_quat[i] = coupling_quat_[i].load(std::memory_order_relaxed);
            }
            const bool is_valid = valid_.load(std::memory_order_relaxed);
            std::atomic_thread_fence(std::memory_order_acquire);
            const uint64_t s2 = seq_.load(std::memory_order_relaxed);
            if (s1 == s2) {
                if (!is_valid) {
                    return false;
                }
                out = local;
                return true;
            }
        }
        return false;
    }

private:
    std::atomic<uint64_t> seq_{0};
    std::array<std::atomic<double>, 7> left_{};
    std::array<std::atomic<double>, 7> right_{};
    std::atomic<bool> left_active_{false};
    std::atomic<bool> right_active_{false};
    std::atomic<bool> has_coupling_{false};
    std::array<std::atomic<double>, 3> coupling_pos_{};
    std::array<std::atomic<double>, 4> coupling_quat_{};
    std::atomic<bool> valid_{false};
};

}  // namespace ocs2::mobile_manipulator
