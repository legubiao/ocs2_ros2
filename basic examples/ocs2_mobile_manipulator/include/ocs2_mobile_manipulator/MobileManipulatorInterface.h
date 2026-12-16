/******************************************************************************
Copyright (c) 2020, Farbod Farshidian. All rights reserved.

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

#pragma once

#include <optional>
#include <string>

// OCS2
#include <ocs2_core/Types.h>
#include <ocs2_core/initialization/Initializer.h>
#include <ocs2_ddp/DDP_Settings.h>
#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_oc/rollout/TimeTriggeredRollout.h>
#include <ocs2_oc/synchronized_module/ReferenceManagerInterface.h>
#include <ocs2_robotic_tools/common/RobotInterface.h>
#include <ocs2_sqp/SqpSettings.h>

#include <ocs2_mobile_manipulator/FactoryFunctions.h>
#include <ocs2_mobile_manipulator/collision/EnvironmentGeometryInterface.h>
#include <ocs2_mobile_manipulator/constraint/Joint67CouplingConstraint.h>
#include <ocs2_mobile_manipulator/reference/HomeJointReferenceFade.h>
#include <ocs2_mobile_manipulator/reference/MobileManipulatorReferenceManager.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>
#include <ocs2_self_collision/PinocchioGeometryInterface.h>

namespace ocs2::mobile_manipulator
{
    /**
     * Optional in-memory overrides after reading task.info.
     * Empty string means keep the value loaded from task.info.
     * Convention in this stack: eeFrame = left tip, eeFrame1 = right tip.
     * recompileLibraries: nullopt keeps model_settings.recompileLibraries from info.
     */
    struct FrameOverrides
    {
        std::string baseFrame;
        std::string eeFrame;
        std::string eeFrame1;
        std::optional<bool> recompileLibraries;
    };

    /**
    * Mobile Manipulator Robot Interface class
    */
    class MobileManipulatorInterface final : public RobotInterface
    {
    public:
        /**
         * Constructor
         *
         * @note Creates directory for generated library into if it does not exist.
         * @throw Invalid argument error if input task file or urdf file does not exist.
         *
         * @param [in] taskFile: The absolute path to the configuration file for the MPC.
         * @param [in] libraryFolder: The absolute path to the directory to generate CppAD library into.
         * @param [in] urdfFile: The absolute path to the URDF file for the robot.
         * @param [in] frameOverrides: Optional frame name overrides applied in memory before
         *        createManipulatorModelInfo (no temporary task file).
         */
        MobileManipulatorInterface(const std::string& taskFile, const std::string& libraryFolder,
                                   const std::string& urdfFile,
                                   const FrameOverrides& frameOverrides = FrameOverrides{});

        const vector_t& getInitialState() { return initialState_; }

        ddp::Settings& ddpSettings() { return ddpSettings_; }

        mpc::Settings& mpcSettings() { return mpcSettings_; }

        sqp::Settings& sqpSettings() { return sqpSettings_; }

        const OptimalControlProblem& getOptimalControlProblem() const override { return problem_; }

        std::shared_ptr<ReferenceManagerInterface> getReferenceManagerPtr() const override
        {
            return referenceManagerPtr_;
        }

        const Initializer& getInitializer() const override { return *initializerPtr_; }

        const RolloutBase& getRollout() const { return *rolloutPtr_; }

        const PinocchioInterface& getPinocchioInterface() const { return *pinocchioInterfacePtr_; }

        const ManipulatorModelInfo& getManipulatorModelInfo() const { return manipulatorModelInfo_; }

        // 获取自碰撞几何接口
        std::unique_ptr<PinocchioGeometryInterface> getPinocchioGeometryInterface() const;

        // 获取自碰撞激活距离
        scalar_t getSelfCollisionActivationDistance() const { return selfCollisionActivationDistance_; }

        // 获取自碰撞最小安全距离
        scalar_t getSelfCollisionMinimumDistance() const { return selfCollisionMinimumDistance_; }

        // 获取自碰撞约束是否启用
        bool isSelfCollisionEnabled() const { return selfCollisionEnabled_; }

        // ========== 环境碰撞接口 ==========

        /**
         * @brief 获取环境几何接口（用于动态添加/移除障碍物）
         * @return 环境几何接口的共享指针，如果未启用则返回nullptr
         */
        std::shared_ptr<EnvironmentGeometryInterface> getEnvironmentGeometryInterface() const {
            return envGeomInterfacePtr_;
        }

        /**
         * @brief 获取环境碰撞最小安全距离
         */
        scalar_t getEnvironmentCollisionMinimumDistance() const {
            return envCollisionMinimumDistance_;
        }

        /**
         * @brief 获取环境碰撞激活距离
         */
        scalar_t getEnvironmentCollisionActivationDistance() const {
            return envCollisionActivationDistance_;
        }

        /**
         * @brief 检查环境碰撞约束是否启用
         */
        bool isEnvironmentCollisionEnabled() const {
            return envCollisionEnabled_;
        }

        /**
         * @brief 6/7 轴耦合约束是否启用
         */
        bool isJoint67CouplingEnabled() const {
            return joint67CouplingEnabled_;
        }

        /**
         * @brief 对给定状态做 6/7 轴耦合检测。
         * @return 每个已配置手臂（左/右）的 CouplingStatus（角度/裕量单位为度）。
         */
        std::vector<Joint67CouplingConstraint::CouplingStatus> checkJoint67Coupling(
            const vector_t& state) const;

        bool hasHomeJointReference() const { return hasHomeJointReference_; }
        bool homeJointReferenceDefaultEnabled() const { return homeJointReferenceDefaultEnabled_; }
        [[nodiscard]] const HomeJointReferenceFadeConfig& getHomeJointReferenceFadeConfig() const {
            return homeJointReferenceFadeConfig_;
        }

        /** Inject arm-local HOME joints (same order as controller joints / armDim). */
        void setHomeJointReferenceFromArmJoints(const std::vector<double>& armJoints);

        void setHomeJointReferenceEnabled(bool enabled);
        [[nodiscard]] bool isHomeJointReferenceEnabled() const;
        void setHomeJointReferenceScale(scalar_t scale);
        void setHomeJointReferenceScales(HomeJointReferenceScales scales);

        [[nodiscard]] bool hasBimanualCoupling() const { return hasBimanualCoupling_; }

        /** Queue a solver reference. Enabled references must contain a finite relative pose. */
        void setBimanualCouplingReference(BimanualCouplingReference reference);

        bool dual_arm_ = false;

    private:
        std::unique_ptr<StateInputCost> getQuadraticInputCost(const std::string& taskFile);
        std::unique_ptr<StateCost> getEndEffectorConstraint(const PinocchioInterface& pinocchioInterface,
                                                            const std::string& taskFile,
                                                            const std::string& prefix, bool useCaching,
                                                            const std::string& libraryFolder,
                                                            bool recompileLibraries);
        std::unique_ptr<StateCost> getSelfCollisionConstraint(const PinocchioInterface& pinocchioInterface,
                                                              const std::string& taskFile,
                                                              const std::string& urdfFile,
                                                              const std::string& prefix,
                                                              bool useCaching,
                                                              const std::string& libraryFolder,
                                                              bool recompileLibraries);
        std::unique_ptr<StateCost> getBodyRelativeConstraint(const PinocchioInterface& pinocchioInterface,
                                                             const std::string& taskFile,
                                                             const std::string& prefix,
                                                             bool usePreComputation,
                                                             const std::string& libraryFolder,
                                                             bool recompileLibraries);
        std::unique_ptr<StateInputCost> getJointLimitSoftConstraint(const PinocchioInterface& pinocchioInterface,
                                                                    const std::string& taskFile);
        std::unique_ptr<StateCost> getJoint67CouplingConstraint(const std::string& taskFile);
        std::unique_ptr<StateCost> getHomeJointReferenceConstraint(const std::string& taskFile);
        std::unique_ptr<StateCost> getEnvironmentCollisionConstraint(const PinocchioInterface& pinocchioInterface,
                                                                     const std::string& taskFile,
                                                                     const std::string& prefix);
        void loadInitialObstacles(const std::string& taskFile, const std::string& prefix);

        ddp::Settings ddpSettings_;
        mpc::Settings mpcSettings_;
        sqp::Settings sqpSettings_;

        OptimalControlProblem problem_;
        std::shared_ptr<MobileManipulatorReferenceManager> referenceManagerPtr_;
        bool hasBimanualCoupling_{false};
        bool hasHomeJointReference_{false};
        bool homeJointReferenceDefaultEnabled_{false};
        HomeJointReferenceFadeConfig homeJointReferenceFadeConfig_;

        std::unique_ptr<RolloutBase> rolloutPtr_;
        std::unique_ptr<Initializer> initializerPtr_;

        std::unique_ptr<PinocchioInterface> pinocchioInterfacePtr_;
        ManipulatorModelInfo manipulatorModelInfo_;

        // 自碰撞几何接口
        std::unique_ptr<PinocchioGeometryInterface> pinocchioGeometryInterfacePtr_;

        // 自碰撞激活距离
        scalar_t selfCollisionActivationDistance_ = 0.0;

        // 自碰撞最小安全距离
        scalar_t selfCollisionMinimumDistance_ = 0.0;

        // 自碰撞约束是否启用
        bool selfCollisionEnabled_ = false;

        // 环境碰撞几何接口
        std::shared_ptr<EnvironmentGeometryInterface> envGeomInterfacePtr_;

        // 环境碰撞激活距离
        scalar_t envCollisionActivationDistance_ = 0.0;

        // 环境碰撞最小安全距离
        scalar_t envCollisionMinimumDistance_ = 0.0;

        // 环境碰撞约束是否启用
        bool envCollisionEnabled_ = false;

        // 6/7 轴耦合检测（度域边界参数 + 绝对状态下标）
        std::vector<Joint67CouplingConstraint::ArmCoupling> joint67CouplingArms_;
        Joint67CouplingConstraint::Config joint67CouplingConfig_;
        bool joint67CouplingEnabled_ = false;

        vector_t initialState_;
    };
}
