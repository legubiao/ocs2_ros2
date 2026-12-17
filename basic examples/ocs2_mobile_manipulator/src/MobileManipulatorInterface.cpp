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

#include <ocs2_mobile_manipulator/constraint/JointPositionPenalty.h>
#include <memory>
#include <optional>
#include <string>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>
#include <vector>

#include <pinocchio/fwd.hpp>  // forward declarations must be included first.

#include <pinocchio/multibody/joint/joint-composite.hpp>
#include <pinocchio/multibody/model.hpp>

#include "ocs2_mobile_manipulator/MobileManipulatorInterface.h"

#include <ocs2_core/initialization/DefaultInitializer.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/misc/LoadStdVectorOfPair.h>
#include <ocs2_core/misc/Log.h>
#include <ocs2_core/penalties/Penalties.h>
#include <ocs2_core/soft_constraint/StateInputSoftBoxConstraint.h>
#include <ocs2_core/soft_constraint/StateSoftConstraint.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematicsCppAd.h>
#include <ocs2_self_collision/SelfCollisionConstraint.h>
#include <ocs2_self_collision/SelfCollisionConstraintCppAd.h>

#include "ocs2_mobile_manipulator/ManipulatorModelInfo.h"
#include "ocs2_mobile_manipulator/MobileManipulatorPreComputation.h"
#include "ocs2_mobile_manipulator/constraint/BimanualCouplingConstraint.h"
#include "ocs2_mobile_manipulator/constraint/EndEffectorConstraint.h"
#include "ocs2_mobile_manipulator/constraint/BodyRelativeConstraint.h"
#include "ocs2_mobile_manipulator/constraint/HomeJointReferenceConstraint.h"
#include "ocs2_mobile_manipulator/constraint/Joint67CouplingConstraint.h"
#include "ocs2_mobile_manipulator/reference/MobileManipulatorReferenceManager.h"

#include "ocs2_mobile_manipulator/constraint/MobileManipulatorSelfCollisionConstraint.h"
#include "ocs2_mobile_manipulator/constraint/EnvironmentCollisionConstraint.h"
#include "ocs2_mobile_manipulator/cost/QuadraticInputCost.h"
#include "ocs2_mobile_manipulator/dynamics/DefaultManipulatorDynamics.h"
#include "ocs2_mobile_manipulator/dynamics/FloatingArmManipulatorDynamics.h"
#include "ocs2_mobile_manipulator/dynamics/FullyActuatedFloatingArmManipulatorDynamics.h"
#include "ocs2_mobile_manipulator/dynamics/WheelBasedMobileManipulatorDynamics.h"
#include "ocs2_mobile_manipulator/dynamics/OmniWheelBasedMobileManipulatorDynamics.h"

// Boost
#include <boost/filesystem/operations.hpp>
#include <boost/filesystem/path.hpp>


namespace ocs2::mobile_manipulator
{
    MobileManipulatorInterface::MobileManipulatorInterface(const std::string& taskFile,
                                                           const std::string& libraryFolder,
                                                           const std::string& urdfFile,
                                                           const FrameOverrides& frameOverrides)
    {
        // check that task file exists
        boost::filesystem::path taskFilePath(taskFile);
        if (boost::filesystem::exists(taskFilePath))
        {
            OCS2_CH_DEBUG("ocs2.interface") << "Loading task file: " << taskFilePath;
        }
        else
        {
            throw std::invalid_argument(
                "[MobileManipulatorInterface] Task file not found: " + taskFilePath.string());
        }
        // check that urdf file exists
        boost::filesystem::path urdfFilePath(urdfFile);
        if (boost::filesystem::exists(urdfFilePath))
        {
            OCS2_CH_DEBUG("ocs2.interface")
                << "Loading Pinocchio model from: " << urdfFilePath;
        }
        else
        {
            throw std::invalid_argument(
                "[MobileManipulatorInterface] URDF file not found: " + urdfFilePath.string());
        }
        // create library folder if it does not exist
        boost::filesystem::path libraryFolderPath(libraryFolder);
        boost::filesystem::create_directories(libraryFolderPath);
        OCS2_CH_DEBUG("ocs2.interface")
            << "Generated library path: " << libraryFolderPath;

        // read the task file
        boost::property_tree::ptree pt;
        boost::property_tree::read_info(taskFile, pt);
        // resolve meta-information about the model
        // read manipulator type
        ManipulatorModelType modelType = loadManipulatorType(
            taskFile, "model_information.manipulatorModelType");
        // read the joints to make fixed
        std::vector<std::string> removeJointNames;
        loadData::loadStdVector<std::string>(taskFile, "model_information.removeJoints", removeJointNames, false);
        // read the frame names
        std::string baseFrame, eeFrame, eeFrame1;
        loadData::loadPtreeValue<std::string>(pt, baseFrame, "model_information.baseFrame", false);
        loadData::loadPtreeValue<std::string>(pt, eeFrame, "model_information.eeFrame", false);
        loadData::loadPtreeValue<std::string>(pt, eeFrame1, "model_information.eeFrame1", false);

        // Optional in-memory overrides (e.g. ROS controller params); empty = keep info value.
        if (!frameOverrides.baseFrame.empty())
        {
            baseFrame = frameOverrides.baseFrame;
        }
        if (!frameOverrides.eeFrame.empty())
        {
            eeFrame = frameOverrides.eeFrame;
        }
        if (!frameOverrides.eeFrame1.empty())
        {
            eeFrame1 = frameOverrides.eeFrame1;
        }

        if (::ocs2::log::shouldLog(::ocs2::log::SeverityLevel::DEBUG, "ocs2.interface"))
        {
            ::ocs2::log::LogStream logStream(::ocs2::log::SeverityLevel::DEBUG, "ocs2.interface");
            auto& os = logStream.stream();
            os << "\n #### Model Information:"
               << "\n #### =============================================================================\n"
               << "\n #### model_information.manipulatorModelType: " << static_cast<int>(modelType)
               << "\n #### model_information.removeJoints: ";
            for (const auto& name : removeJointNames)
            {
                os << "\"" << name << "\" ";
            }
            os << "\n #### Note: All mimic joints will be automatically detected and removed"
               << "\n #### model_information.baseFrame: \"" << baseFrame << "\""
               << "\n #### model_information.eeFrame (left): \"" << eeFrame << "\""
               << "\n #### model_information.eeFrame1 (right): \"" << eeFrame1 << "\"\n"
               << " #### =============================================================================";
        }

        // create pinocchio interface
        pinocchioInterfacePtr_ = std::make_unique<PinocchioInterface>(
            createPinocchioInterface(urdfFile, modelType, removeJointNames));
        OCS2_CH_DEBUG("ocs2.model") << *pinocchioInterfacePtr_;

        // ManipulatorModelInfo
        manipulatorModelInfo_ = createManipulatorModelInfo(
            *pinocchioInterfacePtr_, modelType, baseFrame, eeFrame, eeFrame1);

        bool usePreComputation = true;
        bool recompileLibraries = true;
        OCS2_CH_DEBUG("ocs2.interface")
            << "\n #### Model Settings:"
            << "\n #### =============================================================================";
        loadData::loadPtreeValue(pt, usePreComputation, "model_settings.usePreComputation");
        loadData::loadPtreeValue(pt, recompileLibraries, "model_settings.recompileLibraries");
        if (frameOverrides.recompileLibraries.has_value())
        {
            recompileLibraries = *frameOverrides.recompileLibraries;
            OCS2_CH_DEBUG("ocs2.interface")
                << " #### model_settings.recompileLibraries override: "
                << (recompileLibraries ? "true" : "false");
        }
        OCS2_CH_DEBUG("ocs2.interface")
            << " #### =============================================================================";

        // Default initial state
        initialState_.setZero(manipulatorModelInfo_.stateDim);
        const int baseStateDim = manipulatorModelInfo_.stateDim - manipulatorModelInfo_.armDim;
        const int armStateDim = manipulatorModelInfo_.armDim;

        // arm base DOFs initial state
        if (baseStateDim > 0)
        {
            vector_t initialBaseState = vector_t::Zero(baseStateDim);
            loadData::loadEigenMatrix(taskFile, "initialState.base." + modelTypeEnumToString(modelType),
                                      initialBaseState);
            initialState_.head(baseStateDim) = initialBaseState;
        }

        // arm joints DOFs velocity limits
        vector_t initialArmState = vector_t::Zero(armStateDim);
        loadData::loadEigenMatrix(taskFile, "initialState.arm", initialArmState);
        initialState_.tail(armStateDim) = initialArmState;

        OCS2_CH_DEBUG("ocs2.interface") << "Initial State:   " << initialState_.transpose();

        // DDP-MPC settings
        ddpSettings_ = ddp::loadSettings(taskFile, "ddp");
        mpcSettings_ = mpc::loadSettings(taskFile, "mpc");

        // SQP settings (optional, will use defaults if not present)
        try {
            sqpSettings_ = sqp::loadSettings(taskFile, "sqp");
        } catch (const std::exception& e) {
            OCS2_CH_DEBUG("ocs2.interface") << " #### SQP settings not found in task file, using defaults.";
        }

        // Reference Manager (HOME joint soft-reference state lives here)
        referenceManagerPtr_ = std::make_shared<MobileManipulatorReferenceManager>();

        /*
         * Optimal control problem
         */
        // Constraints
        // joint limits constraint
        problem_.softConstraintPtr->add("jointLimits",
                                        getJointLimitSoftConstraint(*pinocchioInterfacePtr_, taskFile));
        bool activateBimanualCoupling = false;
        loadData::loadPtreeValue(pt, activateBimanualCoupling, "bimanualCoupling.activate", false);
        if (activateBimanualCoupling)
        {
            const auto& model = pinocchioInterfacePtr_->getModel();
            const auto leftId = model.getBodyId(eeFrame);
            const auto rightId = model.getBodyId(eeFrame1);
            const bool dualArmTracking = pt.get<bool>("endEffector.dualArmMode", false) &&
                                         pt.get<bool>("finalEndEffector.dualArmMode", false);
            if (dualArmTracking && usePreComputation && leftId < model.frames.size() &&
                rightId < model.frames.size() && leftId != rightId)
            {
                scalar_t muPosition = 5.0;
                scalar_t muOrientation = 5.0;
                loadData::loadPtreeValue(pt, muPosition, "bimanualCoupling.muPosition", false);
                loadData::loadPtreeValue(pt, muOrientation, "bimanualCoupling.muOrientation", false);
                if (!std::isfinite(muPosition) || !std::isfinite(muOrientation) || muPosition <= 0.0 ||
                    muOrientation <= 0.0)
                {
                    throw std::invalid_argument("Bimanual coupling requires finite positive weights");
                }

                MobileManipulatorPinocchioMapping mapping(manipulatorModelInfo_);
                PinocchioEndEffectorKinematics kinematics(*pinocchioInterfacePtr_, mapping, {eeFrame, eeFrame1});
                auto constraint = std::make_unique<BimanualCouplingConstraint>(
                    kinematics, [manager = referenceManagerPtr_](scalar_t) {
                        return manager->getBimanualCouplingReference();
                    });
                std::vector<std::unique_ptr<PenaltyBase>> penalties(6);
                std::generate_n(penalties.begin(), 3, [muPosition] { return std::make_unique<QuadraticPenalty>(muPosition); });
                std::generate_n(penalties.begin() + 3, 3,
                                [muOrientation] { return std::make_unique<QuadraticPenalty>(muOrientation); });
                problem_.stateSoftConstraintPtr->add("bimanualCoupling",
                    std::make_unique<StateSoftConstraint>(std::move(constraint), std::move(penalties)));
                hasBimanualCoupling_ = true;
            }
            else
            {
                OCS2_CH_WARN("ocs2.interface")
                    << " #### Bimanual coupling unavailable: requires dual-arm tracking, two distinct "
                       "end-effector frames and Pinocchio precomputation.";
            }
        }
        // end-effector state constraint
        problem_.stateSoftConstraintPtr->add("endEffector", getEndEffectorConstraint(
                                                 *pinocchioInterfacePtr_, taskFile, "endEffector",
                                                 usePreComputation, libraryFolder, recompileLibraries));
        problem_.finalSoftConstraintPtr->add("finalEndEffector", getEndEffectorConstraint(
                                                 *pinocchioInterfacePtr_, taskFile, "finalEndEffector",
                                                 usePreComputation, libraryFolder, recompileLibraries));
        // self-collision avoidance constraint
        selfCollisionEnabled_ = true;
        loadData::loadPtreeValue(pt, selfCollisionEnabled_, "selfCollision.activate");
        if (selfCollisionEnabled_)
        {
            problem_.stateSoftConstraintPtr->add(
                "selfCollision", getSelfCollisionConstraint(*pinocchioInterfacePtr_, taskFile, urdfFile,
                                                            "selfCollision", usePreComputation,
                                                            libraryFolder, recompileLibraries));
        }

        // body relative constraint
        bool activateBodyRelative = false;
        loadData::loadPtreeValue(pt, activateBodyRelative, "bodyRelative.activate", false);
        if (activateBodyRelative)
        {
            problem_.stateSoftConstraintPtr->add(
                "bodyRelative", getBodyRelativeConstraint(*pinocchioInterfacePtr_, taskFile,
                                                          "bodyRelative", usePreComputation,
                                                          libraryFolder, recompileLibraries));
        }

        // 6/7-axis coupling constraint (Marvin CCS coupled wrist range).
        // Parse the arms regardless of activation so runtime detection (checkJoint67Coupling)
        // works even when the soft constraint itself is disabled.
        bool activateJoint67Coupling = false;
        loadData::loadPtreeValue(pt, activateJoint67Coupling, "joint67Coupling.activate", false);
        joint67CouplingEnabled_ = activateJoint67Coupling;
        if (pt.get_child_optional("joint67Coupling"))
        {
            auto couplingCost = getJoint67CouplingConstraint(taskFile);
            if (activateJoint67Coupling)
            {
                problem_.stateSoftConstraintPtr->add("joint67Coupling", std::move(couplingCost));
            }
        }

        if (auto homeJointReference = getHomeJointReferenceConstraint(taskFile))
        {
            problem_.stateSoftConstraintPtr->add("homeJointReference", std::move(homeJointReference));
        }

        // The input cost shares the optional per-solve HOME projection set up above.
        problem_.costPtr->add("inputCost", getQuadraticInputCost(taskFile));

        // environment collision avoidance constraint
        envCollisionEnabled_ = false;
        loadData::loadPtreeValue(pt, envCollisionEnabled_, "environmentCollision.activate", false);
        if (envCollisionEnabled_)
        {
            problem_.stateSoftConstraintPtr->add(
                "environmentCollision", getEnvironmentCollisionConstraint(*pinocchioInterfacePtr_, taskFile,
                                                                          "environmentCollision"));
        }

        // Dynamics
        switch (manipulatorModelInfo_.manipulatorModelType)
        {
        case ManipulatorModelType::DefaultManipulator:
            {
                problem_.dynamicsPtr = std::make_unique<DefaultManipulatorDynamics>(
                    manipulatorModelInfo_, "dynamics", libraryFolder,
                    recompileLibraries, true);
                break;
            }
        case ManipulatorModelType::FloatingArmManipulator:
            {
                problem_.dynamicsPtr = std::make_unique<FloatingArmManipulatorDynamics>(
                    manipulatorModelInfo_, "dynamics", libraryFolder,
                    recompileLibraries, true);
                break;
            }
        case ManipulatorModelType::FullyActuatedFloatingArmManipulator:
            {
                problem_.dynamicsPtr = std::make_unique<FullyActuatedFloatingArmManipulatorDynamics>(
                    manipulatorModelInfo_, "dynamics",
                    libraryFolder, recompileLibraries, true);
                break;
            }
        case ManipulatorModelType::WheelBasedMobileManipulator:
            {
                problem_.dynamicsPtr = std::make_unique<WheelBasedMobileManipulatorDynamics>(
                    manipulatorModelInfo_, "dynamics", libraryFolder,
                    recompileLibraries, true);
                break;
            }
        case ManipulatorModelType::OmniWheelBasedMobileManipulator:
            {
                problem_.dynamicsPtr = std::make_unique<OmniWheelBasedMobileManipulatorDynamics>(
                    manipulatorModelInfo_, "dynamics", libraryFolder,
                    recompileLibraries, true);
                break;
            }
        default:
            throw std::invalid_argument("Invalid manipulator model type provided.");
        }

        /*
         * Pre-computation
         */
        if (usePreComputation)
        {
            problem_.preComputationPtr = std::make_unique<MobileManipulatorPreComputation>(
                *pinocchioInterfacePtr_, manipulatorModelInfo_);
        }

        // Rollout
        const auto rolloutSettings = rollout::loadSettings(taskFile, "rollout");
        rolloutPtr_ = std::make_unique<TimeTriggeredRollout>(*problem_.dynamicsPtr, rolloutSettings);

        // Initialization
        initializerPtr_ = std::make_unique<DefaultInitializer>(manipulatorModelInfo_.inputDim);
    }


    std::unique_ptr<StateInputCost> MobileManipulatorInterface::getQuadraticInputCost(const std::string& taskFile)
    {
        matrix_t R = matrix_t::Zero(manipulatorModelInfo_.inputDim, manipulatorModelInfo_.inputDim);
        const int baseInputDim = manipulatorModelInfo_.inputDim - manipulatorModelInfo_.armDim;
        const int armStateDim = manipulatorModelInfo_.armDim;

        // arm base DOFs input costs
        if (baseInputDim > 0)
        {
            matrix_t R_base = matrix_t::Zero(baseInputDim, baseInputDim);
            loadData::loadEigenMatrix(
                taskFile, "inputCost.R.base." + modelTypeEnumToString(manipulatorModelInfo_.manipulatorModelType),
                R_base);
            R.topLeftCorner(baseInputDim, baseInputDim) = R_base;
        }

        // arm joints DOFs input costs
        matrix_t R_arm = matrix_t::Zero(armStateDim, armStateDim);
        loadData::loadEigenMatrix(taskFile, "inputCost.R.arm", R_arm);
        R.bottomRightCorner(armStateDim, armStateDim) = R_arm;

        OCS2_CH_DEBUG("ocs2.interface")
            << "\n #### Input Cost Settings:"
            << "\n #### =============================================================================\n"
            << "inputCost.R:  \n" << R << '\n'
            << " #### =============================================================================";

        return std::make_unique<QuadraticInputCost>(std::move(R), manipulatorModelInfo_.stateDim,
                                                     referenceManagerPtr_->nullSpace());
    }


    std::unique_ptr<StateCost> MobileManipulatorInterface::getEndEffectorConstraint(
        const PinocchioInterface& pinocchioInterface,
        const std::string& taskFile, const std::string& prefix,
        bool usePreComputation, const std::string& libraryFolder,
        bool recompileLibraries)
    {
        scalar_t muPosition = 1.0;
        scalar_t muOrientation = 1.0;

        boost::property_tree::ptree pt;
        boost::property_tree::read_info(taskFile, pt);
        OCS2_CH_DEBUG("ocs2.interface")
            << "\n #### " << prefix << " Settings:"
            << "\n #### =============================================================================";

        // Read dual-arm mode configuration, default to false (single-arm mode)
        loadData::loadPtreeValue(pt, dual_arm_, prefix + ".dualArmMode", false);

        loadData::loadPtreeValue(pt, muPosition, prefix + ".muPosition");
        loadData::loadPtreeValue(pt, muOrientation, prefix + ".muOrientation");

        OCS2_CH_DEBUG("ocs2.interface")
            << " #### Dual arm mode: " << (dual_arm_ ? "enabled" : "disabled") << '\n'
            << " #### =============================================================================";

        if (referenceManagerPtr_ == nullptr)
        {
            throw std::runtime_error("[getEndEffectorConstraint] referenceManagerPtr_ should be set first!");
        }

        std::unique_ptr<StateConstraint> constraint;
        if (usePreComputation)
        {
            MobileManipulatorPinocchioMapping pinocchioMapping(manipulatorModelInfo_);

            if (dual_arm_)
            {
                // Dual-arm mode: create kinematics with two end effectors
                PinocchioEndEffectorKinematics eeKinematics(pinocchioInterface, pinocchioMapping,
                                                            {
                                                                manipulatorModelInfo_.eeFrame,
                                                                manipulatorModelInfo_.eeFrame1
                                                            });
                constraint = std::make_unique<EndEffectorConstraint>(eeKinematics, *referenceManagerPtr_, true);
            }
            else
            {
                PinocchioEndEffectorKinematics eeKinematics(pinocchioInterface, pinocchioMapping,
                                                            {manipulatorModelInfo_.eeFrame});
                constraint = std::make_unique<EndEffectorConstraint>(eeKinematics, *referenceManagerPtr_, false);
            }
        }
        else
        {
            MobileManipulatorPinocchioMappingCppAd pinocchioMappingCppAd(manipulatorModelInfo_);

            if (dual_arm_)
            {
                // Dual-arm mode: create CppAd kinematics with two end effectors
                PinocchioEndEffectorKinematicsCppAd eeKinematics(pinocchioInterface, pinocchioMappingCppAd,
                                                                 {
                                                                     manipulatorModelInfo_.eeFrame,
                                                                     manipulatorModelInfo_.eeFrame1
                                                                 },
                                                                 manipulatorModelInfo_.stateDim,
                                                                 manipulatorModelInfo_.inputDim,
                                                                 "end_effector_kinematics", libraryFolder,
                                                                 recompileLibraries, false);
                constraint = std::make_unique<EndEffectorConstraint>(eeKinematics, *referenceManagerPtr_, true);
            }
            else
            {
                PinocchioEndEffectorKinematicsCppAd eeKinematics(pinocchioInterface, pinocchioMappingCppAd,
                                                                 {manipulatorModelInfo_.eeFrame},
                                                                 manipulatorModelInfo_.stateDim,
                                                                 manipulatorModelInfo_.inputDim,
                                                                 "end_effector_kinematics", libraryFolder,
                                                                 recompileLibraries, false);
                constraint = std::make_unique<EndEffectorConstraint>(eeKinematics, *referenceManagerPtr_, false);
            }
        }

        std::vector<std::unique_ptr<PenaltyBase>> penaltyArray;

        if (dual_arm_)
        {
            // Dual-arm mode: read dual-arm specific configuration, use default if not provided
            scalar_t leftMuPosition = muPosition;
            scalar_t leftMuOrientation = muOrientation;
            scalar_t rightMuPosition = muPosition;
            scalar_t rightMuOrientation = muOrientation;

            loadData::loadPtreeValue(pt, leftMuPosition, prefix + ".leftArm.muPosition", false);
            loadData::loadPtreeValue(pt, leftMuOrientation, prefix + ".leftArm.muOrientation", false);
            loadData::loadPtreeValue(pt, rightMuPosition, prefix + ".rightArm.muPosition", false);
            loadData::loadPtreeValue(pt, rightMuOrientation, prefix + ".rightArm.muOrientation", false);

            penaltyArray.resize(12);
            // Left arm: position + orientation
            std::generate_n(penaltyArray.begin(), 3, [&]
            {
                return std::make_unique<QuadraticPenalty>(leftMuPosition);
            });
            std::generate_n(penaltyArray.begin() + 3, 3, [&]
            {
                return std::make_unique<QuadraticPenalty>(leftMuOrientation);
            });
            // Right arm: position + orientation
            std::generate_n(penaltyArray.begin() + 6, 3, [&]
            {
                return std::make_unique<QuadraticPenalty>(rightMuPosition);
            });
            std::generate_n(penaltyArray.begin() + 9, 3, [&]
            {
                return std::make_unique<QuadraticPenalty>(rightMuOrientation);
            });
        }
        else
        {
            penaltyArray.resize(6);
            std::generate_n(penaltyArray.begin(), 3, [&] { return std::make_unique<QuadraticPenalty>(muPosition); });
            std::generate_n(penaltyArray.begin() + 3, 3, [&]
            {
                return std::make_unique<QuadraticPenalty>(muOrientation);
            });
        }

        return std::make_unique<StateSoftConstraint>(std::move(constraint), std::move(penaltyArray));
    }


    std::unique_ptr<StateCost> MobileManipulatorInterface::getSelfCollisionConstraint(
        const PinocchioInterface& pinocchioInterface,
        const std::string& taskFile, const std::string& urdfFile,
        const std::string& prefix, bool usePreComputation,
        const std::string& libraryFolder,
        bool recompileLibraries)
    {
        std::vector<std::pair<size_t, size_t>> collisionObjectPairs;
        std::vector<std::pair<std::string, std::string>> collisionLinkPairs;
        scalar_t mu = 1e-2;
        scalar_t delta = 1e-3;
        scalar_t minimumDistance = 0.0;
        scalar_t activationDistance = -1.0;  // -1 means use default (5 * minimumDistance)

        boost::property_tree::ptree pt;
        boost::property_tree::read_info(taskFile, pt);
        OCS2_CH_DEBUG("ocs2.interface")
            << "\n #### SelfCollision Settings:"
            << "\n #### =============================================================================";
        loadData::loadPtreeValue(pt, mu, prefix + ".mu");
        loadData::loadPtreeValue(pt, delta, prefix + ".delta");
        loadData::loadPtreeValue(pt, minimumDistance, prefix + ".minimumDistance");
        loadData::loadPtreeValue(pt, activationDistance, prefix + ".activationDistance", false);
        loadData::loadStdVectorOfPair(taskFile, prefix + ".collisionObjectPairs", collisionObjectPairs);
        loadData::loadStdVectorOfPair(taskFile, prefix + ".collisionLinkPairs", collisionLinkPairs);
        
        // If activationDistance not specified, default to 5 * minimumDistance
        if (activationDistance < 0.0) {
            activationDistance = 5.0 * minimumDistance;
        }
        // Store distances for visualization and collision detection
        selfCollisionMinimumDistance_ = minimumDistance;
        selfCollisionActivationDistance_ = activationDistance;
        OCS2_CH_DEBUG("ocs2.interface")
            << " #### minimumDistance: " << minimumDistance << " (minimum allowed distance)\n"
            << " #### activationDistance: " << activationDistance << " (penalty only active when distance < this value)\n"
            << " #### =============================================================================";

        // Create geometry interface (also stored for environment collision to reuse)
        pinocchioGeometryInterfacePtr_ = std::make_unique<PinocchioGeometryInterface>(
            pinocchioInterface, urdfFile, collisionLinkPairs, collisionObjectPairs);

        const size_t numCollisionPairs = pinocchioGeometryInterfacePtr_->getNumCollisionPairs();
        OCS2_CH_DEBUG("ocs2.interface") << "SelfCollision: Testing for " << numCollisionPairs << " collision pairs";

        std::unique_ptr<StateConstraint> constraint;
        if (usePreComputation)
        {
            PinocchioGeometryInterface geometryInterfaceCopy(*pinocchioGeometryInterfacePtr_);
            constraint = std::make_unique<MobileManipulatorSelfCollisionConstraint>(
                MobileManipulatorPinocchioMapping(manipulatorModelInfo_),
                std::move(geometryInterfaceCopy), minimumDistance);
        }
        else
        {
            PinocchioGeometryInterface geometryInterfaceCopy(*pinocchioGeometryInterfacePtr_);
            constraint = std::make_unique<SelfCollisionConstraintCppAd>(
                pinocchioInterface, MobileManipulatorPinocchioMapping(manipulatorModelInfo_),
                std::move(geometryInterfaceCopy), minimumDistance,
                "self_collision", libraryFolder, recompileLibraries, false);
        }

        // Use ThresholdRelaxedBarrierPenalty with activation distance
        // The activationThreshold in penalty space is (activationDistance - minimumDistance)
        // because constraint value h = actual_distance - minimumDistance
        const scalar_t activationThreshold = activationDistance - minimumDistance;
        auto penalty = std::make_unique<ThresholdRelaxedBarrierPenalty>(
            ThresholdRelaxedBarrierPenalty::Config{mu, delta, activationThreshold});

        return std::make_unique<StateSoftConstraint>(std::move(constraint), std::move(penalty));
    }


    std::unique_ptr<StateInputCost> MobileManipulatorInterface::getJointLimitSoftConstraint(
        const PinocchioInterface& pinocchioInterface,
        const std::string& taskFile)
    {
        boost::property_tree::ptree pt;
        boost::property_tree::read_info(taskFile, pt);

        bool activateJointPositionLimit = true;
        loadData::loadPtreeValue(pt, activateJointPositionLimit, "jointPositionLimits.activate");

        const int baseStateDim = manipulatorModelInfo_.stateDim - manipulatorModelInfo_.armDim;
        const int armStateDim = manipulatorModelInfo_.armDim;
        const int baseInputDim = manipulatorModelInfo_.inputDim - manipulatorModelInfo_.armDim;
        const int armInputDim = manipulatorModelInfo_.armDim;
        const auto& model = pinocchioInterface.getModel();

        // Load position limits
        std::vector<StateInputSoftBoxConstraint::BoxConstraint> stateLimits;
        if (activateJointPositionLimit)
        {
            scalar_t muPositionLimits = 1e-2;
            scalar_t deltaPositionLimits = 1e-3;

            // arm joint DOF limits from the parsed URDF
            const vector_t lowerBound = model.lowerPositionLimit.tail(armStateDim);
            const vector_t upperBound = model.upperPositionLimit.tail(armStateDim);

            OCS2_CH_DEBUG("ocs2.interface")
                << "\n #### JointPositionLimits Settings:"
                << "\n #### =============================================================================\n"
                << " #### lowerBound: " << lowerBound.transpose() << '\n'
                << " #### upperBound: " << upperBound.transpose();
            loadData::loadPtreeValue(pt, muPositionLimits, "jointPositionLimits.mu");
            loadData::loadPtreeValue(pt, deltaPositionLimits, "jointPositionLimits.delta");
            OCS2_CH_DEBUG("ocs2.interface")
                << " #### =============================================================================";

            stateLimits.reserve(armStateDim);
            for (int i = 0; i < armStateDim; ++i)
            {
                StateInputSoftBoxConstraint::BoxConstraint boxConstraint;
                boxConstraint.index = baseStateDim + i;
                boxConstraint.lowerBound = lowerBound(i);
                boxConstraint.upperBound = upperBound(i);
                boxConstraint.penaltyPtr = makeJointPositionPenalty(pt, muPositionLimits, deltaPositionLimits);
                stateLimits.push_back(std::move(boxConstraint));
            }
        }

        // load velocity limits
        std::vector<StateInputSoftBoxConstraint::BoxConstraint> inputLimits;
        {
            vector_t lowerBound = vector_t::Zero(manipulatorModelInfo_.inputDim);
            vector_t upperBound = vector_t::Zero(manipulatorModelInfo_.inputDim);
            scalar_t muVelocityLimits = 1e-2;
            scalar_t deltaVelocityLimits = 1e-3;

            // Base DOFs velocity limits
            if (baseInputDim > 0)
            {
                vector_t lowerBoundBase = vector_t::Zero(baseInputDim);
                vector_t upperBoundBase = vector_t::Zero(baseInputDim);
                loadData::loadEigenMatrix(taskFile,
                                          "jointVelocityLimits.lowerBound.base." + modelTypeEnumToString(
                                              manipulatorModelInfo_.manipulatorModelType),
                                          lowerBoundBase);
                loadData::loadEigenMatrix(taskFile,
                                          "jointVelocityLimits.upperBound.base." + modelTypeEnumToString(
                                              manipulatorModelInfo_.manipulatorModelType),
                                          upperBoundBase);
                lowerBound.head(baseInputDim) = lowerBoundBase;
                upperBound.head(baseInputDim) = upperBoundBase;
            }

            // arm joint DOFs velocity limits
            vector_t lowerBoundArm = vector_t::Zero(armInputDim);
            vector_t upperBoundArm = vector_t::Zero(armInputDim);
            loadData::loadEigenMatrix(taskFile, "jointVelocityLimits.lowerBound.arm", lowerBoundArm);
            loadData::loadEigenMatrix(taskFile, "jointVelocityLimits.upperBound.arm", upperBoundArm);
            lowerBound.tail(armInputDim) = lowerBoundArm;
            upperBound.tail(armInputDim) = upperBoundArm;

            OCS2_CH_DEBUG("ocs2.interface")
                << "\n #### JointVelocityLimits Settings:"
                << "\n #### =============================================================================\n"
                << " #### 'lowerBound':  " << lowerBound.transpose() << '\n'
                << " #### 'upperBound':  " << upperBound.transpose();
            loadData::loadPtreeValue(pt, muVelocityLimits, "jointVelocityLimits.mu");
            loadData::loadPtreeValue(pt, deltaVelocityLimits, "jointVelocityLimits.delta");
            OCS2_CH_DEBUG("ocs2.interface")
                << " #### =============================================================================";

            inputLimits.reserve(manipulatorModelInfo_.inputDim);
            for (int i = 0; i < manipulatorModelInfo_.inputDim; ++i)
            {
                StateInputSoftBoxConstraint::BoxConstraint boxConstraint;
                boxConstraint.index = i;
                boxConstraint.lowerBound = lowerBound(i);
                boxConstraint.upperBound = upperBound(i);
                if (i < baseInputDim)
                {
                    boxConstraint.penaltyPtr.reset(new RelaxedBarrierPenalty({muVelocityLimits, deltaVelocityLimits}));
                }
                else
                {
                    boxConstraint.penaltyPtr = makeArmVelocityPenalty(
                        pt, muVelocityLimits, deltaVelocityLimits, lowerBound(i), upperBound(i));
                }
                inputLimits.push_back(std::move(boxConstraint));
            }
        }

        auto boxConstraints = std::make_unique<StateInputSoftBoxConstraint>(stateLimits, inputLimits);
        boxConstraints->initializeOffset(0.0, vector_t::Zero(manipulatorModelInfo_.stateDim),
                                         vector_t::Zero(manipulatorModelInfo_.stateDim));
        return boxConstraints;
    }

    std::unique_ptr<StateCost> MobileManipulatorInterface::getJoint67CouplingConstraint(
        const std::string& taskFile)
    {
        boost::property_tree::ptree pt;
        boost::property_tree::read_info(taskFile, pt);

        const std::string prefix = "joint67Coupling";
        const size_t baseStateDim = manipulatorModelInfo_.stateDim - manipulatorModelInfo_.armDim;

        // The raw CCS boundary is the manufacturer's octagon. Log-sum-exp rounds
        // all eight joins inward, while safetyMarginDeg supplies an additional
        // global clearance. J6/J7 defaults also respect the current M6 URDF.
        Joint67CouplingConstraint::Config config;
        scalar_t penaltyWeight = 50.0;
        scalar_t penaltyActivationDeg = 3.0;
        loadData::loadPtreeValue(pt, config.j6LimitDeg, prefix + ".j6LimitDeg");
        loadData::loadPtreeValue(pt, config.j7LimitDeg, prefix + ".j7LimitDeg");
        loadData::loadPtreeValue(pt, config.diagonalLimitDeg,
                                 prefix + ".diagonalLimitDeg");
        loadData::loadPtreeValue(pt, config.diagonalSlope,
                                 prefix + ".slope");
        loadData::loadPtreeValue(pt, config.smoothTauDeg, prefix + ".smoothTauDeg");
        loadData::loadPtreeValue(pt, config.safetyMarginDeg,
                                 prefix + ".safetyMarginDeg");
        loadData::loadPtreeValue(pt, penaltyWeight, prefix + ".penaltyWeight");
        loadData::loadPtreeValue(pt, penaltyActivationDeg,
                                 prefix + ".penaltyActivationDeg");
        if (!std::isfinite(penaltyWeight) || penaltyWeight <= 0.0 ||
            !std::isfinite(penaltyActivationDeg) || penaltyActivationDeg < 0.0)
        {
            throw std::invalid_argument(
                "[MobileManipulatorInterface] invalid joint67Coupling penalty configuration");
        }

        const size_t armDim = static_cast<size_t>(manipulatorModelInfo_.armDim);

        auto makeArm = [&](size_t j6StateIndex, size_t j7StateIndex)
        {
            Joint67CouplingConstraint::ArmCoupling arm;
            arm.j6StateIndex = j6StateIndex;
            arm.j7StateIndex = j7StateIndex;
            return arm;
        };

        // Optional per-arm J6/J7 index override (only needed for non-standard layouts,
        // e.g. wheel humanoid with waist/head joints before the arms).
        auto loadArm = [&](const std::string& side, size_t defaultJ6, size_t defaultJ7)
            -> std::optional<Joint67CouplingConstraint::ArmCoupling>
        {
            const std::string armPrefix = prefix + "." + side;
            if (!pt.get_child_optional(armPrefix))
            {
                return std::nullopt;
            }
            size_t j6Index = defaultJ6;
            size_t j7Index = defaultJ7;
            loadData::loadPtreeValue(pt, j6Index, armPrefix + ".j6Index", false);
            loadData::loadPtreeValue(pt, j7Index, armPrefix + ".j7Index", false);
            if (j6Index >= armDim || j7Index >= armDim)
            {
                throw std::runtime_error(
                    "[MobileManipulatorInterface] joint67Coupling." + side +
                    " j6Index/j7Index is outside armDim");
            }
            auto arm = makeArm(baseStateDim + j6Index, baseStateDim + j7Index);
            OCS2_CH_DEBUG("ocs2.interface")
                << " ####   " << side << ": J6/J7 state indices "
                << arm.j6StateIndex << "/" << arm.j7StateIndex;
            return arm;
        };

        std::vector<Joint67CouplingConstraint::ArmCoupling> arms;
        if (auto left = loadArm("left", 5, 6))
        {
            arms.push_back(*left);
        }
        if (auto right = loadArm("right", 12, 13))
        {
            arms.push_back(*right);
        }
        // Default: coupling always applies to the 6/7 axes of each 7-DOF arm.
        if (arms.empty())
        {
            if (armDim >= 7)
            {
                arms.push_back(makeArm(baseStateDim + 5, baseStateDim + 6));
            }
            if (armDim >= 14)
            {
                arms.push_back(makeArm(baseStateDim + 12, baseStateDim + 13));
            }
        }
        OCS2_CH_DEBUG("ocs2.interface")
            << " #### Joint67Coupling: J6=" << config.j6LimitDeg
            << "deg J7=" << config.j7LimitDeg
            << "deg diagonal=" << config.diagonalSlope << "*|J6|+|J7|<="
            << config.diagonalLimitDeg << "deg"
            << " smoothTau=" << config.smoothTauDeg << "deg"
            << " safetyMargin=" << config.safetyMarginDeg << "deg"
            << " penaltyWeight=" << penaltyWeight
            << " penaltyActivation=" << penaltyActivationDeg << "deg"
            << " arms=" << arms.size() << '\n'
            << " #### =============================================================================";

        if (arms.empty())
        {
            throw std::runtime_error(
                "[MobileManipulatorInterface] joint67Coupling enabled but armDim too small "
                "for a 6/7-axis coupling layout");
        }

        // Keep the state indices and degree-domain config for runtime checks.
        joint67CouplingArms_ = arms;
        joint67CouplingConfig_ = config;

        auto constraint = std::make_unique<Joint67CouplingConstraint>(
            std::move(arms), config, manipulatorModelInfo_.stateDim);

        constexpr scalar_t kDegToRad = 3.14159265358979323846 / 180.0;
        auto penalty = std::make_unique<SquaredHingePenalty>(SquaredHingePenalty::Config{
            penaltyWeight, penaltyActivationDeg * kDegToRad});
        return std::make_unique<StateSoftConstraint>(std::move(constraint), std::move(penalty));
    }

    std::vector<Joint67CouplingConstraint::CouplingStatus> MobileManipulatorInterface::checkJoint67Coupling(
        const vector_t& state) const
    {
        constexpr scalar_t kRadToDeg = 180.0 / 3.14159265358979323846;
        if (static_cast<size_t>(state.size()) != manipulatorModelInfo_.stateDim)
        {
            throw std::out_of_range(
                "[MobileManipulatorInterface] checkJoint67Coupling state dimension mismatch");
        }
        std::vector<Joint67CouplingConstraint::CouplingStatus> statuses;
        statuses.reserve(joint67CouplingArms_.size());
        for (const auto& arm : joint67CouplingArms_)
        {
            const scalar_t j6Deg = state(static_cast<Eigen::Index>(arm.j6StateIndex)) * kRadToDeg;
            const scalar_t j7Deg = state(static_cast<Eigen::Index>(arm.j7StateIndex)) * kRadToDeg;
            statuses.push_back(Joint67CouplingConstraint::checkCouplingDeg(
                j6Deg, j7Deg, joint67CouplingConfig_));
        }
        return statuses;
    }

    std::unique_ptr<StateCost> MobileManipulatorInterface::getHomeJointReferenceConstraint(
        const std::string& taskFile)
    {
        boost::property_tree::ptree pt;
        boost::property_tree::read_info(taskFile, pt);

        bool activate = false;
        loadData::loadPtreeValue(pt, activate, "homeJointReference.activate", false);
        if (!activate)
        {
            hasHomeJointReference_ = false;
            homeJointReferenceDefaultEnabled_ = false;
            homeJointReferenceFadeConfig_ = HomeJointReferenceFadeConfig{};
            return nullptr;
        }

        scalar_t mu = 1e-3;
        bool activateDefault = false;
        loadData::loadPtreeValue(pt, mu, "homeJointReference.mu", false);
        loadData::loadPtreeValue(pt, activateDefault, "homeJointReference.activateDefault", false);

        const size_t armDim = manipulatorModelInfo_.armDim;
        const size_t baseStateDim =
            manipulatorModelInfo_.stateDim > armDim ? manipulatorModelInfo_.stateDim - armDim : 0;

        std::vector<size_t> excludeJointIndices;
        loadData::loadStdVector<size_t>(
            taskFile, "homeJointReference.excludeJointIndices", excludeJointIndices, false);
        std::unordered_set<size_t> excluded;
        for (const auto index : excludeJointIndices)
        {
            if (index >= armDim)
            {
                throw std::runtime_error(
                    "[MobileManipulatorInterface] homeJointReference.excludeJointIndices contains "
                    "index outside armDim");
            }
            excluded.insert(index);
        }

        std::vector<size_t> trackedArmIndices;
        trackedArmIndices.reserve(armDim);
        for (size_t i = 0; i < armDim; ++i)
        {
            if (excluded.find(i) == excluded.end())
            {
                trackedArmIndices.push_back(i);
            }
        }
        if (trackedArmIndices.empty())
        {
            OCS2_CH_WARN("ocs2.interface")
                << "homeJointReference.activate=true but all "
                   "joints are excluded; skipped.";
            hasHomeJointReference_ = false;
            homeJointReferenceDefaultEnabled_ = false;
            homeJointReferenceFadeConfig_ = HomeJointReferenceFadeConfig{};
            return nullptr;
        }

        hasHomeJointReference_ = true;
        homeJointReferenceDefaultEnabled_ = activateDefault;
        homeJointReferenceFadeConfig_ = loadHomeJointReferenceFadeConfig(pt, "homeJointReference");
        if (homeJointReferenceFadeConfig_.perArm && dual_arm_) {
            if (armDim % 2 != 0) throw std::invalid_argument("perArm HOME requires equal arm dimensions");
            referenceManagerPtr_->setHomeArmLayout(0, armDim / 2, armDim / 2);
        }
        referenceManagerPtr_->setHomeJointReferenceEnabled(activateDefault);
        const auto& home = pt.get_child("homeJointReference");
        const auto mode = home.get<std::string>("mode", "jointPosition");
        if (mode == "nullSpaceVelocity")
        {
            const auto settings = HomeNullSpaceSettings::load(home);
            referenceManagerPtr_->configureNullSpace(std::make_shared<HomeNullSpaceVelocity>(
                *pinocchioInterfacePtr_, manipulatorModelInfo_, dual_arm_, excludeJointIndices, settings));
            OCS2_CH_DEBUG("ocs2.interface") << "HOME nullSpaceVelocity gain=" << settings.gain
                << " maxVelocity=" << settings.maxVelocity << " minFadeScale=" << settings.minFadeScale;
            return nullptr;  // The input cost replaces the full-space HOME state penalty.
        }
        if (mode != "jointPosition")
        {
            throw std::invalid_argument("Unknown homeJointReference.mode: " + mode);
        }

        if (::ocs2::log::shouldLog(::ocs2::log::SeverityLevel::DEBUG, "ocs2.interface"))
        {
            ::ocs2::log::LogStream logStream(::ocs2::log::SeverityLevel::DEBUG, "ocs2.interface");
            auto& os = logStream.stream();
            os << " #### HOME joint reference added: tracked=" << trackedArmIndices.size()
               << "/" << armDim << " mu=" << mu
               << " default=" << (activateDefault ? "ON" : "OFF")
               << " exclude=";
            if (excludeJointIndices.empty())
            {
                os << "(none)";
            }
            else
            {
                for (const auto index : excludeJointIndices)
                {
                    os << " " << index;
                }
            }
            if (homeJointReferenceFadeConfig_.enabled())
            {
                os << " fadeDist=[" << homeJointReferenceFadeConfig_.fadeDistanceOff << ", "
                   << homeJointReferenceFadeConfig_.fadeDistanceOn << "]"
                   << " fadeAngleDeg=[" << homeJointReferenceFadeConfig_.fadeAngleOffDeg << ", "
                   << homeJointReferenceFadeConfig_.fadeAngleOnDeg << "]";
            }
            else
            {
                os << " fade=disabled";
            }
        }

        auto constraint = std::make_unique<HomeJointReferenceConstraint>(
            *referenceManagerPtr_, baseStateDim, std::move(trackedArmIndices));
        const size_t constraintDim = constraint->trackedJointCount();
        std::vector<std::unique_ptr<PenaltyBase>> penaltyArray(constraintDim);
        for (size_t i = 0; i < constraintDim; ++i)
        {
            penaltyArray[i] = std::make_unique<QuadraticPenalty>(mu);
        }
        return std::make_unique<StateSoftConstraint>(std::move(constraint), std::move(penaltyArray));
    }

    void MobileManipulatorInterface::setHomeJointReferenceFromArmJoints(
        const std::vector<double>& armJoints)
    {
        if (!referenceManagerPtr_)
        {
            return;
        }
        const size_t armDim = manipulatorModelInfo_.armDim;
        vector_t qHome = vector_t::Zero(static_cast<Eigen::Index>(armDim));
        const size_t n = std::min(armJoints.size(), armDim);
        for (size_t i = 0; i < n; ++i)
        {
            qHome(static_cast<Eigen::Index>(i)) = armJoints[i];
        }
        referenceManagerPtr_->setHomeJointReference(qHome);
    }

    void MobileManipulatorInterface::setBimanualCouplingReference(BimanualCouplingReference reference)
    {
        if (!hasBimanualCoupling_)
        {
            if (reference.enabled)
            {
                throw std::logic_error("Bimanual coupling is unavailable in this configuration");
            }
            return;
        }
        if (reference.enabled)
        {
            const auto orientationNorm = reference.relativeOrientation.coeffs().stableNorm();
            if (!reference.relativePosition.allFinite() || !std::isfinite(orientationNorm) || orientationNorm <= 0.0)
            {
                throw std::invalid_argument("Bimanual coupling requires a finite relative pose and nonzero quaternion");
            }
            reference.relativeOrientation.coeffs() /= orientationNorm;
        }
        referenceManagerPtr_->setBimanualCouplingReference(std::move(reference));
    }

    void MobileManipulatorInterface::setHomeJointReferenceEnabled(bool enabled)
    {
        if (referenceManagerPtr_)
        {
            referenceManagerPtr_->setHomeJointReferenceEnabled(enabled);
        }
    }

    bool MobileManipulatorInterface::isHomeJointReferenceEnabled() const
    {
        return referenceManagerPtr_ && referenceManagerPtr_->isHomeJointReferenceEnabled();
    }

    void MobileManipulatorInterface::setHomeJointReferenceScale(scalar_t scale)
    {
        if (referenceManagerPtr_)
        {
            referenceManagerPtr_->setHomeJointReferenceScale(scale);
        }
    }

    void MobileManipulatorInterface::setHomeJointReferenceScales(HomeJointReferenceScales scales)
    {
        if (referenceManagerPtr_)
        {
            referenceManagerPtr_->setHomeJointReferenceScales(scales);
        }
    }

    std::unique_ptr<StateCost> MobileManipulatorInterface::getBodyRelativeConstraint(
        const PinocchioInterface& pinocchioInterface,
        const std::string& taskFile, const std::string& prefix,
        bool usePreComputation, const std::string& libraryFolder,
        bool recompileLibraries)
    {
        boost::property_tree::ptree pt;
        boost::property_tree::read_info(taskFile, pt);
        OCS2_CH_DEBUG("ocs2.interface")
            << "\n #### " << prefix << " Settings:"
            << "\n #### =============================================================================";

        // Read configuration parameters
        std::string bodyLinkName = "base_link"; // default link name
        scalar_t rollTolerance = 0.1; // default roll tolerance (radians)
        scalar_t pitchTolerance = 0.1; // default pitch tolerance (radians)
        scalar_t muRoll = 1.0; // default roll penalty weight
        scalar_t muPitch = 1.0; // default pitch penalty weight

        // Position constraint weights for stability (XY plane only, Z free)
        scalar_t muPositionX = 0.5; // default X position penalty weight
        scalar_t muPositionY = 0.5; // default Y position penalty weight

        loadData::loadPtreeValue(pt, bodyLinkName, prefix + ".bodyLinkName", false);
        loadData::loadPtreeValue(pt, rollTolerance, prefix + ".rollTolerance", false);
        loadData::loadPtreeValue(pt, pitchTolerance, prefix + ".pitchTolerance", false);
        loadData::loadPtreeValue(pt, muRoll, prefix + ".muRoll", false);
        loadData::loadPtreeValue(pt, muPitch, prefix + ".muPitch", false);

        // Load position constraint weights
        loadData::loadPtreeValue(pt, muPositionX, prefix + ".muPositionX", false);
        loadData::loadPtreeValue(pt, muPositionY, prefix + ".muPositionY", false);

        OCS2_CH_DEBUG("ocs2.interface")
            << " #### Body link name: " << bodyLinkName << '\n'
            << " #### Roll tolerance: " << rollTolerance << " rad (" << (rollTolerance * 180.0 / M_PI) << " deg)\n"
            << " #### Pitch tolerance: " << pitchTolerance << " rad (" << (pitchTolerance * 180.0 / M_PI) << " deg)\n"
            << " #### Roll penalty weight: " << muRoll << '\n'
            << " #### Pitch penalty weight: " << muPitch << '\n'
            << " #### X position penalty weight: " << muPositionX << '\n'
            << " #### Y position penalty weight: " << muPositionY << '\n'
            << " #### =============================================================================";

        // Create the body relative constraint using our specialized BodyRelativeConstraint
        std::unique_ptr<StateConstraint> constraint;
        if (usePreComputation)
        {
            MobileManipulatorPinocchioMapping pinocchioMapping(manipulatorModelInfo_);

            // Single kinematics interface containing both end effector and base frame
            // Use the baseFrame already loaded in constructor
            PinocchioEndEffectorKinematics eeKinematics(pinocchioInterface, pinocchioMapping,
                                                        {bodyLinkName, manipulatorModelInfo_.baseFrame});

            // Create our specialized constraint
            constraint = std::make_unique<BodyRelativeConstraint>(eeKinematics, bodyLinkName,
                                                                  rollTolerance, pitchTolerance,
                                                                  static_cast<int>(manipulatorModelInfo_.
                                                                      manipulatorModelType));
        }
        else
        {
            MobileManipulatorPinocchioMappingCppAd pinocchioMappingCppAd(manipulatorModelInfo_);

            // Create CppAd kinematics treating the body link as an end effector
            PinocchioEndEffectorKinematicsCppAd eeKinematics(pinocchioInterface, pinocchioMappingCppAd,
                                                             {bodyLinkName, manipulatorModelInfo_.baseFrame},
                                                             manipulatorModelInfo_.stateDim,
                                                             manipulatorModelInfo_.inputDim,
                                                             "body_orientation_kinematics", libraryFolder,
                                                             recompileLibraries, false);

            // Create our specialized constraint
            constraint = std::make_unique<BodyRelativeConstraint>(eeKinematics, bodyLinkName,
                                                                  rollTolerance, pitchTolerance,
                                                                  static_cast<int>(manipulatorModelInfo_.
                                                                      manipulatorModelType));
        }

        // Create penalty array for BodyRelativeConstraint (4 constraints)
        // Roll, pitch, X position, Y position
        std::vector<std::unique_ptr<PenaltyBase>> penaltyArray;
        penaltyArray.resize(4);

        // Rotation constraints: roll and pitch
        penaltyArray[0] = std::make_unique<QuadraticPenalty>(muRoll); // Roll constraint (vertical orientation)
        penaltyArray[1] = std::make_unique<QuadraticPenalty>(muPitch); // Pitch constraint (vertical orientation)
        // Position constraints: XY for stability
        penaltyArray[2] = std::make_unique<QuadraticPenalty>(muPositionX); // X position (constrained for stability)
        penaltyArray[3] = std::make_unique<QuadraticPenalty>(muPositionY); // Y position (constrained for stability)

        return std::make_unique<StateSoftConstraint>(std::move(constraint), std::move(penaltyArray));
    }

    std::unique_ptr<PinocchioGeometryInterface> MobileManipulatorInterface::getPinocchioGeometryInterface() const
    {
        if (pinocchioGeometryInterfacePtr_)
        {
            // 返回一个副本，因为原始指针是私有的
            return std::make_unique<PinocchioGeometryInterface>(*pinocchioGeometryInterfacePtr_);
        }
        return nullptr;
    }

    std::unique_ptr<StateCost> MobileManipulatorInterface::getEnvironmentCollisionConstraint(
        const PinocchioInterface& pinocchioInterface,
        const std::string& taskFile,
        const std::string& prefix)
    {
        std::vector<std::string> collisionLinks;
        scalar_t mu = 1e-2;
        scalar_t delta = 1e-3;
        scalar_t minimumDistance = 0.0;
        scalar_t activationDistance = -1.0;

        boost::property_tree::ptree pt;
        boost::property_tree::read_info(taskFile, pt);
        OCS2_CH_DEBUG("ocs2.interface")
            << "\n #### EnvironmentCollision Settings:"
            << "\n #### =============================================================================";
        loadData::loadPtreeValue(pt, mu, prefix + ".mu");
        loadData::loadPtreeValue(pt, delta, prefix + ".delta");
        loadData::loadPtreeValue(pt, minimumDistance, prefix + ".minimumDistance");
        loadData::loadPtreeValue(pt, activationDistance, prefix + ".activationDistance", false);
        loadData::loadStdVector<std::string>(taskFile, prefix + ".collisionLinks", collisionLinks);

        // If activationDistance not specified, default to 5 * minimumDistance
        if (activationDistance < 0.0) {
            activationDistance = 5.0 * minimumDistance;
        }

        // Store distances for later use
        envCollisionMinimumDistance_ = minimumDistance;
        envCollisionActivationDistance_ = activationDistance;

        if (::ocs2::log::shouldLog(::ocs2::log::SeverityLevel::DEBUG, "ocs2.interface"))
        {
            ::ocs2::log::LogStream logStream(::ocs2::log::SeverityLevel::DEBUG, "ocs2.interface");
            auto& os = logStream.stream();
            os << " #### minimumDistance: " << minimumDistance << " (minimum allowed distance)\n"
               << " #### activationDistance: " << activationDistance << " (penalty only active when distance < this value)\n"
               << " #### collisionLinks: [";
            for (size_t i = 0; i < collisionLinks.size(); ++i) {
                os << collisionLinks[i];
                if (i < collisionLinks.size() - 1) os << ", ";
            }
            os << "]\n"
               << " #### =============================================================================";
        }

        // Environment collision requires self-collision to be enabled (for robot geometry model)
        if (!pinocchioGeometryInterfacePtr_) {
            throw std::runtime_error(
                "[EnvironmentCollision] Environment collision requires selfCollision to be enabled first!");
        }
        
        // Create environment geometry interface (reuses geometry model from self-collision)
        envGeomInterfacePtr_ = std::make_shared<EnvironmentGeometryInterface>(
            *pinocchioGeometryInterfacePtr_, pinocchioInterface, collisionLinks);

        // Load initial obstacles from config
        loadInitialObstacles(taskFile, prefix);

        // Create the constraint
        auto constraint = std::make_unique<MobileManipulatorEnvironmentCollisionConstraint>(
            MobileManipulatorPinocchioMapping(manipulatorModelInfo_),
            envGeomInterfacePtr_,
            minimumDistance);

        // Use ThresholdRelaxedBarrierPenalty with activation distance
        const scalar_t activationThreshold = activationDistance - minimumDistance;
        auto penalty = std::make_unique<ThresholdRelaxedBarrierPenalty>(
            ThresholdRelaxedBarrierPenalty::Config{mu, delta, activationThreshold});

        return std::make_unique<StateSoftConstraint>(std::move(constraint), std::move(penalty));
    }


    void MobileManipulatorInterface::loadInitialObstacles(const std::string& taskFile, const std::string& prefix)
    {
        if (!envGeomInterfacePtr_) {
            return;
        }

        boost::property_tree::ptree pt;
        boost::property_tree::read_info(taskFile, pt);

        // Try to get the obstacles subtree
        const std::string obstaclesKey = prefix + ".obstacles";
        auto obstaclesOpt = pt.get_child_optional(obstaclesKey);
        if (!obstaclesOpt) {
            OCS2_CH_DEBUG("ocs2.interface") << " #### No initial obstacles configured.";
            return;
        }

        OCS2_CH_DEBUG("ocs2.interface") << " #### Loading initial obstacles:";
        int obstacleCount = 0;

        for (const auto& obstaclePair : obstaclesOpt.get()) {
            const std::string& obstacleName = obstaclePair.first;
            const auto& obstacleNode = obstaclePair.second;

            // Get obstacle type
            std::string type = obstacleNode.get<std::string>("type", "");
            if (type.empty()) {
                OCS2_CH_WARN("ocs2.interface")
                    << " ####   Warning: obstacle '" << obstacleName << "' has no type, skipping.";
                continue;
            }

            // Get position (required)
            vector_t position = vector_t::Zero(3);
            auto posOpt = obstacleNode.get_child_optional("position");
            if (posOpt) {
                int idx = 0;
                for (const auto& val : posOpt.get()) {
                    if (idx < 3) position(idx++) = std::stod(val.second.data());
                }
            }

            // Get orientation (optional, default identity)
            Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
            auto orientOpt = obstacleNode.get_child_optional("orientation");
            if (orientOpt) {
                std::vector<double> quat;
                for (const auto& val : orientOpt.get()) {
                    quat.push_back(std::stod(val.second.data()));
                }
                if (quat.size() == 4) {
                    orientation = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]);  // w, x, y, z
                }
            }

            // Get per-obstacle minimumDistance (optional, 0 uses default)
            double obsMinDist = obstacleNode.get<double>("minimumDistance", 0.0);

            if (type == "box") {
                vector_t halfExtents = vector_t::Zero(3);
                auto sizeOpt = obstacleNode.get_child_optional("halfExtents");
                if (sizeOpt) {
                    int idx = 0;
                    for (const auto& val : sizeOpt.get()) {
                        if (idx < 3) halfExtents(idx++) = std::stod(val.second.data());
                    }
                }
                envGeomInterfacePtr_->addBox(obstacleName, halfExtents, position, orientation, obsMinDist);
                OCS2_CH_DEBUG("ocs2.interface")
                    << " ####   - Box '" << obstacleName << "': halfExtents=(" << halfExtents.transpose()
                    << "), pos=(" << position.transpose() << "), minDist=" << obsMinDist;
            }
            else if (type == "sphere") {
                double radius = obstacleNode.get<double>("radius", 0.1);
                envGeomInterfacePtr_->addSphere(obstacleName, radius, position, obsMinDist);
                OCS2_CH_DEBUG("ocs2.interface")
                    << " ####   - Sphere '" << obstacleName << "': radius=" << radius
                    << ", pos=(" << position.transpose() << "), minDist=" << obsMinDist;
            }
            else if (type == "cylinder") {
                double radius = obstacleNode.get<double>("radius", 0.1);
                double height = obstacleNode.get<double>("height", 0.2);
                envGeomInterfacePtr_->addCylinder(obstacleName, radius, height, position, orientation, obsMinDist);
                OCS2_CH_DEBUG("ocs2.interface")
                    << " ####   - Cylinder '" << obstacleName << "': radius=" << radius
                    << ", height=" << height << ", pos=(" << position.transpose() << "), minDist=" << obsMinDist;
            }
            else {
                OCS2_CH_WARN("ocs2.interface")
                    << " ####   Warning: unknown obstacle type '" << type << "' for '" << obstacleName << "'";
                continue;
            }
            obstacleCount++;
        }
        OCS2_CH_DEBUG("ocs2.interface") << " #### Loaded " << obstacleCount << " initial obstacles.";
    }
} // namespace ocs2::mobile_manipulator
