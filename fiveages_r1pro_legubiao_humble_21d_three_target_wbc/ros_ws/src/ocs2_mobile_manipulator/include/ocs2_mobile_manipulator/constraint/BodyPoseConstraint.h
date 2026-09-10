#pragma once

#include <memory>

#include <ocs2_core/constraint/StateConstraint.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <ocs2_robotic_tools/end_effector/EndEffectorKinematics.h>

namespace ocs2::mobile_manipulator
{
    /** Third Cartesian task. Target layout is [left7, right7, body7]. */
    class BodyPoseConstraint final : public StateConstraint
    {
    public:
        using quaternion_t = Eigen::Quaternion<scalar_t>;

        BodyPoseConstraint(const EndEffectorKinematics<scalar_t>& kinematics,
                           const ReferenceManager& referenceManager);

        BodyPoseConstraint* clone() const override
        {
            return new BodyPoseConstraint(*kinematicsPtr_, *referenceManagerPtr_);
        }

        size_t getNumConstraints(scalar_t) const override { return 6; }

        vector_t getValue(scalar_t time, const vector_t& state,
                          const PreComputation& preComputation) const override;

        VectorFunctionLinearApproximation getLinearApproximation(
            scalar_t time, const vector_t& state,
            const PreComputation& preComputation) const override;

    private:
        std::pair<vector_t, quaternion_t> interpolateBodyPose(scalar_t time) const;

        std::unique_ptr<EndEffectorKinematics<scalar_t>> kinematicsPtr_;
        PinocchioEndEffectorKinematics* pinocchioKinematicsPtr_{nullptr};
        const ReferenceManager* referenceManagerPtr_{nullptr};
    };
}
