#pragma once

#include <memory>
#include <optional>
#include <string>

#include <ocs2_core/constraint/StateConstraint.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <ocs2_robotic_tools/end_effector/EndEffectorKinematics.h>

namespace ocs2::mobile_manipulator
{
    /** Keeps a body frame inside a box expressed in the fixed or moving base frame. */
    class BodyWorkspaceConstraint final : public StateConstraint
    {
    public:
        using vector3_t = Eigen::Matrix<scalar_t, 3, 1>;
        using matrix3_t = Eigen::Matrix<scalar_t, 3, 3>;

        BodyWorkspaceConstraint(const EndEffectorKinematics<scalar_t>& kinematics,
                                vector3_t lowerBound, vector3_t upperBound,
                                std::optional<size_t> baseYawStateIndex);

        BodyWorkspaceConstraint* clone() const override
        {
            return new BodyWorkspaceConstraint(*kinematicsPtr_, lowerBound_, upperBound_,
                                               baseYawStateIndex_);
        }

        size_t getNumConstraints(scalar_t) const override { return 6; }

        vector_t getValue(scalar_t time, const vector_t& state,
                          const PreComputation& preComputation) const override;

        VectorFunctionLinearApproximation getLinearApproximation(
            scalar_t time, const vector_t& state,
            const PreComputation& preComputation) const override;

    private:
        void bindPreComputation(const PreComputation& preComputation) const;
        matrix3_t worldToBaseRotation(scalar_t yaw) const;
        matrix3_t worldToBaseRotationDerivative(scalar_t yaw) const;

        vector3_t lowerBound_;
        vector3_t upperBound_;
        std::optional<size_t> baseYawStateIndex_;
        std::unique_ptr<EndEffectorKinematics<scalar_t>> kinematicsPtr_;
        PinocchioEndEffectorKinematics* pinocchioKinematicsPtr_ = nullptr;
    };
}
