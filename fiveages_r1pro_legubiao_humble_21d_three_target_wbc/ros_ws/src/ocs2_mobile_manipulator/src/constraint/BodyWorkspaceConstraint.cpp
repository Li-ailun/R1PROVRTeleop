#include "ocs2_mobile_manipulator/constraint/BodyWorkspaceConstraint.h"

#include <stdexcept>

#include <ocs2_core/constraint/ConstraintOrder.h>
#include <ocs2_mobile_manipulator/MobileManipulatorPreComputation.h>

namespace ocs2::mobile_manipulator
{
    BodyWorkspaceConstraint::BodyWorkspaceConstraint(
        const EndEffectorKinematics<scalar_t>& kinematics,
        vector3_t lowerBound, vector3_t upperBound,
        std::optional<size_t> baseYawStateIndex)
        : StateConstraint(ConstraintOrder::Linear),
          lowerBound_(std::move(lowerBound)),
          upperBound_(std::move(upperBound)),
          baseYawStateIndex_(baseYawStateIndex),
          kinematicsPtr_(kinematics.clone())
    {
        if ((lowerBound_.array() >= upperBound_.array()).any())
        {
            throw std::invalid_argument("Body workspace lower bounds must be smaller than upper bounds");
        }
        if (kinematicsPtr_->getIds().size() != 2)
        {
            throw std::invalid_argument("Body workspace requires [body frame, base frame] kinematics");
        }
        pinocchioKinematicsPtr_ =
            dynamic_cast<PinocchioEndEffectorKinematics*>(kinematicsPtr_.get());
    }

    void BodyWorkspaceConstraint::bindPreComputation(
        const PreComputation& preComputation) const
    {
        if (pinocchioKinematicsPtr_ != nullptr)
        {
            const auto& preComp = cast<MobileManipulatorPreComputation>(preComputation);
            pinocchioKinematicsPtr_->setPinocchioInterface(preComp.getPinocchioInterface());
        }
    }

    BodyWorkspaceConstraint::matrix3_t
    BodyWorkspaceConstraint::worldToBaseRotation(scalar_t yaw) const
    {
        const scalar_t c = std::cos(yaw);
        const scalar_t s = std::sin(yaw);
        matrix3_t rotation;
        rotation << c, s, 0.0,
                   -s, c, 0.0,
                    0.0, 0.0, 1.0;
        return rotation;
    }

    BodyWorkspaceConstraint::matrix3_t
    BodyWorkspaceConstraint::worldToBaseRotationDerivative(scalar_t yaw) const
    {
        const scalar_t c = std::cos(yaw);
        const scalar_t s = std::sin(yaw);
        matrix3_t derivative;
        derivative << -s, c, 0.0,
                      -c, -s, 0.0,
                       0.0, 0.0, 0.0;
        return derivative;
    }

    vector_t BodyWorkspaceConstraint::getValue(
        scalar_t, const vector_t& state,
        const PreComputation& preComputation) const
    {
        bindPreComputation(preComputation);
        const auto positions = kinematicsPtr_->getPosition(state);
        if (positions.size() != 2)
        {
            throw std::runtime_error("Body workspace kinematics did not return body and base positions");
        }
        const vector3_t relative = worldToBaseRotation(baseYawStateIndex_ ? state(*baseYawStateIndex_) : 0.0) *
                                   (positions[0] - positions[1]);
        vector_t value(6);
        value.head<3>() = relative - lowerBound_;
        value.tail<3>() = upperBound_ - relative;
        return value;
    }

    VectorFunctionLinearApproximation BodyWorkspaceConstraint::getLinearApproximation(
        scalar_t, const vector_t& state,
        const PreComputation& preComputation) const
    {
        bindPreComputation(preComputation);
        const auto positions = kinematicsPtr_->getPositionLinearApproximation(state);
        if (positions.size() != 2)
        {
            throw std::runtime_error("Body workspace kinematics did not return body and base positions");
        }

        const scalar_t yaw = baseYawStateIndex_ ? state(*baseYawStateIndex_) : 0.0;
        const matrix3_t rotation = worldToBaseRotation(yaw);
        const vector3_t worldDelta = positions[0].f - positions[1].f;
        const vector3_t relative = rotation * worldDelta;
        matrix_t jacobian = rotation * (positions[0].dfdx - positions[1].dfdx);
        if (baseYawStateIndex_)
        {
            jacobian.col(*baseYawStateIndex_) += worldToBaseRotationDerivative(yaw) * worldDelta;
        }

        VectorFunctionLinearApproximation approximation(6, state.rows(), 0);
        approximation.f.head<3>() = relative - lowerBound_;
        approximation.f.tail<3>() = upperBound_ - relative;
        approximation.dfdx.topRows<3>() = jacobian;
        approximation.dfdx.bottomRows<3>() = -jacobian;
        return approximation;
    }
}
