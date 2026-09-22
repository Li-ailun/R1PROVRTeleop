#include "ocs2_mobile_manipulator/constraint/BodyPoseConstraint.h"

#include <ocs2_core/misc/LinearInterpolation.h>
#include <ocs2_mobile_manipulator/MobileManipulatorPreComputation.h>

namespace ocs2::mobile_manipulator
{
    BodyPoseConstraint::BodyPoseConstraint(
        const EndEffectorKinematics<scalar_t>& kinematics,
        const ReferenceManager& referenceManager)
        : StateConstraint(ConstraintOrder::Linear),
          kinematicsPtr_(kinematics.clone()),
          referenceManagerPtr_(&referenceManager)
    {
        if (kinematics.getIds().size() != 1)
        {
            throw std::runtime_error("BodyPoseConstraint requires exactly one body frame");
        }
        pinocchioKinematicsPtr_ =
            dynamic_cast<PinocchioEndEffectorKinematics*>(kinematicsPtr_.get());
    }

    std::pair<vector_t, BodyPoseConstraint::quaternion_t>
    BodyPoseConstraint::interpolateBodyPose(scalar_t time) const
    {
        const auto& target = referenceManagerPtr_->getTargetTrajectories();
        if (target.stateTrajectory.empty() || target.stateTrajectory.front().size() < 21)
        {
            throw std::runtime_error("BODY_TRACKING requires 21D [left7,right7,body7] references");
        }

        if (target.stateTrajectory.size() == 1)
        {
            const auto& x = target.stateTrajectory.front();
            return {x.segment<3>(14), quaternion_t(x.segment<4>(17))};
        }

        int index;
        scalar_t alpha;
        std::tie(index, alpha) =
            LinearInterpolation::timeSegment(time, target.timeTrajectory);
        const auto& lhs = target.stateTrajectory[index];
        const auto& rhs = target.stateTrajectory[index + 1];
        const quaternion_t q0(lhs.segment<4>(17));
        const quaternion_t q1(rhs.segment<4>(17));
        return {
            alpha * lhs.segment<3>(14) + (1.0 - alpha) * rhs.segment<3>(14),
            q0.slerp(1.0 - alpha, q1)};
    }

    vector_t BodyPoseConstraint::getValue(
        scalar_t time, const vector_t& state,
        const PreComputation& preComputation) const
    {
        if (pinocchioKinematicsPtr_)
        {
            const auto& preComp = cast<MobileManipulatorPreComputation>(preComputation);
            pinocchioKinematicsPtr_->setPinocchioInterface(preComp.getPinocchioInterface());
        }
        const auto desired = interpolateBodyPose(time);
        vector_t value(6);
        value.head<3>() = kinematicsPtr_->getPosition(state).front() - desired.first;
        value.tail<3>() =
            kinematicsPtr_->getOrientationError(state, {desired.second}).front();
        return value;
    }

    VectorFunctionLinearApproximation BodyPoseConstraint::getLinearApproximation(
        scalar_t time, const vector_t& state,
        const PreComputation& preComputation) const
    {
        if (pinocchioKinematicsPtr_)
        {
            const auto& preComp = cast<MobileManipulatorPreComputation>(preComputation);
            pinocchioKinematicsPtr_->setPinocchioInterface(preComp.getPinocchioInterface());
        }
        const auto desired = interpolateBodyPose(time);
        const auto position = kinematicsPtr_->getPositionLinearApproximation(state).front();
        const auto orientation = kinematicsPtr_->getOrientationErrorLinearApproximation(
            state, {desired.second}).front();

        VectorFunctionLinearApproximation approximation(6, state.rows(), 0);
        approximation.f.head<3>() = position.f - desired.first;
        approximation.dfdx.topRows<3>() = position.dfdx;
        approximation.f.tail<3>() = orientation.f;
        approximation.dfdx.bottomRows<3>() = orientation.dfdx;
        return approximation;
    }
}
