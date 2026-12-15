#include "ocs2_mobile_manipulator/constraint/ElbowDirectionConstraint.h"

#include <algorithm>
#include <stdexcept>

#include <pinocchio/algorithm/frames.hpp>

#include <ocs2_core/constraint/ConstraintOrder.h>
#include <ocs2_mobile_manipulator/MobileManipulatorPreComputation.h>

namespace ocs2::mobile_manipulator
{
    namespace
    {
        Eigen::Vector3d normalizedOrThrow(const Eigen::Vector3d& value,
                                          const char* name)
        {
            if (!value.allFinite() || value.norm() <= 1e-12)
            {
                throw std::invalid_argument(std::string(name) + " must be finite and nonzero");
            }
            return value.normalized();
        }
    }

    ElbowDirectionGeometry computeElbowDirectionGeometry(
        const Eigen::Vector3d& shoulder, const Eigen::Vector3d& elbow,
        const Eigen::Vector3d& wrist, const ElbowDirectionParameters& parameters)
    {
        if (parameters.axisEpsilon <= 0.0 || parameters.directionEpsilon <= 0.0 ||
            parameters.gateEpsilon <= 0.0 || parameters.transitionDuration < 0.0)
        {
            throw std::invalid_argument("Invalid elbow-direction smoothing parameters");
        }

        Eigen::Matrix<scalar_t, 3, 9> ju = Eigen::Matrix<scalar_t, 3, 9>::Zero();
        Eigen::Matrix<scalar_t, 3, 9> jv = Eigen::Matrix<scalar_t, 3, 9>::Zero();
        ju.block<3, 3>(0, 0) = -Eigen::Matrix3d::Identity();
        ju.block<3, 3>(0, 6) = Eigen::Matrix3d::Identity();
        jv.block<3, 3>(0, 0) = -Eigen::Matrix3d::Identity();
        jv.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();

        const Eigen::Vector3d u = wrist - shoulder;
        const Eigen::Vector3d v = elbow - shoulder;
        const scalar_t denominator = u.squaredNorm() +
                                     parameters.axisEpsilon * parameters.axisEpsilon;
        const scalar_t numerator = v.dot(u);
        const scalar_t projection = numerator / denominator;
        const Eigen::Matrix<scalar_t, 1, 9> denominatorJacobian = 2.0 * u.transpose() * ju;
        const Eigen::Matrix<scalar_t, 1, 9> numeratorJacobian =
            u.transpose() * jv + v.transpose() * ju;
        const Eigen::Matrix<scalar_t, 1, 9> projectionJacobian =
            (denominator * numeratorJacobian - numerator * denominatorJacobian) /
            (denominator * denominator);

        const Eigen::Vector3d offset = v - projection * u;
        const Eigen::Matrix<scalar_t, 3, 9> offsetJacobian =
            jv - u * projectionJacobian - projection * ju;
        const scalar_t squaredBend = offset.squaredNorm();
        const scalar_t directionNorm = std::sqrt(
            squaredBend + parameters.directionEpsilon * parameters.directionEpsilon);
        const scalar_t gateDenominator =
            squaredBend + parameters.gateEpsilon * parameters.gateEpsilon;

        ElbowDirectionGeometry result;
        result.direction = offset / directionNorm;
        result.bendDistance = std::sqrt(squaredBend);
        result.gate = squaredBend / gateDenominator;
        result.directionJacobian =
            (Eigen::Matrix3d::Identity() / directionNorm -
             offset * offset.transpose() /
                 (directionNorm * directionNorm * directionNorm)) *
            offsetJacobian;
        result.gateJacobian =
            (2.0 * parameters.gateEpsilon * parameters.gateEpsilon /
             (gateDenominator * gateDenominator)) *
            offset.transpose() * offsetJacobian;
        return result;
    }

    void ElbowDirectionReference::set(
        scalar_t captureTime, const Eigen::Vector3d& leftEntryInBase,
        bool leftValid, const Eigen::Vector3d& rightEntryInBase, bool rightValid)
    {
        auto snapshot = std::make_shared<Snapshot>();
        snapshot->captureTime = captureTime;
        snapshot->leftValid = leftValid;
        snapshot->rightValid = rightValid;
        if (leftValid) snapshot->leftEntryInBase = normalizedOrThrow(leftEntryInBase, "left entry reference");
        if (rightValid) snapshot->rightEntryInBase = normalizedOrThrow(rightEntryInBase, "right entry reference");
        std::atomic_store_explicit(&snapshot_, std::shared_ptr<const Snapshot>(std::move(snapshot)),
                                   std::memory_order_release);
    }

    void ElbowDirectionReference::clear()
    {
        std::atomic_store_explicit(&snapshot_, std::shared_ptr<const Snapshot>{},
                                   std::memory_order_release);
    }

    std::shared_ptr<const ElbowDirectionReference::Snapshot>
    ElbowDirectionReference::get() const
    {
        return std::atomic_load_explicit(&snapshot_, std::memory_order_acquire);
    }

    Eigen::Vector3d ElbowDirectionReference::referenceInBase(
        scalar_t time, bool left, const Eigen::Vector3d& naturalInBase,
        const ElbowDirectionParameters& parameters) const
    {
        const Eigen::Vector3d natural = normalizedOrThrow(naturalInBase, "natural reference");
        const auto snapshot = get();
        if (!snapshot || !(left ? snapshot->leftValid : snapshot->rightValid)) return natural;
        const Eigen::Vector3d& entry = left ? snapshot->leftEntryInBase : snapshot->rightEntryInBase;
        if (parameters.holdEntryReference) return entry;
        if (parameters.transitionDuration <= 0.0) return natural;
        const scalar_t tau = std::clamp((time - snapshot->captureTime) /
                                            parameters.transitionDuration,
                                        scalar_t(0.0), scalar_t(1.0));
        const scalar_t gamma = tau * tau * (3.0 - 2.0 * tau);
        const Eigen::Vector3d blended = (1.0 - gamma) * entry + gamma * natural;
        if (blended.norm() <= 1e-12) return natural;
        return blended.normalized();
    }

    ElbowDirectionConstraint::ElbowDirectionConstraint(
        std::array<std::string, 6> frameNames,
        ManipulatorModelInfo modelInfo,
        vector3_t leftNaturalReferenceInBase,
        vector3_t rightNaturalReferenceInBase,
        ElbowDirectionParameters parameters,
        std::shared_ptr<ElbowDirectionReference> reference,
        std::optional<size_t> baseYawStateIndex)
        : StateConstraint(ConstraintOrder::Linear),
          frameNames_(std::move(frameNames)),
          modelInfo_(std::move(modelInfo)),
          mapping_(modelInfo_),
          leftNaturalReferenceInBase_(normalizedOrThrow(leftNaturalReferenceInBase,
                                                        "left natural reference")),
          rightNaturalReferenceInBase_(normalizedOrThrow(rightNaturalReferenceInBase,
                                                         "right natural reference")),
          parameters_(parameters),
          reference_(std::move(reference)),
          baseYawStateIndex_(baseYawStateIndex)
    {
        if (!reference_) throw std::invalid_argument("Elbow direction reference is null");
        (void)computeElbowDirectionGeometry(Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitY(),
                                            Eigen::Vector3d::UnitX(), parameters_);
    }

    std::array<ElbowDirectionConstraint::vector3_t, 6>
    ElbowDirectionConstraint::framePositions(
        const PreComputation& preComputation) const
    {
        const auto& interface =
            cast<MobileManipulatorPreComputation>(preComputation).getPinocchioInterface();
        const auto& model = interface.getModel();
        const auto& data = interface.getData();
        std::array<vector3_t, 6> positions;
        for (size_t index = 0; index < frameNames_.size(); ++index)
        {
            positions[index] = data.oMf[model.getFrameId(frameNames_[index])].translation();
        }
        return positions;
    }

    std::array<VectorFunctionLinearApproximation, 6>
    ElbowDirectionConstraint::framePositionLinearizations(
        const vector_t& state, const PreComputation& preComputation) const
    {
        const auto& interface =
            cast<MobileManipulatorPreComputation>(preComputation).getPinocchioInterface();
        const auto& model = interface.getModel();
        auto data = interface.getData();
        const auto referenceFrame = pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED;
        std::array<VectorFunctionLinearApproximation, 6> positions;
        for (size_t index = 0; index < frameNames_.size(); ++index)
        {
            const auto frameId = model.getFrameId(frameNames_[index]);
            matrix_t jacobian = matrix_t::Zero(6, model.nv);
            pinocchio::getFrameJacobian(model, data, frameId, referenceFrame, jacobian);
            positions[index].f = data.oMf[frameId].translation();
            std::tie(positions[index].dfdx, std::ignore) = mapping_.getOcs2Jacobian(
                state, jacobian.topRows<3>(), matrix_t::Zero(3, model.nv));
        }
        return positions;
    }

    ElbowDirectionConstraint::matrix3_t
    ElbowDirectionConstraint::baseToWorldRotation(scalar_t yaw) const
    {
        const scalar_t c = std::cos(yaw);
        const scalar_t s = std::sin(yaw);
        matrix3_t rotation;
        rotation << c, -s, 0.0,
                    s,  c, 0.0,
                  0.0, 0.0, 1.0;
        return rotation;
    }

    ElbowDirectionConstraint::matrix3_t
    ElbowDirectionConstraint::baseToWorldRotationDerivative(scalar_t yaw) const
    {
        const scalar_t c = std::cos(yaw);
        const scalar_t s = std::sin(yaw);
        matrix3_t derivative;
        derivative << -s, -c, 0.0,
                       c, -s, 0.0,
                     0.0, 0.0, 0.0;
        return derivative;
    }

    ElbowDirectionConstraint::DirectionLinearization
    ElbowDirectionConstraint::elbowDirection(
        const VectorFunctionLinearApproximation& shoulder,
        const VectorFunctionLinearApproximation& elbow,
        const VectorFunctionLinearApproximation& wrist) const
    {
        const auto geometry = computeElbowDirectionGeometry(shoulder.f, elbow.f, wrist.f,
                                                            parameters_);
        matrix_t pointJacobian(9, shoulder.dfdx.cols());
        pointJacobian << shoulder.dfdx, elbow.dfdx, wrist.dfdx;
        DirectionLinearization result;
        result.value = geometry.direction;
        result.gate = geometry.gate;
        result.bendDistance = geometry.bendDistance;
        result.dfdx = geometry.directionJacobian * pointJacobian;
        result.gateDfdx = geometry.gateJacobian * pointJacobian;
        return result;
    }

    vector_t ElbowDirectionConstraint::getValue(
        scalar_t time, const vector_t& state,
        const PreComputation& preComputation) const
    {
        const auto positions = framePositions(preComputation);
        const auto left = computeElbowDirectionGeometry(positions[0], positions[1], positions[2], parameters_);
        const auto right = computeElbowDirectionGeometry(positions[3], positions[4], positions[5], parameters_);
        const matrix3_t rotation = baseToWorldRotation(baseYawStateIndex_ ? state(*baseYawStateIndex_) : 0.0);
        const vector3_t leftReference = rotation * reference_->referenceInBase(
            time, true, leftNaturalReferenceInBase_, parameters_);
        const vector3_t rightReference = rotation * reference_->referenceInBase(
            time, false, rightNaturalReferenceInBase_, parameters_);

        vector_t value(6);
        value.head<3>() = left.gate * (left.direction - leftReference);
        value.tail<3>() = right.gate * (right.direction - rightReference);
        return value;
    }

    VectorFunctionLinearApproximation
    ElbowDirectionConstraint::getLinearApproximation(
        scalar_t time, const vector_t& state,
        const PreComputation& preComputation) const
    {
        const auto positions = framePositionLinearizations(state, preComputation);

        const auto left = elbowDirection(positions[0], positions[1], positions[2]);
        const auto right = elbowDirection(positions[3], positions[4], positions[5]);
        const scalar_t yaw = baseYawStateIndex_ ? state(*baseYawStateIndex_) : 0.0;
        const matrix3_t rotation = baseToWorldRotation(yaw);
        const vector3_t leftReferenceInBase = reference_->referenceInBase(
            time, true, leftNaturalReferenceInBase_, parameters_);
        const vector3_t rightReferenceInBase = reference_->referenceInBase(
            time, false, rightNaturalReferenceInBase_, parameters_);
        const vector3_t leftReference = rotation * leftReferenceInBase;
        const vector3_t rightReference = rotation * rightReferenceInBase;

        VectorFunctionLinearApproximation approximation(6, state.rows(), 0);
        const vector3_t leftError = left.value - leftReference;
        const vector3_t rightError = right.value - rightReference;
        approximation.f.head<3>() = left.gate * leftError;
        approximation.f.tail<3>() = right.gate * rightError;
        approximation.dfdx.topRows<3>() = left.gate * left.dfdx + leftError * left.gateDfdx;
        approximation.dfdx.bottomRows<3>() = right.gate * right.dfdx + rightError * right.gateDfdx;
        if (baseYawStateIndex_)
        {
            const matrix3_t rotationDerivative = baseToWorldRotationDerivative(yaw);
            approximation.dfdx.block<3, 1>(0, *baseYawStateIndex_) -=
                left.gate * rotationDerivative * leftReferenceInBase;
            approximation.dfdx.block<3, 1>(3, *baseYawStateIndex_) -=
                right.gate * rotationDerivative * rightReferenceInBase;
        }
        return approximation;
    }
}
