#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <optional>
#include <string>

#include <ocs2_core/constraint/StateConstraint.h>
#include <ocs2_mobile_manipulator/ManipulatorModelInfo.h>
#include <ocs2_mobile_manipulator/MobileManipulatorPinocchioMapping.h>

namespace ocs2::mobile_manipulator
{
    struct ElbowDirectionParameters
    {
        scalar_t axisEpsilon = 1e-4;
        scalar_t directionEpsilon = 1e-3;
        scalar_t gateEpsilon = 0.03;
        scalar_t transitionDuration = 2.0;
        bool holdEntryReference = false;
    };

    struct ElbowDirectionGeometry
    {
        Eigen::Vector3d direction = Eigen::Vector3d::Zero();
        scalar_t gate = 0.0;
        scalar_t bendDistance = 0.0;
        Eigen::Matrix<scalar_t, 3, 9> directionJacobian =
            Eigen::Matrix<scalar_t, 3, 9>::Zero();
        Eigen::Matrix<scalar_t, 1, 9> gateJacobian =
            Eigen::Matrix<scalar_t, 1, 9>::Zero();
    };

    ElbowDirectionGeometry computeElbowDirectionGeometry(
        const Eigen::Vector3d& shoulder, const Eigen::Vector3d& elbow,
        const Eigen::Vector3d& wrist, const ElbowDirectionParameters& parameters);

    /** Lock-free per-session entry reference shared by every MPC cost clone. */
    class ElbowDirectionReference
    {
    public:
        struct Snapshot
        {
            scalar_t captureTime = 0.0;
            Eigen::Vector3d leftEntryInBase = Eigen::Vector3d::Zero();
            Eigen::Vector3d rightEntryInBase = Eigen::Vector3d::Zero();
            bool leftValid = false;
            bool rightValid = false;
        };

        void set(scalar_t captureTime, const Eigen::Vector3d& leftEntryInBase,
                 bool leftValid, const Eigen::Vector3d& rightEntryInBase,
                 bool rightValid);
        void clear();
        std::shared_ptr<const Snapshot> get() const;
        Eigen::Vector3d referenceInBase(
            scalar_t time, bool left, const Eigen::Vector3d& naturalInBase,
            const ElbowDirectionParameters& parameters) const;

    private:
        std::shared_ptr<const Snapshot> snapshot_;
    };

    /** Selects the natural elbow branch of each 7-DoF arm. */
    class ElbowDirectionConstraint final : public StateConstraint
    {
    public:
        using vector3_t = Eigen::Matrix<scalar_t, 3, 1>;
        using matrix3_t = Eigen::Matrix<scalar_t, 3, 3>;
        using row_vector_t = Eigen::Matrix<scalar_t, 1, Eigen::Dynamic>;

        ElbowDirectionConstraint(std::array<std::string, 6> frameNames,
                                 ManipulatorModelInfo modelInfo,
                                 vector3_t leftNaturalReferenceInBase,
                                 vector3_t rightNaturalReferenceInBase,
                                 ElbowDirectionParameters parameters,
                                 std::shared_ptr<ElbowDirectionReference> reference,
                                 std::optional<size_t> baseYawStateIndex);

        ElbowDirectionConstraint* clone() const override
        {
            return new ElbowDirectionConstraint(frameNames_, modelInfo_,
                                                leftNaturalReferenceInBase_,
                                                rightNaturalReferenceInBase_, parameters_,
                                                reference_, baseYawStateIndex_);
        }

        size_t getNumConstraints(scalar_t) const override { return 6; }

        vector_t getValue(scalar_t time, const vector_t& state,
                          const PreComputation& preComputation) const override;

        VectorFunctionLinearApproximation getLinearApproximation(
            scalar_t time, const vector_t& state,
            const PreComputation& preComputation) const override;

    private:
        struct DirectionLinearization
        {
            vector3_t value;
            scalar_t gate;
            scalar_t bendDistance;
            matrix_t dfdx;
            row_vector_t gateDfdx;
        };

        matrix3_t baseToWorldRotation(scalar_t yaw) const;
        matrix3_t baseToWorldRotationDerivative(scalar_t yaw) const;
        DirectionLinearization elbowDirection(
            const VectorFunctionLinearApproximation& shoulder,
            const VectorFunctionLinearApproximation& elbow,
            const VectorFunctionLinearApproximation& wrist) const;

        std::array<vector3_t, 6> framePositions(
            const PreComputation& preComputation) const;
        std::array<VectorFunctionLinearApproximation, 6> framePositionLinearizations(
            const vector_t& state, const PreComputation& preComputation) const;

        std::array<std::string, 6> frameNames_;
        ManipulatorModelInfo modelInfo_;
        MobileManipulatorPinocchioMapping mapping_;
        vector3_t leftNaturalReferenceInBase_;
        vector3_t rightNaturalReferenceInBase_;
        ElbowDirectionParameters parameters_;
        std::shared_ptr<ElbowDirectionReference> reference_;
        std::optional<size_t> baseYawStateIndex_;
    };
}
