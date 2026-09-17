#include <gtest/gtest.h>

#include "ocs2_mobile_manipulator/constraint/ElbowDirectionConstraint.h"

namespace ocs2::mobile_manipulator
{
namespace
{
    using vector3_t = Eigen::Vector3d;

    TEST(ElbowDirectionGeometry, StraightArmIsFiniteAndGatedOff)
    {
        ElbowDirectionParameters parameters;
        const auto result = computeElbowDirectionGeometry(
            vector3_t::Zero(), vector3_t(0.5, 0.0, 0.0),
            vector3_t(1.0, 0.0, 0.0), parameters);

        EXPECT_TRUE(result.direction.allFinite());
        EXPECT_TRUE(result.directionJacobian.allFinite());
        EXPECT_TRUE(result.gateJacobian.allFinite());
        EXPECT_NEAR(result.gate, 0.0, 1e-12);
    }

    TEST(ElbowDirectionGeometry, GateApproachesOneForBentArm)
    {
        ElbowDirectionParameters parameters;
        const auto result = computeElbowDirectionGeometry(
            vector3_t::Zero(), vector3_t(0.5, 0.25, 0.0),
            vector3_t(1.0, 0.0, 0.0), parameters);

        EXPECT_GT(result.gate, 0.98);
        EXPECT_NEAR(result.direction.y(), 1.0, 1e-4);
    }

    TEST(ElbowDirectionGeometry, AnalyticJacobianMatchesCentralDifference)
    {
        ElbowDirectionParameters parameters;
        const vector3_t shoulder(0.1, -0.2, 0.3);
        const vector3_t elbow(0.45, 0.16, 0.08);
        const vector3_t wrist(0.82, -0.05, 0.18);
        const auto analytic = computeElbowDirectionGeometry(shoulder, elbow, wrist, parameters);

        Eigen::Matrix<double, 4, 9> numerical;
        constexpr double step = 1e-7;
        Eigen::Matrix<double, 9, 1> points;
        points << shoulder, elbow, wrist;
        for (Eigen::Index column = 0; column < points.size(); ++column)
        {
            auto plus = points;
            auto minus = points;
            plus(column) += step;
            minus(column) -= step;
            const auto plusResult = computeElbowDirectionGeometry(
                plus.segment<3>(0), plus.segment<3>(3), plus.segment<3>(6), parameters);
            const auto minusResult = computeElbowDirectionGeometry(
                minus.segment<3>(0), minus.segment<3>(3), minus.segment<3>(6), parameters);
            numerical.block<3, 1>(0, column) =
                (plusResult.direction - minusResult.direction) / (2.0 * step);
            numerical(3, column) = (plusResult.gate - minusResult.gate) / (2.0 * step);
        }

        EXPECT_LT((analytic.directionJacobian - numerical.topRows<3>()).cwiseAbs().maxCoeff(), 2e-6);
        EXPECT_LT((analytic.gateJacobian - numerical.bottomRows<1>()).cwiseAbs().maxCoeff(), 2e-6);
    }

    TEST(ElbowDirectionReference, StartsAtEntryAndEndsAtNaturalDirection)
    {
        ElbowDirectionParameters parameters;
        parameters.transitionDuration = 2.0;
        ElbowDirectionReference reference;
        reference.set(10.0, vector3_t(0.0, 1.0, 0.0), true,
                      vector3_t(0.0, -1.0, 0.0), true);

        const vector3_t naturalLeft = vector3_t(0.0, 0.3, -1.0).normalized();
        EXPECT_TRUE(reference.referenceInBase(10.0, true, naturalLeft, parameters)
                        .isApprox(vector3_t(0.0, 1.0, 0.0), 1e-12));
        EXPECT_TRUE(reference.referenceInBase(12.0, true, naturalLeft, parameters)
                        .isApprox(naturalLeft, 1e-12));
    }

    TEST(ElbowDirectionReference, HoldEntryModeKeepsCapturedSessionDirection)
    {
        ElbowDirectionParameters parameters;
        parameters.holdEntryReference = true;
        parameters.transitionDuration = 2.0;
        ElbowDirectionReference reference;
        const vector3_t capturedLeft(0.0, 1.0, 0.0);
        const vector3_t capturedRight(0.0, -1.0, 0.0);
        reference.set(10.0, capturedLeft, true, capturedRight, true);

        const vector3_t naturalLeft = vector3_t(0.0, 0.3, -1.0).normalized();
        const vector3_t naturalRight = vector3_t(0.0, -0.3, -1.0).normalized();
        EXPECT_TRUE(reference.referenceInBase(1000.0, true, naturalLeft, parameters)
                        .isApprox(capturedLeft, 1e-12));
        EXPECT_TRUE(reference.referenceInBase(1000.0, false, naturalRight, parameters)
                        .isApprox(capturedRight, 1e-12));
    }
}
}
