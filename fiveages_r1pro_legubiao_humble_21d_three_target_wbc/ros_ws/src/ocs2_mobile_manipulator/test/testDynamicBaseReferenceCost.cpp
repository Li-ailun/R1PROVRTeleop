#include <cmath>
#include <gtest/gtest.h>
#include <ocs2_mobile_manipulator/cost/DynamicBaseReferenceCost.h>

using namespace ocs2;
using namespace ocs2::mobile_manipulator;

TEST(DynamicBaseReference, ReleasesDominantAxisThenRecapturesStoppedPose)
{
    DynamicBaseReferenceConfig cfg;
    cfg.stopSettleTime = 0.30;
    DynamicBaseReference ref(cfg);
    ref.initialize(Eigen::Vector3d(1.0, 2.0, 0.4), 0.0);
    ref.updateBodyTargetIntent(Eigen::Vector2d(0.02, 0.0), 0.1);
    ref.updateMeasuredBase(Eigen::Vector3d(1.1, 2.0, 0.4), Eigen::Vector3d(0.1, 0, 0), 0.1);
    auto moving = ref.get();
    EXPECT_EQ(moving.mode, BaseReferenceMode::FORWARD_BACK);
    EXPECT_DOUBLE_EQ(moving.weights.x(), 0.0);
    EXPECT_GT(moving.weights.y(), 0.0);
    EXPECT_NEAR(moving.pose.y(), 2.0, 1e-12);

    ref.updateMeasuredBase(Eigen::Vector3d(1.3, 2.01, 0.41), Eigen::Vector3d::Zero(), 0.7);
    ref.updateMeasuredBase(Eigen::Vector3d(1.3, 2.01, 0.41), Eigen::Vector3d::Zero(), 1.01);
    auto stopped = ref.get();
    EXPECT_EQ(stopped.mode, BaseReferenceMode::STATIONARY);
    EXPECT_TRUE(stopped.pose.isApprox(Eigen::Vector3d(1.3, 2.01, 0.41)));
}

TEST(DynamicBaseReference, DoesNotArbitrateMixedAxisInput)
{
    DynamicBaseReference ref(DynamicBaseReferenceConfig{});
    ref.initialize(Eigen::Vector3d::Zero(), 0.0);
    ref.updateBodyTargetIntent(Eigen::Vector2d(0.02, 0.02), 0.1);
    ref.updateMeasuredBase(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 0.1);
    EXPECT_EQ(ref.get().mode, BaseReferenceMode::STATIONARY);
}

TEST(DynamicBaseReferenceCost, WrapsYawAtPi)
{
    auto ref = std::make_shared<DynamicBaseReference>(DynamicBaseReferenceConfig{});
    ref->initialize(Eigen::Vector3d(0, 0, M_PI - 0.01), 0.0);
    DynamicBaseReferenceCost cost(ref);
    vector_t state = vector_t::Zero(21);
    state(2) = -M_PI + 0.01;
    EXPECT_LT(cost.getValue(0.0, state, TargetTrajectories{}, PreComputation{}), 0.01);
}
