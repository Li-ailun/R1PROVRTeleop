#pragma once

#include <deque>
#include <array>
#include <atomic>
#include <memory>
#include <mutex>

#include <ocs2_core/cost/StateCost.h>

namespace ocs2::mobile_manipulator
{
enum class BaseReferenceMode { STATIONARY, FORWARD_BACK, LEFT_RIGHT };

struct DynamicBaseReferenceConfig
{
    Eigen::Vector3d stationaryWeights{2.0, 8.0, 8.0};
    Eigen::Vector3d forwardBackWeights{0.0, 8.0, 8.0};
    Eigen::Vector3d leftRightWeights{8.0, 0.0, 8.0};
    scalar_t intentWindowSec{0.30};
    scalar_t intentEnterThreshold{0.010};
    scalar_t intentReleaseThreshold{0.004};
    scalar_t stopLinearVelocity{0.025};
    scalar_t stopAngularVelocity{0.035};
    scalar_t stopSettleTime{0.30};
};

struct DynamicBaseReferenceSnapshot
{
    Eigen::Vector3d pose{Eigen::Vector3d::Zero()};
    Eigen::Vector3d weights{Eigen::Vector3d::Zero()};
    BaseReferenceMode mode{BaseReferenceMode::STATIONARY};
    bool active{false};
};

/** Real-only Pink-style base task: release the intended translation axis and retain the others. */
class DynamicBaseReference
{
public:
    explicit DynamicBaseReference(DynamicBaseReferenceConfig config);
    void initialize(const Eigen::Vector3d& measuredPose, scalar_t time);
    void clear();
    void updateBodyTargetIntent(const Eigen::Vector2d& delta, scalar_t time);
    void updateMeasuredBase(const Eigen::Vector3d& measuredPose,
                            const Eigen::Vector3d& measuredTwist, scalar_t time);
    DynamicBaseReferenceSnapshot get() const;
    static const char* modeName(BaseReferenceMode mode);

private:
    struct IntentSample { scalar_t time; Eigen::Vector2d delta; };
    Eigen::Vector2d windowIntentLocked(scalar_t time);
    void enterModeLocked(BaseReferenceMode mode, const Eigen::Vector3d& measuredPose);
    void publishLocked();

    DynamicBaseReferenceConfig config_;
    mutable std::mutex mutex_;
    std::deque<IntentSample> intentSamples_;
    DynamicBaseReferenceSnapshot snapshot_;
    scalar_t stoppedSince_{-1.0};
    BaseReferenceMode latestIntentMode_{BaseReferenceMode::STATIONARY};
    scalar_t latestIntentTime_{-1.0};
    std::atomic<uint64_t> sequence_{0};
    std::array<std::atomic<scalar_t>, 3> publishedPose_{{0.0, 0.0, 0.0}};
    std::array<std::atomic<scalar_t>, 3> publishedWeights_{{0.0, 0.0, 0.0}};
    std::atomic<int> publishedMode_{static_cast<int>(BaseReferenceMode::STATIONARY)};
    std::atomic_bool publishedActive_{false};
};

class DynamicBaseReferenceCost final : public StateCost
{
public:
    explicit DynamicBaseReferenceCost(std::shared_ptr<DynamicBaseReference> reference);
    DynamicBaseReferenceCost* clone() const override { return new DynamicBaseReferenceCost(*this); }
    bool isActive(scalar_t time) const override;
    scalar_t getValue(scalar_t time, const vector_t& state,
                      const TargetTrajectories&, const PreComputation&) const override;
    ScalarFunctionQuadraticApproximation getQuadraticApproximation(
        scalar_t time, const vector_t& state,
        const TargetTrajectories&, const PreComputation&) const override;

private:
    static scalar_t wrapAngle(scalar_t angle);
    std::shared_ptr<DynamicBaseReference> reference_;
};
}
