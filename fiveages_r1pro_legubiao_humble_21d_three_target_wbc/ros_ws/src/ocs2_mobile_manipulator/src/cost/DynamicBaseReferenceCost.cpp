#include "ocs2_mobile_manipulator/cost/DynamicBaseReferenceCost.h"

#include <cmath>
#include <stdexcept>

namespace ocs2::mobile_manipulator
{
DynamicBaseReference::DynamicBaseReference(DynamicBaseReferenceConfig config) : config_(std::move(config))
{
    if ((config_.stationaryWeights.array() < 0.0).any() ||
        (config_.forwardBackWeights.array() < 0.0).any() ||
        (config_.leftRightWeights.array() < 0.0).any() || config_.intentWindowSec <= 0.0 ||
        config_.intentEnterThreshold < 0.0 || config_.intentReleaseThreshold < 0.0 ||
        config_.stopLinearVelocity < 0.0 || config_.stopAngularVelocity < 0.0 ||
        config_.stopSettleTime < 0.0)
        throw std::invalid_argument("Invalid dynamic base-reference configuration");
}

void DynamicBaseReference::initialize(const Eigen::Vector3d& pose, scalar_t)
{
    std::lock_guard<std::mutex> lock(mutex_);
    intentSamples_.clear();
    snapshot_ = {pose, config_.stationaryWeights, BaseReferenceMode::STATIONARY, pose.allFinite()};
    stoppedSince_ = -1.0;
    latestIntentTime_ = -1.0;
    publishLocked();
}

void DynamicBaseReference::clear()
{
    std::lock_guard<std::mutex> lock(mutex_);
    snapshot_.active = false;
    intentSamples_.clear();
    stoppedSince_ = -1.0;
    latestIntentTime_ = -1.0;
    publishLocked();
}

void DynamicBaseReference::updateBodyTargetIntent(const Eigen::Vector2d& delta, scalar_t time)
{
    if (!delta.allFinite() || !std::isfinite(time)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    constexpr scalar_t kSingleAxisEpsilon = 1e-12;
    const bool hasX = std::abs(delta.x()) > kSingleAxisEpsilon;
    const bool hasY = std::abs(delta.y()) > kSingleAxisEpsilon;
    // Direction ownership belongs to the validated upstream single-axis gate.
    // Never arbitrate a mixed X/Y frame again inside OCS2.
    if (hasX == hasY) return;
    latestIntentMode_ = hasX ? BaseReferenceMode::FORWARD_BACK : BaseReferenceMode::LEFT_RIGHT;
    latestIntentTime_ = time;
    intentSamples_.push_back({time, delta});
    windowIntentLocked(time);
}

Eigen::Vector2d DynamicBaseReference::windowIntentLocked(scalar_t time)
{
    while (!intentSamples_.empty() && time - intentSamples_.front().time > config_.intentWindowSec)
        intentSamples_.pop_front();
    Eigen::Vector2d total = Eigen::Vector2d::Zero();
    for (const auto& sample : intentSamples_) total += sample.delta.cwiseAbs();
    return total;
}

void DynamicBaseReference::enterModeLocked(BaseReferenceMode mode, const Eigen::Vector3d& pose)
{
    snapshot_.mode = mode;
    if (mode == BaseReferenceMode::STATIONARY)
    {
        snapshot_.pose = pose;
        snapshot_.weights = config_.stationaryWeights;
    }
    else if (mode == BaseReferenceMode::FORWARD_BACK)
    {
        snapshot_.pose.x() = pose.x();
        snapshot_.weights = config_.forwardBackWeights;
    }
    else
    {
        snapshot_.pose.y() = pose.y();
        snapshot_.weights = config_.leftRightWeights;
    }
    stoppedSince_ = -1.0;
    publishLocked();
}

void DynamicBaseReference::publishLocked()
{
    sequence_.fetch_add(1, std::memory_order_acq_rel);
    for (size_t i = 0; i < 3; ++i)
    {
        publishedPose_[i].store(snapshot_.pose(static_cast<Eigen::Index>(i)), std::memory_order_relaxed);
        publishedWeights_[i].store(snapshot_.weights(static_cast<Eigen::Index>(i)), std::memory_order_relaxed);
    }
    publishedMode_.store(static_cast<int>(snapshot_.mode), std::memory_order_relaxed);
    publishedActive_.store(snapshot_.active, std::memory_order_relaxed);
    sequence_.fetch_add(1, std::memory_order_release);
}

void DynamicBaseReference::updateMeasuredBase(const Eigen::Vector3d& pose,
                                               const Eigen::Vector3d& twist, scalar_t time)
{
    if (!pose.allFinite() || !twist.allFinite() || !std::isfinite(time)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!snapshot_.active)
    {
        snapshot_ = {pose, config_.stationaryWeights, BaseReferenceMode::STATIONARY, true};
        publishLocked();
    }

    const Eigen::Vector2d intent = windowIntentLocked(time);
    const bool recentIntent = latestIntentTime_ >= 0.0 &&
                              time - latestIntentTime_ <= config_.intentWindowSec;
    const bool enterX = recentIntent && latestIntentMode_ == BaseReferenceMode::FORWARD_BACK &&
                        intent.x() >= config_.intentEnterThreshold;
    const bool enterY = recentIntent && latestIntentMode_ == BaseReferenceMode::LEFT_RIGHT &&
                        intent.y() >= config_.intentEnterThreshold;
    if (snapshot_.mode == BaseReferenceMode::STATIONARY)
    {
        if (enterX) enterModeLocked(BaseReferenceMode::FORWARD_BACK, pose);
        else if (enterY) enterModeLocked(BaseReferenceMode::LEFT_RIGHT, pose);
        return;
    }

    if (snapshot_.mode == BaseReferenceMode::FORWARD_BACK) snapshot_.pose.x() = pose.x();
    else snapshot_.pose.y() = pose.y();
    publishLocked();
    if (snapshot_.mode == BaseReferenceMode::FORWARD_BACK && enterY)
        return enterModeLocked(BaseReferenceMode::LEFT_RIGHT, pose);
    if (snapshot_.mode == BaseReferenceMode::LEFT_RIGHT && enterX)
        return enterModeLocked(BaseReferenceMode::FORWARD_BACK, pose);

    const bool held = recentIntent && latestIntentMode_ == snapshot_.mode &&
        (snapshot_.mode == BaseReferenceMode::FORWARD_BACK
            ? intent.x() >= config_.intentReleaseThreshold
            : intent.y() >= config_.intentReleaseThreshold);
    const bool stopped = twist.head<2>().norm() <= config_.stopLinearVelocity &&
                         std::abs(twist.z()) <= config_.stopAngularVelocity;
    if (held || !stopped) { stoppedSince_ = -1.0; return; }
    if (stoppedSince_ < 0.0) stoppedSince_ = time;
    if (time - stoppedSince_ >= config_.stopSettleTime)
        enterModeLocked(BaseReferenceMode::STATIONARY, pose);
}

DynamicBaseReferenceSnapshot DynamicBaseReference::get() const
{
    DynamicBaseReferenceSnapshot result;
    uint64_t before = 0;
    uint64_t after = 0;
    do
    {
        before = sequence_.load(std::memory_order_acquire);
        if (before & 1U) continue;
        for (size_t i = 0; i < 3; ++i)
        {
            result.pose(static_cast<Eigen::Index>(i)) = publishedPose_[i].load(std::memory_order_relaxed);
            result.weights(static_cast<Eigen::Index>(i)) = publishedWeights_[i].load(std::memory_order_relaxed);
        }
        result.mode = static_cast<BaseReferenceMode>(publishedMode_.load(std::memory_order_relaxed));
        result.active = publishedActive_.load(std::memory_order_relaxed);
        after = sequence_.load(std::memory_order_acquire);
    } while (before != after || (after & 1U));
    return result;
}

const char* DynamicBaseReference::modeName(BaseReferenceMode mode)
{
    if (mode == BaseReferenceMode::FORWARD_BACK) return "FORWARD_BACK";
    if (mode == BaseReferenceMode::LEFT_RIGHT) return "LEFT_RIGHT";
    return "STATIONARY";
}

DynamicBaseReferenceCost::DynamicBaseReferenceCost(std::shared_ptr<DynamicBaseReference> reference)
    : reference_(std::move(reference))
{
    if (!reference_) throw std::invalid_argument("Dynamic base reference is null");
}

scalar_t DynamicBaseReferenceCost::wrapAngle(scalar_t angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

bool DynamicBaseReferenceCost::isActive(scalar_t) const { return reference_->get().active; }

scalar_t DynamicBaseReferenceCost::getValue(scalar_t, const vector_t& state,
    const TargetTrajectories&, const PreComputation&) const
{
    if (state.size() < 3) throw std::runtime_error("Dynamic base cost requires x/y/yaw state");
    const auto snap = reference_->get();
    Eigen::Vector3d error = state.head<3>() - snap.pose;
    error.z() = wrapAngle(error.z());
    return 0.5 * error.dot(snap.weights.cwiseProduct(error));
}

ScalarFunctionQuadraticApproximation DynamicBaseReferenceCost::getQuadraticApproximation(
    scalar_t, const vector_t& state, const TargetTrajectories&, const PreComputation&) const
{
    if (state.size() < 3) throw std::runtime_error("Dynamic base cost requires x/y/yaw state");
    const auto snap = reference_->get();
    Eigen::Vector3d error = state.head<3>() - snap.pose;
    error.z() = wrapAngle(error.z());
    auto result = ScalarFunctionQuadraticApproximation::Zero(state.size());
    result.f = 0.5 * error.dot(snap.weights.cwiseProduct(error));
    result.dfdx.head<3>() = snap.weights.cwiseProduct(error);
    result.dfdxx.topLeftCorner<3, 3>() = snap.weights.asDiagonal();
    return result;
}
}
