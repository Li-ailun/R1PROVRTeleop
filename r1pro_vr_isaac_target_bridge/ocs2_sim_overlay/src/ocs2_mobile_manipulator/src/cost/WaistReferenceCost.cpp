#include "ocs2_mobile_manipulator/cost/WaistReferenceCost.h"

#include <stdexcept>

namespace ocs2::mobile_manipulator
{
    void WaistReference::set(const Eigen::Vector3d& value)
    {
        sequence.fetch_add(1, std::memory_order_acq_rel);
        for (size_t i = 0; i < 3; ++i)
        {
            q[i].store(value(static_cast<Eigen::Index>(i)), std::memory_order_relaxed);
        }
        active.store(true, std::memory_order_relaxed);
        sequence.fetch_add(1, std::memory_order_release);
    }

    Eigen::Vector3d WaistReference::get() const
    {
        Eigen::Vector3d value;
        uint64_t before = 0;
        uint64_t after = 0;
        do
        {
            before = sequence.load(std::memory_order_acquire);
            if (before & 1U) continue;
            for (size_t i = 0; i < 3; ++i)
            {
                value(static_cast<Eigen::Index>(i)) = q[i].load(std::memory_order_relaxed);
            }
            after = sequence.load(std::memory_order_acquire);
        } while (before != after || (after & 1U));
        return value;
    }

    WaistReferenceCost::WaistReferenceCost(size_t stateOffset, Eigen::Vector3d weights,
                                           std::shared_ptr<WaistReference> reference)
        : stateOffset_(stateOffset), weights_(std::move(weights)), reference_(std::move(reference))
    {
        if (!reference_ || (weights_.array() < 0.0).any())
        {
            throw std::invalid_argument("Invalid waist reference cost configuration");
        }
    }

    bool WaistReferenceCost::isActive(scalar_t) const
    {
        return reference_->active.load(std::memory_order_acquire);
    }

    scalar_t WaistReferenceCost::getValue(scalar_t, const vector_t& state,
                                          const TargetTrajectories&, const PreComputation&) const
    {
        const Eigen::Vector3d error = state.segment<3>(static_cast<Eigen::Index>(stateOffset_)) - reference_->get();
        return 0.5 * error.dot(weights_.cwiseProduct(error));
    }

    ScalarFunctionQuadraticApproximation WaistReferenceCost::getQuadraticApproximation(
        scalar_t, const vector_t& state, const TargetTrajectories&, const PreComputation&) const
    {
        auto approximation = ScalarFunctionQuadraticApproximation::Zero(state.size());
        const Eigen::Vector3d error = state.segment<3>(static_cast<Eigen::Index>(stateOffset_)) - reference_->get();
        approximation.f = 0.5 * error.dot(weights_.cwiseProduct(error));
        approximation.dfdx.segment<3>(static_cast<Eigen::Index>(stateOffset_)) = weights_.cwiseProduct(error);
        approximation.dfdxx.block<3, 3>(static_cast<Eigen::Index>(stateOffset_),
                                        static_cast<Eigen::Index>(stateOffset_)) = weights_.asDiagonal();
        return approximation;
    }
}
