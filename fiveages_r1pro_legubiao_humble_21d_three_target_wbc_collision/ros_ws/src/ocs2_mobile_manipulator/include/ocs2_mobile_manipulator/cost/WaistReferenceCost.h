#pragma once

#include <array>
#include <atomic>
#include <memory>

#include <ocs2_core/cost/StateCost.h>

namespace ocs2::mobile_manipulator
{
    /** Lock-free reference shared by the MPC cost clones and the ROS callback. */
    struct WaistReference
    {
        std::atomic<uint64_t> sequence{0};
        std::array<std::atomic<scalar_t>, 3> q{{0.0, 0.0, 0.0}};
        std::atomic_bool active{false};

        void set(const Eigen::Vector3d& value);
        Eigen::Vector3d get() const;
        void clear() { active.store(false, std::memory_order_release); }
    };

    /** Soft state reference for torso_joint1..3; mobile-base states remain untouched. */
    class WaistReferenceCost final : public StateCost
    {
    public:
        WaistReferenceCost(size_t stateOffset, Eigen::Vector3d weights,
                           std::shared_ptr<WaistReference> reference);
        WaistReferenceCost* clone() const override { return new WaistReferenceCost(*this); }

        bool isActive(scalar_t time) const override;
        scalar_t getValue(scalar_t time, const vector_t& state,
                          const TargetTrajectories& targetTrajectories,
                          const PreComputation& preComp) const override;
        ScalarFunctionQuadraticApproximation getQuadraticApproximation(
            scalar_t time, const vector_t& state,
            const TargetTrajectories& targetTrajectories,
            const PreComputation& preComp) const override;

    private:
        size_t stateOffset_;
        Eigen::Vector3d weights_;
        std::shared_ptr<WaistReference> reference_;
    };
}
