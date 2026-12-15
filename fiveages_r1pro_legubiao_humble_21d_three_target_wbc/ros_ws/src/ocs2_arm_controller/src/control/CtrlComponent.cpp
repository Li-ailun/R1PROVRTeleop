//
// Created for OCS2 Arm Controller - CtrlComponent
//

#include "ocs2_arm_controller/control/CtrlComponent.h"
#include "ocs2_arm_controller/Ocs2ArmController.h"
#include <ocs2_mobile_manipulator/cost/DynamicBaseReferenceCost.h>
#include <ocs2_controller_common/rt/ThreadScheduling.h>
#include <ocs2_core/thread_support/ThreadPool.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <arms_controller_common/utils/TrajectoryRecorder.h>
#include <ocs2_core/misc/LinearInterpolation.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_ros_interfaces/common/RosMsgConversions.h>
#include <ocs2_ddp/GaussNewtonDDP_MPC.h>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <exception>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <chrono>
#include <limits>
#include <optional>

namespace ocs2::mobile_manipulator
{
    FrameOverrides loadInfoFrameDefaults(const std::string& task_file)
    {
        boost::property_tree::ptree pt;
        boost::property_tree::read_info(task_file, pt);
        FrameOverrides frames;
        loadData::loadPtreeValue<std::string>(pt, frames.baseFrame, "model_information.baseFrame", false);
        loadData::loadPtreeValue<std::string>(pt, frames.eeFrame, "model_information.eeFrame", false);
        loadData::loadPtreeValue<std::string>(pt, frames.eeFrame1, "model_information.eeFrame1", false);
        return frames;
    }

    rcl_interfaces::msg::SetParametersResult CtrlComponent::on_parameter_change(
        const std::vector<rclcpp::Parameter>& parameters)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        // Apply dir before enabled so a same-batch update uses the new directory.
        std::optional<bool> traj_record_enabled_update;
        for (const auto& param : parameters)
        {
            if (param.get_name() == "hardware_latency")
            {
                hardware_latency_ = param.as_double();
                RCLCPP_INFO(node_->get_logger(), "Updated hardware_latency to: %f", hardware_latency_);
            }
            else if (param.get_name() == "traj_record_dir")
            {
                traj_record_dir_ = param.as_string();
            }
            else if (param.get_name() == "traj_record_enabled")
            {
                traj_record_enabled_update = param.as_bool();
            }
            else if (param.get_name() == "rt_timing_enabled")
            {
                rt_timing_.enabled.store(param.as_bool(), std::memory_order_relaxed);
                RCLCPP_INFO(node_->get_logger(),
                            "rt_timing_enabled=%s. Remote-desktop: HOLD 20s / OCS2 idle 20s / "
                            "drag markers 20s / HOLD. Collect [rt_timing] and Overrun detected.",
                            param.as_bool() ? "true" : "false");
            }
        }
        if (traj_record_enabled_update.has_value())
        {
            arms_controller_common::TrajectoryRecorder::instance()
                .setEnabled(*traj_record_enabled_update, traj_record_dir_);
            RCLCPP_INFO(node_->get_logger(), "traj_record_enabled=%d, dir=%s",
                        *traj_record_enabled_update, traj_record_dir_.c_str());
        }

        return result;
    }


    void CtrlComponent::setupInterface(const std::string& task_file,
                                       const std::string& lib_folder,
                                       const std::string& urdf_file,
                                       const FrameOverrides& frame_overrides)
    {
        // Create Mobile Manipulator interface (frame overrides applied in-memory)
        interface_ = std::make_shared<MobileManipulatorInterface>(
            task_file, lib_folder, urdf_file, frame_overrides);
        task_file_ = task_file;
        urdf_file_ = urdf_file;
        // Setup publishers
        setupPublisher();
    }

    void CtrlComponent::setupPublisher()
    {
        // Initialize MPC observation publisher
        mpc_observation_publisher_ = node_->create_publisher<ocs2_msgs::msg::MpcObservation>(
            robot_name_ + "_mpc_observation", 1);

        // Initialize FSM command publisher (for stopping all controllers)
        fsm_command_publisher_ = node_->create_publisher<std_msgs::msg::Int32>("/fsm_command", 10);
    }

    void CtrlComponent::setupMobileBaseIo()
    {
        base_command_publisher_ =
            node_->create_publisher<geometry_msgs::msg::Twist>(base_cmd_vel_topic_, 10);
        base_odom_subscription_ = node_->create_subscription<nav_msgs::msg::Odometry>(
            base_odom_topic_, rclcpp::QoS(10),
            std::bind(&CtrlComponent::baseOdomCallback, this, std::placeholders::_1));
        if (interface_->getDynamicBaseReference())
        {
            body_target_intent_subscription_ = node_->create_subscription<geometry_msgs::msg::Pose>(
                "/body_target", rclcpp::QoS(10),
                std::bind(&CtrlComponent::bodyTargetIntentCallback, this, std::placeholders::_1));
        }

        RCLCPP_INFO(node_->get_logger(),
                    "Mobile base I/O enabled: stateDim=%zu inputDim=%zu armDim=%zu, odom='%s', cmd='%s'",
                    interface_->getManipulatorModelInfo().stateDim,
                    interface_->getManipulatorModelInfo().inputDim,
                    interface_->getManipulatorModelInfo().armDim,
                    base_odom_topic_.c_str(), base_cmd_vel_topic_.c_str());
    }

    void CtrlComponent::handleWaistReference(
        const std_msgs::msg::Float64MultiArray::SharedPtr& msg)
    {
        if (!msg || msg->data.size() != 3)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "Waist reference rejected: expected [x, z, phi] (3 values)");
            return;
        }
        const Eigen::Vector3d requested(msg->data[0], msg->data[1], msg->data[2]);
        if (!requested.allFinite())
        {
            RCLCPP_WARN(node_->get_logger(), "Waist reference rejected: non-finite value");
            return;
        }

        Eigen::Vector3d current;
        for (size_t i = 0; i < 3; ++i)
        {
            current(static_cast<Eigen::Index>(i)) =
                measured_waist_q_[i].load(std::memory_order_relaxed);
        }
        Eigen::Vector3d current_pose;
        if (!waist_planner_.calculateThreeJointEndpointXzPhi(current, current_pose))
        {
            RCLCPP_ERROR(node_->get_logger(), "FiveAges waist FK failed");
            return;
        }

        // Run the original FiveAges planner to completion off the real-time
        // thread. Its per-step IK intentionally rejects branch jumps >0.05 rad,
        // so the endpoint must be reached through the original interpolation.
        constexpr double kPlannerPeriod = 0.01;
        constexpr double kPlannerDuration = 1.0;
        if (!waist_planner_.initTargetLiftingLength(
                current, requested - current_pose, kPlannerDuration, kPlannerPeriod))
        {
            RCLCPP_WARN(node_->get_logger(), "FiveAges waist planner rejected target");
            return;
        }
        std::vector<double> planned;
        constexpr size_t kMaxPlannerSteps = 200;
        size_t step = 0;
        do
        {
            if (!waist_planner_.calNextPoint(planned) || planned.size() != 3)
            {
                RCLCPP_WARN(node_->get_logger(),
                            "FiveAges waist planner produced no point at step %zu", step);
                return;
            }
            ++step;
        } while (!waist_planner_.isMotionOver() && step < kMaxPlannerSteps);
        if (!waist_planner_.isMotionOver())
        {
            RCLCPP_WARN(node_->get_logger(), "FiveAges waist planner did not finish");
            return;
        }
        const Eigen::Vector3d q_ref(planned[0], planned[1], planned[2]);
        interface_->setWaistReference(q_ref);
        const auto accepted = waist_planner_.getPlannedTargetPose();
        RCLCPP_INFO(node_->get_logger(),
                    "Waist ref x/z/phi requested=[%.3f %.3f %.3f], accepted=[%.3f %.3f %.3f], q=[%.3f %.3f %.3f]",
                    requested.x(), requested.y(), requested.z(), accepted.x(), accepted.y(), accepted.z(),
                    q_ref.x(), q_ref.y(), q_ref.z());
    }

    void CtrlComponent::baseOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        const auto& p = msg->pose.pose.position;
        const auto& q = msg->pose.pose.orientation;
        const double q_norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
        if (!std::isfinite(q_norm_sq) || q_norm_sq < 1e-12)
        {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                 "Ignoring mobile-base odometry with an invalid quaternion");
            return;
        }
        const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        const double yaw = std::atan2(siny_cosp, cosy_cosp);
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(yaw))
        {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                 "Ignoring non-finite mobile-base odometry");
            return;
        }

        // Sequence lock: the RT reader observes one coherent x/y/yaw sample without a mutex.
        base_odom_sequence_.fetch_add(1, std::memory_order_acq_rel);  // odd: write in progress
        base_x_.store(p.x, std::memory_order_relaxed);
        base_y_.store(p.y, std::memory_order_relaxed);
        base_yaw_.store(yaw, std::memory_order_relaxed);
        base_odom_arrival_ns_.store(node_->now().nanoseconds(), std::memory_order_relaxed);
        base_odom_received_.store(true, std::memory_order_relaxed);
        base_odom_sequence_.fetch_add(1, std::memory_order_release);  // even: sample complete

        if (auto reference = interface_->getDynamicBaseReference())
        {
            const Eigen::Vector3d pose(p.x, p.y, yaw);
            const Eigen::Vector3d twist(msg->twist.twist.linear.x,
                                        msg->twist.twist.linear.y,
                                        msg->twist.twist.angular.z);
            const auto before = reference->get().mode;
            reference->updateMeasuredBase(pose, twist, node_->now().seconds());
            const auto after = reference->get();
            if (after.mode != before)
            {
                RCLCPP_INFO(node_->get_logger(),
                    "Dynamic base reference mode=%s ref=[%.3f %.3f %.3f] weights=[%.2f %.2f %.2f]",
                    DynamicBaseReference::modeName(after.mode), after.pose.x(), after.pose.y(),
                    after.pose.z(), after.weights.x(), after.weights.y(), after.weights.z());
            }
        }
    }

    void CtrlComponent::bodyTargetIntentCallback(const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        auto reference = interface_->getDynamicBaseReference();
        if (!reference || !msg || !std::isfinite(msg->position.x) || !std::isfinite(msg->position.y)) return;
        const Eigen::Vector2d current(msg->position.x, msg->position.y);
        if (body_target_previous_valid_)
            reference->updateBodyTargetIntent(current - body_target_previous_xy_, node_->now().seconds());
        body_target_previous_xy_ = current;
        body_target_previous_valid_ = true;
    }

    bool CtrlComponent::baseFeedbackReady(const rclcpp::Time& /*time*/) const
    {
        if (base_state_dim_ == 0)
        {
            return true;
        }
        if (!base_odom_received_.load(std::memory_order_acquire))
        {
            return false;
        }
        const int64_t arrival_ns = base_odom_arrival_ns_.load(std::memory_order_acquire);
        // The controller update timestamp is captured before subscription callbacks can run.
        // Comparing that earlier cycle timestamp with a callback arrival timestamp can produce
        // a small negative age and falsely trip HOLD while fresh odometry is streaming. Sample
        // the same node clock at the instant freshness is checked instead.
        const int64_t check_ns = node_->now().nanoseconds();
        const double age = static_cast<double>(check_ns - arrival_ns) * 1e-9;
        return std::isfinite(age) && age >= 0.0 && age <= base_odom_timeout_sec_;
    }

    void CtrlComponent::publishBaseCommand(const vector_t& input) const
    {
        if (!base_command_publisher_ || base_input_dim_ == 0)
        {
            return;
        }

        geometry_msgs::msg::Twist command;
        if (input.size() < static_cast<Eigen::Index>(base_input_dim_))
        {
            base_command_publisher_->publish(command);
            return;
        }

        const double vx = input(0);
        const double vy = input(1);
        const double omega = input(2);
        if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(omega))
        {
            RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                  "Non-finite OCS2 base command rejected; publishing zero Twist");
            base_command_publisher_->publish(command);
            return;
        }

        // Relay the optimized input unchanged.  Base velocity bounds are part
        // of the OCS2 problem; applying another clamp here would make the
        // simulated plant differ from the model used by the solver.
        command.linear.x = vx;
        command.linear.y = vy;
        command.angular.z = omega;
        base_command_publisher_->publish(command);
    }

    void CtrlComponent::publishZeroBaseCommand() const
    {
        if (base_command_publisher_)
        {
            base_command_publisher_->publish(geometry_msgs::msg::Twist{});
        }
    }

    void CtrlComponent::updateObservation(const rclcpp::Time& time)
    {
        if (!mpc_mrt_interface_)
        {
            return;
        }
        // Mobile state is [world x, world y, yaw]; arm state follows at base_state_dim_.
        observation_.time = time.seconds();
        if (base_state_dim_ > 0)
        {
            uint64_t seq_before = 0;
            uint64_t seq_after = 0;
            double x = 0.0;
            double y = 0.0;
            double yaw = 0.0;
            do
            {
                seq_before = base_odom_sequence_.load(std::memory_order_acquire);
                if ((seq_before & 1U) != 0U)
                {
                    continue;
                }
                x = base_x_.load(std::memory_order_relaxed);
                y = base_y_.load(std::memory_order_relaxed);
                yaw = base_yaw_.load(std::memory_order_relaxed);
                seq_after = base_odom_sequence_.load(std::memory_order_acquire);
            } while (seq_before != seq_after || (seq_after & 1U) != 0U);
            observation_.state(0) = x;
            observation_.state(1) = y;
            observation_.state(2) = yaw;
        }
        for (size_t i = 0; i < joint_names_.size(); ++i)
        {
            double value = ctrl_interfaces_.joint_position_state_interface_[i].get().get_value();
            observation_.state[static_cast<Eigen::Index>(base_state_dim_ + i)] = value;
            if (i < 3)
            {
                measured_waist_q_[i].store(value, std::memory_order_relaxed);
            }
        }
        observation_.input = vector_t::Zero(interface_->getManipulatorModelInfo().inputDim);

        // 更新PoseBasedReferenceManager的当前观测
        if (pose_reference_manager_)
        {
            pose_reference_manager_->setCurrentObservation(observation_);
        }

        if (visualizer_)
        {
            ocs2::controller_common::Ocs2PinocchioVisualizer::EndEffectorPoses poses;
            {
                auto fk_scope = rt_timing_.scope(&rt_timing_.ee_fk_us);
                poses = visualizer_->computeEndEffectorPoses(observation_.state);
            }
            auto pub_scope = rt_timing_.scope(&rt_timing_.ee_pub_us);
            visualizer_->publishEndEffectorPoses(time, poses);
        }

    }

    void CtrlComponent::evaluatePolicy(const rclcpp::Time& time)
    {
        auto eval_scope = rt_timing_.scope(&rt_timing_.eval_us);
        if (!mpc_mrt_interface_)
        {
            RCLCPP_WARN(node_->get_logger(), "MPC MRT interface not available");
            return;
        }
        {
            auto upd_scope = rt_timing_.scope(&rt_timing_.eval_upd_us);
            if (mpc_mrt_interface_->updatePolicy())
            {
                policy_active_ = true;
            }
        }
        bool trigger_cached_state = (time - last_execute_time_).seconds() < hardware_latency_;
        if (trigger_cached_state && cached_ob_state_)
        {
            // Keep measured base odometry authoritative; compensate only arm actuator latency.
            observation_.state.tail(static_cast<Eigen::Index>(joint_names_.size())) =
                cached_last_action_.tail(static_cast<Eigen::Index>(joint_names_.size()));
        }

        mpc_mrt_interface_->setCurrentObservation(observation_);
        {
            auto pub_scope = rt_timing_.scope(&rt_timing_.eval_obs_pub_us);
            if (shouldPublishDds(time))
            {
                mpc_observation_publisher_->publish(ros_msg_conversions::createObservationMsg(observation_));
            }
        }

        if (!policy_active_)
        {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                 "Policy not ready (no active MRT policy yet), holding");
            holdLastSentPositions();
            return;
        }

        size_t planned_mode = 0;
        vector_t future_state;
        vector_t future_input;
        {
            auto mrt_scope = rt_timing_.scope(&rt_timing_.eval_mrt_us);
            mpc_mrt_interface_->evaluatePolicy(time.seconds(), observation_.state, optimized_state_, optimized_input_,
                                               planned_mode);
            const auto& policy = mpc_mrt_interface_->getPolicy();
            const double future_time = observation_.time + future_time_offset_ / ctrl_interfaces_.frequency_;
            future_state = LinearInterpolation::interpolate(
                future_time, policy.timeTrajectory_, policy.stateTrajectory_);
            future_input = LinearInterpolation::interpolate(
                future_time, policy.timeTrajectory_, policy.inputTrajectory_);

            // DDP carries the same one-sided safety objective. Clamp the sampled
            // command as a final numerical guard, so interpolation cannot send
            // torso_joint2 into the verified backward-bending region.
            if (torso_joint2_safety_enabled_ && joint_names_.size() >= 2)
            {
                const Eigen::Index q2StateIndex =
                    static_cast<Eigen::Index>(base_state_dim_ + 1);
                if (q2StateIndex < future_state.size())
                {
                    const bool atUpperBound =
                        future_state(q2StateIndex) >= torso_joint2_safety_upper_bound_;
                    future_state(q2StateIndex) = std::min(
                        future_state(q2StateIndex), torso_joint2_safety_upper_bound_);

                    const Eigen::Index q2InputIndex =
                        static_cast<Eigen::Index>(base_input_dim_ + 1);
                    if (atUpperBound && q2InputIndex < future_input.size())
                    {
                        future_input(q2InputIndex) = std::min(future_input(q2InputIndex), 0.0);
                    }
                }
            }
            if (torso_joint3_safety_enabled_ && joint_names_.size() >= 3)
            {
                const Eigen::Index q3StateIndex =
                    static_cast<Eigen::Index>(base_state_dim_ + 2);
                if (q3StateIndex < future_state.size())
                {
                    const bool atUpperBound =
                        future_state(q3StateIndex) >= torso_joint3_safety_upper_bound_;
                    future_state(q3StateIndex) = std::min(
                        future_state(q3StateIndex), torso_joint3_safety_upper_bound_);

                    const Eigen::Index q3InputIndex =
                        static_cast<Eigen::Index>(base_input_dim_ + 2);
                    if (atUpperBound && q3InputIndex < future_input.size())
                    {
                        future_input(q3InputIndex) = std::min(future_input(q3InputIndex), 0.0);
                    }
                }
            }
            pending_viz_has_pred_ = true;
            pending_viz_pred_time_ = future_time;
            pending_viz_pred_state_ = future_state;
        }

        auto cmd_scope = rt_timing_.scope(&rt_timing_.eval_cmd_us);
        if (ctrl_interfaces_.control_mode_ == ControlMode::POSITION)
        {
            for (size_t i = 0;
                 i < joint_names_.size() && base_state_dim_ + i < static_cast<size_t>(future_state.size()); ++i)
            {
                ctrl_interfaces_.setJointPositionCommand(
                    i, future_state(static_cast<Eigen::Index>(base_state_dim_ + i)));
            }
            publishBaseCommand(future_input);
            cached_last_action_ = future_state;
            last_execute_time_ = time;
        }
        else if (ctrl_interfaces_.control_mode_ == ControlMode::MIX)
        {
            vector_t static_torques = calculateStaticTorques();
            for (size_t i = 0; i < joint_names_.size() && i < static_cast<size_t>(static_torques.size()); ++i)
            {
                ctrl_interfaces_.joint_force_command_interface_[i].get().set_value(static_torques(i));
            }
            for (size_t i = 0;
                 i < joint_names_.size() && base_state_dim_ + i < static_cast<size_t>(future_state.size()); ++i)
            {
                ctrl_interfaces_.setJointPositionCommand(
                    i, future_state(static_cast<Eigen::Index>(base_state_dim_ + i)));
            }
            for (size_t i = 0;
                 i < joint_names_.size() && base_input_dim_ + i < static_cast<size_t>(future_input.size()); ++i)
            {
                ctrl_interfaces_.joint_velocity_command_interface_[i].get().set_value(
                    future_input(static_cast<Eigen::Index>(base_input_dim_ + i)));
            }
            publishBaseCommand(future_input);
            cached_last_action_ = future_state;
            last_execute_time_ = time;
        }
        else
        {
            RCLCPP_ERROR(node_->get_logger(), "Unknown control output mode");
        }
    }

    vector_t CtrlComponent::computeBodyPose(const vector_t& state) const
    {
        auto pinocchioInterface = interface_->getPinocchioInterface();
        const auto& model = pinocchioInterface.getModel();
        auto& data = pinocchioInterface.getData();
        MobileManipulatorPinocchioMapping mapping(interface_->getManipulatorModelInfo());
        const vector_t q = mapping.getPinocchioJointPosition(state);
        pinocchio::forwardKinematics(model, data, q);
        pinocchio::updateFramePlacements(model, data);
        const auto frameId = model.getFrameId("torso_link4");
        if (frameId >= model.frames.size())
        {
            throw std::runtime_error("BODY_TRACKING frame torso_link4 is missing from Pinocchio model");
        }
        const auto& placement = data.oMf[frameId];
        const Eigen::Quaterniond quat(placement.rotation());
        vector_t pose(7);
        pose << placement.translation(), quat.x(), quat.y(), quat.z(), quat.w();
        return pose;
    }

    void CtrlComponent::resetMpc()
    {
        // Update observation time to current time
        observation_.time = node_->now().seconds();

        if (base_state_dim_ == 0)
        {
            // The fixed-base hardware bridge owns external HOLD/reset targets.
            // updateObservation() ran this cycle. Seed the internal hold while
            // waiting for a new policy from those same measured joint positions.
            for (size_t i = 0; i < joint_names_.size(); ++i)
            {
                ctrl_interfaces_.setJointPositionCommand(i, observation_.state[static_cast<Eigen::Index>(i)]);
            }
            cached_last_action_ = observation_.state;
        }
        else
        {
            // Preserve the mobile controller's last-command handover.
            for (size_t i = 0; i < joint_names_.size() && i < ctrl_interfaces_.last_sent_joint_positions_.size(); ++i)
            {
                observation_.state[static_cast<Eigen::Index>(base_state_dim_ + i)] =
                    ctrl_interfaces_.last_sent_joint_positions_[i];
            }
        }

        // Freeze the posture reference at the actual HOLD pose for this OCS2
        // session. The MPC worker is stopped here, so all shared cost clones
        // observe the new snapshot before the first solve starts.
        interface_->setPostureNominalState(observation_.state);
        interface_->captureElbowDirectionReference(observation_.state, observation_.time);
        if (auto reference = interface_->getDynamicBaseReference(); reference && base_state_dim_ == 3)
        {
            reference->initialize(observation_.state.head<3>(), observation_.time);
            body_target_previous_valid_ = false;
        }
        RCLCPP_INFO(node_->get_logger(),
                    "Captured current %zuD state as this OCS2 session's posture nominal and elbow entry reference%s",
                    interface_->getManipulatorModelInfo().stateDim,
                    interface_->getDynamicBaseReference() ? ", plus dynamic base hold point" : "");

        TargetTrajectories target_trajectories;

        if (dual_arm_mode_)
        {
            const auto poses = visualizer_->computeEndEffectorPoses(observation_.state);
            vector_t left_initial_ee_state = poses.left;
            vector_t right_initial_ee_state = poses.right;
            vector_t body_initial_state = computeBodyPose(observation_.state);

            // Output initial target trajectory information
            RCLCPP_INFO(node_->get_logger(),
                        "Initial Target Trajectory - Time: %.3f", observation_.time);
            RCLCPP_INFO(node_->get_logger(),
                        "Left EE State: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f]",
                        left_initial_ee_state(0), left_initial_ee_state(1), left_initial_ee_state(2),
                        // Position x, y, z
                        left_initial_ee_state(3), left_initial_ee_state(4), left_initial_ee_state(5),
                        left_initial_ee_state(6)); // Quaternion w, x, y, z
            RCLCPP_INFO(node_->get_logger(),
                        "Right EE State: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f]",
                        right_initial_ee_state(0), right_initial_ee_state(1), right_initial_ee_state(2),
                        // Position x, y, z
                        right_initial_ee_state(3), right_initial_ee_state(4), right_initial_ee_state(5),
                        right_initial_ee_state(6)); // Quaternion x, y, z, w
            RCLCPP_INFO(node_->get_logger(),
                        "Body EE State (torso_link4): [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f]",
                        body_initial_state(0), body_initial_state(1), body_initial_state(2),
                        // Position x, y, z
                        body_initial_state(3), body_initial_state(4), body_initial_state(5),
                        body_initial_state(6)); // Quaternion x, y, z, w

            // 将当前末端执行器pose设置到PoseBasedReferenceManager缓存
            if (pose_reference_manager_)
            {
                pose_reference_manager_->setCurrentObservation(observation_);
                pose_reference_manager_->setCurrentEndEffectorPoses(left_initial_ee_state, right_initial_ee_state,
                                                                    false);
                pose_reference_manager_->setBodyPoseReference(body_initial_state);
                // Explicit enter publish: markers subscribe to *_current_target.
                pose_reference_manager_->publishCurrentTargetsFromCache();
            }

            vector_t dual_arm_target =
                ocs2::controller_common::PoseBasedReferenceManager::assembleWheelHumanoidTargetState(
                    left_initial_ee_state, right_initial_ee_state, body_initial_state);

            RCLCPP_INFO(node_->get_logger(),
                        "BODY_TRACKING active: frame=torso_link4, reference=left7+right7+body7");

            target_trajectories = TargetTrajectories({observation_.time},
                                                     {dual_arm_target},
                                                     {observation_.input});
        }
        else
        {
            // Single arm mode: maintain original logic
            // Calculate initial end effector position and orientation
            vector_t initial_ee_state = visualizer_->computeEndEffectorPose(observation_.state);

            // Output initial target trajectory information
            RCLCPP_INFO(node_->get_logger(),
                        "Initial Target Trajectory - Time: %.3f, EE State: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f]",
                        observation_.time,
                        initial_ee_state(0), initial_ee_state(1), initial_ee_state(2), // Position x, y, z
                        initial_ee_state(3), initial_ee_state(4), initial_ee_state(5),
                        initial_ee_state(6)); // Quaternion w, x, y, z

            // 将当前末端执行器pose设置到PoseBasedReferenceManager缓存（单臂模式，右臂使用零向量）
            if (pose_reference_manager_)
            {
                pose_reference_manager_->setCurrentObservation(observation_);
                vector_t zero_pose = vector_t::Zero(7);
                pose_reference_manager_->setCurrentEndEffectorPoses(initial_ee_state, zero_pose, false);
                pose_reference_manager_->publishCurrentTargetsFromCache();
            }

            // Initialize TargetTrajectories - use end effector position and orientation
            target_trajectories = TargetTrajectories({observation_.time},
                                                     {initial_ee_state},
                                                     {observation_.input});
        }

        // Set initial observation and target trajectory (non-blocking).
        // Waiting for initialPolicyReceived() must happen on the MPC worker thread —
        // blocking here runs inside controller_manager::update and causes overruns.
        mpc_mrt_interface_->reset();
        policy_active_ = false;
        collision_active_.store(false, std::memory_order_release);
        mpc_mrt_interface_->setCurrentObservation(observation_);
        mpc_mrt_interface_->resetMpcNode(target_trajectories);
        RCLCPP_INFO(node_->get_logger(),
                    "MPC reset complete; waiting for initial policy on MPC thread");
    }

    bool CtrlComponent::initialPolicyReceived() const
    {
        return mpc_mrt_interface_ && mpc_mrt_interface_->initialPolicyReceived();
    }

    void CtrlComponent::holdLastSentPositions() const
    {
        for (size_t i = 0; i < joint_names_.size() && i < ctrl_interfaces_.last_sent_joint_positions_.size(); ++i)
        {
            ctrl_interfaces_.setJointPositionCommand(i, ctrl_interfaces_.last_sent_joint_positions_[i]);
        }
        publishZeroBaseCommand();
    }

    void CtrlComponent::publishCachedCurrentTargets() const
    {
        if (pose_reference_manager_)
        {
            pose_reference_manager_->publishCurrentTargetsFromCache();
        }
    }

    void CtrlComponent::setMpcPeriodSec(double period_sec)
    {
        if (period_sec <= 0.0)
        {
            return;
        }
        mpc_period_us_.store(static_cast<int64_t>(period_sec * 1e6 + 0.5), std::memory_order_relaxed);
    }

    void CtrlComponent::advanceMpc()
    {
        const auto t0 = std::chrono::steady_clock::now();
        mpc_mrt_interface_->advanceMpc();
        const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::steady_clock::now() - t0)
                            .count();
        const auto period_us = mpc_period_us_.load(std::memory_order_relaxed);
        if (period_us > 0 && us > period_us)
        {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                 "MPC solve %ld us exceeds period %ld us (%.1f Hz); tracking will lag",
                                 static_cast<long>(us), static_cast<long>(period_us),
                                 1e6 / static_cast<double>(period_us));
        }
    }

    void CtrlComponent::startVisualizationThread(int thread_sleep_ms, double visualization_period_sec)
    {
        if (visualization_running_.load())
        {
            return;
        }
        visualization_thread_sleep_ms_ = std::max(1, thread_sleep_ms);
        visualization_period_sec_ = std::max(0.001, visualization_period_sec);
        if (visualizer_)
        {
            visualizer_->setPosePublishPeriod(visualization_period_sec_);
        }
        visualization_running_ = true;
        // Do not set visualization_update_requested_ here — caller must call
        // requestVisualizationUpdate() after observation_ is ready (e.g. post-resetMpc),
        // otherwise the first snapshot can be empty/stale.
        visualization_thread_ = std::thread(&CtrlComponent::visualizationThreadLoop, this);
    }

    void CtrlComponent::stopVisualizationThread()
    {
        if (!visualization_running_.exchange(false) && !visualization_thread_.joinable())
        {
            return;
        }
        if (visualization_thread_.joinable())
        {
            visualization_thread_.join();
        }
        collision_active_.store(false, std::memory_order_release);
    }

    void CtrlComponent::requestVisualizationUpdate()
    {
        auto snap = std::make_shared<VisualizationSnapshot>();
        snap->observation = observation_;
        snap->collision_state = buildCollisionState();
        snap->has_pred = pending_viz_has_pred_;
        snap->pred_time = pending_viz_pred_time_;
        snap->pred_state = std::move(pending_viz_pred_state_);
        pending_viz_has_pred_ = false;
        pending_viz_pred_time_ = 0.0;
        {
            auto traj_scope = rt_timing_.scope(&rt_timing_.eval_traj_us);
            if (policy_active_ && mpc_mrt_interface_)
            {
                snap->stateTrajectory = mpc_mrt_interface_->getVisualizationStateTrajectory();
                snap->has_policy_traj = snap->stateTrajectory && !snap->stateTrajectory->empty();
            }
        }
        std::atomic_store_explicit(&visualization_snapshot_, std::move(snap), std::memory_order_release);
        visualization_update_requested_ = true;
    }

    void CtrlComponent::maybeRequestVisualizationUpdate(const rclcpp::Time& time)
    {
        if (!visualization_running_)
        {
            return;
        }
        if (last_visualization_request_time_.nanoseconds() != 0 &&
            (time - last_visualization_request_time_).seconds() < visualization_period_sec_)
        {
            return;
        }
        requestVisualizationUpdate();
        last_visualization_request_time_ = time;
    }

    void CtrlComponent::visualizationThreadLoop()
    {
        applyWorkerThreadScheduling("viz");
        RCLCPP_DEBUG(node_->get_logger(),
                     "Visualization thread started (sleep=%d ms, MPC-rate)",
                     visualization_thread_sleep_ms_);
        while (visualization_running_.load())
        {
            if (visualization_update_requested_.load())
            {
                auto snap = std::atomic_load_explicit(&visualization_snapshot_, std::memory_order_acquire);
                if (snap)
                {
                    runVisualizationOnce(*snap);
                }
                visualization_update_requested_ = false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(visualization_thread_sleep_ms_));
        }
        RCLCPP_DEBUG(node_->get_logger(), "Visualization thread stopped");
    }

    void CtrlComponent::runVisualizationOnce(const VisualizationSnapshot& snap)
    {
        const auto& obs = snap.observation;
        if (!visualizer_ || obs.state.size() == 0)
        {
            return;
        }

        // One FCL per viz tick on command-overlay q: updates markers + collision_active_ for RT.
        const vector_t& collision_q =
            snap.collision_state.size() > 0 ? snap.collision_state : obs.state;
        bool active = false;
        if (visualizer_->publishSelfCollisionVisualization(collision_q))
        {
            const scalar_t thr = interface_->getSelfCollisionMinimumDistance();
            active = visualizer_->getLastMinDistance() <= thr;
        }
        collision_active_.store(active, std::memory_order_release);

        if (snap.has_policy_traj && snap.stateTrajectory && !snap.stateTrajectory->empty())
        {
            visualizer_->updateEndEffectorTrajectoryFromStates(*snap.stateTrajectory);
            visualizer_->publishEndEffectorTrajectory(node_->now());
        }

        auto& rec = arms_controller_common::TrajectoryRecorder::instance();
        if (rec.enabled())
        {
            const double t = obs.time;
            const vector_t lp = visualizer_->computeEndEffectorPose(obs.state);
            arms_controller_common::TrajSample ls;
            ls.stamp_sec = t;
            ls.position = {lp(0), lp(1), lp(2)};
            ls.quat_xyzw = {lp(3), lp(4), lp(5), lp(6)};
            rec.appendReal("left", ls);
            if (dual_arm_mode_)
            {
                const vector_t rp = visualizer_->computeRightEndEffectorPose(obs.state);
                arms_controller_common::TrajSample rs;
                rs.stamp_sec = t;
                rs.position = {rp(0), rp(1), rp(2)};
                rs.quat_xyzw = {rp(3), rp(4), rp(5), rp(6)};
                rec.appendReal("right", rs);
            }

            if (snap.has_pred && snap.pred_state.size() > 0)
            {
                arms_controller_common::TrajSample lps;
                lps.stamp_sec = snap.pred_time;
                const vector_t lpe = visualizer_->computeEndEffectorPose(snap.pred_state);
                lps.position = {lpe(0), lpe(1), lpe(2)};
                lps.quat_xyzw = {lpe(3), lpe(4), lpe(5), lpe(6)};
                rec.appendPred("left", lps);
                if (dual_arm_mode_)
                {
                    arms_controller_common::TrajSample rps;
                    rps.stamp_sec = snap.pred_time;
                    const vector_t rpe = visualizer_->computeRightEndEffectorPose(snap.pred_state);
                    rps.position = {rpe(0), rpe(1), rpe(2)};
                    rps.quat_xyzw = {rpe(3), rpe(4), rpe(5), rpe(6)};
                    rec.appendPred("right", rps);
                }
            }
        }
    }

    void CtrlComponent::clearTrajectoryVisualization()
    {
        visualizer_->clearTrajectoryHistory();
        pose_reference_manager_->resetTargetStateCache();
    }

    std::string CtrlComponent::resolvePlanningUrdfPath() const
    {
        if (planning_urdf_variant_ != "xacro" || planning_urdf_path_.empty())
        {
            throw std::runtime_error(
                "OCS2 planning URDF must come from xacro (planning_urdf_variant:=xacro, "
                "planning_urdf_path set by robot_common_launch). Static urdf/ lookup was removed.");
        }
        if (!std::filesystem::exists(planning_urdf_path_))
        {
            throw std::runtime_error(
                "planning_urdf_path does not exist: " + planning_urdf_path_);
        }
        RCLCPP_INFO(node_->get_logger(),
                    "Using xacro-generated planning URDF: %s",
                    planning_urdf_path_.c_str());
        return planning_urdf_path_;
    }

    vector_t CtrlComponent::calculateStaticTorques() const
    {
        const auto& pinocchio_model = interface_->getPinocchioInterface().getModel();
        if (!rnea_data_)
        {
            rnea_data_.emplace(pinocchio_model);
        }
        Eigen::VectorXd q = observation_.state;
        const vector_t tau = pinocchio::rnea(pinocchio_model, *rnea_data_, q,
                                             Eigen::VectorXd::Zero(pinocchio_model.nv),
                                             Eigen::VectorXd::Zero(pinocchio_model.nv));
        if (tau.size() < static_cast<Eigen::Index>(joint_names_.size()))
        {
            throw std::runtime_error("Pinocchio torque vector is smaller than the controlled joint set");
        }
        return tau.tail(static_cast<Eigen::Index>(joint_names_.size()));
    }

    bool CtrlComponent::shouldPublishDds(const rclcpp::Time& time)
    {
        if (dds_publish_period_sec_ <= 0.0)
        {
            return true;
        }
        if (last_dds_publish_time_.nanoseconds() != 0 &&
            (time - last_dds_publish_time_).seconds() < dds_publish_period_sec_)
        {
            return false;
        }
        last_dds_publish_time_ = time;
        return true;
    }

    void CtrlComponent::applyWorkerThreadScheduling(const char* thread_name) const
    {
        const bool is_mpc = thread_name != nullptr && std::string(thread_name) == "MPC";
        if (is_mpc)
        {
            const std::vector<int>& cpus = mpc_thread_cpus_.empty() ? cpu_affinity_ : mpc_thread_cpus_;
            ocs2::controller_common::applyThisThreadSchedulingLogged(
                thread_priority_, cpus, node_->get_logger(), thread_name);
            return;
        }
        // viz: CFS on the MPC core. FIFO 85 on DDP cores would preempt DDP workers (priority 50).
        const std::vector<int>& cpus = mpc_thread_cpus_.empty() ? cpu_affinity_ : mpc_thread_cpus_;
        ocs2::controller_common::applyThisThreadSchedulingLogged(0, cpus, node_->get_logger(), thread_name);
    }

    void CtrlComponent::applyRtLoopSchedulingOnce()
    {
        if (rt_loop_scheduling_applied_)
        {
            return;
        }
        rt_loop_scheduling_applied_ = true;
        if (rt_loop_cpus_.empty())
        {
            return;
        }
        ocs2::controller_common::applyThisThreadCpuAffinity(rt_loop_cpus_);
        RCLCPP_INFO(node_->get_logger(), "Pinned RT control loop to CPU [%s]",
                    ocs2::controller_common::formatCpuList(rt_loop_cpus_).c_str());
    }

    void CtrlComponent::prepareThreadIsolation()
    {
        const auto plan = ocs2::controller_common::planIsolatedCpus(cpu_affinity_);
        mpc_thread_cpus_ = plan.mpc;
        rt_loop_cpus_ = plan.rt;
        worker_thread_cpus_ = plan.workers;
        if (plan.isolated)
        {
            ocs2::ThreadPool::setLaunchWorkerCpuAffinity(plan.workers);
            RCLCPP_INFO(node_->get_logger(),
                        "CPU isolation: RT=[%s] MPC=[%s] DDP=[%s] (viz shares MPC core at CFS)",
                        ocs2::controller_common::formatCpuList(plan.rt).c_str(),
                        ocs2::controller_common::formatCpuList(plan.mpc).c_str(),
                        ocs2::controller_common::formatCpuList(plan.workers).c_str());
        }
    }

    vector_t CtrlComponent::buildCollisionState() const
    {
        vector_t q = observation_.state;
        const auto& cmd = ctrl_interfaces_.last_sent_joint_positions_;
        for (size_t i = 0;
             i < joint_names_.size() && i < cmd.size() && base_state_dim_ + i < static_cast<size_t>(q.size()); ++i)
        {
            q[static_cast<Eigen::Index>(base_state_dim_ + i)] = cmd[i];
        }
        return q;
    }

    void CtrlComponent::publishFsmCommand(int32_t command) const
    {
        if (fsm_command_publisher_)
        {
            std_msgs::msg::Int32 fsm_cmd;
            fsm_cmd.data = command;
            fsm_command_publisher_->publish(fsm_cmd);
        }
    }
} // namespace ocs2::mobile_manipulator
