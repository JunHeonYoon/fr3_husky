#include <fr3_husky_controller/servers/fr3/joint_excitation_action_server.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <pthread.h>
#include <sched.h>
#include <stdexcept>

namespace fr3_husky_controller::servers::fr3
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kMaxDuration = 120.0;
constexpr double kMaxExcitationTorque = 6.0;
constexpr double kMaxMotionAmplitude = 0.35;
constexpr double kMaxFrequency = 3.0;
constexpr double kMaxCommandTorque = 12.0;
constexpr double kMaxTorqueRate = 1000.0;
constexpr double kInitialCollisionTimeout = 2.0;
constexpr double kPreflightTimeout = 90.0;
constexpr int64_t kCollisionHeartbeatTimeoutNs = 300000000;
constexpr double kPreflightDt = 0.001;
constexpr double kPreflightMaxJointDelta = 0.005;
constexpr double kMotionBackoff = 0.8;

int64_t steadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

FR3ModelUpdater& getFR3ModelUpdater(ModelUpdaterBase& model_updater,
                                    const std::string& server_name)
{
    auto* updater = dynamic_cast<FR3ModelUpdater*>(&model_updater);
    if (!updater)
        throw std::runtime_error("[" + server_name + "] requires FR3ModelUpdater");
    return *updater;
}

Eigen::VectorXd makePerJointDefaults(
    size_t dof, const std::array<double, FR3_DOF>& one_arm)
{
    Eigen::VectorXd out(static_cast<Eigen::Index>(dof));
    for (size_t i = 0; i < dof; ++i)
        out(static_cast<Eigen::Index>(i)) = one_arm[i % FR3_DOF];
    return out;
}
}  // namespace

JointExcitation::JointExcitation(
    const std::string& name, const NodePtr& node, ModelUpdaterBase& model_updater)
: Base(name, node, model_updater),
  fr3_model_updater_(getFR3ModelUpdater(model_updater, name))
{
    active_dof_ = model_updater_.manipulator_dof_;
    collision_client_ = node_->create_client<moveit_msgs::srv::GetStateValidity>(
        "/check_state_validity");
    fk_client_ = node_->create_client<moveit_msgs::srv::GetPositionFK>("/compute_fk");

    size_t index = 0;
    for (const auto& robot_name : model_updater_.robot_names_)
    {
        for (size_t joint = 1; joint <= FR3_DOF && index < kMaxDof; ++joint, ++index)
        {
            joint_names_[index] = robot_name + "_" + model_updater_.arm_id_ +
                "_joint" + std::to_string(joint);
        }
    }
    for (size_t i = 0; i < kMaxDof; ++i)
    {
        latest_q_[i].store(0.0, std::memory_order_relaxed);
        latest_dq_[i].store(0.0, std::memory_order_relaxed);
        latest_measured_torque_[i].store(0.0, std::memory_order_relaxed);
        latest_commanded_torque_[i].store(0.0, std::memory_order_relaxed);
    }
    if (node_->has_parameter("excitation_safety_cpu_affinity"))
    {
        safety_cpu_affinity_ = static_cast<int>(
            node_->get_parameter("excitation_safety_cpu_affinity").as_int());
    }
    collision_thread_ = std::thread(&JointExcitation::collisionLoop, this);
    RCLCPP_INFO(node_->get_logger(), "[%s] JointExcitation created", name_.c_str());
}

JointExcitation::~JointExcitation()
{
    collision_monitor_active_.store(false, std::memory_order_release);
    stop_thread_.store(true, std::memory_order_release);
    if (collision_thread_.joinable()) collision_thread_.join();
}

bool JointExcitation::acceptGoal(const ActionT::Goal& goal)
{
    const size_t dof = model_updater_.manipulator_dof_;
    const auto preflight = preflight_state_.load(std::memory_order_acquire);
    if (preflight != PreflightState::IDLE)
    {
        RCLCPP_WARN(node_->get_logger(), "[%s] previous safety preflight is still active",
                    name_.c_str());
        return false;
    }
    const auto vector_size_ok = [dof](const std::vector<double>& values)
    {
        return values.empty() || values.size() == 1 ||
            values.size() == FR3_DOF || values.size() == dof;
    };
    if (!model_updater_.HasEffortCommandInterface())
    {
        RCLCPP_WARN(node_->get_logger(), "[%s] effort command interface is required",
                    name_.c_str());
        return false;
    }
    if ((dof != FR3_DOF && dof != kMaxDof) || model_updater_.robot_names_.empty() ||
        model_updater_.robot_names_.size() > 2)
    {
        RCLCPP_WARN(node_->get_logger(), "[%s] supports one or two FR3 arms",
                    name_.c_str());
        return false;
    }
    if (goal.active_arm != "left" && goal.active_arm != "right" &&
        goal.active_arm != "both")
    {
        RCLCPP_WARN(node_->get_logger(), "[%s] active_arm must be left, right, or both",
                    name_.c_str());
        return false;
    }
    if (model_updater_.robot_names_.size() == 1 && goal.active_arm != "both" &&
        model_updater_.robot_names_.front().find(goal.active_arm) == std::string::npos)
    {
        RCLCPP_WARN(node_->get_logger(), "[%s] active_arm does not match the running arm",
                    name_.c_str());
        return false;
    }
    if (goal.excitation_type > ActionT::Goal::CHIRP ||
        !std::isfinite(goal.duration) || goal.duration <= 0.0 ||
        goal.duration > kMaxDuration || !std::isfinite(goal.ramp_time) ||
        goal.ramp_time < 0.0 || goal.ramp_time > 0.5 * goal.duration)
    {
        RCLCPP_WARN(node_->get_logger(), "[%s] invalid excitation type or duration",
                    name_.c_str());
        return false;
    }
    const std::array<const std::vector<double>*, 8> vectors{{
        &goal.motion_amplitude, &goal.torque_amplitude, &goal.frequency,
        &goal.end_frequency, &goal.phase, &goal.stiffness, &goal.damping,
        &goal.torque_limit}};
    for (const auto* values : vectors)
    {
        if (!vector_size_ok(*values) ||
            !std::all_of(values->begin(), values->end(),
                         [](double x) { return std::isfinite(x); }))
        {
            RCLCPP_WARN(node_->get_logger(),
                        "[%s] vectors must have size 0, 1, 7, or controller DoF",
                        name_.c_str());
            return false;
        }
    }
    if (goal.excitation_type != ActionT::Goal::HOLD && goal.frequency.empty())
        return false;
    if (goal.excitation_type == ActionT::Goal::CHIRP && goal.end_frequency.empty())
        return false;
    if (std::any_of(goal.motion_amplitude.begin(), goal.motion_amplitude.end(),
                    [](double x) { return std::abs(x) > kMaxMotionAmplitude; }) ||
        std::any_of(goal.torque_amplitude.begin(), goal.torque_amplitude.end(),
                    [](double x) { return std::abs(x) > kMaxExcitationTorque; }) ||
        std::any_of(goal.frequency.begin(), goal.frequency.end(),
                    [](double x) { return x <= 0.0 || x > kMaxFrequency; }) ||
        std::any_of(goal.end_frequency.begin(), goal.end_frequency.end(),
                    [](double x) { return x <= 0.0 || x > kMaxFrequency; }) ||
        std::any_of(goal.stiffness.begin(), goal.stiffness.end(),
                    [](double x) { return x < 0.0 || x > 1000.0; }) ||
        std::any_of(goal.damping.begin(), goal.damping.end(),
                    [](double x) { return x < 0.0 || x > 30.0; }) ||
        std::any_of(goal.torque_limit.begin(), goal.torque_limit.end(),
                    [](double x) { return x <= 0.0 || x > kMaxCommandTorque; }))
    {
        RCLCPP_WARN(node_->get_logger(), "[%s] excitation value exceeds hard limits",
                    name_.c_str());
        return false;
    }
    if (!goal.stiffness.empty())
    {
        const auto stiffness_at = [&goal, dof](size_t index)
        {
            if (goal.stiffness.size() == 1) return goal.stiffness.front();
            if (goal.stiffness.size() == FR3_DOF) return goal.stiffness[index % FR3_DOF];
            if (goal.stiffness.size() == dof) return goal.stiffness[index];
            return 0.0;
        };
        for (size_t index = 0; index < dof; ++index)
        {
            const size_t arm_index = index / FR3_DOF;
            const bool active = goal.active_arm == "both" ||
                model_updater_.robot_names_.at(arm_index).find(goal.active_arm) !=
                    std::string::npos;
            if (active && stiffness_at(index) > 150.0)
            {
                RCLCPP_WARN(node_->get_logger(),
                            "[%s] active-arm stiffness must not exceed 150 Nm/rad",
                            name_.c_str());
                return false;
            }
        }
    }
    if (!std::isfinite(goal.max_position_deviation) ||
        goal.max_position_deviation < 0.0 || goal.max_position_deviation > 0.5 ||
        !std::isfinite(goal.max_tracking_error) || goal.max_tracking_error < 0.0 ||
        goal.max_tracking_error > 0.5 || !std::isfinite(goal.max_velocity) ||
        goal.max_velocity < 0.0 || goal.max_velocity > 2.0 ||
        !std::isfinite(goal.min_motion_scale) || goal.min_motion_scale < 0.0 ||
        goal.min_motion_scale > 1.0)
    {
        RCLCPP_WARN(node_->get_logger(), "[%s] invalid safety limit", name_.c_str());
        return false;
    }
    if (goal.workspace_frame.empty() != goal.workspace_links.empty() ||
        (!goal.workspace_frame.empty() &&
         (!std::isfinite(goal.workspace_min_y) ||
          !std::isfinite(goal.workspace_max_y) ||
          goal.workspace_min_y > goal.workspace_max_y)))
    {
        RCLCPP_WARN(node_->get_logger(), "[%s] invalid workspace bound", name_.c_str());
        return false;
    }
    if (!collision_client_->service_is_ready())
    {
        RCLCPP_WARN(node_->get_logger(),
                    "[%s] /check_state_validity unavailable; launch move_group",
                    name_.c_str());
        return false;
    }
    if (!goal.workspace_frame.empty() && !fk_client_->service_is_ready())
    {
        RCLCPP_WARN(node_->get_logger(), "[%s] /compute_fk unavailable",
                    name_.c_str());
        return false;
    }
    return true;
}

void JointExcitation::onGoalAccepted(const ActionT::Goal& goal)
{
    if (preflight_state_.load(std::memory_order_acquire) == PreflightState::RUNNING)
        throw std::runtime_error("previous preflight worker has not stopped");

    const size_t dof = model_updater_.manipulator_dof_;
    const Eigen::Index n = static_cast<Eigen::Index>(dof);
    const Eigen::VectorXd zeros = Eigen::VectorXd::Zero(n);
    const Eigen::VectorXd default_frequency = Eigen::VectorXd::Constant(n, 0.25);
    const Eigen::VectorXd default_kp = makePerJointDefaults(
        dof, {{40.0, 40.0, 35.0, 30.0, 12.0, 10.0, 6.0}});
    const Eigen::VectorXd default_kd = makePerJointDefaults(
        dof, {{8.0, 8.0, 7.0, 6.0, 3.0, 2.5, 1.5}});
    const Eigen::VectorXd default_limits = makePerJointDefaults(
        dof, {{10.0, 10.0, 10.0, 10.0, 6.0, 5.0, 4.0}});
    const Eigen::VectorXd inactive_kp_floor = makePerJointDefaults(
        dof, {{600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0}});
    const Eigen::VectorXd inactive_kd_floor = makePerJointDefaults(
        dof, {{30.0, 30.0, 30.0, 30.0, 10.0, 10.0, 5.0}});

    excitation_type_ = goal.excitation_type;
    active_arm_ = goal.active_arm;
    if (!goal.collision_group.empty()) collision_group_ = goal.collision_group;
    else if (model_updater_.robot_names_.size() == 2) collision_group_ = "dual_fr3_arm";
    else
        collision_group_ = model_updater_.robot_names_.front() + "_" +
            model_updater_.arm_id_ + "_arm";
    workspace_frame_ = goal.workspace_frame;
    workspace_links_ = goal.workspace_links;
    workspace_min_y_ = goal.workspace_min_y;
    workspace_max_y_ = goal.workspace_max_y;
    duration_ = goal.duration;
    ramp_time_ = goal.ramp_time;
    max_position_deviation_ = goal.max_position_deviation > 0.0 ?
        goal.max_position_deviation : 0.25;
    max_tracking_error_ = goal.max_tracking_error;
    max_velocity_ = goal.max_velocity > 0.0 ? goal.max_velocity : 0.8;
    motion_amplitude_ = expandVector(goal.motion_amplitude, zeros);
    torque_amplitude_ = expandVector(goal.torque_amplitude, zeros);
    frequency_ = expandVector(goal.frequency, default_frequency);
    end_frequency_ = expandVector(goal.end_frequency, frequency_);
    phase_ = expandVector(goal.phase, zeros);
    stiffness_ = expandVector(goal.stiffness, default_kp);
    damping_ = expandVector(goal.damping, default_kd);
    torque_limit_ = expandVector(goal.torque_limit, default_limits);
    auto_scale_motion_ = goal.auto_scale_motion;
    min_motion_scale_ = goal.min_motion_scale > 0.0 ? goal.min_motion_scale : 0.25;

    for (size_t i = 0; i < dof; ++i)
    {
        const size_t arm_index = i / FR3_DOF;
        const bool active = active_arm_ == "both" ||
            model_updater_.robot_names_.at(arm_index).find(active_arm_) !=
                std::string::npos;
        if (!active)
        {
            const Eigen::Index j = static_cast<Eigen::Index>(i);
            motion_amplitude_(j) = 0.0;
            torque_amplitude_(j) = 0.0;
            stiffness_(j) = std::max(stiffness_(j), inactive_kp_floor(j));
            damping_(j) = std::max(damping_(j), inactive_kd_floor(j));
        }
    }

    q_start_.setZero(n);
    previous_command_.setZero(n);
    command_.setZero(n);
    q_ref_.setZero(n);
    dq_ref_.setZero(n);
}

void JointExcitation::onStart()
{
    model_updater_.clearJointReference();
    q_start_ = fr3_model_updater_.q_total_;
    previous_command_.setZero();
    command_.setZero();
    q_ref_ = q_start_;
    dq_ref_.setZero();
    elapsed_ = 0.0;
    sample_count_ = 0;
    collision_wait_elapsed_ = 0.0;
    preflight_wait_elapsed_ = 0.0;
    collision_checks_.store(0, std::memory_order_relaxed);
    preflight_checks_.store(0, std::memory_order_relaxed);
    applied_motion_scale_.store(1.0, std::memory_order_relaxed);
    collision_heartbeat_ns_.store(0, std::memory_order_relaxed);
    collision_state_.store(CollisionState::UNKNOWN, std::memory_order_relaxed);
    latest_elapsed_.store(0.0, std::memory_order_relaxed);
    latest_samples_.store(0, std::memory_order_relaxed);
    updateWorkerObservation(fr3_model_updater_.q_total_, fr3_model_updater_.qdot_total_,
                            fr3_model_updater_.torque_total_, command_);
    collision_monitor_active_.store(true, std::memory_order_release);
    preflight_state_.store(PreflightState::REQUESTED, std::memory_order_release);
    result_message_ = "prevalidating the complete reference trajectory";
}

JointExcitation::ComputeResult JointExcitation::compute(
    const rclcpp::Time&, const rclcpp::Duration& period)
{
    const Eigen::VectorXd& q = fr3_model_updater_.q_total_;
    const Eigen::VectorXd& dq = fr3_model_updater_.qdot_total_;
    if (q.size() != static_cast<Eigen::Index>(active_dof_) ||
        dq.size() != static_cast<Eigen::Index>(active_dof_) ||
        !q.allFinite() || !dq.allFinite())
    {
        model_updater_.clearJointReference();
        result_message_ = "invalid robot state";
        return ComputeResult::ABORTED;
    }
    const double dt = std::clamp(period.seconds(), 1.0e-6, 0.01);
    makeHoldCommand(q, dq);
    limitCommand(dt);
    q_ref_ = q_start_;
    dq_ref_.setZero();
    model_updater_.setJointReference(q_ref_, dq_ref_);

    if (dq.cwiseAbs().maxCoeff() > max_velocity_)
    {
        result_message_ = "velocity safety guard triggered";
        return ComputeResult::ABORTED;
    }
    if ((q - q_start_).cwiseAbs().maxCoeff() > max_position_deviation_)
    {
        result_message_ = "start-position deviation safety guard triggered";
        return ComputeResult::ABORTED;
    }

    const auto write_hold = [&]()
    {
        fr3_model_updater_.torque_desired_total_ = command_;
        fr3_model_updater_.writeCommand(command_);
        previous_command_ = command_;
        updateWorkerObservation(q, dq, fr3_model_updater_.torque_total_, command_);
    };

    const PreflightState preflight = preflight_state_.load(std::memory_order_acquire);
    if (preflight == PreflightState::REQUESTED || preflight == PreflightState::RUNNING)
    {
        write_hold();
        preflight_wait_elapsed_ += dt;
        if (preflight_wait_elapsed_ > kPreflightTimeout)
        {
            result_message_ = "MoveIt trajectory preflight exceeded 90 seconds";
            return ComputeResult::ABORTED;
        }
        return ComputeResult::RUNNING;
    }
    if (preflight == PreflightState::FAILED)
    {
        result_message_ = "no safe trajectory found above min_motion_scale";
        return ComputeResult::ABORTED;
    }
    if (preflight != PreflightState::PASSED)
    {
        result_message_ = "trajectory preflight entered an invalid state";
        return ComputeResult::ABORTED;
    }

    const CollisionState collision = collision_state_.load(std::memory_order_acquire);
    if (collision == CollisionState::INVALID)
    {
        result_message_ = "MoveIt collision/state-validity guard triggered";
        return ComputeResult::ABORTED;
    }
    if (collision != CollisionState::VALID)
    {
        write_hold();
        collision_wait_elapsed_ += dt;
        if (collision_wait_elapsed_ > kInitialCollisionTimeout)
        {
            result_message_ = "no valid MoveIt check within 2 seconds";
            return ComputeResult::ABORTED;
        }
        return ComputeResult::RUNNING;
    }
    const int64_t heartbeat = collision_heartbeat_ns_.load(std::memory_order_acquire);
    if (heartbeat == 0 || steadyNowNs() - heartbeat > kCollisionHeartbeatTimeoutNs)
    {
        result_message_ = "MoveIt collision checker heartbeat timed out";
        return ComputeResult::ABORTED;
    }

    const double motion_scale = applied_motion_scale_.load(std::memory_order_acquire);
    for (Eigen::Index i = 0; i < command_.size(); ++i)
    {
        const size_t joint = static_cast<size_t>(i);
        q_ref_(i) = q_start_(i) + motion_scale * referenceOffset(joint, elapsed_);
    }
    // Match the real joint-impedance interface used for identification: the
    // chirp is a position target and the derivative term damps measured
    // velocity.  The analytic target derivative is only a preflight safety
    // quantity; it is deliberately not a commanded velocity target.
    dq_ref_.setZero();
    if (max_tracking_error_ > 0.0 &&
        (q - q_ref_).cwiseAbs().maxCoeff() > max_tracking_error_)
    {
        result_message_ = "reference tracking-error safety guard triggered";
        return ComputeResult::ABORTED;
    }
    for (Eigen::Index i = 0; i < command_.size(); ++i)
    {
        command_(i) = stiffness_(i) * (q_ref_(i) - q(i)) - damping_(i) * dq(i);
        command_(i) += rampEnvelope(elapsed_) *
            excitation(static_cast<size_t>(i), elapsed_);
    }
    limitCommand(dt);
    model_updater_.setJointReference(q_ref_, dq_ref_);
    fr3_model_updater_.torque_desired_total_ = command_;
    fr3_model_updater_.writeCommand(command_);
    previous_command_ = command_;
    ++sample_count_;
    elapsed_ += dt;
    latest_elapsed_.store(elapsed_, std::memory_order_relaxed);
    latest_samples_.store(sample_count_, std::memory_order_relaxed);
    updateWorkerObservation(q, dq, fr3_model_updater_.torque_total_, command_);
    if (elapsed_ >= duration_)
    {
        result_message_ = "excitation completed";
        return ComputeResult::SUCCEEDED;
    }
    return ComputeResult::RUNNING;
}

void JointExcitation::onStop(StopReason reason)
{
    collision_monitor_active_.store(false, std::memory_order_release);
    model_updater_.clearJointReference();
    model_updater_.haltCommands();
    RCLCPP_INFO(node_->get_logger(), "[%s] stopped (%d)", name_.c_str(),
                static_cast<int>(reason));
}

JointExcitation::ResultPtr JointExcitation::makeResult(StopReason reason)
{
    auto result = std::make_shared<ActionT::Result>();
    result->success = reason == StopReason::SUCCEEDED;
    result->message = reason == StopReason::CANCELED ? "canceled" : result_message_;
    result->samples = sample_count_;
    result->collision_checks = collision_checks_.load(std::memory_order_acquire);
    result->preflight_checks = preflight_checks_.load(std::memory_order_acquire);
    result->applied_motion_scale = applied_motion_scale_.load(std::memory_order_acquire);
    return result;
}

Eigen::VectorXd JointExcitation::expandVector(
    const std::vector<double>& values, const Eigen::VectorXd& defaults) const
{
    if (values.empty()) return defaults;
    if (values.size() == 1)
        return Eigen::VectorXd::Constant(defaults.size(), values.front());
    if (values.size() == FR3_DOF && defaults.size() == static_cast<Eigen::Index>(kMaxDof))
    {
        Eigen::VectorXd out(defaults.size());
        const Eigen::Map<const Eigen::VectorXd> one_arm(values.data(), FR3_DOF);
        out.head(FR3_DOF) = one_arm;
        out.tail(FR3_DOF) = one_arm;
        return out;
    }
    return Eigen::Map<const Eigen::VectorXd>(values.data(),
                                             static_cast<Eigen::Index>(values.size()));
}

double JointExcitation::rampEnvelope(double elapsed) const
{
    if (ramp_time_ <= std::numeric_limits<double>::epsilon()) return 1.0;
    if (elapsed < ramp_time_)
        return 0.5 - 0.5 * std::cos(kPi * elapsed / ramp_time_);
    if (elapsed > duration_ - ramp_time_)
        return 0.5 - 0.5 * std::cos(kPi * (duration_ - elapsed) / ramp_time_);
    return 1.0;
}

double JointExcitation::rampEnvelopeDerivative(double elapsed) const
{
    if (ramp_time_ <= std::numeric_limits<double>::epsilon()) return 0.0;
    if (elapsed < ramp_time_)
        return 0.5 * kPi / ramp_time_ * std::sin(kPi * elapsed / ramp_time_);
    if (elapsed > duration_ - ramp_time_)
        return -0.5 * kPi / ramp_time_ *
            std::sin(kPi * (duration_ - elapsed) / ramp_time_);
    return 0.0;
}

double JointExcitation::excitation(size_t joint, double elapsed) const
{
    const Eigen::Index i = static_cast<Eigen::Index>(joint);
    if (excitation_type_ == ActionT::Goal::HOLD) return 0.0;
    if (excitation_type_ == ActionT::Goal::SINE)
        return torque_amplitude_(i) *
            std::sin(2.0 * kPi * frequency_(i) * elapsed + phase_(i));
    if (excitation_type_ == ActionT::Goal::MULTISINE)
    {
        const double w = 2.0 * kPi * frequency_(i);
        const double p = phase_(i);
        const double value = std::sin(w * elapsed + p) +
            0.50 * std::sin(1.7 * w * elapsed + p + 0.7) +
            0.35 * std::sin(2.3 * w * elapsed + p + 1.4);
        return torque_amplitude_(i) * value / 1.85;
    }
    const double sweep_rate = (end_frequency_(i) - frequency_(i)) / duration_;
    const double phase = 2.0 * kPi *
        (frequency_(i) * elapsed + 0.5 * sweep_rate * elapsed * elapsed) + phase_(i);
    return torque_amplitude_(i) * std::sin(phase);
}

double JointExcitation::referenceOffset(size_t joint, double elapsed) const
{
    const Eigen::Index i = static_cast<Eigen::Index>(joint);
    if (excitation_type_ == ActionT::Goal::HOLD) return 0.0;
    const double envelope = rampEnvelope(elapsed);
    if (excitation_type_ == ActionT::Goal::SINE)
        return envelope * motion_amplitude_(i) *
            std::sin(2.0 * kPi * frequency_(i) * elapsed + phase_(i));
    if (excitation_type_ == ActionT::Goal::MULTISINE)
    {
        const double w = 2.0 * kPi * frequency_(i);
        const double p = phase_(i);
        const double value = std::sin(w * elapsed + p) +
            0.50 * std::sin(1.7 * w * elapsed + p + 0.7) +
            0.35 * std::sin(2.3 * w * elapsed + p + 1.4);
        return envelope * motion_amplitude_(i) * value / 1.85;
    }
    const double sweep_rate = (end_frequency_(i) - frequency_(i)) / duration_;
    const double phase = 2.0 * kPi *
        (frequency_(i) * elapsed + 0.5 * sweep_rate * elapsed * elapsed) + phase_(i);
    return envelope * motion_amplitude_(i) * std::sin(phase);
}

double JointExcitation::referenceVelocity(size_t joint, double elapsed) const
{
    const Eigen::Index i = static_cast<Eigen::Index>(joint);
    if (excitation_type_ == ActionT::Goal::HOLD) return 0.0;
    double value = 0.0;
    double derivative = 0.0;
    if (excitation_type_ == ActionT::Goal::SINE)
    {
        const double w = 2.0 * kPi * frequency_(i);
        const double angle = w * elapsed + phase_(i);
        value = std::sin(angle);
        derivative = w * std::cos(angle);
    }
    else if (excitation_type_ == ActionT::Goal::MULTISINE)
    {
        const double w = 2.0 * kPi * frequency_(i);
        const double p = phase_(i);
        value = (std::sin(w * elapsed + p) +
                 0.50 * std::sin(1.7 * w * elapsed + p + 0.7) +
                 0.35 * std::sin(2.3 * w * elapsed + p + 1.4)) / 1.85;
        derivative = (w * std::cos(w * elapsed + p) +
                      0.85 * w * std::cos(1.7 * w * elapsed + p + 0.7) +
                      0.805 * w * std::cos(2.3 * w * elapsed + p + 1.4)) / 1.85;
    }
    else
    {
        const double sweep_rate = (end_frequency_(i) - frequency_(i)) / duration_;
        const double angle = 2.0 * kPi *
            (frequency_(i) * elapsed + 0.5 * sweep_rate * elapsed * elapsed) + phase_(i);
        value = std::sin(angle);
        derivative = 2.0 * kPi * (frequency_(i) + sweep_rate * elapsed) *
            std::cos(angle);
    }
    return motion_amplitude_(i) *
        (rampEnvelopeDerivative(elapsed) * value + rampEnvelope(elapsed) * derivative);
}

void JointExcitation::makeHoldCommand(const Eigen::VectorXd& q,
                                      const Eigen::VectorXd& dq)
{
    for (Eigen::Index i = 0; i < command_.size(); ++i)
        command_(i) = stiffness_(i) * (q_start_(i) - q(i)) - damping_(i) * dq(i);
}

void JointExcitation::limitCommand(double dt)
{
    const double max_delta = kMaxTorqueRate * dt;
    for (Eigen::Index i = 0; i < command_.size(); ++i)
    {
        command_(i) = std::clamp(command_(i), -torque_limit_(i), torque_limit_(i));
        command_(i) = std::clamp(command_(i), previous_command_(i) - max_delta,
                                 previous_command_(i) + max_delta);
    }
}

void JointExcitation::updateWorkerObservation(
    const Eigen::VectorXd& q, const Eigen::VectorXd& dq,
    const Eigen::VectorXd& measured_torque,
    const Eigen::VectorXd& commanded_torque) noexcept
{
    for (size_t i = 0; i < active_dof_; ++i)
    {
        const Eigen::Index j = static_cast<Eigen::Index>(i);
        latest_q_[i].store(q(j), std::memory_order_relaxed);
        latest_dq_[i].store(dq(j), std::memory_order_relaxed);
        latest_measured_torque_[i].store(measured_torque(j), std::memory_order_relaxed);
        latest_commanded_torque_[i].store(commanded_torque(j), std::memory_order_relaxed);
    }
}

void JointExcitation::publishWorkerFeedback()
{
    auto feedback = std::make_shared<ActionT::Feedback>();
    feedback->elapsed_time = latest_elapsed_.load(std::memory_order_relaxed);
    feedback->progress = duration_ > 0.0 ?
        std::clamp(feedback->elapsed_time / duration_, 0.0, 1.0) : 0.0;
    feedback->samples_recorded = latest_samples_.load(std::memory_order_relaxed);
    feedback->collision_valid =
        collision_state_.load(std::memory_order_acquire) == CollisionState::VALID;
    feedback->q.resize(active_dof_);
    feedback->dq.resize(active_dof_);
    feedback->measured_torque.resize(active_dof_);
    feedback->commanded_torque.resize(active_dof_);
    for (size_t i = 0; i < active_dof_; ++i)
    {
        feedback->q[i] = latest_q_[i].load(std::memory_order_relaxed);
        feedback->dq[i] = latest_dq_[i].load(std::memory_order_relaxed);
        feedback->measured_torque[i] =
            latest_measured_torque_[i].load(std::memory_order_relaxed);
        feedback->commanded_torque[i] =
            latest_commanded_torque_[i].load(std::memory_order_relaxed);
    }
    publishFeedback(feedback);
}

void JointExcitation::collisionLoop()
{
    using namespace std::chrono_literals;
    if (safety_cpu_affinity_ >= 0 && safety_cpu_affinity_ < CPU_SETSIZE)
    {
        cpu_set_t affinity;
        CPU_ZERO(&affinity);
        CPU_SET(safety_cpu_affinity_, &affinity);
        const int rc = pthread_setaffinity_np(pthread_self(), sizeof(affinity), &affinity);
        if (rc != 0)
            RCLCPP_WARN(node_->get_logger(),
                        "[%s] failed to pin safety worker to CPU %d (error %d)",
                        name_.c_str(), safety_cpu_affinity_, rc);
    }
    while (!stop_thread_.load(std::memory_order_acquire))
    {
        if (!collision_monitor_active_.load(std::memory_order_acquire))
        {
            if (preflight_state_.load(std::memory_order_acquire) != PreflightState::RUNNING)
                preflight_state_.store(PreflightState::IDLE, std::memory_order_release);
            std::this_thread::sleep_for(5ms);
            continue;
        }
        if (!collision_client_->service_is_ready() ||
            (!workspace_frame_.empty() && !fk_client_->service_is_ready()))
        {
            collision_state_.store(CollisionState::UNAVAILABLE, std::memory_order_release);
            publishWorkerFeedback();
            std::this_thread::sleep_for(50ms);
            continue;
        }
        PreflightState expected = PreflightState::REQUESTED;
        if (preflight_state_.compare_exchange_strong(
                expected, PreflightState::RUNNING, std::memory_order_acq_rel))
        {
            const bool passed = runTrajectoryPreflight();
            if (!collision_monitor_active_.load(std::memory_order_acquire))
                preflight_state_.store(PreflightState::IDLE, std::memory_order_release);
            else
                preflight_state_.store(passed ? PreflightState::PASSED :
                                       PreflightState::FAILED, std::memory_order_release);
            if (!passed) continue;
        }
        if (preflight_state_.load(std::memory_order_acquire) != PreflightState::PASSED)
        {
            publishWorkerFeedback();
            std::this_thread::sleep_for(5ms);
            continue;
        }
        std::array<double, kMaxDof> q{};
        for (size_t i = 0; i < active_dof_; ++i)
            q[i] = latest_q_[i].load(std::memory_order_relaxed);
        const bool valid = checkMoveItState(q, false) && checkWorkspaceBound(q, false);
        collision_state_.store(valid ? CollisionState::VALID : CollisionState::INVALID,
                               std::memory_order_release);
        publishWorkerFeedback();
        std::this_thread::sleep_for(10ms);
    }
}

bool JointExcitation::runTrajectoryPreflight()
{
    double scale = 1.0;
    while (scale + 1.0e-12 >= min_motion_scale_)
    {
        bool valid = true;
        const size_t steps = static_cast<size_t>(std::ceil(duration_ / kPreflightDt));
        std::array<double, kMaxDof> last_checked{};
        bool have_last_checked = false;
        for (size_t step = 0; step <= steps; ++step)
        {
            if (stop_thread_.load(std::memory_order_acquire) ||
                !collision_monitor_active_.load(std::memory_order_acquire))
                return false;
            const double t = std::min(duration_, static_cast<double>(step) * kPreflightDt);
            std::array<double, kMaxDof> q{};
            for (size_t joint = 0; joint < active_dof_; ++joint)
            {
                const double offset = scale * referenceOffset(joint, t);
                const double velocity = scale * referenceVelocity(joint, t);
                if (std::abs(offset) > max_position_deviation_ ||
                    std::abs(velocity) > max_velocity_)
                {
                    valid = false;
                    break;
                }
                q[joint] = q_start_(static_cast<Eigen::Index>(joint)) + offset;
            }
            if (!valid) break;
            double max_delta = 0.0;
            if (have_last_checked)
                for (size_t joint = 0; joint < active_dof_; ++joint)
                    max_delta = std::max(max_delta,
                        std::abs(q[joint] - last_checked[joint]));
            const bool endpoint = step == steps;
            if (have_last_checked && !endpoint && max_delta < kPreflightMaxJointDelta)
                continue;
            if (!checkMoveItState(q, true) || !checkWorkspaceBound(q, true))
            {
                valid = false;
                break;
            }
            last_checked = q;
            have_last_checked = true;
        }
        if (valid)
        {
            applied_motion_scale_.store(scale, std::memory_order_release);
            collision_state_.store(CollisionState::VALID, std::memory_order_release);
            collision_heartbeat_ns_.store(steadyNowNs(), std::memory_order_release);
            RCLCPP_INFO(node_->get_logger(),
                        "[%s] trajectory preflight passed at motion scale %.3f",
                        name_.c_str(), scale);
            return true;
        }
        if (!auto_scale_motion_) break;
        const double next_scale = std::max(min_motion_scale_, scale * kMotionBackoff);
        if (std::abs(next_scale - scale) <= 1.0e-12) break;
        RCLCPP_WARN(node_->get_logger(),
                    "[%s] preflight invalid at scale %.3f; retrying %.3f",
                    name_.c_str(), scale, next_scale);
        scale = next_scale;
    }
    return false;
}

bool JointExcitation::checkMoveItState(
    const std::array<double, kMaxDof>& q, bool preflight)
{
    using namespace std::chrono_literals;
    if (!collision_client_->service_is_ready())
    {
        collision_state_.store(CollisionState::UNAVAILABLE, std::memory_order_release);
        return false;
    }
    auto request = std::make_shared<moveit_msgs::srv::GetStateValidity::Request>();
    request->group_name = collision_group_;
    request->robot_state.is_diff = true;
    request->robot_state.joint_state.name.assign(
        joint_names_.begin(), joint_names_.begin() + static_cast<std::ptrdiff_t>(active_dof_));
    request->robot_state.joint_state.position.assign(
        q.begin(), q.begin() + static_cast<std::ptrdiff_t>(active_dof_));
    auto future = collision_client_->async_send_request(request);
    if (future.wait_for(preflight ? 500ms : 100ms) != std::future_status::ready)
    {
        collision_state_.store(CollisionState::UNAVAILABLE, std::memory_order_release);
        return false;
    }
    const auto response = future.get();
    if (!response->valid && preflight)
    {
        if (!response->contacts.empty())
        {
            const auto& contact = response->contacts.front();
            RCLCPP_WARN(node_->get_logger(), "[%s] MoveIt collision %s <-> %s",
                        name_.c_str(), contact.contact_body_1.c_str(),
                        contact.contact_body_2.c_str());
        }
        else
            RCLCPP_WARN(node_->get_logger(), "[%s] MoveIt rejected the state",
                        name_.c_str());
    }
    if (preflight) preflight_checks_.fetch_add(1, std::memory_order_relaxed);
    else collision_checks_.fetch_add(1, std::memory_order_relaxed);
    collision_heartbeat_ns_.store(steadyNowNs(), std::memory_order_release);
    return response->valid;
}

bool JointExcitation::checkWorkspaceBound(
    const std::array<double, kMaxDof>& q, bool preflight)
{
    using namespace std::chrono_literals;
    if (workspace_frame_.empty()) return true;
    if (!fk_client_->service_is_ready())
    {
        collision_state_.store(CollisionState::UNAVAILABLE, std::memory_order_release);
        return false;
    }
    auto request = std::make_shared<moveit_msgs::srv::GetPositionFK::Request>();
    request->header.frame_id = workspace_frame_;
    request->fk_link_names = workspace_links_;
    request->robot_state.is_diff = true;
    request->robot_state.joint_state.name.assign(
        joint_names_.begin(), joint_names_.begin() + static_cast<std::ptrdiff_t>(active_dof_));
    request->robot_state.joint_state.position.assign(
        q.begin(), q.begin() + static_cast<std::ptrdiff_t>(active_dof_));
    auto future = fk_client_->async_send_request(request);
    if (future.wait_for(preflight ? 500ms : 100ms) != std::future_status::ready)
    {
        collision_state_.store(CollisionState::UNAVAILABLE, std::memory_order_release);
        return false;
    }
    const auto response = future.get();
    if (response->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS ||
        response->pose_stamped.size() != workspace_links_.size() ||
        response->fk_link_names.size() != workspace_links_.size())
        return false;
    for (const auto& requested_link : workspace_links_)
    {
        if (std::find(response->fk_link_names.begin(), response->fk_link_names.end(),
                      requested_link) == response->fk_link_names.end())
            return false;
    }
    for (size_t i = 0; i < response->pose_stamped.size(); ++i)
    {
        const double y = response->pose_stamped[i].pose.position.y;
        if (!std::isfinite(y) || y < workspace_min_y_ || y > workspace_max_y_)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "[%s] workspace rejected %s: y=%.4f outside [%.4f, %.4f]",
                        name_.c_str(), response->fk_link_names[i].c_str(), y,
                        workspace_min_y_, workspace_max_y_);
            return false;
        }
    }
    return true;
}

REGISTER_FR3_ACTION_SERVER(JointExcitation, "fr3_joint_excitation")

}  // namespace fr3_husky_controller::servers::fr3
