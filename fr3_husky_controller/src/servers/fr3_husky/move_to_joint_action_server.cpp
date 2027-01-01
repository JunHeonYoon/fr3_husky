#include <fr3_husky_controller/servers/fr3_husky/move_to_joint_action_server.hpp>

#include <chrono>
#include <map>
#include <stdexcept>
#include <string>

#include <action_msgs/msg/goal_status.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/parameter_client.hpp>

namespace fr3_husky_controller::servers::fr3_husky
{

namespace
{
FR3HuskyModelUpdater& getFR3HuskyModelUpdater(ModelUpdaterBase& model_updater,
                                               const std::string& server_name)
{
    auto* p = dynamic_cast<FR3HuskyModelUpdater*>(&model_updater);
    if (!p)
        throw std::runtime_error("[" + server_name + "] requires FR3HuskyModelUpdater");
    return *p;
}
}  // namespace

// ============================================================
// Constructor / Destructor
// ============================================================

MoveToJoint::MoveToJoint(const std::string& name, const NodePtr& node,
                         ModelUpdaterBase& model_updater)
: Base(name, node, model_updater),
  fr3_husky_model_updater_(getFR3HuskyModelUpdater(model_updater, name))
{
    rclcpp::NodeOptions mgi_opts;
    mgi_opts.automatically_declare_parameters_from_overrides(true);
    moveit_node_ = rclcpp::Node::make_shared(name_ + "_mgi", mgi_opts);

    jtc_client_ = rclcpp_action::create_client<FJT>(
        node_, "fr3_husky_joint_trajectory_controller");

    auto qos = rclcpp::QoS(1).reliable().transient_local();
    jtc_status_sub_ = node_->create_subscription<action_msgs::msg::GoalStatusArray>(
        "fr3_husky_joint_trajectory_controller/_action/status",
        qos,
        [this](const action_msgs::msg::GoalStatusArray::SharedPtr msg)
        {
            bool busy = false;
            for (const auto& gs : msg->status_list)
            {
                if (gs.status == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
                    gs.status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED)
                {
                    busy = true;
                    break;
                }
            }
            jtc_busy_.store(busy, std::memory_order_relaxed);
        });

    // --- Derive planning group and valid joint prefixes from robot_names ---
    const auto& rnames = model_updater.robot_names_;
    const auto& arm_id = model_updater.arm_id_;

    if (rnames.size() >= 2)
    {
        planning_group_ = "dual_fr3_arm";
        for (const auto& rn : rnames)
            valid_joint_prefixes_.insert(rn + "_" + arm_id + "_");
    }
    else if (rnames.size() == 1)
    {
        planning_group_ = rnames[0] + "_" + arm_id + "_arm";
        valid_joint_prefixes_.insert(rnames[0] + "_" + arm_id + "_");
    }
    else
    {
        planning_group_ = arm_id + "_arm";
    }

    // --- Create persistent MoveGroupInterface ---
    {
        bool params_ok = false;
        try
        {
            auto pc = std::make_shared<rclcpp::SyncParametersClient>(moveit_node_, "move_group");
            if (pc->wait_for_service(std::chrono::seconds(5)))
            {
                const auto copy_parameter = [this](const std::string& name,
                                                   const rclcpp::Parameter& value)
                {
                    if (value.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET)
                        return false;

                    if (moveit_node_->has_parameter(name))
                    {
                        const auto result = moveit_node_->set_parameter(value);
                        if (!result.successful)
                        {
                            RCLCPP_WARN(node_->get_logger(),
                                        "[%s] failed to update parameter %s: %s",
                                        name_.c_str(), name.c_str(), result.reason.c_str());
                            return false;
                        }
                    }
                    else
                    {
                        moveit_node_->declare_parameter(name, value.get_parameter_value());
                    }
                    return true;
                };

                // URDF and SRDF must come from the same move_group instance.  In
                // particular, do not retain an earlier robot_description override
                // while replacing only robot_description_semantic.
                const std::vector<std::string> required_names{
                    "robot_description", "robot_description_semantic"};
                const auto required_values = pc->get_parameters(required_names);
                bool complete_pair = required_values.size() == required_names.size();
                for (std::size_t i = 0;
                     i < required_names.size() && i < required_values.size(); ++i)
                {
                    complete_pair =
                        copy_parameter(required_names[i], required_values[i]) && complete_pair;
                }

                const auto nested = pc->list_parameters(
                    {"robot_description_kinematics", "robot_description_planning"}, 10);
                const auto nested_values = pc->get_parameters(nested.names);
                for (std::size_t i = 0;
                     i < nested.names.size() && i < nested_values.size(); ++i)
                {
                    // Optional MoveIt entries such as kinematics_solver_ik_links
                    // may intentionally be unset.  Copy only concrete values;
                    // they do not invalidate the required URDF/SRDF pair.
                    if (nested_values[i].get_type() !=
                        rclcpp::ParameterType::PARAMETER_NOT_SET)
                    {
                        copy_parameter(nested.names[i], nested_values[i]);
                    }
                }
                params_ok = complete_pair;
                if (!params_ok)
                {
                    RCLCPP_WARN(node_->get_logger(),
                                "[%s] incomplete or inconsistent MoveIt robot parameters — "
                                "MoveGroupInterface not created", name_.c_str());
                }
            }
            else
            {
                RCLCPP_WARN(node_->get_logger(),
                            "[%s] move_group param service not available within 5 s — "
                            "MoveGroupInterface not created", name_.c_str());
            }
        }
        catch (const std::exception& e)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "[%s] param forwarding failed: %s", name_.c_str(), e.what());
        }

        if (params_ok)
        {
            try
            {
                mgi_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(
                    moveit_node_, planning_group_,
                    std::shared_ptr<tf2_ros::Buffer>{},
                    rclcpp::Duration::from_seconds(10.0));
                RCLCPP_INFO(node_->get_logger(),
                            "[%s] MoveGroupInterface ready", name_.c_str());
            }
            catch (const std::exception& e)
            {
                RCLCPP_WARN(node_->get_logger(),
                            "[%s] MoveGroupInterface creation failed: %s",
                            name_.c_str(), e.what());
            }
        }
    }

    RCLCPP_INFO(node_->get_logger(), "[%s] MoveToJoint created — group=%s", name_.c_str(),
                planning_group_.c_str());
}

MoveToJoint::~MoveToJoint()
{
    cancel_flag_.store(true, std::memory_order_relaxed);
    if (planning_thread_.joinable())
        planning_thread_.join();
}

// ============================================================
// Helpers
// ============================================================

void MoveToJoint::writeHoldCommands()
{
    const size_t dof = model_updater_.manipulator_dof_;
    const Eigen::VectorXd qdot_zero = Eigen::VectorXd::Zero(dof);
    const Eigen::Vector2d wheel_zero = Eigen::Vector2d::Zero();

    if (model_updater_.HasEffortCommandInterface())
    {
        if (!fr3_husky_model_updater_.robot_controller_)
        {
            model_updater_.haltCommands();
            return;
        }
        const Eigen::VectorXd torque =
            fr3_husky_model_updater_.robot_controller_->mani.moveJointTorqueStep(
                q_hold_, qdot_zero, false);
        fr3_husky_model_updater_.torque_desired_total_ = torque - fr3_husky_model_updater_.g_total_;
        fr3_husky_model_updater_.writeCommand(fr3_husky_model_updater_.torque_desired_total_,
                                              wheel_zero);
    }
    else if (model_updater_.HasVelocityCommandInterface())
    {
        fr3_husky_model_updater_.qdot_desired_total_ = qdot_zero;
        fr3_husky_model_updater_.writeCommand(fr3_husky_model_updater_.qdot_desired_total_,
                                              wheel_zero);
    }
    else if (model_updater_.HasPositionCommandInterface())
    {
        fr3_husky_model_updater_.q_desired_total_ = q_hold_;
        fr3_husky_model_updater_.writeCommand(fr3_husky_model_updater_.q_desired_total_,
                                              wheel_zero);
    }
}

// ============================================================
// Background planning thread
// ============================================================

void MoveToJoint::runPlanning()
{
    RCLCPP_INFO(node_->get_logger(), "[%s] planning group: %s", name_.c_str(),
                planning_group_.c_str());

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    bool plan_ok = false;
    std::string err_msg;

    if (!mgi_)
    {
        RCLCPP_ERROR(node_->get_logger(),
                     "[%s] MoveGroupInterface not available. "
                     "Is move_group running? (use launch_move_group:=true)",
                     name_.c_str());
        std::lock_guard<std::mutex> lk(msg_mutex_);
        plan_error_msg_ = "MoveGroupInterface not available — start move_group first";
        plan_state_.store(PlanState::FAILED, std::memory_order_release);
        return;
    }

    if (!cancel_flag_.load(std::memory_order_relaxed))
    {
        try
        {
            mgi_->setPlanningTime(10.0);
            mgi_->setStartStateToCurrentState();
            mgi_->setMaxVelocityScalingFactor(goal_vel_scale_);
            mgi_->setMaxAccelerationScalingFactor(goal_acc_scale_);

            // Build target: fill ALL group joints from hardware q_total_,
            // then override with the goal's specified joints.
            std::map<std::string, double> target;
            {
                const auto& rnames = model_updater_.robot_names_;
                const auto& arm_id = model_updater_.arm_id_;
                const Eigen::VectorXd& q_hw = fr3_husky_model_updater_.q_total_;

                size_t q_idx = 0;
                for (const auto& rn : rnames)
                {
                    for (int j = 1; j <= FR3_DOF; ++j, ++q_idx)
                    {
                        const std::string jname = rn + "_" + arm_id + "_joint" + std::to_string(j);
                        target[jname] = (q_idx < static_cast<size_t>(q_hw.size()))
                                        ? q_hw[q_idx] : 0.0;
                    }
                }

                for (size_t i = 0; i < goal_joint_names_.size(); ++i)
                    target[goal_joint_names_[i]] = goal_target_positions_[i];
            }

            if (!mgi_->setJointValueTarget(target))
            {
                err_msg = "setJointValueTarget failed";
            }
            else if (cancel_flag_.load(std::memory_order_relaxed))
            {
                err_msg = "Cancelled before planning";
            }
            else
            {
                const auto ec = mgi_->plan(plan);
                if (ec)
                {
                    plan_ok = true;
                    #if ROS_DISTRO == 22
                        RCLCPP_INFO(node_->get_logger(),
                                    "[%s] planning succeeded (%zu waypoints)",
                                    name_.c_str(),
                                    plan.trajectory_.joint_trajectory.points.size());
                    #else
                        RCLCPP_INFO(node_->get_logger(),
                                    "[%s] planning succeeded (%zu waypoints)",
                                    name_.c_str(),
                                    plan.trajectory.joint_trajectory.points.size());
                    #endif
                }
                else
                {
                    err_msg = "MoveIt2 plan failed (error_code=" +
                              std::to_string(ec.val) + ")";
                }
            }
        }
        catch (const std::exception& e)
        {
            err_msg = std::string("MoveGroupInterface exception: ") + e.what();
        }
        catch (...)
        {
            err_msg = "Unknown exception in MoveGroupInterface";
        }
    }
    else
    {
        err_msg = "Cancelled before planning";
    }

    if (!plan_ok)
    {
        RCLCPP_ERROR(node_->get_logger(), "[%s] %s", name_.c_str(), err_msg.c_str());
        {
            std::lock_guard<std::mutex> lk(msg_mutex_);
            plan_error_msg_ = err_msg;
        }
        plan_state_.store(PlanState::FAILED, std::memory_order_release);
        return;
    }

    if (cancel_flag_.load(std::memory_order_relaxed))
    {
        std::lock_guard<std::mutex> lk(msg_mutex_);
        plan_error_msg_ = "Cancelled after planning";
        plan_state_.store(PlanState::FAILED, std::memory_order_release);
        return;
    }

    // Prepare handoff to fr3_husky_joint_trajectory_controller
    if (!jtc_client_->wait_for_action_server(std::chrono::seconds(5)))
    {
        std::lock_guard<std::mutex> lk(msg_mutex_);
        plan_error_msg_ = "fr3_husky_joint_trajectory_controller not available";
        RCLCPP_ERROR(node_->get_logger(), "[%s] %s", name_.c_str(), plan_error_msg_.c_str());
        plan_state_.store(PlanState::FAILED, std::memory_order_release);
        return;
    }

    plan_state_.store(PlanState::READY, std::memory_order_release);

    // Wait until MoveToJoint has fully finished before sending the lower-priority
    // JTC goal. This avoids the controller consuming JTC's activate request while
    // MoveToJoint is still the active_server_.
    while (isActive() && !cancel_flag_.load(std::memory_order_relaxed))
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    if (!handoff_requested_.load(std::memory_order_acquire) ||
        cancel_flag_.load(std::memory_order_relaxed))
    {
        RCLCPP_INFO(node_->get_logger(),
                    "[%s] skipping JTC handoff because the goal did not finish successfully",
                    name_.c_str());
        return;
    }

    FJT::Goal jtc_goal;
    #if ROS_DISTRO == 22
        jtc_goal.trajectory = plan.trajectory_.joint_trajectory;
    #else
        jtc_goal.trajectory = plan.trajectory.joint_trajectory;
    #endif

    auto send_opts = rclcpp_action::Client<FJT>::SendGoalOptions();
    send_opts.goal_response_callback =
        [this](std::shared_ptr<GoalHandleFJT> gh)
        {
            if (!gh)
            {
                RCLCPP_ERROR(node_->get_logger(),
                             "[%s] fr3_husky_joint_trajectory_controller rejected handoff goal",
                             name_.c_str());
            }
            else
            {
                RCLCPP_INFO(node_->get_logger(),
                            "[%s] trajectory handed off to fr3_husky_joint_trajectory_controller",
                            name_.c_str());
            }
        };

    jtc_client_->async_send_goal(jtc_goal, send_opts);
}

// ============================================================
// Goal lifecycle
// ============================================================

bool MoveToJoint::acceptGoal(const ActionT::Goal& goal)
{
    if (goal.joint_names.empty())
    {
        RCLCPP_WARN(node_->get_logger(), "[%s] Reject: joint_names is empty", name_.c_str());
        return false;
    }
    if (goal.joint_names.size() != goal.target_positions.size())
    {
        RCLCPP_WARN(node_->get_logger(),
                    "[%s] Reject: joint_names.size()=%zu != target_positions.size()=%zu",
                    name_.c_str(),
                    goal.joint_names.size(), goal.target_positions.size());
        return false;
    }
    // Validate that every joint name belongs to the planning group.
    if (!valid_joint_prefixes_.empty())
    {
        for (const auto& jname : goal.joint_names)
        {
            bool ok = false;
            for (const auto& prefix : valid_joint_prefixes_)
            {
                if (jname.rfind(prefix, 0) == 0) { ok = true; break; }
            }
            if (!ok)
            {
                std::string valid;
                for (const auto& p : valid_joint_prefixes_) valid += p + "* ";
                RCLCPP_WARN(node_->get_logger(),
                            "[%s] Reject: joint '%s' not in group '%s' (valid: %s)",
                            name_.c_str(), jname.c_str(), planning_group_.c_str(),
                            valid.c_str());
                return false;
            }
        }
    }

    if (jtc_busy_.load(std::memory_order_relaxed))
    {
        RCLCPP_WARN(node_->get_logger(),
                    "[%s] Reject: fr3_husky_joint_trajectory_controller is already executing",
                    name_.c_str());
        return false;
    }
    return true;
}

void MoveToJoint::onGoalAccepted(const ActionT::Goal& goal)
{
    goal_joint_names_      = goal.joint_names;
    goal_target_positions_ = goal.target_positions;
    goal_vel_scale_ = (goal.max_velocity_scaling_factor > 0.0)
                      ? goal.max_velocity_scaling_factor : 0.1;
    goal_acc_scale_ = (goal.max_acceleration_scaling_factor > 0.0)
                      ? goal.max_acceleration_scaling_factor : 0.1;

    cancel_flag_.store(false, std::memory_order_relaxed);
    handoff_requested_.store(false, std::memory_order_relaxed);
    plan_state_.store(PlanState::PLANNING, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lk(msg_mutex_);
        plan_error_msg_.clear();
    }

    if (planning_thread_.joinable())
        planning_thread_.join();

    planning_thread_ = std::thread([this] {
        try
        {
            runPlanning();
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(node_->get_logger(),
                         "[%s] planning thread threw: %s", name_.c_str(), e.what());
            std::lock_guard<std::mutex> lk(msg_mutex_);
            plan_error_msg_ = e.what();
            plan_state_.store(PlanState::FAILED, std::memory_order_release);
        }
        catch (...)
        {
            RCLCPP_ERROR(node_->get_logger(),
                         "[%s] planning thread threw unknown exception", name_.c_str());
            std::lock_guard<std::mutex> lk(msg_mutex_);
            plan_error_msg_ = "Unknown exception in planning thread";
            plan_state_.store(PlanState::FAILED, std::memory_order_release);
        }
    });

    RCLCPP_INFO(node_->get_logger(), "[%s] goal accepted — planning started", name_.c_str());
}

void MoveToJoint::onStart()
{
    fr3_husky_model_updater_.setInitFromCurrent();
    q_hold_           = fr3_husky_model_updater_.q_total_;
    result_error_code_ = ActionT::Result::ERROR_PLAN_FAILED;
    RCLCPP_INFO(node_->get_logger(),
                "[%s] started, holding position during planning", name_.c_str());
}

// ============================================================
// Control loop
// ============================================================

MoveToJoint::ComputeResult MoveToJoint::compute(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/)
{
    const auto state = plan_state_.load(std::memory_order_acquire);

    if (state == PlanState::PLANNING)
    {
        writeHoldCommands();

        auto fb = std::make_shared<ActionT::Feedback>();
        fb->state          = 0;
        fb->progress       = 0.0;
        fb->status_message = "Planning trajectory with MoveIt2 ...";
        publishFeedback(fb);
        return ComputeResult::RUNNING;
    }

    if (state == PlanState::FAILED)
    {
        std::string msg;
        {
            std::lock_guard<std::mutex> lk(msg_mutex_);
            msg = plan_error_msg_;
        }
        RCLCPP_ERROR(node_->get_logger(), "[%s] aborting: %s", name_.c_str(), msg.c_str());
        return ComputeResult::ABORTED;
    }

    // READY — planning is done and the background thread is waiting to hand off
    // the trajectory once this server is no longer active.
    auto fb = std::make_shared<ActionT::Feedback>();
    fb->state          = 1;
    fb->progress       = 0.1;
    fb->status_message = "Trajectory planned; handing off to fr3_husky_joint_trajectory_controller";
    publishFeedback(fb);

    handoff_requested_.store(true, std::memory_order_release);
    result_error_code_ = 0;
    return ComputeResult::SUCCEEDED;
}

// ============================================================
// Stop / Result
// ============================================================

void MoveToJoint::onStop(StopReason reason)
{
    if (reason != StopReason::SUCCEEDED)
        cancel_flag_.store(true, std::memory_order_relaxed);

    if (reason != StopReason::SUCCEEDED)
        model_updater_.haltCommands();

    const char* rs = (reason == StopReason::CANCELED)  ? "canceled"  :
                     (reason == StopReason::SUCCEEDED)  ? "succeeded" :
                     (reason == StopReason::ABORTED)    ? "aborted"   : "none";
    RCLCPP_INFO(node_->get_logger(), "[%s] stopped (%s)", name_.c_str(), rs);
}

MoveToJoint::ResultPtr MoveToJoint::makeResult(StopReason reason)
{
    auto result = std::make_shared<ActionT::Result>();
    if (reason == StopReason::SUCCEEDED)
    {
        result->success    = true;
        result->message    = "Planning succeeded; trajectory ready for "
                             "fr3_husky_joint_trajectory_controller handoff";
        result->error_code = 0;
    }
    else if (reason == StopReason::CANCELED)
    {
        result->success    = false;
        result->message    = "Cancelled";
        result->error_code = 0;
    }
    else
    {
        result->success    = false;
        std::lock_guard<std::mutex> lk(msg_mutex_);
        result->message    = plan_error_msg_.empty() ? "Aborted" : plan_error_msg_;
        result->error_code = result_error_code_;
    }
    return result;
}

REGISTER_FR3_HUSKY_ACTION_SERVER(MoveToJoint, "fr3_husky_move_to_joint")

}  // namespace fr3_husky_controller::servers::fr3_husky

/*
# send goal 
ros2 action send_goal /fr3_husky_move_to_joint fr3_husky_msgs/action/MoveToJoint  \
    "{joint_names: [left_fr3_joint1, left_fr3_joint2, left_fr3_joint3, left_fr3_joint4, left_fr3_joint5, left_fr3_joint6, left_fr3_joint7],
    target_positions: [0., -0.785, 0.0, -2.356, 0.0, 1.571, 0.785],
    max_velocity_scaling_factor: 0.1,
    max_acceleration_scaling_factor: 0.1}"

ros2 action send_goal /fr3_husky_move_to_joint fr3_husky_msgs/action/MoveToJoint  \
    "{joint_names: [right_fr3_joint1, right_fr3_joint2, right_fr3_joint3, right_fr3_joint4, right_fr3_joint5, right_fr3_joint6, right_fr3_joint7],
    target_positions: [0., -0.785, 0.0, -2.356, 0.0, 1.571, 0.785],
    max_velocity_scaling_factor: 0.1,
    max_acceleration_scaling_factor: 0.1}"

ros2 action send_goal /fr3_husky_move_to_joint fr3_husky_msgs/action/MoveToJoint  \
    "{joint_names: [left_fr3_joint1, left_fr3_joint2, left_fr3_joint3, left_fr3_joint4, left_fr3_joint5, left_fr3_joint6, left_fr3_joint7, 
                    right_fr3_joint1, right_fr3_joint2, right_fr3_joint3, right_fr3_joint4, right_fr3_joint5, right_fr3_joint6, right_fr3_joint7],
    target_positions: [0., -0.785, 0.0, -2.356, 0.0, 1.571, 0.785,
                       0., -0.785, 0.0, -2.356, 0.0, 1.571, 0.785],
    max_velocity_scaling_factor: 0.1,
    max_acceleration_scaling_factor: 0.1}"
*/
