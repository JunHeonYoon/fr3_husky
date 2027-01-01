#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Core>

#include <fr3_husky_msgs/action/joint_excitation.hpp>
#include <moveit_msgs/srv/get_position_fk.hpp>
#include <moveit_msgs/srv/get_state_validity.hpp>

#include <fr3_husky_controller/model/fr3_model_updater.hpp>
#include <fr3_husky_controller/servers/action_server_base.hpp>

namespace fr3_husky_controller::servers::fr3
{

class JointExcitation final : public ActionServerBase<fr3_husky_msgs::action::JointExcitation>
{
public:
    using ActionT = fr3_husky_msgs::action::JointExcitation;
    using Base = ActionServerBase<ActionT>;
    using ComputeResult = typename Base::ComputeResult;
    using StopReason = typename Base::StopReason;
    using ResultPtr = typename Base::ResultPtr;

    JointExcitation(const std::string& name, const NodePtr& node,
                    ModelUpdaterBase& model_updater);
    ~JointExcitation() override;

    int priority() const override { return 20; }
    bool allowPreemption() const override { return false; }

private:
    static constexpr size_t kMaxDof = 2 * FR3_DOF;

    enum class CollisionState : uint8_t { UNKNOWN, VALID, INVALID, UNAVAILABLE };
    enum class PreflightState : uint8_t { IDLE, REQUESTED, RUNNING, PASSED, FAILED };

    bool acceptGoal(const ActionT::Goal& goal) override;
    void onGoalAccepted(const ActionT::Goal& goal) override;
    void onStart() override;
    ComputeResult compute(const rclcpp::Time& time,
                          const rclcpp::Duration& period) override;
    void onStop(StopReason reason) override;
    ResultPtr makeResult(StopReason reason) override;

    Eigen::VectorXd expandVector(const std::vector<double>& values,
                                 const Eigen::VectorXd& defaults) const;
    double excitation(size_t joint, double elapsed) const;
    double referenceOffset(size_t joint, double elapsed) const;
    double referenceVelocity(size_t joint, double elapsed) const;
    double rampEnvelope(double elapsed) const;
    double rampEnvelopeDerivative(double elapsed) const;
    void makeHoldCommand(const Eigen::VectorXd& q, const Eigen::VectorXd& dq);
    void limitCommand(double dt);
    void updateWorkerObservation(const Eigen::VectorXd& q,
                                 const Eigen::VectorXd& dq,
                                 const Eigen::VectorXd& measured_torque,
                                 const Eigen::VectorXd& commanded_torque) noexcept;
    void publishWorkerFeedback();

    void collisionLoop();
    bool runTrajectoryPreflight();
    bool checkMoveItState(const std::array<double, kMaxDof>& q, bool preflight);
    bool checkWorkspaceBound(const std::array<double, kMaxDof>& q, bool preflight);

    FR3ModelUpdater& fr3_model_updater_;

    uint8_t excitation_type_{0};
    std::string active_arm_{"left"};
    std::string collision_group_{"dual_fr3_arm"};
    std::string workspace_frame_;
    std::vector<std::string> workspace_links_;
    double workspace_min_y_{0.0};
    double workspace_max_y_{0.0};
    double duration_{0.0};
    double ramp_time_{0.0};
    double max_position_deviation_{0.25};
    double max_tracking_error_{0.25};
    double max_velocity_{0.8};
    double elapsed_{0.0};
    uint64_t sample_count_{0};
    double collision_wait_elapsed_{0.0};
    double preflight_wait_elapsed_{0.0};

    Eigen::VectorXd q_start_;
    Eigen::VectorXd motion_amplitude_;
    Eigen::VectorXd torque_amplitude_;
    Eigen::VectorXd frequency_;
    Eigen::VectorXd end_frequency_;
    Eigen::VectorXd phase_;
    Eigen::VectorXd stiffness_;
    Eigen::VectorXd damping_;
    Eigen::VectorXd torque_limit_;
    Eigen::VectorXd previous_command_;
    Eigen::VectorXd command_;
    Eigen::VectorXd q_ref_;
    Eigen::VectorXd dq_ref_;
    bool auto_scale_motion_{true};
    double min_motion_scale_{0.25};
    std::atomic<double> applied_motion_scale_{1.0};
    std::string result_message_{"not started"};

    rclcpp::Client<moveit_msgs::srv::GetStateValidity>::SharedPtr collision_client_;
    rclcpp::Client<moveit_msgs::srv::GetPositionFK>::SharedPtr fk_client_;
    size_t active_dof_{0};
    std::array<std::atomic<double>, kMaxDof> latest_q_{};
    std::array<std::atomic<double>, kMaxDof> latest_dq_{};
    std::array<std::atomic<double>, kMaxDof> latest_measured_torque_{};
    std::array<std::atomic<double>, kMaxDof> latest_commanded_torque_{};
    std::array<std::string, kMaxDof> joint_names_{};
    std::atomic<double> latest_elapsed_{0.0};
    std::atomic<uint64_t> latest_samples_{0};
    std::atomic<bool> collision_monitor_active_{false};
    std::atomic<CollisionState> collision_state_{CollisionState::UNKNOWN};
    std::atomic<PreflightState> preflight_state_{PreflightState::IDLE};
    std::atomic<int64_t> collision_heartbeat_ns_{0};
    std::atomic<uint64_t> collision_checks_{0};
    std::atomic<uint64_t> preflight_checks_{0};
    std::atomic<bool> stop_thread_{false};
    int safety_cpu_affinity_{-1};
    std::thread collision_thread_;
};

}  // namespace fr3_husky_controller::servers::fr3
