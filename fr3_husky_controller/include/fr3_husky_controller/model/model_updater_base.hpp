#pragma once

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <array>
#include <vector>

#include <Eigen/Eigen>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <franka_semantic_components/franka_robot_model.hpp>
#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/move.hpp>
#include <franka_msgs/action/homing.hpp>

#ifndef FR3_DOF
#define FR3_DOF 7
#endif

#ifndef WHEEL_PER_SIDE
#define WHEEL_PER_SIDE 2 // front, rear
#endif

namespace fr3_husky_controller
{

struct GripperClients
{
    rclcpp_action::Client<franka_msgs::action::Grasp>::SharedPtr   grasp;
    rclcpp_action::Client<franka_msgs::action::Move>::SharedPtr    move;
    rclcpp_action::Client<franka_msgs::action::Homing>::SharedPtr  homing;
};

struct JointHandle
{
    std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> state;
    std::reference_wrapper<hardware_interface::LoanedCommandInterface> command;
    
    explicit JointHandle(std::reference_wrapper<hardware_interface::LoanedCommandInterface> cmd)
    : command(cmd)
    {
    }
};

struct WheelHandle
{
    std::vector<std::reference_wrapper<const hardware_interface::LoanedStateInterface>> state; // position, velocity
    std::reference_wrapper<hardware_interface::LoanedCommandInterface> command; // only velocity
};

struct RobotHandle
{
  std::vector<JointHandle> mani_joints;

  std::vector<WheelHandle> left_wheels;
  std::vector<WheelHandle> right_wheels;

};

class ModelUpdaterBase
{
    public:
        virtual ~ModelUpdaterBase();

        void setNode(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node) { node_ = node; }
        void setInterfaceFlags(bool has_position_state_interface,
                               bool has_velocity_state_interface,
                               bool has_effort_state_interface,
                               bool has_position_command_interface,
                               bool has_velocity_command_interface,
                               bool has_effort_command_interface);
        virtual bool initialize(size_t num_robots,
                                size_t manipulator_dof,
                                double dt, 
                                const std::vector<std::string>& robot_names,
                                const std::vector<std::string>& ee_names);
        void setFrankaModel(std::vector<std::unique_ptr<franka_semantic_components::FrankaRobotModel>>* franka_robot_model) { franka_robot_model_ = franka_robot_model; }
        void setRobotHandles(RobotHandle&& robot_handle);
        void latchTorqueCommand() { torque_command_prev_ = torque_command_; } // once at the start of a control cycle
        virtual void updateJointStates() = 0;
        virtual void updateRobotData() = 0;
        virtual void haltCommands() = 0;
        virtual bool getHandlesReady() const = 0;

        const bool HasPositionStateInterface()   { return has_position_state_interface_; }
        const bool HasVelocityStateInterface()   { return has_velocity_state_interface_; }
        const bool HasEffortStateInterface()     { return has_effort_state_interface_; }
        const bool HasPositionCommandInterface() { return has_position_command_interface_; }
        const bool HasVelocityCommandInterface() { return has_velocity_command_interface_; }
        const bool HasEffortCommandInterface()   { return has_effort_command_interface_; }

        const double getDT() { return dt_; }

        // Reference consumed by the active joint-space controller.  This is
        // intentionally kept separate from command interfaces: effort control
        // still needs q_ref/qdot_ref for system-identification logging.
        void setJointReference(const Eigen::VectorXd& position,
                               const Eigen::VectorXd& velocity);
        void clearJointReference();
        bool hasValidJointReference() const { return joint_reference_valid_; }
        const Eigen::VectorXd& getJointReferencePosition() const
        {
            return joint_reference_position_;
        }
        const Eigen::VectorXd& getJointReferenceVelocity() const
        {
            return joint_reference_velocity_;
        }

        std::vector<std::unique_ptr<franka_semantic_components::FrankaRobotModel>>*getFrankaRobotModel() { return franka_robot_model_; }

    public:
        std::vector<std::string> robot_names_;
        std::vector<std::string> ee_names_;
        size_t num_robots_{0}; // number of FR3 arms

        // Gripper action clients (populated when hand is detected in URDF)
        bool has_hand_{false};
        std::map<std::string, GripperClients> gripper_clients_; // key: robot_name ("left"/"right")
        size_t manipulator_dof_{0};
        const size_t mobile_dof_{2};
        const size_t virtual_dof_{3};
        double dt_{0.0};
        const std::string arm_id_{"fr3"};
        double torque_cut_max_{0.0}; // [Nm] largest change of a joint's torque command by its limits


    protected:
        int jointNameToIndex(const std::string& iface_name);
        // torque command: every torque command is kept within the torque limit of the FR3 and the rate limit of its
        // hardware interface (franka::kMaxTorqueRate)
        static constexpr std::array<double, FR3_DOF> kMaxTorque{87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0}; // [Nm], without the gravity torque
        static constexpr double kMaxTorqueRate = 1000.0; // [Nm/s]
        double limitTorque(size_t i, double torque);     // torque command of the i-th manipulator joint handle
        std::vector<double> torque_max_;                 // torque limit of each manipulator joint handle
        std::vector<double> torque_command_;             // torque command of each manipulator joint handle
        std::vector<double> torque_command_prev_;        // that of the previous control cycle
        
    protected:
        rclcpp_lifecycle::LifecycleNode::SharedPtr node_;



        std::mutex robot_data_mutex_;
        
        bool is_configured_{false};
        Eigen::VectorXd joint_reference_position_;
        Eigen::VectorXd joint_reference_velocity_;
        bool joint_reference_valid_{false};
        bool halt_initialized_{false};
        std::map<std::string, double> halt_position_; // [joint_name][initial pos], for manipulator

        std::vector<std::unique_ptr<franka_semantic_components::FrankaRobotModel>>* franka_robot_model_{nullptr};
        RobotHandle robot_handle_;

        static constexpr size_t kPositionIndex         = 0;
        static constexpr size_t kVelocityIndex         = 1;
        static constexpr size_t kEffortIndex           = 2;
        static constexpr size_t kFeedbackPositionIndex = 0;
        static constexpr size_t kFeedbackVelocityIndex = 1;
        static constexpr size_t kFeedbackEffortIndex   = 2;

        bool has_position_state_interface_{false};
        bool has_velocity_state_interface_{false};
        bool has_effort_state_interface_{false};
        bool has_position_command_interface_{false};
        bool has_velocity_command_interface_{false};
        bool has_effort_command_interface_{false};

};

}  // namespace fr3_husky_controller
