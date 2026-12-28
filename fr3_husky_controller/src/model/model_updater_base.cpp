#include "fr3_husky_controller/model/model_updater_base.hpp"

#include <algorithm>
#include <cmath>

namespace fr3_husky_controller
{

ModelUpdaterBase::~ModelUpdaterBase() = default;

int ModelUpdaterBase::jointNameToIndex(const std::string& iface_name)
{
    for (int joint_idx = 1; joint_idx <= FR3_DOF; ++joint_idx)
    {
        if (iface_name.find("joint" + std::to_string(joint_idx)) != std::string::npos)
        {
            return joint_idx - 1;  // 0-based index
        }
    }
    return -1;
}

void ModelUpdaterBase::setRobotHandles(RobotHandle&& robot_handle)
{
    robot_handle_ = std::move(robot_handle);
    torque_command_.assign(robot_handle_.mani_joints.size(), 0.0);
    torque_command_prev_ = torque_command_;
    torque_max_.resize(robot_handle_.mani_joints.size());
    for (size_t i = 0; i < torque_max_.size(); ++i)
    {
        const int joint_idx = jointNameToIndex(robot_handle_.mani_joints[i].command.get().get_name());
        torque_max_[i] = kMaxTorque[joint_idx >= 0 ? joint_idx : i % FR3_DOF];
    }
}

double ModelUpdaterBase::limitTorque(const size_t i, const double torque)
{
    const double max_change = kMaxTorqueRate * dt_;
    const double limited = torque_command_prev_[i] + std::clamp(std::clamp(torque, -torque_max_[i], torque_max_[i]) - torque_command_prev_[i], -max_change, max_change);
    torque_cut_max_ = std::max(torque_cut_max_, std::abs(torque - limited));
    torque_command_[i] = limited;
    return limited;
}

void ModelUpdaterBase::setInterfaceFlags(bool has_position_state_interface,
                                         bool has_velocity_state_interface,
                                         bool has_effort_state_interface,
                                         bool has_position_command_interface,
                                         bool has_velocity_command_interface,
                                         bool has_effort_command_interface)
{
    has_position_state_interface_ = has_position_state_interface;
    has_velocity_state_interface_ = has_velocity_state_interface;
    has_effort_state_interface_ = has_effort_state_interface;

    has_position_command_interface_ = has_position_command_interface;
    has_velocity_command_interface_ = has_velocity_command_interface;
    has_effort_command_interface_ = has_effort_command_interface;
}


bool ModelUpdaterBase::initialize(size_t num_robots,
                                  size_t manipulator_dof,
                                  double dt,
                                  const std::vector<std::string>& robot_names,
                                  const std::vector<std::string>& ee_names)
{
    num_robots_ = num_robots;
    manipulator_dof_ = manipulator_dof;
    dt_ = dt;
    robot_names_ = robot_names;
    ee_names_ = ee_names;

    halt_initialized_ = false;
    halt_position_.clear();

    is_configured_ = true;

    return true;
}

}  // namespace fr3_husky_controller
