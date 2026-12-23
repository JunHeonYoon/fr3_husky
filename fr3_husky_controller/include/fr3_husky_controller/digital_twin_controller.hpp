#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <fr3_husky_msgs/msg/digital_twin_command.hpp>
#include <fr3_husky_msgs/msg/digital_twin_state_batch.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <rclcpp/rclcpp.hpp>

namespace fr3_husky_controller
{

class DigitalTwinController final : public controller_interface::ControllerInterface
{
public:
  ~DigitalTwinController() override;
  [[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration()
    const override;
  [[nodiscard]] controller_interface::InterfaceConfiguration command_interface_configuration()
    const override;
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  static constexpr std::size_t kMaxDof = 32;
  struct CommandFrame
  {
    bool valid{false};
    std::uint64_t cycle_id{0};
    std::uint64_t monotonic_time_ns{0};
    std::size_t size{0};
    std::array<double, kMaxDof> effort{};
    std::array<double, kMaxDof> position{};
    std::array<double, kMaxDof> velocity{};
    std::array<double, kMaxDof> external_effort{};
  };
  static constexpr std::size_t kFeedbackQueueCapacity = 16384;
  struct FeedbackSample
  {
    std::int64_t stamp_ns{0};
    std::uint64_t simulation_cycle_id{0};
    std::uint64_t monotonic_time_ns{0};
    std::uint64_t command_cycle_id{0};
    std::uint64_t command_monotonic_time_ns{0};
    std::uint64_t command_age_ns{0};
    std::uint64_t dropped_command_count{0};
    bool command_valid{false};
    bool new_command_received{false};
    bool command_stale{false};
    std::size_t size{0};
    std::array<double, kMaxDof> position{};
    std::array<double, kMaxDof> velocity{};
    std::array<double, kMaxDof> measured_effort{};
    std::array<double, kMaxDof> commanded_effort{};
    std::array<double, kMaxDof> external_effort{};
    std::array<double, kMaxDof> applied_effort{};
  };

  static std::uint64_t monotonicNowNs();
  void commandCallback(const fr3_husky_msgs::msg::DigitalTwinCommand::SharedPtr message);
  void enqueueFeedback(
    const rclcpp::Time & time, std::uint64_t now_ns, const CommandFrame * frame,
    bool valid, bool advanced, std::uint64_t age_ns,
    const std::array<double, kMaxDof> & applied_effort);
  void startFeedbackPublisher();
  void stopFeedbackPublisher();
  void feedbackPublisherLoop();

  std::vector<std::string> joint_names_;
  std::string command_topic_;
  std::string feedback_log_topic_;
  std::size_t feedback_log_batch_size_{32};
  std::uint64_t stale_timeout_ns_{20'000'000};
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> commands_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> positions_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> velocities_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> efforts_;

  realtime_tools::RealtimeBuffer<CommandFrame> command_buffer_;
  rclcpp::Subscription<fr3_husky_msgs::msg::DigitalTwinCommand>::SharedPtr command_subscription_;
  rclcpp::Publisher<fr3_husky_msgs::msg::DigitalTwinStateBatch>::SharedPtr feedback_log_publisher_;
  std::array<FeedbackSample, kFeedbackQueueCapacity> feedback_queue_{};
  std::atomic<std::uint64_t> feedback_queue_write_{0};
  std::atomic<std::uint64_t> feedback_queue_read_{0};
  std::atomic<std::uint64_t> feedback_queue_dropped_{0};
  std::atomic<bool> feedback_publisher_running_{false};
  std::thread feedback_publisher_thread_;

  std::uint64_t simulation_cycle_id_{0};
  std::uint64_t last_command_cycle_id_{0};
  std::uint64_t dropped_command_count_{0};
};

}  // namespace fr3_husky_controller
