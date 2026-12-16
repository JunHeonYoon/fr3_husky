#include "fr3_husky_controller/digital_twin_controller.hpp"

#include <algorithm>
#include <chrono>
#include <time.h>

#include <controller_interface/helpers.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace fr3_husky_controller
{

DigitalTwinController::~DigitalTwinController()
{
  stopFeedbackPublisher();
}

controller_interface::InterfaceConfiguration
DigitalTwinController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration configuration;
  configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : joint_names_)
  {
    configuration.names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
    configuration.names.push_back(joint + "/" + hardware_interface::HW_IF_VELOCITY);
    configuration.names.push_back(joint + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return configuration;
}

controller_interface::InterfaceConfiguration
DigitalTwinController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration configuration;
  configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : joint_names_)
  {
    configuration.names.push_back(joint + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return configuration;
}

controller_interface::CallbackReturn DigitalTwinController::on_init()
{
  try
  {
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::string>("command_topic", "/digital_twin/command");
    auto_declare<std::string>("feedback_log_topic", "twin/feedback_batch");
    auto_declare<int>("feedback_log_batch_size", 32);
    auto_declare<int>("stale_timeout_ms", 20);
  }
  catch (const std::exception & exception)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to declare twin parameters: %s",
      exception.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn DigitalTwinController::on_configure(
  const rclcpp_lifecycle::State &)
{
  stopFeedbackPublisher();
  joint_names_ = get_node()->get_parameter("joints").as_string_array();
  command_topic_ = get_node()->get_parameter("command_topic").as_string();
  feedback_log_topic_ = get_node()->get_parameter("feedback_log_topic").as_string();
  const auto feedback_batch_size =
    get_node()->get_parameter("feedback_log_batch_size").as_int();
  const auto stale_ms = get_node()->get_parameter("stale_timeout_ms").as_int();
  if (joint_names_.empty() || joint_names_.size() > kMaxDof || stale_ms <= 0 ||
    feedback_batch_size <= 0 || feedback_batch_size > 1024)
  {
    RCLCPP_ERROR(get_node()->get_logger(),
      "Invalid digital twin parameters: joints=%zu (max=%zu), stale_timeout_ms=%ld",
      joint_names_.size(), kMaxDof, static_cast<long>(stale_ms));
    return controller_interface::CallbackReturn::ERROR;
  }
  stale_timeout_ns_ = static_cast<std::uint64_t>(stale_ms) * 1'000'000ULL;
  feedback_log_batch_size_ = static_cast<std::size_t>(feedback_batch_size);
  command_buffer_.writeFromNonRT(CommandFrame{});

  auto command_qos = rclcpp::QoS(rclcpp::KeepLast(64)).best_effort().durability_volatile();
  command_subscription_ = get_node()->create_subscription<fr3_husky_msgs::msg::DigitalTwinCommand>(
    command_topic_, command_qos,
    std::bind(&DigitalTwinController::commandCallback, this, std::placeholders::_1));

  auto log_qos = rclcpp::QoS(rclcpp::KeepLast(16)).reliable().durability_volatile();
  feedback_log_publisher_ =
    get_node()->create_publisher<fr3_husky_msgs::msg::DigitalTwinStateBatch>(
      feedback_log_topic_, log_qos);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn DigitalTwinController::on_activate(
  const rclcpp_lifecycle::State &)
{
  commands_.clear();
  positions_.clear();
  velocities_.clear();
  efforts_.clear();
  const bool interfaces_ok =
    controller_interface::get_ordered_interfaces(
      command_interfaces_, joint_names_, hardware_interface::HW_IF_EFFORT, commands_) &&
    controller_interface::get_ordered_interfaces(
      state_interfaces_, joint_names_, hardware_interface::HW_IF_POSITION, positions_) &&
    controller_interface::get_ordered_interfaces(
      state_interfaces_, joint_names_, hardware_interface::HW_IF_VELOCITY, velocities_) &&
    controller_interface::get_ordered_interfaces(
      state_interfaces_, joint_names_, hardware_interface::HW_IF_EFFORT, efforts_);
  if (!interfaces_ok || commands_.size() != joint_names_.size() ||
    positions_.size() != joint_names_.size() || velocities_.size() != joint_names_.size() ||
    efforts_.size() != joint_names_.size())
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Could not order all digital twin interfaces.");
    return controller_interface::CallbackReturn::ERROR;
  }
  for (auto & command : commands_)
  {
    command.get().set_value(0.0);
  }
  simulation_cycle_id_ = 0;
  last_command_cycle_id_ = 0;
  dropped_command_count_ = 0;
  startFeedbackPublisher();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn DigitalTwinController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  stopFeedbackPublisher();
  for (auto & command : commands_)
  {
    command.get().set_value(0.0);
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type DigitalTwinController::update(
  const rclcpp::Time & time, const rclcpp::Duration &)
{
  const auto now_ns = monotonicNowNs();
  const CommandFrame * frame = command_buffer_.readFromRT();
  const bool valid = frame != nullptr && frame->valid && frame->size == joint_names_.size();
  const bool advanced = valid && frame->cycle_id != last_command_cycle_id_;
  if (advanced && last_command_cycle_id_ != 0 && frame->cycle_id > last_command_cycle_id_ + 1)
  {
    dropped_command_count_ += frame->cycle_id - last_command_cycle_id_ - 1;
  }
  const std::uint64_t age_ns = valid && now_ns >= frame->monotonic_time_ns ?
    now_ns - frame->monotonic_time_ns : 0;

  // Zero-order hold is valid only inside the bounded freshness window.  Keep
  // the last received command in feedback for diagnosis, but apply zero torque
  // when the live stream is invalid or stale.
  const bool command_usable = valid && age_ns <= stale_timeout_ns_;
  std::array<double, kMaxDof> applied_effort{};
  for (std::size_t i = 0; i < commands_.size(); ++i)
  {
    applied_effort[i] = command_usable ? frame->effort[i] : 0.0;
    commands_[i].get().set_value(applied_effort[i]);
  }
  enqueueFeedback(
    time, now_ns, frame, valid, advanced, age_ns, applied_effort);
  if (advanced)
  {
    last_command_cycle_id_ = frame->cycle_id;
  }
  ++simulation_cycle_id_;
  return controller_interface::return_type::OK;
}

void DigitalTwinController::enqueueFeedback(
  const rclcpp::Time & time, std::uint64_t now_ns, const CommandFrame * frame,
  bool valid, bool advanced, std::uint64_t age_ns,
  const std::array<double, kMaxDof> & applied_effort)
{
  if (!feedback_log_publisher_ ||
    !feedback_publisher_running_.load(std::memory_order_relaxed)) return;
  FeedbackSample sample;
  sample.stamp_ns = time.nanoseconds();
  sample.simulation_cycle_id = simulation_cycle_id_;
  sample.monotonic_time_ns = now_ns;
  sample.command_cycle_id = valid ? frame->cycle_id : 0;
  sample.command_monotonic_time_ns = valid ? frame->monotonic_time_ns : 0;
  sample.command_age_ns = age_ns;
  sample.dropped_command_count = dropped_command_count_;
  sample.command_valid = valid;
  sample.new_command_received = advanced;
  sample.command_stale = !valid || age_ns > stale_timeout_ns_;
  sample.size = joint_names_.size();
  for (std::size_t i = 0; i < sample.size; ++i)
  {
    sample.position[i] = positions_[i].get().get_value();
    sample.velocity[i] = velocities_[i].get().get_value();
    sample.measured_effort[i] = efforts_[i].get().get_value();
    sample.commanded_effort[i] = valid ? frame->effort[i] : 0.0;
    sample.external_effort[i] = valid ? frame->external_effort[i] : 0.0;
    sample.applied_effort[i] = applied_effort[i];
  }
  const auto write = feedback_queue_write_.load(std::memory_order_relaxed);
  const auto read = feedback_queue_read_.load(std::memory_order_acquire);
  if (write - read >= kFeedbackQueueCapacity)
  {
    feedback_queue_dropped_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  feedback_queue_[write % kFeedbackQueueCapacity] = sample;
  feedback_queue_write_.store(write + 1, std::memory_order_release);
}

void DigitalTwinController::startFeedbackPublisher()
{
  if (!feedback_log_publisher_ || feedback_publisher_running_.exchange(true)) return;
  feedback_queue_write_.store(0, std::memory_order_relaxed);
  feedback_queue_read_.store(0, std::memory_order_relaxed);
  feedback_queue_dropped_.store(0, std::memory_order_relaxed);
  feedback_publisher_thread_ = std::thread(&DigitalTwinController::feedbackPublisherLoop, this);
}

void DigitalTwinController::stopFeedbackPublisher()
{
  feedback_publisher_running_.store(false, std::memory_order_release);
  if (feedback_publisher_thread_.joinable()) feedback_publisher_thread_.join();
  const auto dropped = feedback_queue_dropped_.load(std::memory_order_relaxed);
  if (dropped > 0 && get_node())
  {
    RCLCPP_WARN(get_node()->get_logger(),
      "Twin feedback SPSC queue dropped %lu controller samples.",
      static_cast<unsigned long>(dropped));
  }
}

void DigitalTwinController::feedbackPublisherLoop()
{
  fr3_husky_msgs::msg::DigitalTwinStateBatch message;
  message.controller_name = get_node()->get_name();
  message.joint_names = joint_names_;
  while (feedback_publisher_running_.load(std::memory_order_acquire) ||
    feedback_queue_read_.load(std::memory_order_relaxed) <
      feedback_queue_write_.load(std::memory_order_acquire))
  {
    auto read = feedback_queue_read_.load(std::memory_order_relaxed);
    const auto write = feedback_queue_write_.load(std::memory_order_acquire);
    if (read == write)
    {
      std::this_thread::sleep_for(std::chrono::microseconds(100));
      continue;
    }
    if (feedback_publisher_running_.load(std::memory_order_acquire) &&
      write - read < feedback_log_batch_size_)
    {
      std::this_thread::sleep_for(std::chrono::microseconds(200));
      continue;
    }
    const auto count = static_cast<std::size_t>(std::min<std::uint64_t>(
      write - read, feedback_log_batch_size_));
    const auto flat_size = count * joint_names_.size();
    message.sample_count = static_cast<std::uint32_t>(count);
    message.cumulative_samples_dropped =
      feedback_queue_dropped_.load(std::memory_order_relaxed);
    message.sample_stamp.resize(count);
    message.simulation_cycle_id.resize(count);
    message.monotonic_time_ns.resize(count);
    message.command_cycle_id.resize(count);
    message.command_monotonic_time_ns.resize(count);
    message.command_age_ns.resize(count);
    message.dropped_command_count.resize(count);
    message.command_valid.resize(count);
    message.new_command_received.resize(count);
    message.command_stale.resize(count);
    message.position.resize(flat_size);
    message.velocity.resize(flat_size);
    message.measured_effort.resize(flat_size);
    message.commanded_effort.resize(flat_size);
    message.external_effort.resize(flat_size);
    message.applied_effort.resize(flat_size);
    for (std::size_t batch_index = 0; batch_index < count; ++batch_index)
    {
      const auto & sample =
        feedback_queue_[(read + batch_index) % kFeedbackQueueCapacity];
      message.sample_stamp[batch_index] = rclcpp::Time(sample.stamp_ns);
      message.simulation_cycle_id[batch_index] = sample.simulation_cycle_id;
      message.monotonic_time_ns[batch_index] = sample.monotonic_time_ns;
      message.command_cycle_id[batch_index] = sample.command_cycle_id;
      message.command_monotonic_time_ns[batch_index] = sample.command_monotonic_time_ns;
      message.command_age_ns[batch_index] = sample.command_age_ns;
      message.dropped_command_count[batch_index] =
        sample.dropped_command_count;
      message.command_valid[batch_index] = sample.command_valid;
      message.new_command_received[batch_index] = sample.new_command_received;
      message.command_stale[batch_index] = sample.command_stale;
      for (std::size_t i = 0; i < sample.size; ++i)
      {
        const auto flat_index = batch_index * joint_names_.size() + i;
        message.position[flat_index] = sample.position[i];
        message.velocity[flat_index] = sample.velocity[i];
        message.measured_effort[flat_index] = sample.measured_effort[i];
        message.commanded_effort[flat_index] = sample.commanded_effort[i];
        message.external_effort[flat_index] = sample.external_effort[i];
        message.applied_effort[flat_index] = sample.applied_effort[i];
      }
    }
    message.stamp = message.sample_stamp.back();
    feedback_log_publisher_->publish(message);
    feedback_queue_read_.store(read + count, std::memory_order_release);
  }
}

std::uint64_t DigitalTwinController::monotonicNowNs()
{
  struct timespec stamp;
  clock_gettime(CLOCK_MONOTONIC, &stamp);
  return static_cast<std::uint64_t>(stamp.tv_sec) * 1'000'000'000ULL +
    static_cast<std::uint64_t>(stamp.tv_nsec);
}

void DigitalTwinController::commandCallback(
  const fr3_husky_msgs::msg::DigitalTwinCommand::SharedPtr message)
{
  CommandFrame frame;
  frame.cycle_id = message->cycle_id;
  frame.monotonic_time_ns = message->monotonic_time_ns;
  frame.size = joint_names_.size();
  if (message->joint_names.size() != message->commanded_effort.size() ||
    message->joint_names.size() != message->position.size() ||
    message->joint_names.size() != message->velocity.size() ||
    message->joint_names.size() != message->external_effort.size())
  {
    command_buffer_.writeFromNonRT(frame);
    return;
  }
  for (std::size_t i = 0; i < joint_names_.size(); ++i)
  {
    const auto iterator = std::find(
      message->joint_names.begin(), message->joint_names.end(), joint_names_[i]);
    if (iterator == message->joint_names.end())
    {
      command_buffer_.writeFromNonRT(frame);
      return;
    }
    const auto index = static_cast<std::size_t>(
      std::distance(message->joint_names.begin(), iterator));
    frame.effort[i] = message->commanded_effort[index];
    frame.position[i] = message->position[index];
    frame.velocity[i] = message->velocity[index];
    frame.external_effort[i] = message->external_effort[index];
  }
  frame.valid = true;
  command_buffer_.writeFromNonRT(frame);
}

}  // namespace fr3_husky_controller

PLUGINLIB_EXPORT_CLASS(
  fr3_husky_controller::DigitalTwinController, controller_interface::ControllerInterface)
