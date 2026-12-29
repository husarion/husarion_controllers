// Copyright 2025 Husarion sp. z o.o.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "twist_mux_controller/twist_mux_controller.hpp"

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

#include <controller_interface/chainable_controller_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp/rclcpp.hpp>

namespace twist_mux_controller
{

TwistMuxController::TwistMuxController() : controller_interface::ChainableControllerInterface() {}

std::vector<std::string> TwistMuxController::resolve_command_interface_names() const
{
  if (params_.drive_controller.empty()) {
    if (params_.holonomic) {
      return {
        params_.command_interface_linear_x, params_.command_interface_linear_y,
        params_.command_interface_angular_z};
    }
    return {params_.command_interface_linear_x, params_.command_interface_angular_z};
  }

  const std::string prefix = params_.drive_controller + "/";
  const std::string suffix = std::string("/") + hardware_interface::HW_IF_VELOCITY;

  if (params_.holonomic) {
    return {
      prefix + "linear/x" + suffix, prefix + "linear/y" + suffix, prefix + "angular/z" + suffix};
  }

  // diff_drive_controller is the one upstream base controller that omits the axis from its
  // reference interfaces; mecanum_drive_controller and omni_wheel_drive_controller keep it.
  return {prefix + "linear" + suffix, prefix + "angular" + suffix};
}

controller_interface::InterfaceConfiguration TwistMuxController::command_interface_configuration()
  const
{
  controller_interface::InterfaceConfiguration command_interfaces_config;
  command_interfaces_config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  command_interfaces_config.names = resolve_command_interface_names();

  return command_interfaces_config;
}

controller_interface::InterfaceConfiguration TwistMuxController::state_interface_configuration()
  const
{
  std::vector<std::string> conf_names;
  return {controller_interface::interface_configuration_type::INDIVIDUAL, conf_names};
}

controller_interface::return_type TwistMuxController::update_reference_from_subscribers(
  const rclcpp::Time & time, const rclcpp::Duration &)
{
  std::string source = kSourceNotPublished;

  TwistStampedMsg::SharedPtr command_msg_ptr = nullptr;

  // TODO: Add a bit more logic that checks if multiple topics are being published at the same time
  // and sends a warning if so.
  std::uint8_t highest_priority = 0;
  bool locked = false;
  for (auto subscriber : cmd_vel_subscribers_) {
    if (subscriber->get_priority() >= highest_priority && !subscriber->timeout(time)) {
      command_msg_ptr = subscriber->get_velocity_command();
      source = subscriber->get_source_type();
      highest_priority = subscriber->get_priority();
      locked = subscriber->is_locked();
    }
  }

  // The locked source keeps its priority: letting a lower one through would move the robot while
  // somebody is trying to take over.
  if (locked) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 5000,
      "Ignoring '%s' commands: they were already being sent when the controller started. Send a "
      "zero velocity or stop sending for %ld s.",
      source.c_str(), static_cast<long>(TwistMsgSubscriber::kStartSilence.count()));
    command_msg_ptr = nullptr;
    source = kSourceNotPublished;
  }

  update_reference_interfaces(command_msg_ptr);

  // Publish the source of the cmd_vel
  if (cmd_vel_source_ != source) {
    cmd_vel_source_msg_.data = source;
    if (realtime_cmd_vel_source_publisher_->try_publish(cmd_vel_source_msg_)) {
      cmd_vel_source_ = source;
    }
  }

  return controller_interface::return_type::OK;
}

controller_interface::return_type TwistMuxController::update_and_write_commands(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  read_reference_values();

  auto result = std::vector<bool>();

  if (params_.holonomic) {
    result.push_back(command_interfaces_[0].set_value(reference_values_[0]));
    result.push_back(command_interfaces_[1].set_value(reference_values_[1]));
    result.push_back(command_interfaces_[2].set_value(reference_values_[2]));
  } else {
    result.push_back(command_interfaces_[0].set_value(reference_values_[0]));
    result.push_back(command_interfaces_[1].set_value(reference_values_[1]));
  }

  if (!std::all_of(result.begin(), result.end(), [](bool success) { return success; })) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Unable to set the command to one of the command handles!");
    return controller_interface::return_type::ERROR;
  }

  return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn TwistMuxController::on_init()
{
  try {
    param_listener_ = std::make_shared<ParamListener>(get_node());
    params_ = param_listener_->get_params();
  } catch (const std::exception & err) {
    RCLCPP_ERROR(this->get_node()->get_logger(), "Failed to load parameters: %s", err.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  rcl_interfaces::msg::ListParametersResult list = get_node()->list_parameters(
    {"cmd_vel_inputs"}, 10);

  for (const auto & prefix : list.prefixes) {
    if (!get_node()->has_parameter(prefix + ".topic")) {
      get_node()->declare_parameter(prefix + ".topic", get_source_from_prefix(prefix) + "/cmd_vel");
    }
    if (!get_node()->has_parameter(prefix + ".timeout")) {
      get_node()->declare_parameter(prefix + ".timeout", 0.5);
    }
    if (!get_node()->has_parameter(prefix + ".priority")) {
      get_node()->declare_parameter(prefix + ".priority", 0);
    }
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn TwistMuxController::on_configure(
  const rclcpp_lifecycle::State &)
{
  const auto reference_interfaces_size = params_.holonomic ? 3 : 2;
  reference_values_.assign(reference_interfaces_size, std::numeric_limits<double>::quiet_NaN());

  // Logged because a name that no controller exports only surfaces later, as a claim failure
  // during activation, and the message there does not say where the name came from.
  for (const auto & name : resolve_command_interface_names()) {
    RCLCPP_INFO(get_node()->get_logger(), "Forwarding commands to interface '%s'", name.c_str());
  }

  rcl_interfaces::msg::ListParametersResult list = get_node()->list_parameters(
    {"cmd_vel_inputs"}, 10);

  for (const auto & prefix : list.prefixes) {
    std::string topic;
    double timeout = 0;
    std::uint8_t priority = 0;

    get_node()->get_parameter(prefix + ".topic", topic);
    get_node()->get_parameter(prefix + ".timeout", timeout);
    get_node()->get_parameter(prefix + ".priority", priority);

    RCLCPP_DEBUG(
      get_node()->get_logger(), "Params for prefix: %s: topic: %s, timeout: %f, priority: %d",
      prefix.c_str(), topic.c_str(), timeout, priority);

    // TODO: Add a check if there are no multiple inputs with the same priority

    cmd_vel_subscribers_.push_back(std::make_shared<TwistMsgSubscriber>(
      this->get_node(), topic, get_source_from_prefix(prefix), timeout, priority));
  }

  cmd_vel_source_publisher_ = this->get_node()->create_publisher<StringMsg>(
    "~/source", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  realtime_cmd_vel_source_publisher_ =
    std::make_shared<realtime_tools::RealtimePublisher<StringMsg>>(cmd_vel_source_publisher_);

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn TwistMuxController::on_activate(
  const rclcpp_lifecycle::State &)
{
  for (const auto & subscriber : cmd_vel_subscribers_) {
    subscriber->lock_until_idle();
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn TwistMuxController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn TwistMuxController::on_cleanup(const rclcpp_lifecycle::State &)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn TwistMuxController::on_error(const rclcpp_lifecycle::State &)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
TwistMuxController::on_export_reference_interfaces_list()
{
  const std::vector<std::string> axes =
    params_.holonomic ? std::vector<std::string>{"linear/x", "linear/y", "angular/z"}
                      : std::vector<std::string>{"linear/x", "angular/z"};

  std::vector<hardware_interface::CommandInterface::SharedPtr> reference_interfaces;
  reference_interfaces.reserve(axes.size());
  for (const auto & axis : axes) {
    reference_interfaces.push_back(std::make_shared<hardware_interface::CommandInterface>(
      get_node()->get_name() + std::string("/") + axis, hardware_interface::HW_IF_VELOCITY));
  }

  return reference_interfaces;
}

void TwistMuxController::read_reference_values()
{
  for (std::size_t i = 0; i < reference_values_.size(); ++i) {
    if (const auto value = ordered_exported_reference_interfaces_[i]->get_optional()) {
      reference_values_[i] = *value;
    }
  }
}

void TwistMuxController::write_reference_values()
{
  for (std::size_t i = 0; i < reference_values_.size(); ++i) {
    std::ignore = ordered_exported_reference_interfaces_[i]->set_value(reference_values_[i]);
  }
}

void TwistMuxController::update_reference_interfaces(
  const TwistStampedMsg::SharedPtr & command_msg_ptr)
{
  if (command_msg_ptr == nullptr) {
    std::fill(reference_values_.begin(), reference_values_.end(), 0.0);
    write_reference_values();
    return;
  }

  auto commands = std::vector<double>();
  if (params_.holonomic) {
    commands = {
      command_msg_ptr->twist.linear.x, command_msg_ptr->twist.linear.y,
      command_msg_ptr->twist.angular.z};
  } else {
    commands = {command_msg_ptr->twist.linear.x, command_msg_ptr->twist.angular.z};
  }

  if (std::any_of(
        commands.begin(), commands.end(), [](double value) { return !std::isfinite(value); })) {
    RCLCPP_WARN_SKIPFIRST_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 1000,
      "Command message contains NaNs. Not updating reference interfaces.");
    return;
  }

  std::copy(commands.begin(), commands.end(), reference_values_.begin());
  write_reference_values();
}

std::string TwistMuxController::get_source_from_prefix(const std::string & prefix) const
{
  auto pos = prefix.rfind('.');
  if (pos != std::string::npos) {
    return prefix.substr(pos + 1);
  }

  return prefix;
}

}  // namespace twist_mux_controller

#include "class_loader/register_macro.hpp"

CLASS_LOADER_REGISTER_CLASS(
  twist_mux_controller::TwistMuxController, controller_interface::ChainableControllerInterface)
