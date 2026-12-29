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

#ifndef TWIST_MUX_CONTROLLER_TWIST_MSG_SUBSCRIBER
#define TWIST_MUX_CONTROLLER_TWIST_MSG_SUBSCRIBER

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <realtime_tools/realtime_buffer.hpp>

#include <geometry_msgs/msg/twist_stamped.hpp>

namespace twist_mux_controller
{

using TwistStampedMsg = geometry_msgs::msg::TwistStamped;

class TwistMsgSubscriber
{
public:
  // Steady, because the ROS time jumps when the robot synchronises its clock after boot.
  using SteadyClock = std::chrono::steady_clock;
  using SteadyTime = SteadyClock::time_point;

  // Longer than the 3 s between Fast DDS announcements, so a source that is already sending is
  // discovered before its silence counts.
  static constexpr std::chrono::seconds kStartSilence{5};

  TwistMsgSubscriber(
    rclcpp_lifecycle::LifecycleNode::SharedPtr node, const std::string & topic_name,
    const std::string & source_type, const float timeout = 0.5, const std::uint8_t priority = 0)
  : node_(std::move(node)),
    source_type_(source_type),
    cmd_vel_timeout_(rclcpp::Duration(std::chrono::milliseconds(static_cast<int>(timeout * 1000)))),
    priority_(priority)
  {
    if (auto node = node_.lock()) {
      subscriber_ = node->create_subscription<TwistStampedMsg>(
        topic_name, rclcpp::SystemDefaultsQoS(),
        std::bind(&TwistMsgSubscriber::velocity_command_callback, this, std::placeholders::_1));

      RCLCPP_INFO(
        node->get_logger(),
        "Created subscriber for topic '%s' with source type '%s' and priority %d",
        topic_name.c_str(), source_type_.c_str(), priority_);
    }
  }

  // Age is measured from local receipt, not header.stamp: a publisher whose clock runs ahead
  // would otherwise keep its last command alive past the timeout.
  bool timeout(const rclcpp::Time & time)
  {
    const auto * received = received_.readFromRT();

    if (received->msg == nullptr) {
      return true;
    }

    return (time - received->time) >= cmd_vel_timeout_;
  }

  // Refuses this source until it sends a zero velocity or stays silent for kStartSilence. Without
  // it a command that was already being sent would move the robot as soon as its computer is back.
  void lock_until_idle(const SteadyTime now = SteadyClock::now())
  {
    last_activity_ = now;
    locked_ = true;
  }

  bool is_locked() const { return locked_; }

  TwistStampedMsg::SharedPtr get_velocity_command() { return received_.readFromRT()->msg; }

  std::string get_source_type() const { return source_type_; }

  std::uint8_t get_priority() const { return priority_; }

protected:
  void velocity_command_callback(const TwistStampedMsg::SharedPtr msg)
  {
    // Before the stamp checks: a source whose messages are rejected is still sending.
    update_lock(*msg, SteadyClock::now());

    if (auto node = node_.lock()) {
      if ((msg->header.stamp.sec == 0) && (msg->header.stamp.nanosec == 0)) {
        RCLCPP_WARN_ONCE(
          node->get_logger(),
          "Received TwistStamped with zero timestamp for topic '%s', setting it to current "
          "time, this message will only be shown once",
          subscriber_->get_topic_name());
        msg->header.stamp = node->now();
      }

      const auto current_time_diff = node->now() - msg->header.stamp;

      if (cmd_vel_timeout_ != rclcpp::Duration::from_seconds(0.0)) {
        if (current_time_diff >= cmd_vel_timeout_) {
          RCLCPP_WARN(
            node->get_logger(),
            "Ignoring the received message for topic '%s' (timestamp %.10f) because it is older "
            "than the current time by %.10f seconds, which exceeds the allowed timeout (%.4f)",
            subscriber_->get_topic_name(), rclcpp::Time(msg->header.stamp).seconds(),
            current_time_diff.seconds(), cmd_vel_timeout_.seconds());
          return;
        }

        // In case systems are slightly out of sync, we can receive messages with a timestamp
        // in the future. They would still be valid as the negative value would be very small,
        // that's why we use a negative timeout check.
        if (current_time_diff <= rclcpp::Duration::from_seconds(-cmd_vel_timeout_.seconds())) {
          RCLCPP_WARN(
            node->get_logger(),
            "Ignoring the received message for topic '%s' (timestamp %.10f) because it is in the "
            "future by %.10f seconds, which exceeds the allowed timeout (%.4f)",
            subscriber_->get_topic_name(), rclcpp::Time(msg->header.stamp).seconds(),
            -current_time_diff.seconds(), cmd_vel_timeout_.seconds());
          return;
        }
      }

      received_.writeFromNonRT(ReceivedCommand{msg, node->now()});
    }
  }

  void update_lock(const TwistStampedMsg & msg, const SteadyTime now)
  {
    const auto & twist = msg.twist;
    const bool is_zero = twist.linear.x == 0.0 && twist.linear.y == 0.0 && twist.angular.z == 0.0;
    if (is_zero || now - last_activity_.load() >= kStartSilence) {
      locked_ = false;
    }
    last_activity_ = now;
  }

  std::weak_ptr<rclcpp_lifecycle::LifecycleNode> node_;

  const std::string source_type_;
  const rclcpp::Duration cmd_vel_timeout_;
  const std::uint8_t priority_;

  std::atomic<bool> locked_{false};
  std::atomic<SteadyTime> last_activity_{SteadyTime()};

  rclcpp::Subscription<TwistStampedMsg>::SharedPtr subscriber_;
  struct ReceivedCommand
  {
    TwistStampedMsg::SharedPtr msg;
    rclcpp::Time time;
  };

  realtime_tools::RealtimeBuffer<ReceivedCommand> received_{
    ReceivedCommand{nullptr, rclcpp::Time(0, 0, RCL_ROS_TIME)}};
};

}  // namespace twist_mux_controller

#endif  // TWIST_MUX_CONTROLLER_TWIST_MSG_SUBSCRIBER
