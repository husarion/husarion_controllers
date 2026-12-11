// Copyright 2026 Husarion S.A.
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

#include <chrono>
#include <memory>

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "twist_mux_controller/twist_msg_subscriber.hpp"

using twist_mux_controller::TwistMsgSubscriber;
using twist_mux_controller::TwistStampedMsg;

class TestTwistMsgSubscriber : public ::testing::Test
{
protected:
  static constexpr double kTimeout = 0.2;

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_twist_msg_subscriber");
    subscriber_ = std::make_unique<TwistMsgSubscriber>(node_, "cmd_vel", "test", kTimeout, 1);
    publisher_ = node_->create_publisher<TwistStampedMsg>("cmd_vel", rclcpp::SystemDefaultsQoS());
    executor_.add_node(node_->get_node_base_interface());
  }

  void TearDown() override { executor_.remove_node(node_->get_node_base_interface()); }

  bool PublishAndWait(const builtin_interfaces::msg::Time & stamp)
  {
    TwistStampedMsg msg;
    msg.header.stamp = stamp;
    msg.twist.linear.x = 0.5;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < deadline) {
      if (publisher_->get_subscription_count() > 0) {
        publisher_->publish(msg);
        executor_.spin_some(std::chrono::milliseconds(50));
        if (subscriber_->get_velocity_command() != nullptr) {
          return true;
        }
      }
      executor_.spin_some(std::chrono::milliseconds(10));
    }
    return false;
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::unique_ptr<TwistMsgSubscriber> subscriber_;
  rclcpp::Publisher<TwistStampedMsg>::SharedPtr publisher_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

TEST_F(TestTwistMsgSubscriber, TimesOutWithoutMessage)
{
  EXPECT_TRUE(subscriber_->timeout(node_->now()));
  EXPECT_EQ(subscriber_->get_velocity_command(), nullptr);
}

TEST_F(TestTwistMsgSubscriber, FreshMessageIsActive)
{
  ASSERT_TRUE(PublishAndWait(node_->now()));
  EXPECT_FALSE(subscriber_->timeout(node_->now()));
  EXPECT_DOUBLE_EQ(subscriber_->get_velocity_command()->twist.linear.x, 0.5);
}

TEST_F(TestTwistMsgSubscriber, FutureStampDoesNotExtendLifetime)
{
  const auto future_stamp = node_->now() + rclcpp::Duration::from_seconds(0.9 * kTimeout);
  ASSERT_TRUE(PublishAndWait(future_stamp));
  const auto received = node_->now();

  EXPECT_FALSE(subscriber_->timeout(received));
  EXPECT_TRUE(subscriber_->timeout(received + rclcpp::Duration::from_seconds(1.1 * kTimeout)));
}

TEST_F(TestTwistMsgSubscriber, ZeroStampIsAccepted)
{
  ASSERT_TRUE(PublishAndWait(builtin_interfaces::msg::Time()));
  EXPECT_FALSE(subscriber_->timeout(node_->now()));
}

TEST_F(TestTwistMsgSubscriber, StaleStampIsRejected)
{
  const auto stale_stamp = node_->now() - rclcpp::Duration::from_seconds(2.0 * kTimeout);
  EXPECT_FALSE(PublishAndWait(stale_stamp));
  EXPECT_TRUE(subscriber_->timeout(node_->now()));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
