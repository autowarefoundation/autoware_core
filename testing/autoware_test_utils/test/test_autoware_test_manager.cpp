// Copyright 2024 TIER IV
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

#include "autoware_test_utils/autoware_test_utils.hpp"

#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/string.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>

class RelayNode : public rclcpp::Node
{
public:
  RelayNode() : Node("relay_node")
  {
    subscription_ = this->create_subscription<std_msgs::msg::String>(
      "input_topic", 10, [this](const std_msgs::msg::String::ConstSharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "Received message: %s", msg->data.c_str());
        auto new_msg = std::make_shared<std_msgs::msg::String>();
        new_msg->data = msg->data;
        publisher_->publish(*new_msg);
      });

    publisher_ = this->create_publisher<std_msgs::msg::String>("output_topic", 10);
  }

private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
};

TEST(AutowareTestManagerTest, TestRelayNode)
{
  rclcpp::init(0, nullptr);

  const std::string input_topic_name = "input_topic";
  const std::string output_topic_name = "output_topic";

  // Setup target node and its test manager
  auto target_node = std::make_shared<RelayNode>();
  auto manager = std::make_shared<autoware::test_utils::AutowareTestManager>();

  // Setup subscriber for test manager
  std::string received_msg;
  manager->set_subscriber<std_msgs::msg::String>(
    "output_topic",
    [&received_msg](const std_msgs::msg::String::ConstSharedPtr msg) { received_msg = msg->data; });

  // Publish a message to the relay node
  std_msgs::msg::String msg;
  msg.data = "Hello, Relay!";
  manager->test_pub_msg<std_msgs::msg::String>(target_node, input_topic_name, msg);

  // Spin to process callbacks
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.spin_node_some(target_node);

  // Check that the message was relayed and received by the test node
  EXPECT_EQ(received_msg, "Hello, Relay!");
}

TEST(AutowareTestManagerTest, SpinsNodesInSeparateContexts)
{
  rclcpp::InitOptions init_options;
  init_options.auto_initialize_logging(false);
  auto first = std::make_shared<rclcpp::Context>();
  auto second = std::make_shared<rclcpp::Context>();
  first->init(0, nullptr, init_options);
  second->init(0, nullptr, init_options);

  auto test_node =
    std::make_shared<rclcpp::Node>("test_node", rclcpp::NodeOptions().context(first));
  auto target_node =
    std::make_shared<rclcpp::Node>("target_node", rclcpp::NodeOptions().context(second));
  bool test_called = false;
  bool target_called = false;
  const auto test_timer = test_node->create_wall_timer(
    std::chrono::milliseconds(0), [&test_called]() { test_called = true; });
  const auto target_timer = target_node->create_wall_timer(
    std::chrono::milliseconds(0), [&target_called]() { target_called = true; });

  autoware::test_utils::spinSomeNodes(test_node, target_node, 1);
  EXPECT_TRUE(test_called);
  EXPECT_TRUE(target_called);

  first->shutdown("test complete");
  second->shutdown("test complete");
}
