// Copyright 2026 The Autoware Foundation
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

// A composable node shaped like an Autoware planner, for the bindings' own tests:
// - a callback subscription that republishes at once (event driven, like a downstream planner),
// - a subscription in a callback group no executor spins, read with take() from a ROS-time
//   timer (Autoware's InterProcessPollingSubscriber pattern, like path_generator).

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <limits>
#include <memory>

namespace autoware::testing::planning::test
{
class Doubler : public rclcpp::Node
{
public:
  explicit Doubler(const rclcpp::NodeOptions & options) : Node("doubler", options)
  {
    using std_msgs::msg::Float64;
    echo_pub_ = create_publisher<Float64>("~/output/echo", 1);
    timer_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("~/output/timer", 1);
    callback_sub_ =
      create_subscription<Float64>("~/input/value", 1, [this](Float64::ConstSharedPtr msg) {
        Float64 out;
        out.data = 2.0 * msg->data;
        echo_pub_->publish(out);
      });
    rclcpp::SubscriptionOptions polling;
    polling.callback_group =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    polled_sub_ =
      create_subscription<Float64>("~/input/polled", 1, [](Float64::ConstSharedPtr) {}, polling);
    const double rate = declare_parameter<double>("rate_hz", 10.0);
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Rate(rate).period(), [this]() {
      Float64 polled;
      rclcpp::MessageInfo info;
      if (polled_sub_->take(polled, info)) {
        last_polled_ = polled.data;
      }
      std_msgs::msg::Float64MultiArray out;
      out.data = {get_clock()->now().seconds(), 2.0 * last_polled_};
      timer_pub_->publish(out);
    });
  }

private:
  double last_polled_{std::numeric_limits<double>::quiet_NaN()};
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr echo_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr timer_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr callback_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr polled_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace autoware::testing::planning::test

RCLCPP_COMPONENTS_REGISTER_NODE(autoware::testing::planning::test::Doubler)
