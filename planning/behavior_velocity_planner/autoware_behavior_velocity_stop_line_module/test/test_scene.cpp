// Copyright 2024 TIER IV, Inc.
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

#include "../src/scene.hpp"

#include <autoware/behavior_velocity_planner_common/planner_data.hpp>
#include <autoware_utils_system/get_package_share_path.hpp>
#include <rclcpp/node.hpp>

#include <autoware_internal_planning_msgs/msg/path_point_with_lane_id.hpp>

#include <gtest/gtest.h>

#include <memory>
#include <optional>
#include <string>
#include <tuple>

using autoware::behavior_velocity_planner::StopLineModule;

namespace
{
geometry_msgs::msg::Point make_geom_point(const double x, const double y)
{
  geometry_msgs::msg::Point point;
  point.x = x;
  point.y = y;
  return point;
}

autoware_internal_planning_msgs::msg::PathPointWithLaneId make_path_point(
  const double x, const double y)
{
  autoware_internal_planning_msgs::msg::PathPointWithLaneId point;
  point.point.pose.position = make_geom_point(x, y);
  point.lane_ids = {0};
  return point;
}
}  // namespace

class StopLineModuleTest : public ::testing::Test
{
protected:
  // Set up the test case
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    rclcpp::NodeOptions options;
    options.arguments(
      {"--ros-args", "--params-file",
       autoware_utils_system::get_package_share_path("autoware_behavior_velocity_planner_common")
           .string() +
         "/config/behavior_velocity_planner_common.param.yaml",
       "--params-file",
       autoware_utils_system::get_package_share_path("autoware_test_utils").string() +
         "/config/test_vehicle_info.param.yaml"});
    node_ = std::make_shared<rclcpp::Node>("test_node", options);

    // Initialize parameters, logger, and clock
    planner_param_.stop_margin = 0.5;
    planner_param_.required_stop_duration_sec = 2.0;
    planner_param_.hold_stop_margin_distance = 0.5;

    planner_data_ = std::make_shared<autoware::behavior_velocity_planner::PlannerData>(*node_);
    planner_data_->vehicle_info_.max_longitudinal_offset_m = 1.0;

    stop_line_ = lanelet::ConstLineString3d(
      lanelet::utils::getId(), {lanelet::Point3d(lanelet::utils::getId(), 7.0, -1.0, 0.0),
                                lanelet::Point3d(lanelet::utils::getId(), 7.0, 1.0, 0.0)});

    path_.points = {make_path_point(0.0, 0.0), make_path_point(1.0, 0.0), make_path_point(2.0, 0.0),
                    make_path_point(3.0, 0.0), make_path_point(4.0, 0.0), make_path_point(5.0, 0.0),
                    make_path_point(6.0, 0.0), make_path_point(7.0, 0.0), make_path_point(8.0, 0.0),
                    make_path_point(9.0, 0.0), make_path_point(10.0, 0.0)};
    path_.left_bound = {make_geom_point(0.0, 1.0), make_geom_point(10.0, 1.0)};
    path_.right_bound = {make_geom_point(0.0, -1.0), make_geom_point(10.0, -1.0)};

    trajectory_ = *StopLineModule::Trajectory::Builder{}.build(path_.points);

    clock_ = std::make_shared<rclcpp::Clock>();

    module_ = std::make_shared<StopLineModule>(
      1, stop_line_, 0, planner_param_, rclcpp::get_logger("test_logger"), clock_,
      std::make_shared<autoware_utils_debug::TimeKeeper>(),
      std::make_shared<autoware::planning_factor_interface::PlanningFactorInterface>(
        node_.get(), "test_stopline"));

    module_->setPlannerData(planner_data_);
  }

  void TearDown() override { rclcpp::shutdown(); }

  autoware_internal_planning_msgs::msg::PathWithLaneId path_;
  StopLineModule::Trajectory trajectory_;
  StopLineModule::PlannerParam planner_param_{};
  lanelet::ConstLineString3d stop_line_;
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<StopLineModule> module_;
  std::shared_ptr<autoware::behavior_velocity_planner::PlannerData> planner_data_;

  rclcpp::Node::SharedPtr node_;
};

TEST_F(StopLineModuleTest, TestGetEgoAndStopPoint)
{
  // Prepare parameters

  geometry_msgs::msg::Pose ego_pose;
  ego_pose.position.x = 5.0;
  ego_pose.position.y = 1.0;

  {  // Test for APPROACH state
    // Execute the function
    const auto [ego_s, stop_point_s] =
      module_->getEgoAndStopPoint(trajectory_, path_, ego_pose, StopLineModule::State::APPROACH);

    // Verify results
    EXPECT_DOUBLE_EQ(ego_s, 5.0);
    EXPECT_DOUBLE_EQ(stop_point_s.value(), 7.0 - 0.5 - 1.0);
  }

  {  // Test for STOPPED state
    const auto [ego_s, stop_point_s] =
      module_->getEgoAndStopPoint(trajectory_, path_, ego_pose, StopLineModule::State::STOPPED);

    EXPECT_TRUE(stop_point_s.has_value());
    EXPECT_DOUBLE_EQ(ego_s, 5.0);
    EXPECT_DOUBLE_EQ(stop_point_s.value(), 5.0);
  }
}

TEST_F(StopLineModuleTest, TestUpdateStateAndStoppedTime)
{
  StopLineModule::State state = StopLineModule::State::APPROACH;
  std::optional<rclcpp::Time> stopped_time;
  double distance_to_stop_point = 0.1;
  bool is_vehicle_stopped = true;

  // Simulate clock progression
  auto test_start_time = clock_->now();
  stopped_time = test_start_time;

  // Execute the function
  module_->updateStateAndStoppedTime(
    &state, &stopped_time, test_start_time, distance_to_stop_point, is_vehicle_stopped);

  // Verify state transition to STOPPED
  EXPECT_EQ(state, StopLineModule::State::STOPPED);
  EXPECT_TRUE(stopped_time.has_value());

  // Simulate time elapsed to exceed stop duration
  auto now = test_start_time + rclcpp::Duration::from_seconds(3.0);
  module_->updateStateAndStoppedTime(
    &state, &stopped_time, now, distance_to_stop_point, is_vehicle_stopped);

  // Verify state transition to START
  EXPECT_EQ(state, StopLineModule::State::START);
  EXPECT_FALSE(stopped_time.has_value());

  // Test different combinations of state transitions

  // Case 1: APPROACH state with non-stopped vehicle
  {
    StopLineModule::State state = StopLineModule::State::APPROACH;
    std::optional<rclcpp::Time> stopped_time;
    double distance_to_stop_point = 0.1;
    bool is_vehicle_stopped = false;  // Vehicle is not stopped

    auto test_time = clock_->now();

    module_->updateStateAndStoppedTime(
      &state, &stopped_time, test_time, distance_to_stop_point, is_vehicle_stopped);

    // Should remain in APPROACH state
    EXPECT_EQ(state, StopLineModule::State::APPROACH);
    EXPECT_FALSE(stopped_time.has_value());
  }

  // Case 2: APPROACH state with distance too far
  {
    StopLineModule::State state = StopLineModule::State::APPROACH;
    std::optional<rclcpp::Time> stopped_time;
    double distance_to_stop_point = 2.0;  // Distance is far enough
    bool is_vehicle_stopped = true;

    auto test_time = clock_->now();

    module_->updateStateAndStoppedTime(
      &state, &stopped_time, test_time, distance_to_stop_point, is_vehicle_stopped);

    // Should remain in APPROACH state
    EXPECT_EQ(state, StopLineModule::State::APPROACH);
    EXPECT_FALSE(stopped_time.has_value());
  }

  // Case 3: Vehicle starts moving from STOPPED state
  {
    StopLineModule::State state = StopLineModule::State::STOPPED;
    std::optional<rclcpp::Time> stopped_time = clock_->now();
    double distance_to_stop_point = 0.1;
    bool is_vehicle_stopped = false;  // Vehicle starts moving

    auto test_time = clock_->now();

    module_->updateStateAndStoppedTime(
      &state, &stopped_time, test_time, distance_to_stop_point, is_vehicle_stopped);

    // In actual code, when vehicle starts moving, state remains STOPPED until stop time is long
    // enough So we expect the state to still be STOPPED and stopped_time to still exist
    EXPECT_EQ(state, StopLineModule::State::STOPPED);
    EXPECT_TRUE(stopped_time.has_value());
  }
}

TEST_F(StopLineModuleTest, TestCreateDebugMarkerArray)
{
  // This test verifies that createDebugMarkerArray returns an empty marker array
  auto markers = module_->createDebugMarkerArray();
  EXPECT_EQ(markers.markers.size(), 0);
}

TEST_F(StopLineModuleTest, TestCreateVirtualWalls)
{
  // Test the virtual walls creation functionality
  auto virtual_walls = module_->createVirtualWalls();
  // Since no processing has been done, we expect no virtual walls
  EXPECT_EQ(virtual_walls.size(), 0);

  // Set debug data and verify wall creation
  StopLineModule::DebugData debug_data;
  geometry_msgs::msg::Pose stop_pose;
  stop_pose.position.x = 7.0;
  stop_pose.position.y = 0.0;

  module_->updateDebugData(&debug_data, stop_pose, StopLineModule::State::APPROACH);

  // Verify debug data was updated correctly
  EXPECT_TRUE(debug_data.stop_pose.has_value());
  EXPECT_DOUBLE_EQ(debug_data.stop_pose->position.x, stop_pose.position.x);
  EXPECT_DOUBLE_EQ(debug_data.stop_pose->position.y, stop_pose.position.y);
  EXPECT_DOUBLE_EQ(
    debug_data.base_link2front, planner_data_->vehicle_info_.max_longitudinal_offset_m);
}

TEST_F(StopLineModuleTest, TestGetEgoAndStopPointStartState)
{
  // Test with START state (should return no stop point)
  geometry_msgs::msg::Pose ego_pose;
  ego_pose.position.x = 5.0;
  ego_pose.position.y = 0.0;

  const auto [ego_s, stop_point_s] =
    module_->getEgoAndStopPoint(trajectory_, path_, ego_pose, StopLineModule::State::START);

  EXPECT_DOUBLE_EQ(ego_s, 5.0);
  EXPECT_FALSE(stop_point_s.has_value());
}

TEST_F(StopLineModuleTest, TestModifyPathVelocity)
{
  // Create a copy of the path to modify
  auto test_path = path_;

  // Setup odometry data
  auto odometry = std::make_shared<geometry_msgs::msg::PoseStamped>();
  odometry->pose.position.x = 5.0;
  odometry->pose.position.y = 0.0;
  planner_data_->current_odometry = odometry;

  // Create and set velocity data
  auto velocity = std::make_shared<geometry_msgs::msg::TwistStamped>();
  velocity->twist.linear.x = 0.0;  // Stopped
  planner_data_->current_velocity = velocity;

  EXPECT_TRUE(module_->modifyPathVelocity(&test_path));
  EXPECT_GT(test_path.points.size(), 0);
}

TEST_F(StopLineModuleTest, TestUpdateDebugData)
{
  // Test debug data update for different states

  // First, set debug_data members
  StopLineModule::DebugData debug_data;
  debug_data.base_link2front = planner_data_->vehicle_info_.max_longitudinal_offset_m;

  geometry_msgs::msg::Pose stop_pose;
  stop_pose.position.x = 7.0;
  stop_pose.position.y = 0.0;

  // APPROACH state
  module_->updateDebugData(&debug_data, stop_pose, StopLineModule::State::APPROACH);
  EXPECT_TRUE(debug_data.stop_pose.has_value());
  EXPECT_DOUBLE_EQ(debug_data.stop_pose->position.x, stop_pose.position.x);

  // Reinitialize debug_data to test STOPPED state
  StopLineModule::DebugData debug_data2;
  debug_data2.base_link2front = planner_data_->vehicle_info_.max_longitudinal_offset_m;
  debug_data2.stop_pose = stop_pose;  // Must manually set stop_pose

  // STOPPED state
  module_->updateDebugData(&debug_data2, stop_pose, StopLineModule::State::STOPPED);
  EXPECT_TRUE(debug_data2.stop_pose.has_value());

  // Reinitialize debug_data to test START state
  StopLineModule::DebugData debug_data3;
  debug_data3.base_link2front = planner_data_->vehicle_info_.max_longitudinal_offset_m;
  debug_data3.stop_pose = stop_pose;  // Must manually set stop_pose

  // START state - In START state, stop_pose will be reset to std::nullopt
  module_->updateDebugData(&debug_data3, stop_pose, StopLineModule::State::START);
  EXPECT_FALSE(debug_data3.stop_pose.has_value());
}
