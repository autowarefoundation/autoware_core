// Copyright 2020-2024 Tier IV, Inc.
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

#include <autoware/vehicle_info_utils/vehicle_info_utils.hpp>
#include <autoware_utils_geometry/geometry.hpp>
#include <autoware_utils_system/get_package_share_path.hpp>

#include <gtest/gtest.h>

#include <limits>
#include <memory>
#include <string>

class VehicleInfoUtilTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    rclcpp::NodeOptions options;
    options.arguments(
      {"--ros-args", "--params-file",
       autoware_utils_system::get_package_share_path("autoware_vehicle_info_utils").string() +
         "/config/vehicle_info.param.yaml"});
    node_ = std::make_shared<rclcpp::Node>("test_vehicle_info_utils", options);
  }

  void TearDown() override { rclcpp::shutdown(); }

  std::shared_ptr<rclcpp::Node> node_;
};

TEST_F(VehicleInfoUtilTest, check_vehicle_info_value)
{
  using autoware::vehicle_info_utils::VehicleInfo;
  using autoware::vehicle_info_utils::VehicleInfoUtils;
  std::optional<VehicleInfoUtils> vehicle_info_util_opt{std::nullopt};
  ASSERT_NO_THROW({ vehicle_info_util_opt.emplace(VehicleInfoUtils(*node_)); });
  const auto & vehicle_info_util = vehicle_info_util_opt.value();
  const auto vehicle_info = vehicle_info_util.getVehicleInfo();

  EXPECT_FLOAT_EQ(0.39, vehicle_info.wheel_radius_m);
  EXPECT_FLOAT_EQ(0.42, vehicle_info.wheel_width_m);
  EXPECT_FLOAT_EQ(2.74, vehicle_info.wheel_base_m);
  EXPECT_FLOAT_EQ(1.63, vehicle_info.wheel_tread_m);
  EXPECT_FLOAT_EQ(1.0, vehicle_info.front_overhang_m);
  EXPECT_FLOAT_EQ(1.03, vehicle_info.rear_overhang_m);
  EXPECT_FLOAT_EQ(0.1, vehicle_info.left_overhang_m);
  EXPECT_FLOAT_EQ(0.1, vehicle_info.right_overhang_m);
  EXPECT_FLOAT_EQ(2.5, vehicle_info.vehicle_height_m);
  EXPECT_FLOAT_EQ(0.7, vehicle_info.max_steer_angle_rad);

  const auto footprint = vehicle_info.createFootprint();
  // front-left
  EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontLeftIndex).x(), 2.74 + 1.0);
  EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontLeftIndex).y(), 1.63 / 2 + 0.1);
  // front-right
  EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontRightIndex).x(), 2.74 + 1.0);
  EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontRightIndex).y(), -(1.63 / 2 + 0.1));
  // rear-right
  EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearRightIndex).x(), -1.03);
  EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearRightIndex).y(), -(1.63 / 2 + 0.1));
  // rear-left
  EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearLeftIndex).x(), -1.03);
  EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearLeftIndex).y(), 1.63 / 2 + 0.1);

  EXPECT_FLOAT_EQ(
    vehicle_info.calcMaxCurvature(),
    1.0 / (vehicle_info.wheel_base_m / std::tan(vehicle_info.max_steer_angle_rad)));
  EXPECT_FLOAT_EQ(
    vehicle_info.calcCurvatureFromSteerAngle(0.7),
    1.0 / (vehicle_info.wheel_base_m / std::tan(0.7)));
  EXPECT_NEAR(vehicle_info.calcCurvatureFromSteerAngle(1e-8), 0.0, 1e-6);
  EXPECT_FLOAT_EQ(
    vehicle_info.calcSteerAngleFromCurvature(1.0 / (vehicle_info.wheel_base_m / std::tan(0.7))),
    0.7);
  EXPECT_NEAR(vehicle_info.calcSteerAngleFromCurvature(1e-8), 0.0, 1e-6);
}

TEST_F(VehicleInfoUtilTest, check_internal_pose_transformation)
{
  using autoware::vehicle_info_utils::VehicleInfo;
  using autoware::vehicle_info_utils::VehicleInfoUtils;
  std::optional<VehicleInfoUtils> vehicle_info_util_opt{std::nullopt};
  ASSERT_NO_THROW({ vehicle_info_util_opt.emplace(VehicleInfoUtils(*node_)); });
  const auto & vehicle_info_util = vehicle_info_util_opt.value();
  const auto vehicle_info = vehicle_info_util.getVehicleInfo();

  // without pose test is in previous test.
  // translation
  {
    geometry_msgs::msg::Pose p;
    p.position.x = 1.0;
    p.position.y = 1.5;

    const auto footprint = vehicle_info.createFootprint(0.0, p);
    // front-left
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontLeftIndex).x(), 2.74 + 1.0 + 1.0);
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontLeftIndex).y(), 1.63 / 2 + 0.1 + 1.5);
    // front-right
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontRightIndex).x(), 2.74 + 1.0 + 1.0);
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontRightIndex).y(), -(1.63 / 2 + 0.1) + 1.5);
    // rear-right
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearRightIndex).x(), -1.03 + 1.0);
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearRightIndex).y(), -(1.63 / 2 + 0.1) + 1.5);
    // rear-left
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearLeftIndex).x(), -1.03 + 1.0);
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearLeftIndex).y(), 1.63 / 2 + 0.1 + 1.5);
  }

  // rotation
  {
    geometry_msgs::msg::Pose p{};
    p.orientation = autoware_utils_geometry::create_quaternion_from_yaw(M_PI / 2);

    const auto footprint = vehicle_info.createFootprint(0.0, p);
    // front-left
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontLeftIndex).x(), -(1.63 / 2 + 0.1));
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontLeftIndex).y(), 2.74 + 1.0);
    // front-right
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontRightIndex).x(), 1.63 / 2 + 0.1);
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontRightIndex).y(), 2.74 + 1.0);
    // rear-right
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearRightIndex).x(), 1.63 / 2 + 0.1);
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearRightIndex).y(), -1.03);
    // rear-left
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearLeftIndex).x(), -(1.63 / 2 + 0.1));
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearLeftIndex).y(), -1.03);
  }

  // both translation and rotation
  {
    geometry_msgs::msg::Pose p{};
    p.position.x = 1.0;
    p.position.y = 1.5;
    p.orientation = autoware_utils_geometry::create_quaternion_from_yaw(M_PI / 2);

    const auto footprint = vehicle_info.createFootprint(0.0, p);
    // front-left
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontLeftIndex).x(), -(1.63 / 2 + 0.1) + 1.0);
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontLeftIndex).y(), 2.74 + 1.0 + 1.5);
    // front-right
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontRightIndex).x(), 1.63 / 2 + 0.1 + 1.0);
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::FrontRightIndex).y(), 2.74 + 1.0 + 1.5);
    // rear-right
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearRightIndex).x(), 1.63 / 2 + 0.1 + 1.0);
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearRightIndex).y(), -1.03 + 1.5);
    // rear-left
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearLeftIndex).x(), -(1.63 / 2 + 0.1) + 1.0);
    EXPECT_FLOAT_EQ(footprint.at(VehicleInfo::RearLeftIndex).y(), -1.03 + 1.5);
  }
}
