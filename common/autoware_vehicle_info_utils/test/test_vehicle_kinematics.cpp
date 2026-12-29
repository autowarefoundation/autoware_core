// Copyright 2026 TIER IV, Inc.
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

#include <autoware/vehicle_info_utils/vehicle_kinematics.hpp>
#include <autoware/vehicle_kinematics/footprint.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace
{
namespace kinematics = autoware::vehicle_kinematics;

autoware::vehicle_info_utils::VehicleInfo make_info()
{
  autoware::vehicle_info_utils::VehicleInfo info{};
  info.wheel_base_m = 2.7;
  info.max_steer_angle_rad = 0.6;
  info.wheel_tread_m = 1.5;
  info.front_overhang_m = 0.8;
  info.rear_overhang_m = 0.9;
  info.left_overhang_m = 0.1;
  info.right_overhang_m = 0.2;
  return info;
}

TEST(VehicleKinematics, Conversion)
{
  const auto info = make_info();
  const auto p = kinematics::from_vehicle_info(info);
  EXPECT_EQ(p.wheel_base, info.wheel_base_m);
  EXPECT_EQ(p.max_steer_angle, info.max_steer_angle_rad);
  EXPECT_EQ(p.wheel_tread, info.wheel_tread_m);
  EXPECT_EQ(p.front_overhang, info.front_overhang_m);
  EXPECT_EQ(p.rear_overhang, info.rear_overhang_m);
  EXPECT_EQ(p.left_overhang, info.left_overhang_m);
  EXPECT_EQ(p.right_overhang, info.right_overhang_m);
}

TEST(VehicleKinematics, Delegation)
{
  auto info = make_info();
  const auto p = kinematics::from_vehicle_info(info);
  EXPECT_EQ(info.calcMaxCurvature(), kinematics::max_curvature(p));
  for (double value : {-0.7, 0.0, 0.7}) {
    EXPECT_EQ(
      info.calcCurvatureFromSteerAngle(value), kinematics::curvature_from_steer_angle(p, value));
    EXPECT_EQ(
      info.calcSteerAngleFromCurvature(value), kinematics::steer_angle_from_curvature(p, value));
  }
  for (double wheel_base :
       {0.0, -1.0, std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::quiet_NaN()}) {
    info.wheel_base_m = wheel_base;
    const double expected_curvature = std::tan(info.max_steer_angle_rad) / wheel_base;
    const double expected_steering = std::atan(wheel_base * 0.2);
    if (std::isnan(wheel_base)) {
      EXPECT_TRUE(std::isnan(info.calcMaxCurvature()));
      EXPECT_TRUE(std::isnan(info.calcSteerAngleFromCurvature(0.2)));
    } else {
      EXPECT_EQ(info.calcMaxCurvature(), expected_curvature);
      EXPECT_EQ(info.calcSteerAngleFromCurvature(0.2), expected_steering);
    }
    if (wheel_base < 1e-6 || std::isnan(wheel_base)) {
      EXPECT_TRUE(std::isnan(info.calcCurvatureFromSteerAngle(0.2)));
    } else {
      EXPECT_EQ(info.calcCurvatureFromSteerAngle(0.2), std::tan(0.2) / wheel_base);
    }
  }
  info.wheel_base_m = 1e-7;
  EXPECT_TRUE(std::isnan(info.calcCurvatureFromSteerAngle(0.2)));
}

TEST(VehicleKinematics, FootprintCompatibility)
{
  const auto info = make_info();
  for (double yaw : {0.0, 0.4, -1.2}) {
    for (const auto margin :
         {kinematics::FootprintMargin{}, kinematics::FootprintMargin{0.2, 0.3}}) {
      geometry_msgs::msg::Pose pose;
      pose.position.x = 1.5;
      pose.position.y = -2.0;
      pose.orientation.z = std::sin(yaw / 2);
      pose.orientation.w = std::cos(yaw / 2);
      const auto expected = info.createFootprint(margin.lateral, margin.longitudinal, pose);
      const auto actual = kinematics::footprints(
        kinematics::from_vehicle_info(info), kinematics::State{{1.5, -2.0, yaw}, {}}, margin);
      ASSERT_EQ(actual.size(), 1U);
      ASSERT_EQ(actual.front().outer().size(), expected.size());
      for (std::size_t i = 0; i < expected.size(); ++i) {
        EXPECT_NEAR(actual.front().outer()[i].x(), expected[i].x(), 1e-14);
        EXPECT_NEAR(actual.front().outer()[i].y(), expected[i].y(), 1e-14);
      }
    }
  }
}
}  // namespace
