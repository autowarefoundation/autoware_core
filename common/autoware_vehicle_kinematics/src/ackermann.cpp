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

#include "autoware/vehicle_kinematics/ackermann.hpp"

#include "autoware/vehicle_kinematics/footprint.hpp"

#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace autoware::vehicle_kinematics
{
double max_curvature(const AckermannParams & p) noexcept
{
  return curvature_from_steer_angle(p, p.max_steer_angle);
}

double min_turning_radius(const AckermannParams & p) noexcept
{
  if (p.max_steer_angle == 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  return p.wheel_base / std::tan(p.max_steer_angle);
}

double turning_radius_from_steer_angle(const AckermannParams & p, double steer_angle) noexcept
{
  return p.wheel_base / std::tan(steer_angle);
}

double steer_angle_from_turning_radius(const AckermannParams & p, double radius) noexcept
{
  return std::atan(p.wheel_base / radius);
}

double curvature_from_steer_angle(const AckermannParams & p, double steer_angle) noexcept
{
  return std::tan(steer_angle) / p.wheel_base;
}

double steer_angle_from_curvature(const AckermannParams & p, double curvature) noexcept
{
  return std::atan(p.wheel_base * curvature);
}

double yaw_rate_from_steer_angle(
  const AckermannParams & p, double velocity, double steer_angle) noexcept
{
  return velocity * std::tan(steer_angle) / p.wheel_base;
}

double lateral_acceleration_from_steer_angle(
  const AckermannParams & p, double velocity, double steer_angle) noexcept
{
  return velocity * velocity * std::tan(steer_angle) / p.wheel_base;
}

double steer_angle_from_lateral_acceleration(
  const AckermannParams & p, double velocity, double lateral_acceleration) noexcept
{
  return std::atan(lateral_acceleration * p.wheel_base / (velocity * velocity));
}

State step(
  const AckermannParams & p, const State & state, double velocity, double steer_angle, double dt)
{
  State result = state;
  const double yaw_rate = yaw_rate_from_steer_angle(p, velocity, steer_angle);
  const double d_yaw = yaw_rate * dt;
  const double half = d_yaw / 2;
  const double sinc = std::abs(half) < 1e-6 ? 1 : std::sin(half) / half;
  const double chord = velocity * dt * sinc;
  result.pose.x += chord * std::cos(state.pose.yaw + half);
  result.pose.y += chord * std::sin(state.pose.yaw + half);
  result.pose.yaw += d_yaw;
  return result;
}

std::vector<State> propagate(
  const AckermannParams & p, const State & initial, const std::vector<Input> & inputs, double dt)
{
  std::vector<State> states;
  states.reserve(inputs.size() + 1);
  states.push_back(initial);
  for (const auto & input : inputs) {
    states.push_back(step(p, states.back(), input.velocity, input.steer_angle, dt));
  }
  return states;
}

std::vector<State> propagate(
  const AckermannParams & p, const State & initial, const std::vector<Input> & inputs,
  const std::vector<double> & dts)
{
  if (inputs.size() != dts.size()) {
    return {};
  }
  std::vector<State> states;
  states.reserve(inputs.size() + 1);
  states.push_back(initial);
  for (std::size_t i = 0; i < inputs.size(); ++i) {
    states.push_back(step(p, states.back(), inputs[i].velocity, inputs[i].steer_angle, dts[i]));
  }
  return states;
}

std::vector<autoware_utils_geometry::Polygon2d> footprints(
  const AckermannParams & p, const State & state, const FootprintMargin & margin)
{
  const double front = p.front_overhang + p.wheel_base + margin.longitudinal;
  const double center = p.wheel_base / 2.0;
  const double rear = -(p.rear_overhang + margin.longitudinal);
  const double left = p.wheel_tread * 0.5 + p.left_overhang + margin.lateral;
  const double right = -(p.wheel_tread * 0.5 + p.right_overhang + margin.lateral);

  std::vector<autoware_utils_geometry::Polygon2d> polygons(1);
  auto & ring = polygons.front().outer();
  ring = {{front, left}, {front, right}, {center, right}, {rear, right},
          {rear, left},  {center, left}, {front, left}};
  const double c = std::cos(state.pose.yaw);
  const double s = std::sin(state.pose.yaw);
  for (auto & point : ring) {
    const double x = point.x();
    const double y = point.y();
    point.x() = c * x - s * y + state.pose.x;
    point.y() = s * x + c * y + state.pose.y;
  }
  return polygons;
}
}  // namespace autoware::vehicle_kinematics
