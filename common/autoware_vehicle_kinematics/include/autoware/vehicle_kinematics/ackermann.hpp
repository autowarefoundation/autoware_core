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

#ifndef AUTOWARE__VEHICLE_KINEMATICS__ACKERMANN_HPP_
#define AUTOWARE__VEHICLE_KINEMATICS__ACKERMANN_HPP_

#include <vector>

namespace autoware::vehicle_kinematics
{
struct AckermannParams
{
  double wheel_base{};       // [m]
  double max_steer_angle{};  // [rad]
  double wheel_tread{};      // [m]
  double front_overhang{};   // [m]
  double rear_overhang{};    // [m]
  double left_overhang{};    // [m]
  double right_overhang{};   // [m]
};

// Pose of the rear axle center, with yaw in radians.
struct Pose2D
{
  double x{};
  double y{};
  double yaw{};
};

struct State
{
  Pose2D pose;
  std::vector<double> joint_angles;  // Empty for a single rigid body; preserved by prediction.
};

struct Input
{
  double velocity{};     // [m/s]
  double steer_angle{};  // [rad]
};

// The functions evaluate the formulas as written and do not validate the parameters;
// a zero, negative or non-finite wheel base follows IEEE 754 arithmetic. Relations marked
// "steady-state" hold only for steady-state circular motion.

/// @brief Curvature [1/m] of the rear axle center path at the maximum steering angle.
[[nodiscard]] double max_curvature(const AckermannParams & p) noexcept;
/// @brief Turning radius [m] of the rear axle center at the maximum steering angle.
[[nodiscard]] double min_turning_radius(const AckermannParams & p) noexcept;
/// @brief Steady-state turning radius [m]: wheel_base / tan(steer_angle).
/// Zero steering follows IEEE signed-zero division.
[[nodiscard]] double turning_radius_from_steer_angle(
  const AckermannParams & p, double steer_angle) noexcept;
/// @brief Steady-state steering angle [rad] for a turning radius: atan(wheel_base / radius).
/// Zero radius follows IEEE division (the result is +-pi/2 for a positive wheel base).
[[nodiscard]] double steer_angle_from_turning_radius(
  const AckermannParams & p, double radius) noexcept;
/// @brief Steady-state curvature [1/m] for a steering angle: tan(steer_angle) / wheel_base.
[[nodiscard]] double curvature_from_steer_angle(
  const AckermannParams & p, double steer_angle) noexcept;
/// @brief Steady-state steering angle [rad] for a curvature: atan(wheel_base * curvature).
/// The result is in [-pi/2, pi/2] and follows the sign of wheel_base * curvature.
[[nodiscard]] double steer_angle_from_curvature(
  const AckermannParams & p, double curvature) noexcept;
/// @brief Steady-state yaw rate [rad/s]: velocity * tan(steer_angle) / wheel_base.
[[nodiscard]] double yaw_rate_from_steer_angle(
  const AckermannParams & p, double velocity, double steer_angle) noexcept;
/// @brief Steady-state lateral acceleration [m/s^2]: velocity^2 * tan(steer_angle) / wheel_base.
[[nodiscard]] double lateral_acceleration_from_steer_angle(
  const AckermannParams & p, double velocity, double steer_angle) noexcept;
/// @brief Steady-state steering angle [rad] that gives the lateral acceleration at the velocity.
[[nodiscard]] double steer_angle_from_lateral_acceleration(
  const AckermannParams & p, double velocity, double lateral_acceleration) noexcept;
/// @brief Predict the state after dt [s] with constant velocity and steering angle, integrating
/// the circular arc exactly. Yaw is not normalized and joint angles are kept.
[[nodiscard]] State step(
  const AckermannParams & p, const State & state, double velocity, double steer_angle, double dt);
/// @brief Apply step() for each input with a common time interval.
/// @return the initial state followed by one state per input
[[nodiscard]] std::vector<State> propagate(
  const AckermannParams & p, const State & initial, const std::vector<Input> & inputs, double dt);
/// @brief Apply step() for each input with one time interval per input.
/// @return the initial state followed by one state per input, or an empty vector if inputs and
/// dts have different sizes
[[nodiscard]] std::vector<State> propagate(
  const AckermannParams & p, const State & initial, const std::vector<Input> & inputs,
  const std::vector<double> & dts);
}  // namespace autoware::vehicle_kinematics

#endif  // AUTOWARE__VEHICLE_KINEMATICS__ACKERMANN_HPP_
