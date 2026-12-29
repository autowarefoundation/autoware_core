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

#include <autoware/vehicle_kinematics/ackermann.hpp>
#include <autoware/vehicle_kinematics/footprint.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>
#include <vector>

namespace
{
using autoware::vehicle_kinematics::AckermannParams;
using autoware::vehicle_kinematics::curvature_from_steer_angle;
using autoware::vehicle_kinematics::FootprintMargin;
using autoware::vehicle_kinematics::footprints;
using autoware::vehicle_kinematics::Input;
using autoware::vehicle_kinematics::lateral_acceleration_from_steer_angle;
using autoware::vehicle_kinematics::max_curvature;
using autoware::vehicle_kinematics::min_turning_radius;
using autoware::vehicle_kinematics::propagate;
using autoware::vehicle_kinematics::State;
using autoware::vehicle_kinematics::steer_angle_from_curvature;
using autoware::vehicle_kinematics::steer_angle_from_lateral_acceleration;
using autoware::vehicle_kinematics::step;
using autoware::vehicle_kinematics::yaw_rate_from_steer_angle;
constexpr double pi = 3.14159265358979323846;

void expect_formula_bits(double actual, double expected)
{
  if (std::isnan(expected)) {
    EXPECT_TRUE(std::isnan(actual));
  } else {
    EXPECT_EQ(std::memcmp(&actual, &expected, sizeof(double)), 0);
  }
}

void expect_state(const State & actual, const State & expected)
{
  EXPECT_DOUBLE_EQ(actual.pose.x, expected.pose.x);
  EXPECT_DOUBLE_EQ(actual.pose.y, expected.pose.y);
  EXPECT_DOUBLE_EQ(actual.pose.yaw, expected.pose.yaw);
  EXPECT_EQ(actual.joint_angles, expected.joint_angles);
}

TEST(Ackermann, RelationsAndRoundTrips)
{
  const AckermannParams p{2.7, 0.6};
  EXPECT_DOUBLE_EQ(max_curvature(p), curvature_from_steer_angle(p, 0.6));
  EXPECT_DOUBLE_EQ(min_turning_radius(p), 2.7 / std::tan(0.6));
  for (double angle : {-1.2, -0.3, 0.0, 0.3, 1.2}) {
    const double curvature = curvature_from_steer_angle(p, angle);
    EXPECT_NEAR(steer_angle_from_curvature(p, curvature), angle, 1e-14);
    EXPECT_DOUBLE_EQ(curvature_from_steer_angle(p, -angle), -curvature);
    EXPECT_DOUBLE_EQ(
      steer_angle_from_curvature(p, -curvature), -steer_angle_from_curvature(p, curvature));
    for (double velocity : {-4.0, 2.0}) {
      EXPECT_DOUBLE_EQ(
        yaw_rate_from_steer_angle(p, velocity, angle), velocity * std::tan(angle) / 2.7);
      const double acceleration = lateral_acceleration_from_steer_angle(p, velocity, angle);
      EXPECT_DOUBLE_EQ(acceleration, velocity * velocity * std::tan(angle) / 2.7);
      EXPECT_NEAR(steer_angle_from_lateral_acceleration(p, velocity, acceleration), angle, 1e-14);
      EXPECT_DOUBLE_EQ(lateral_acceleration_from_steer_angle(p, velocity, -angle), -acceleration);
    }
  }
  for (double curvature : {-10.0, -0.1, 0.0, 0.1, 10.0}) {
    EXPECT_NEAR(
      curvature_from_steer_angle(p, steer_angle_from_curvature(p, curvature)), curvature, 1e-12);
  }
}

TEST(Ackermann, InvalidWheelBase)
{
  using autoware::vehicle_kinematics::steer_angle_from_turning_radius;
  using autoware::vehicle_kinematics::turning_radius_from_steer_angle;
  const double inf = std::numeric_limits<double>::infinity();
  const double quiet_nan = std::numeric_limits<double>::quiet_NaN();
  for (double wheel_base : {0.0, -0.0, -1.0, inf, -inf, quiet_nan}) {
    const AckermannParams p{wheel_base, 0.5};
    expect_formula_bits(max_curvature(p), std::tan(p.max_steer_angle) / wheel_base);
    expect_formula_bits(min_turning_radius(p), wheel_base / std::tan(p.max_steer_angle));
    for (double angle : {-0.3, -0.0, 0.0, 0.3}) {
      expect_formula_bits(curvature_from_steer_angle(p, angle), std::tan(angle) / wheel_base);
      expect_formula_bits(steer_angle_from_curvature(p, angle), std::atan(wheel_base * angle));
      expect_formula_bits(turning_radius_from_steer_angle(p, angle), wheel_base / std::tan(angle));
      expect_formula_bits(steer_angle_from_turning_radius(p, angle), std::atan(wheel_base / angle));
      for (double velocity : {-2.0, 0.0, 2.0}) {
        expect_formula_bits(
          yaw_rate_from_steer_angle(p, velocity, angle), velocity * std::tan(angle) / wheel_base);
        expect_formula_bits(
          lateral_acceleration_from_steer_angle(p, velocity, angle),
          velocity * velocity * std::tan(angle) / wheel_base);
        expect_formula_bits(
          steer_angle_from_lateral_acceleration(p, velocity, angle),
          std::atan(angle * wheel_base / (velocity * velocity)));
      }
    }
    for (double max_angle : {-0.0, 0.0}) {
      expect_formula_bits(min_turning_radius(AckermannParams{wheel_base, max_angle}), inf);
    }
  }
  const State initial{{1.0, 2.0, 0.3}, {0.4}};
  for (double angle : {-0.3, 0.3}) {
    const auto next = step(AckermannParams{0.0}, initial, 2.0, angle, 0.1);
    EXPECT_FALSE(std::isfinite(next.pose.x));
    EXPECT_FALSE(std::isfinite(next.pose.y));
    EXPECT_EQ(next.joint_angles, initial.joint_angles);
  }
  EXPECT_TRUE(std::isfinite(curvature_from_steer_angle(AckermannParams{1e-9}, 0.3)));
}

TEST(Ackermann, ZeroAndNearRightAngle)
{
  const AckermannParams p{2.0};
  EXPECT_EQ(max_curvature(p), 0.0);
  EXPECT_EQ(min_turning_radius(p), std::numeric_limits<double>::infinity());
  EXPECT_EQ(
    min_turning_radius(AckermannParams{2.0, -0.0}), std::numeric_limits<double>::infinity());
  for (double velocity : {-0.0, 0.0}) {
    EXPECT_EQ(steer_angle_from_lateral_acceleration(p, velocity, 1.0), pi / 2);
    EXPECT_EQ(steer_angle_from_lateral_acceleration(p, velocity, -1.0), -pi / 2);
    EXPECT_TRUE(std::isnan(steer_angle_from_lateral_acceleration(p, velocity, 0.0)));
  }
  for (double angle : {pi / 2 - 1e-12, -pi / 2 + 1e-12}) {
    const double curvature = curvature_from_steer_angle(p, angle);
    EXPECT_TRUE(std::isfinite(curvature));
    EXPECT_EQ(std::signbit(curvature), std::signbit(angle));
    EXPECT_GT(std::abs(curvature), 1e10);
  }
}

TEST(Ackermann, StraightStationaryAndReverse)
{
  const AckermannParams p{2.0};
  const State initial{{1.0, -2.0, pi / 2}, {0.2, -0.1}};
  const auto straight = step(p, initial, 3.0, 0.0, 2.0);
  EXPECT_NEAR(straight.pose.x, 1.0, 1e-14);
  EXPECT_NEAR(straight.pose.y, 4.0, 1e-14);
  EXPECT_EQ(straight.pose.yaw, initial.pose.yaw);
  EXPECT_EQ(straight.joint_angles, initial.joint_angles);
  expect_state(step(p, initial, 0.0, 0.3, 2.0), initial);
  expect_state(step(p, initial, 3.0, 0.3, 0.0), initial);
  const auto reverse = step(p, straight, -3.0, 0.0, 2.0);
  EXPECT_NEAR(reverse.pose.x, initial.pose.x, 1e-14);
  EXPECT_NEAR(reverse.pose.y, initial.pose.y, 1e-14);
}

TEST(Ackermann, CircularArcAndFullTurn)
{
  const AckermannParams p{2.0};
  const double angle = std::atan(0.5);
  const State initial{{0.0, 0.0, 0.0}, {0.7}};
  State state{{0.0, 0.0, 0.0}, {0.7}};
  for (int i = 0; i < 100; ++i) {
    state = step(p, state, 2.0, angle, 4 * pi / 100);
    EXPECT_NEAR(std::hypot(state.pose.x, state.pose.y - 4.0), 4.0, 1e-12);
  }
  EXPECT_NEAR(state.pose.x, 0.0, 1e-12);
  EXPECT_NEAR(state.pose.y, 0.0, 1e-12);
  EXPECT_NEAR(state.pose.yaw, 2 * pi, 1e-12);
  EXPECT_EQ(state.joint_angles, initial.joint_angles);
  const auto forward = step(p, initial, 2.0, angle, 1.0);
  const auto back = step(p, forward, -2.0, angle, 1.0);
  EXPECT_NEAR(back.pose.x, 0.0, 1e-14);
  EXPECT_NEAR(back.pose.y, 0.0, 1e-14);
  EXPECT_NEAR(back.pose.yaw, 0.0, 1e-14);
  const auto right = step(p, initial, 2.0, -angle, 1.0);
  EXPECT_DOUBLE_EQ(right.pose.x, forward.pose.x);
  EXPECT_DOUBLE_EQ(right.pose.y, -forward.pose.y);
}

TEST(Ackermann, StraightContinuityAndSincThreshold)
{
  const AckermannParams p{2.0};
  const State initial{{0.0, 0.0, 0.3}, {}};
  const auto straight = step(p, initial, 2.0, 0.0, 1.0);
  for (double angle : {-1e-10, 1e-10}) {
    const auto next = step(p, initial, 2.0, angle, 1.0);
    EXPECT_NEAR(next.pose.x, straight.pose.x, 1e-9);
    EXPECT_NEAR(next.pose.y, straight.pose.y, 1e-9);
  }
  const auto below = step(p, initial, 2.0, std::atan(2e-6 * (1 - 1e-8)), 1.0);
  const auto above = step(p, initial, 2.0, std::atan(2e-6 * (1 + 1e-8)), 1.0);
  EXPECT_NEAR(below.pose.x, above.pose.x, 1e-12);
  EXPECT_NEAR(below.pose.y, above.pose.y, 1e-12);
}

TEST(Ackermann, Propagation)
{
  const AckermannParams p{2.4};
  const State initial{{1.0, 2.0, 7.0}, {0.3}};
  const std::vector<Input> inputs{{2.0, 0.3}, {-1.0, -0.2}, {0.0, 0.1}};
  const std::vector<double> dts{0.1, 0.2, 0.4};
  const auto uniform = propagate(p, initial, inputs, 0.2);
  const auto varying = propagate(p, initial, inputs, dts);
  ASSERT_EQ(uniform.size(), inputs.size() + 1);
  ASSERT_EQ(varying.size(), inputs.size() + 1);
  expect_state(uniform.front(), initial);
  expect_state(varying.front(), initial);
  auto a = initial;
  auto b = initial;
  for (std::size_t i = 0; i < inputs.size(); ++i) {
    a = step(p, a, inputs[i].velocity, inputs[i].steer_angle, 0.2);
    b = step(p, b, inputs[i].velocity, inputs[i].steer_angle, dts[i]);
    expect_state(uniform[i + 1], a);
    expect_state(varying[i + 1], b);
  }
  EXPECT_TRUE(propagate(p, initial, inputs, std::vector<double>{0.1}).empty());
  EXPECT_TRUE(propagate(p, initial, inputs, std::vector<double>(4)).empty());
  ASSERT_EQ(propagate(p, initial, {}, 0.1).size(), 1U);
  ASSERT_EQ(propagate(p, initial, {}, std::vector<double>{}).size(), 1U);
}

TEST(Ackermann, FootprintPointsAndOrientation)
{
  const AckermannParams p{2.0, 0.5, 1.0, 0.5, 0.25, 0.125, 0.25};
  const auto polygons = footprints(p, State{}, {0.125, 0.25});
  ASSERT_EQ(polygons.size(), 1U);
  const auto & ring = polygons.front().outer();
  const std::vector<double> xs{2.75, 2.75, 1.0, -0.5, -0.5, 1.0, 2.75};
  const std::vector<double> ys{0.75, -0.875, -0.875, -0.875, 0.75, 0.75, 0.75};
  ASSERT_EQ(ring.size(), 7U);
  double signed_area = 0;
  const auto moved = footprints(p, State{{3.0, -1.0, pi / 2}, {}}, {0.125, 0.25});
  for (std::size_t i = 0; i < ring.size(); ++i) {
    EXPECT_EQ(ring[i].x(), xs[i]);
    EXPECT_EQ(ring[i].y(), ys[i]);
    EXPECT_NEAR(moved.front().outer()[i].x(), 3.0 - ys[i], 1e-14);
    EXPECT_NEAR(moved.front().outer()[i].y(), -1.0 + xs[i], 1e-14);
    if (i > 0) {
      signed_area += ring[i - 1].x() * ring[i].y() - ring[i].x() * ring[i - 1].y();
    }
  }
  EXPECT_LT(signed_area, 0.0);
  EXPECT_TRUE(polygons.front().inners().empty());
  EXPECT_EQ(footprints(p, State{}).front().outer().front().x(), 2.5);
}

TEST(Ackermann, TurningRadius)
{
  const AckermannParams p{2.7, 0.6};
  using autoware::vehicle_kinematics::turning_radius_from_steer_angle;
  EXPECT_DOUBLE_EQ(turning_radius_from_steer_angle(p, 0.6), min_turning_radius(p));
  for (double angle : {-1.2, -0.3, 0.3, 1.2}) {
    const auto radius = turning_radius_from_steer_angle(p, angle);
    EXPECT_DOUBLE_EQ(radius, p.wheel_base / std::tan(angle));
    EXPECT_EQ(std::signbit(radius), std::signbit(angle));
    EXPECT_DOUBLE_EQ(turning_radius_from_steer_angle(p, -angle), -radius);
    EXPECT_NEAR(radius, 1.0 / curvature_from_steer_angle(p, angle), 1e-14);
  }
  for (double angle : {-0.0, 0.0}) {
    const auto radius = turning_radius_from_steer_angle(p, angle);
    EXPECT_TRUE(std::isinf(radius));
    EXPECT_EQ(std::signbit(radius), std::signbit(angle));
  }
  const double inf = std::numeric_limits<double>::infinity();
  const double quiet_nan = std::numeric_limits<double>::quiet_NaN();
  for (double wheel_base : {0.0, -0.0, -1.0, inf, -inf, quiet_nan}) {
    expect_formula_bits(
      turning_radius_from_steer_angle(AckermannParams{wheel_base}, 0.3),
      wheel_base / std::tan(0.3));
  }
}

TEST(Ackermann, NegativeTimeInterval)
{
  const AckermannParams p{2.7};
  const State initial{{1.0, -2.0, 0.4}, {0.2}};
  for (double velocity : {-3.0, 3.0}) {
    for (double angle : {-0.3, 0.0, 0.3}) {
      const auto forward = step(p, initial, velocity, angle, 0.8);
      const auto back = step(p, forward, velocity, angle, -0.8);
      EXPECT_NEAR(back.pose.x, initial.pose.x, 1e-14);
      EXPECT_NEAR(back.pose.y, initial.pose.y, 1e-14);
      EXPECT_NEAR(back.pose.yaw, initial.pose.yaw, 1e-14);
      EXPECT_EQ(back.joint_angles, initial.joint_angles);
    }
  }
}

TEST(Ackermann, NonFiniteVelocityAndSteering)
{
  const AckermannParams p{2.7};
  const double inf = std::numeric_limits<double>::infinity();
  const double quiet_nan = std::numeric_limits<double>::quiet_NaN();
  using autoware::vehicle_kinematics::turning_radius_from_steer_angle;
  for (double value : {quiet_nan, inf, -inf}) {
    EXPECT_TRUE(std::isnan(curvature_from_steer_angle(p, value)));
    EXPECT_TRUE(std::isnan(turning_radius_from_steer_angle(p, value)));
    EXPECT_TRUE(std::isnan(yaw_rate_from_steer_angle(p, 2.0, value)));
    EXPECT_TRUE(std::isnan(lateral_acceleration_from_steer_angle(p, 2.0, value)));
    for (const Input input : {Input{2.0, value}, Input{value, 0.3}}) {
      const auto next = step(p, State{}, input.velocity, input.steer_angle, 0.1);
      EXPECT_TRUE(std::isnan(next.pose.x));
      EXPECT_TRUE(std::isnan(next.pose.y));
      EXPECT_FALSE(std::isfinite(next.pose.yaw));
    }
    if (std::isnan(value)) {
      EXPECT_TRUE(std::isnan(yaw_rate_from_steer_angle(p, value, 0.3)));
      EXPECT_TRUE(std::isnan(lateral_acceleration_from_steer_angle(p, value, 0.3)));
      EXPECT_TRUE(std::isnan(steer_angle_from_lateral_acceleration(p, value, 1.0)));
    } else {
      EXPECT_EQ(yaw_rate_from_steer_angle(p, value, 0.3), value);
      EXPECT_EQ(lateral_acceleration_from_steer_angle(p, value, 0.3), inf);
      EXPECT_EQ(steer_angle_from_lateral_acceleration(p, value, 1.0), 0.0);
    }
  }
}

TEST(Ackermann, NegativeMaximumSteering)
{
  const AckermannParams p{2.7, -0.6};
  EXPECT_DOUBLE_EQ(max_curvature(p), curvature_from_steer_angle(p, -0.6));
  EXPECT_DOUBLE_EQ(min_turning_radius(p), p.wheel_base / std::tan(-0.6));
  EXPECT_LT(max_curvature(p), 0.0);
  EXPECT_LT(min_turning_radius(p), 0.0);
}

TEST(Ackermann, PropagationWithInvalidWheelBase)
{
  const double inf = std::numeric_limits<double>::infinity();
  const double quiet_nan = std::numeric_limits<double>::quiet_NaN();
  const State initial{{1.0, 2.0, 0.3}, {0.4}};
  const std::vector<Input> inputs{{2.0, 0.3}, {1.0, -0.2}};
  for (double wheel_base : {0.0, -0.0, -1.0, inf, -inf, quiet_nan}) {
    const AckermannParams p{wheel_base};
    for (const auto & dts : {std::vector<double>{0.1, 0.1}, std::vector<double>{0.1, 0.2}}) {
      const auto states =
        dts[1] == 0.1 ? propagate(p, initial, inputs, 0.1) : propagate(p, initial, inputs, dts);
      ASSERT_EQ(states.size(), inputs.size() + 1);
      expect_state(states.front(), initial);
      auto expected = initial.pose;
      for (std::size_t i = 0; i < inputs.size(); ++i) {
        const auto & input = inputs[i];
        const double previous_yaw = expected.yaw;
        expected.yaw += input.velocity * std::tan(input.steer_angle) / wheel_base * dts[i];
        const auto & actual = states[i + 1];
        if (std::isinf(wheel_base)) {
          expected.x += input.velocity * dts[i] * std::cos(previous_yaw);
          expected.y += input.velocity * dts[i] * std::sin(previous_yaw);
        } else if (wheel_base == -1.0) {
          const double radius = wheel_base / std::tan(input.steer_angle);
          expected.x += radius * (std::sin(expected.yaw) - std::sin(previous_yaw));
          expected.y -= radius * (std::cos(expected.yaw) - std::cos(previous_yaw));
        } else {
          EXPECT_FALSE(std::isfinite(actual.pose.x));
          EXPECT_FALSE(std::isfinite(actual.pose.y));
        }
        if (wheel_base == -1.0 || std::isinf(wheel_base)) {
          EXPECT_NEAR(actual.pose.x, expected.x, 1e-14);
          EXPECT_NEAR(actual.pose.y, expected.y, 1e-14);
        }
        expect_formula_bits(actual.pose.yaw, expected.yaw);
        EXPECT_EQ(actual.joint_angles, initial.joint_angles);
      }
    }
  }
}
TEST(Ackermann, SteeringFromTurningRadiusValuesAndBits)
{
  using autoware::vehicle_kinematics::steer_angle_from_turning_radius;
  for (double wheel_base : {1e-6, 0.1, 2.7, 10.0}) {
    const AckermannParams p{wheel_base};
    for (double radius : {-1e12, -100.0, -3.0, -0.1, -1e-12, 1e-12, 0.1, 3.0, 100.0, 1e12}) {
      const double expected = std::atan(wheel_base / radius);
      const double actual = steer_angle_from_turning_radius(p, radius);
      EXPECT_EQ(std::memcmp(&actual, &expected, sizeof(double)), 0);
      EXPECT_EQ(std::signbit(actual), std::signbit(radius));
      EXPECT_DOUBLE_EQ(steer_angle_from_turning_radius(p, -radius), -actual);
    }
  }
  EXPECT_DOUBLE_EQ(steer_angle_from_turning_radius(AckermannParams{2.0}, 2.0), pi / 4);
}

TEST(Ackermann, SteeringFromTurningRadiusRoundTrips)
{
  using autoware::vehicle_kinematics::steer_angle_from_turning_radius;
  using autoware::vehicle_kinematics::turning_radius_from_steer_angle;
  const AckermannParams p{2.7};
  for (double angle : {-1.2, -0.3, -0.001, 0.001, 0.3, 1.2}) {
    const auto radius = turning_radius_from_steer_angle(p, angle);
    EXPECT_NEAR(steer_angle_from_turning_radius(p, radius), angle, 1e-14);
  }
  for (double radius : {-100.0, -3.0, -0.1, 0.1, 3.0, 100.0}) {
    const auto angle = steer_angle_from_turning_radius(p, radius);
    EXPECT_NEAR(turning_radius_from_steer_angle(p, angle), radius, 1e-12);
  }
}

TEST(Ackermann, SteeringFromTurningRadiusEdges)
{
  using autoware::vehicle_kinematics::steer_angle_from_turning_radius;
  const AckermannParams p{2.7};
  const double inf = std::numeric_limits<double>::infinity();
  const double quiet_nan = std::numeric_limits<double>::quiet_NaN();
  for (double radius : {-0.0, 0.0, -inf, inf}) {
    const double expected = std::atan(p.wheel_base / radius);
    const double actual = steer_angle_from_turning_radius(p, radius);
    EXPECT_EQ(std::memcmp(&actual, &expected, sizeof(double)), 0);
    EXPECT_EQ(std::signbit(actual), std::signbit(radius));
    EXPECT_EQ(std::abs(actual), std::isinf(radius) ? 0.0 : pi / 2);
  }
  for (double wheel_base : {0.0, -0.0, -1.0, inf, -inf, quiet_nan}) {
    for (double radius : {-3.0, 3.0, -0.0, 0.0, -inf, inf}) {
      expect_formula_bits(
        steer_angle_from_turning_radius(AckermannParams{wheel_base}, radius),
        std::atan(wheel_base / radius));
    }
  }
}
}  // namespace
