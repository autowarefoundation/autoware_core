// Copyright 2024 Autoware Foundation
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

#include "src/ekf_localizer.hpp"
#include "utils/hyper_parameters.hpp"
#include "utils/state_index.hpp"

#include <autoware_utils_geometry/msg/covariance.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.hpp>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace autoware::ekf_localizer
{
// Floating point tolerance at EXPECT_NEAR and similar checks
constexpr float near_tol = 1e-4F;

namespace
{
// Build a HyperParameters instance with hand-set values, so EKFLocalizer can be exercised without a
// live rclcpp::Node. HyperParameters is a plain data struct (no rclcpp dependency); the test owns
// the values it cares about and value-initializes the rest to zero/empty.
HyperParameters make_params()
{
  HyperParameters params{};  // value-initialize every field to zero/empty

  params.show_debug_info = false;
  params.ekf_rate = 50.0;
  params.ekf_dt = 1.0 / 50.0;
  params.tf_rate_ = 10.0;
  params.enable_yaw_bias_estimation = true;
  params.extend_state_step = 50;
  params.pose_frame_id = "map";
  params.pose_additional_delay = 0.0;
  params.pose_gate_dist = 10000.0;
  params.pose_smoothing_steps = 5;
  params.max_pose_queue_size = 5;
  params.twist_additional_delay = 0.0;
  params.twist_gate_dist = 10000.0;
  params.twist_smoothing_steps = 2;
  params.max_twist_queue_size = 7;
  params.proc_stddev_vx_c = 10.0;
  params.proc_stddev_wz_c = 5.0;
  params.proc_stddev_yaw_c = 0.005;
  params.z_filter_proc_dev = 1.0;
  params.roll_filter_proc_dev = 0.01;
  params.pitch_filter_proc_dev = 0.01;
  params.ellipse_scale = 3.0;

  return params;
}

std::shared_ptr<EKFLocalizer> make_ekf_localizer(const HyperParameters & params)
{
  return std::make_shared<EKFLocalizer>(params);
}

geometry_msgs::msg::PoseWithCovarianceStamped make_pose(
  const double x, const double y, const double yaw, const std::string & frame_id,
  const rclcpp::Time & stamp)
{
  geometry_msgs::msg::PoseWithCovarianceStamped pose;
  pose.header.frame_id = frame_id;
  pose.header.stamp = stamp;
  pose.pose.pose.position.x = x;
  pose.pose.pose.position.y = y;
  pose.pose.pose.position.z = 0.0;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  pose.pose.pose.orientation.x = q.x();
  pose.pose.pose.orientation.y = q.y();
  pose.pose.pose.orientation.z = q.z();
  pose.pose.pose.orientation.w = q.w();
  pose.pose.covariance.fill(0.0);
  using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
  pose.pose.covariance[COV_IDX::X_X] = 1.0;
  pose.pose.covariance[COV_IDX::Y_Y] = 1.0;
  pose.pose.covariance[COV_IDX::Z_Z] = 1.0;
  pose.pose.covariance[COV_IDX::ROLL_ROLL] = 0.01;
  pose.pose.covariance[COV_IDX::PITCH_PITCH] = 0.01;
  pose.pose.covariance[COV_IDX::YAW_YAW] = 0.01;
  return pose;
}

geometry_msgs::msg::TwistWithCovarianceStamped make_twist(
  const double vx, const double wz, const std::string & frame_id, const rclcpp::Time & stamp)
{
  geometry_msgs::msg::TwistWithCovarianceStamped twist;
  twist.header.frame_id = frame_id;
  twist.header.stamp = stamp;
  twist.twist.twist.linear.x = vx;
  twist.twist.twist.angular.z = wz;
  twist.twist.covariance.fill(0.0);
  using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
  twist.twist.covariance[COV_IDX::X_X] = 1.0;
  twist.twist.covariance[COV_IDX::YAW_YAW] = 1.0;
  return twist;
}

geometry_msgs::msg::TransformStamped identity_transform()
{
  geometry_msgs::msg::TransformStamped transform;
  transform.transform.rotation.w = 1.0;
  return transform;
}

}  // namespace

// ---------------------------------------------------------------------------
// find_closest_delay_time_index
// ---------------------------------------------------------------------------
TEST(TestEKFLocalizer, FindClosestDelayTimeIndex)
{
  const auto params = make_params();
  auto ekf_localizer = make_ekf_localizer(params);

  // Build a strictly increasing delay-time table: front becomes 0 and the rest accumulate.
  // After one accumulate_delay_time(dt), the table is [0, 1e15 + dt, 1e15 + dt, ...].
  // Repeatedly accumulating builds a monotonically-increasing prefix.
  const double dt = 0.1;
  for (size_t i = 0; i < params.extend_state_step; ++i) {
    ekf_localizer->accumulate_delay_time(dt);
  }
  // After extend_state_step accumulations the table is [0, dt, 2*dt, ..., (n-1)*dt].

  // target below the first element -> lower_bound at begin -> index 0
  EXPECT_EQ(ekf_localizer->find_closest_delay_time_index(-1.0), 0u);

  // target exactly the first element (0) -> begin -> index 0
  EXPECT_EQ(ekf_localizer->find_closest_delay_time_index(0.0), 0u);

  // closest-of-two: a value between two grid points snaps to the nearer one.
  // grid is 0, 0.1, 0.2, ...; 0.14 is closer to 0.1 (index 1) than 0.2 (index 2).
  EXPECT_EQ(ekf_localizer->find_closest_delay_time_index(0.14), 1u);
  // 0.16 is closer to 0.2 (index 2).
  EXPECT_EQ(ekf_localizer->find_closest_delay_time_index(0.16), 2u);

  // target beyond the last element -> returns size (== extend_state_step).
  const double beyond = static_cast<double>(params.extend_state_step) * dt + 1.0;
  EXPECT_EQ(ekf_localizer->find_closest_delay_time_index(beyond), params.extend_state_step);
}

// Degenerate configuration: extend_state_step == 0 leaves accumulated_delay_times_ empty.
// find_closest_delay_time_index() must not dereference .back() on the empty table; it returns the
// safe index 0 (== size()) for any target instead of crashing. The default of 50 must NOT mask
// this, so the test sets extend_state_step to 0 explicitly.
TEST(TestEKFLocalizer, FindClosestDelayTimeIndexEmptyTable)
{
  HyperParameters params = make_params();
  params.extend_state_step = 0;
  auto ekf_localizer = make_ekf_localizer(params);

  EXPECT_EQ(ekf_localizer->find_closest_delay_time_index(-1.0), 0u);
  EXPECT_EQ(ekf_localizer->find_closest_delay_time_index(0.0), 0u);
  EXPECT_EQ(ekf_localizer->find_closest_delay_time_index(1.0), 0u);
  EXPECT_EQ(ekf_localizer->find_closest_delay_time_index(1.0e15), 0u);
}

// ---------------------------------------------------------------------------
// accumulate_delay_time: copy_backward shift + accumulation
// ---------------------------------------------------------------------------
TEST(TestEKFLocalizer, AccumulateDelayTime)
{
  HyperParameters params = make_params();
  params.extend_state_step = 4;
  auto ekf_localizer = make_ekf_localizer(params);

  // Initial table is filled with 1.0E15. find_closest_delay_time_index uses the table directly,
  // so we can probe its boundary behaviour to characterize the shift/accumulation.
  const double dt = 0.2;

  // First accumulation: front -> 0, others -> 1e15 + dt (still huge).
  ekf_localizer->accumulate_delay_time(dt);
  // Index 0 corresponds to delay 0.
  EXPECT_EQ(ekf_localizer->find_closest_delay_time_index(0.0), 0u);

  // Second accumulation shifts and the second element becomes 0 + dt = dt, the rest stay huge.
  ekf_localizer->accumulate_delay_time(dt);
  // Now table[0] = 0, table[1] = dt, table[2..] huge. A target at dt snaps to index 1.
  EXPECT_EQ(ekf_localizer->find_closest_delay_time_index(dt), 1u);

  // Third accumulation: table[0]=0, table[1]=dt, table[2]=2*dt, table[3] huge.
  ekf_localizer->accumulate_delay_time(dt);
  EXPECT_EQ(ekf_localizer->find_closest_delay_time_index(2.0 * dt), 2u);

  // A target larger than the (still huge) last element returns size().
  EXPECT_EQ(ekf_localizer->find_closest_delay_time_index(2.0e15), params.extend_state_step);
}

// ---------------------------------------------------------------------------
// Simple1DFilter init + update
// ---------------------------------------------------------------------------
TEST(TestSimple1DFilter, InitAndUpdate)
{
  Simple1DFilter filter;
  // Before init, update() must initialize from the first observation.
  filter.update(5.0, 2.0, 0.1);
  EXPECT_DOUBLE_EQ(filter.get_x(), 5.0);
  EXPECT_DOUBLE_EQ(filter.get_var(), 2.0);

  // A subsequent update performs the Kalman blend.
  // With proc_var = 0, var stays 2.0 during prediction.
  // kalman_gain = var / (var + obs_var) = 2 / (2 + 2) = 0.5.
  // x = 5 + 0.5 * (7 - 5) = 6.0; var = (1 - 0.5) * 2 = 1.0.
  filter.update(7.0, 2.0, 0.1);
  EXPECT_DOUBLE_EQ(filter.get_x(), 6.0);
  EXPECT_DOUBLE_EQ(filter.get_var(), 1.0);
}

TEST(TestSimple1DFilter, ProcessVarianceInflatesPrediction)
{
  Simple1DFilter filter;
  filter.set_proc_var(4.0);  // proc_var_x_c_
  filter.init(0.0, 1.0);     // x_ = 0, var_ = 1.0

  // Prediction step: proc_var_x_d = 4.0 * dt^2 = 4.0 * 0.25 = 1.0; var = 1.0 + 1.0 = 2.0.
  // Update step: kalman_gain = 2 / (2 + 2) = 0.5; x = 0 + 0.5 * (10 - 0) = 5.0;
  // var = (1 - 0.5) * 2 = 1.0.
  filter.update(10.0, 2.0, 0.5);
  EXPECT_DOUBLE_EQ(filter.get_x(), 5.0);
  EXPECT_DOUBLE_EQ(filter.get_var(), 1.0);
}

// ---------------------------------------------------------------------------
// compensate_rph_with_delay: zero vs non-zero angular velocity, delta_z correction
// ---------------------------------------------------------------------------
TEST(TestEKFLocalizer, CompensateRphWithDelayZeroAngularVelocity)
{
  const auto params = make_params();
  auto ekf_localizer = make_ekf_localizer(params);

  const rclcpp::Time stamp(100, 0, RCL_ROS_TIME);
  auto pose = make_pose(1.0, 2.0, 0.3, "map", stamp);

  const tf2::Vector3 zero_angular_velocity(0.0, 0.0, 0.0);
  const double delay_time = 0.2;
  const auto compensated =
    ekf_localizer->compensate_rph_with_delay(pose, zero_angular_velocity, delay_time);

  // With zero angular velocity the orientation is unchanged (delta is identity).
  EXPECT_NEAR(compensated.pose.pose.orientation.x, pose.pose.pose.orientation.x, 1e-9);
  EXPECT_NEAR(compensated.pose.pose.orientation.y, pose.pose.pose.orientation.y, 1e-9);
  EXPECT_NEAR(compensated.pose.pose.orientation.z, pose.pose.pose.orientation.z, 1e-9);
  EXPECT_NEAR(compensated.pose.pose.orientation.w, pose.pose.pose.orientation.w, 1e-9);

  // The header stamp is shifted forward by delay_time.
  const rclcpp::Time compensated_stamp(compensated.header.stamp);
  EXPECT_NEAR(compensated_stamp.seconds(), stamp.seconds() + delay_time, 1e-9);

  // With a fresh ekf_localizer (VX == 0) and zero pitch, delta_z is 0.
  EXPECT_NEAR(compensated.pose.pose.position.z, pose.pose.pose.position.z, 1e-9);
}

TEST(TestEKFLocalizer, CompensateRphWithDelayNonZeroAngularVelocity)
{
  const auto params = make_params();
  auto ekf_localizer = make_ekf_localizer(params);

  const rclcpp::Time stamp(100, 0, RCL_ROS_TIME);
  auto pose = make_pose(0.0, 0.0, 0.0, "map", stamp);

  // Non-zero yaw rate -> orientation must rotate by omega * delay_time about Z.
  const tf2::Vector3 angular_velocity(0.0, 0.0, 1.0);
  const double delay_time = 0.5;
  const auto compensated =
    ekf_localizer->compensate_rph_with_delay(pose, angular_velocity, delay_time);

  // Expected yaw delta = |omega| * delay_time = 1.0 * 0.5 = 0.5 rad.
  tf2::Quaternion q(
    compensated.pose.pose.orientation.x, compensated.pose.pose.orientation.y,
    compensated.pose.pose.orientation.z, compensated.pose.pose.orientation.w);
  const double yaw = tf2::getYaw(q);
  EXPECT_NEAR(yaw, 0.5, 1e-6);
}

TEST(TestEKFLocalizer, UpdateStepReportsBothStartupConditions)
{
  const auto params = make_params();
  auto ekf_localizer = make_ekf_localizer(params);

  const rclcpp::Time t_curr(100, 0, RCL_ROS_TIME);

  // Call update_step without activating or initializing
  auto result = ekf_localizer->update_step(t_curr);

  // Expect early return flags to be correctly set
  EXPECT_FALSE(result.is_activated);
  EXPECT_FALSE(result.is_set_initialpose);
}

TEST(TestEKFLocalizer, UpdateStepNormalExecution)
{
  const auto params = make_params();
  auto ekf_localizer = make_ekf_localizer(params);

  const rclcpp::Time t0(100, 0, RCL_ROS_TIME);
  ekf_localizer->initialize(make_pose(0.0, 0.0, 0.0, "map", t0), identity_transform());
  ekf_localizer->activate(true);

  // Push measurements to temporary queues
  const rclcpp::Time t1(100, 1e8, RCL_ROS_TIME);  // 0.1s later
  auto pose = make_pose(1.0, 0.0, 0.0, "map", t1);
  auto twist = make_twist(1.0, 0.0, "base_link", t1);

  using PoseWithCov = geometry_msgs::msg::PoseWithCovarianceStamped;
  using TwistWithCov = geometry_msgs::msg::TwistWithCovarianceStamped;

  ekf_localizer->push_pose(std::make_shared<PoseWithCov>(pose));
  ekf_localizer->push_twist(std::make_shared<TwistWithCov>(twist));

  auto result = ekf_localizer->update_step(t1);

  // Expects flags OK
  EXPECT_TRUE(result.is_activated);
  EXPECT_TRUE(result.is_set_initialpose);

  // Expects mega-struct assembly and frame IDs OK
  EXPECT_EQ(result.pose.header.frame_id, "map");
  EXPECT_EQ(result.twist.header.frame_id, "base_link");
  EXPECT_EQ(result.odom.child_frame_id, "base_link");
  EXPECT_EQ(result.odom.header.frame_id, "map");

  // Expects queues drained and processed (so no_update_count resets to 0)
  EXPECT_EQ(result.pose_diag_info.no_update_count, 0u);
  EXPECT_EQ(result.twist_diag_info.no_update_count, 0u);

  // Expects math algorithms were triggered (ellipse should be > 0)
  EXPECT_GT(result.ellipse_long_radius, 0.0);
}

TEST(TestEKFLocalizer, UpdateStepPassesGatesWithoutNewInput)
{
  using PoseWithCov = geometry_msgs::msg::PoseWithCovarianceStamped;
  using TwistWithCov = geometry_msgs::msg::TwistWithCovarianceStamped;

  // Arrange
  const auto params = make_params();
  auto ekf_localizer = make_ekf_localizer(params);
  const auto ekf_period = rclcpp::Duration::from_seconds(params.ekf_dt);

  const rclcpp::Time t0(100, 0, RCL_ROS_TIME);
  ekf_localizer->initialize(make_pose(0.0, 0.0, 0.0, "map", t0), identity_transform());
  ekf_localizer->activate(true);

  // Process one pose and one twist so the gate diagnostics hold real (non-NaN) values
  // that must not be carried over to the tick under test.
  const rclcpp::Time t1(100, 1e8, RCL_ROS_TIME);
  ekf_localizer->push_pose(std::make_shared<PoseWithCov>(make_pose(0.0, 0.0, 0.0, "map", t1)));
  ekf_localizer->push_twist(std::make_shared<TwistWithCov>(make_twist(0.0, 0.0, "base_link", t1)));
  const auto result_with_input = ekf_localizer->update_step(t1);
  ASSERT_FALSE(std::isnan(result_with_input.pose_diag_info.delay_time));   // precondition
  ASSERT_FALSE(std::isnan(result_with_input.twist_diag_info.delay_time));  // precondition

  // Tick without new input until the smoothing steps have consumed the queued measurements
  // (input rate lower than EKF rate), so that the next tick starts with empty queues.
  const size_t n_ticks = std::max(params.pose_smoothing_steps, params.twist_smoothing_steps);
  rclcpp::Time t_curr = t1;
  for (size_t i = 1; i < n_ticks; ++i) {
    t_curr = t_curr + ekf_period;
    ekf_localizer->update_step(t_curr);
  }
  const rclcpp::Time t_without_input = t_curr + ekf_period;

  // Act
  const auto result = ekf_localizer->update_step(t_without_input);

  // Assert: gates passed and values not carried over from previous ticks
  EXPECT_EQ(result.pose_diag_info.queue_size, 0u);
  EXPECT_EQ(result.twist_diag_info.queue_size, 0u);
  EXPECT_GT(result.pose_diag_info.no_update_count, 0u);
  EXPECT_GT(result.twist_diag_info.no_update_count, 0u);
  EXPECT_TRUE(result.pose_diag_info.is_passed_delay_gate);
  EXPECT_TRUE(result.pose_diag_info.is_passed_mahalanobis_gate);
  EXPECT_TRUE(result.twist_diag_info.is_passed_delay_gate);
  EXPECT_TRUE(result.twist_diag_info.is_passed_mahalanobis_gate);
  EXPECT_TRUE(std::isnan(result.pose_diag_info.delay_time));
  EXPECT_TRUE(std::isnan(result.pose_diag_info.mahalanobis_distance));
  EXPECT_TRUE(std::isnan(result.twist_diag_info.delay_time));
  EXPECT_TRUE(std::isnan(result.twist_diag_info.mahalanobis_distance));
}

TEST(TestEKFLocalizer, UpdateStepAsyncWarningPropagation)
{
  auto params = make_params();
  params.max_twist_queue_size = 1;  // Now I tighten queue limit here
  auto ekf_localizer = make_ekf_localizer(params);

  const rclcpp::Time t0(100, 0, RCL_ROS_TIME);
  ekf_localizer->initialize(make_pose(0.0, 0.0, 0.0, "map", t0), identity_transform());
  ekf_localizer->activate(true);

  // Flood staging queue to trigger async warning
  auto twist = make_twist(1.0, 0.0, "base_link", t0);
  using TwistWithCov = geometry_msgs::msg::TwistWithCovarianceStamped;

  ekf_localizer->push_twist(std::make_shared<TwistWithCov>(twist));
  ekf_localizer->push_twist(std::make_shared<TwistWithCov>(twist));

  // Execute to drain warnings
  auto result = ekf_localizer->update_step(t0);

  // Expects flood warning was successfully packaged into struct
  ASSERT_FALSE(result.warnings.empty());
  // The staging queue drops measurements that were never used, so it is a WARN at once
  const auto staging_warning = std::find_if(
    result.warnings.begin(), result.warnings.end(),
    [](const CoreWarning & w) { return w.text.find("staging queue") != std::string::npos; });
  ASSERT_NE(staging_warning, result.warnings.end());
  EXPECT_EQ(staging_warning->level, CoreWarning::Level::WARN);
}

TEST(TestEKFLocalizer, UpdateStepWarnsWhenQueueOverflowsInManyRecentTicks)
{
  using TwistWithCov = geometry_msgs::msg::TwistWithCovarianceStamped;

  // Arrange: max_twist_queue_size twists fill the staging queue without overflowing it. Each twist
  // is used in 2 ticks, so 2 such ticks in a row overflow the main queue in the second one.
  const auto params = make_params();
  ASSERT_EQ(params.twist_smoothing_steps, 2u);
  auto ekf_localizer = make_ekf_localizer(params);
  const auto twist_period = rclcpp::Duration::from_seconds(0.01);

  rclcpp::Time t_curr(100, 0, RCL_ROS_TIME);
  ekf_localizer->initialize(make_pose(0.0, 0.0, 0.0, "map", t_curr), identity_transform());
  ekf_localizer->activate(true);

  const auto push_twists_and_tick = [&](const size_t n_twists) {
    for (size_t i = 0; i < n_twists; ++i) {
      t_curr = t_curr + twist_period;
      ekf_localizer->push_twist(
        std::make_shared<TwistWithCov>(make_twist(1.0, 0.0, "base_link", t_curr)));
    }
    return ekf_localizer->update_step(t_curr);
  };
  const auto twist_queue_warnings = [](const EKFUpdateResult & result) {
    std::vector<CoreWarning> warnings;
    for (const auto & warning : result.warnings) {
      if (warning.text.find("queue") != std::string::npos) {
        EXPECT_NE(warning.text.find("Twist queue size"), std::string::npos) << warning.text;
        warnings.push_back(warning);
      }
    }
    return warnings;
  };
  const size_t n = params.max_twist_queue_size;

  // Act & Assert: the queue overflows in every third tick, never in consecutive ticks.
  // It is an INFO up to queue_overflow_count_to_warn - 1 overflows, and a WARN from then on.
  for (size_t count = 1; count <= queue_overflow_count_to_warn + 1; ++count) {
    EXPECT_TRUE(twist_queue_warnings(push_twists_and_tick(n)).empty()) << "count " << count;
    const auto result = push_twists_and_tick(n);
    const auto warnings = twist_queue_warnings(result);
    ASSERT_EQ(warnings.size(), 1u) << "count " << count;
    const auto expected_level =
      count < queue_overflow_count_to_warn ? CoreWarning::Level::INFO : CoreWarning::Level::WARN;
    EXPECT_EQ(warnings.front().level, expected_level) << warnings.front().text;
    EXPECT_EQ(result.twist_diag_info.queue_overflow_count, count);
    EXPECT_TRUE(twist_queue_warnings(push_twists_and_tick(0)).empty()) << "count " << count;
  }

  // After queue_overflow_window ticks without overflow, the next overflow is an INFO again
  EKFUpdateResult result;
  for (size_t i = 1; i < queue_overflow_window; ++i) {
    result = push_twists_and_tick(0);
    EXPECT_TRUE(twist_queue_warnings(result).empty());
  }
  EXPECT_EQ(result.twist_diag_info.queue_overflow_count, 0u);
  EXPECT_TRUE(twist_queue_warnings(push_twists_and_tick(n)).empty());
  result = push_twists_and_tick(n);
  const auto warnings = twist_queue_warnings(result);
  ASSERT_EQ(warnings.size(), 1u);
  EXPECT_EQ(warnings.front().level, CoreWarning::Level::INFO);
  EXPECT_EQ(result.twist_diag_info.queue_overflow_count, 1u);
}

TEST(TestEKFLocalizer, UpdateStepWarnsWhenUndersizedQueueOverflowsIntermittently)
{
  using TwistWithCov = geometry_msgs::msg::TwistWithCovarianceStamped;

  // Arrange: 60 Hz twists and a 50 Hz EKF bring 1 or 2 twists per tick, so each tick has 2 or 3
  // twists to use, and a size of 2 overflows the queue in 2 of every 5 ticks
  auto params = make_params();
  params.max_twist_queue_size = 2;
  ASSERT_EQ(params.twist_smoothing_steps, 2u);
  auto ekf_localizer = make_ekf_localizer(params);

  const rclcpp::Time t0(100, 0, RCL_ROS_TIME);
  ekf_localizer->initialize(make_pose(0.0, 0.0, 0.0, "map", t0), identity_transform());
  ekf_localizer->activate(true);

  // Act
  size_t n_twists = 0;
  size_t n_info = 0;
  size_t n_warn = 0;
  for (size_t k = 1; k <= queue_overflow_window; ++k) {
    const double t_tick = static_cast<double>(k) / params.ekf_rate;
    for (; (static_cast<double>(n_twists) + 0.5) / 60.0 <= t_tick; ++n_twists) {
      const auto t =
        t0 + rclcpp::Duration::from_seconds((static_cast<double>(n_twists) + 0.5) / 60.0);
      ekf_localizer->push_twist(
        std::make_shared<TwistWithCov>(make_twist(1.0, 0.0, "base_link", t)));
    }
    const auto result = ekf_localizer->update_step(t0 + rclcpp::Duration::from_seconds(t_tick));
    for (const auto & warning : result.warnings) {
      EXPECT_EQ(warning.text.find("staging queue"), std::string::npos) << warning.text;
      if (warning.text.find("Twist queue size") != std::string::npos) {
        ++(warning.level == CoreWarning::Level::WARN ? n_warn : n_info);
      }
    }
  }

  // Assert: the queue never overflows in queue_overflow_count_to_warn consecutive ticks, but it
  // is a WARN once it has overflowed in queue_overflow_count_to_warn ticks
  EXPECT_EQ(n_info, queue_overflow_count_to_warn - 1);
  EXPECT_GT(n_warn, 0u);
}

TEST(TestEKFLocalizer, UpdateStepKeepsTwistsWhenTickIsLate)
{
  using TwistWithCov = geometry_msgs::msg::TwistWithCovarianceStamped;

  // Arrange: 100 Hz twists and a 50 Hz EKF, i.e. 2 twists per tick
  const auto params = make_params();
  auto ekf_localizer = make_ekf_localizer(params);
  const auto twist_period = rclcpp::Duration::from_seconds(0.01);

  rclcpp::Time t_curr(100, 0, RCL_ROS_TIME);
  ekf_localizer->initialize(make_pose(0.0, 0.0, 0.0, "map", t_curr), identity_transform());
  ekf_localizer->activate(true);

  const auto push_twists_and_tick = [&](const int n_twists) {
    for (int i = 0; i < n_twists; ++i) {
      t_curr = t_curr + twist_period;
      ekf_localizer->push_twist(
        std::make_shared<TwistWithCov>(make_twist(1.0, 0.0, "base_link", t_curr)));
    }
    return ekf_localizer->update_step(t_curr);
  };

  push_twists_and_tick(2);
  const auto result_on_time = push_twists_and_tick(2);
  ASSERT_EQ(result_on_time.twist_diag_info.queue_size, 4u);  // precondition: steady state

  // Act: the tick is late by one period (2 more twists), and jitter brings 1 twist forward
  const auto result_late = push_twists_and_tick(5);

  // Assert: the queue is exactly full, and neither queue drops a twist
  EXPECT_EQ(result_late.twist_diag_info.queue_size, params.max_twist_queue_size);
  const auto result_next = push_twists_and_tick(1);
  EXPECT_EQ(
    result_next.twist_diag_info.queue_size, 6u);  // the 5 twists of the late tick are reused
  for (const auto & result : {result_late, result_next}) {
    for (const auto & warning : result.warnings) {
      EXPECT_EQ(warning.text.find("queue"), std::string::npos) << warning.text;
    }
  }
}

TEST(TestEKFLocalizer, UpdateStepDeterministicKinematics)
{
  auto params = make_params();
  auto ekf_localizer = make_ekf_localizer(params);

  rclcpp::Time t_curr(100, 0, RCL_ROS_TIME);
  ekf_localizer->initialize(make_pose(0.0, 0.0, 0.0, "map", t_curr), identity_transform());
  ekf_localizer->activate(true);

  EKFUpdateResult result;

  // Run filter for 1s (50 ticks at 50Hz, each 0.02s) in loop (deterministic)
  for (int i = 1; i <= 50; ++i) {
    t_curr = t_curr + rclcpp::Duration::from_seconds(0.02);
    auto twist = make_twist(5.0, 0.0, "base_link", t_curr);
    using TwistWithCov = geometry_msgs::msg::TwistWithCovarianceStamped;

    ekf_localizer->push_twist(std::make_shared<TwistWithCov>(twist));
    result = ekf_localizer->update_step(t_curr);
  }

  // This result is now 100% deterministic, fetched from a good run
  EXPECT_NEAR(result.pose.pose.position.x, 4.38252, near_tol);
  EXPECT_NEAR(result.pose.pose.position.y, 0.0, near_tol);

  // Expects memory of covariance to grow due to prediction
  using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
  EXPECT_GT(result.pose_cov.pose.covariance[COV_IDX::X_X], 1.0);
}

TEST(TestEKFLocalizer, UpdateStepCounterChecks)
{
  const auto params = make_params();

  // Params fetched from legacy code setup
  const int update_count_warn = 50;
  const int update_count_error = update_count_warn * 2;

  auto ekf_localizer = make_ekf_localizer(params);

  rclcpp::Time t_curr(100, 0, RCL_ROS_TIME);
  ekf_localizer->initialize(make_pose(0.0, 0.0, 0.0, "map", t_curr), identity_transform());
  ekf_localizer->activate(true);

  EKFUpdateResult result;

  // Some ticks, no sensor inputs (reach warn threshold)
  for (int i = 1; i <= update_count_warn; ++i) {
    t_curr = t_curr + rclcpp::Duration::from_seconds(0.02);
    result = ekf_localizer->update_step(t_curr);
  }

  // Diagnostic counters should hit WARN threshold
  EXPECT_EQ(result.pose_diag_info.no_update_count, update_count_warn);
  EXPECT_EQ(result.twist_diag_info.no_update_count, update_count_warn);

  // Advance exactly those more ticks (reach error threshold)
  for (int i = 1; i <= update_count_warn; ++i) {
    t_curr = t_curr + rclcpp::Duration::from_seconds(0.02);
    result = ekf_localizer->update_step(t_curr);
  }

  // The diagnostics counter should hit ERROR threshold
  EXPECT_EQ(result.pose_diag_info.no_update_count, update_count_error);
  EXPECT_EQ(result.twist_diag_info.no_update_count, update_count_error);
}

// ---------------------------------------------------------------------------
// measurement_update_pose: success and safety-critical rejection branches
// ---------------------------------------------------------------------------
class MeasurementUpdatePose : public ::testing::Test
{
protected:
  void SetUp() override
  {
    params_ = make_params();
    reset_ekf_localizer();
  }

  // (Re)build the ekf_localizer from the current params_, initialize at the origin, fill the
  // delay-time table with realistic small values (one accumulation per predict cycle in the real
  // node), and run a prediction so the EKF state is well-defined.
  void reset_ekf_localizer()
  {
    ekf_localizer_ = make_ekf_localizer(params_);
    const rclcpp::Time t0(100, 0, RCL_ROS_TIME);
    auto initial_pose = make_pose(0.0, 0.0, 0.0, "map", t0);
    ekf_localizer_->initialize(initial_pose, identity_transform());
    for (size_t i = 0; i < params_.extend_state_step; ++i) {
      ekf_localizer_->accumulate_delay_time(params_.ekf_dt);
    }
    std::vector<CoreWarning> warnings;
    ekf_localizer_->predict_with_delay(params_.ekf_dt, warnings);
  }

  HyperParameters params_;
  std::shared_ptr<EKFLocalizer> ekf_localizer_;
};

TEST_F(MeasurementUpdatePose, AcceptsValidMeasurement)
{
  using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
  const rclcpp::Time t_curr(100, 0, RCL_ROS_TIME);

  // Feed a measurement offset from the predicted state (origin) so a real Kalman update has an
  // externally-observable effect: the state must move toward the measurement and the position
  // covariance must shrink. A silent no-op after passing the gates would leave the state at the
  // origin and the covariance unchanged, failing these postconditions.
  auto pose = make_pose(1.0, 2.0, 0.0, "map", t_curr);

  const auto pose_before = ekf_localizer_->get_current_pose(false);
  const auto cov_before = ekf_localizer_->get_current_pose_covariance();
  EXPECT_DOUBLE_EQ(pose_before.pose.position.x, 0.0);
  EXPECT_DOUBLE_EQ(pose_before.pose.position.y, 0.0);

  std::vector<CoreWarning> warnings;
  EKFDiagnosticInfo diag;
  const bool ok = ekf_localizer_->measurement_update_pose(pose, t_curr.seconds(), diag, warnings);

  EXPECT_TRUE(ok);
  EXPECT_EQ(warnings.size(), 0u);  // No warning on valid measurement
  EXPECT_TRUE(diag.is_passed_delay_gate);
  EXPECT_TRUE(diag.is_passed_mahalanobis_gate);

  // Postcondition: the state is blended toward the measurement (strictly between the prior
  // estimate and the measurement), not snapped to it.
  const auto pose_after = ekf_localizer_->get_current_pose(false);
  EXPECT_GT(pose_after.pose.position.x, 0.0);
  EXPECT_LT(pose_after.pose.position.x, 1.0);
  EXPECT_GT(pose_after.pose.position.y, 0.0);
  EXPECT_LT(pose_after.pose.position.y, 2.0);

  // Postcondition: the position covariance is reduced by incorporating the measurement.
  const auto cov_after = ekf_localizer_->get_current_pose_covariance();
  EXPECT_LT(cov_after[COV_IDX::X_X], cov_before[COV_IDX::X_X]);
  EXPECT_LT(cov_after[COV_IDX::Y_Y], cov_before[COV_IDX::Y_Y]);
}

TEST_F(MeasurementUpdatePose, RejectsOnDelayGate)
{
  // A pose timestamped far in the past produces a delay larger than the table threshold,
  // so delay_step >= extend_state_step and the update is rejected.
  const rclcpp::Time t_curr(1000, 0, RCL_ROS_TIME);
  const rclcpp::Time t_old(100, 0, RCL_ROS_TIME);
  auto pose = make_pose(0.0, 0.0, 0.0, "map", t_old);

  std::vector<CoreWarning> warnings;
  EKFDiagnosticInfo diag;
  const bool ok = ekf_localizer_->measurement_update_pose(pose, t_curr.seconds(), diag, warnings);

  EXPECT_FALSE(ok);
  EXPECT_FALSE(diag.is_passed_delay_gate);
}

TEST_F(MeasurementUpdatePose, RejectsOnNan)
{
  const rclcpp::Time t_curr(100, 0, RCL_ROS_TIME);
  auto pose = make_pose(0.0, 0.0, 0.0, "map", t_curr);
  pose.pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();

  EKFDiagnosticInfo diag;
  std::vector<CoreWarning> warnings;
  const bool ok = ekf_localizer_->measurement_update_pose(pose, t_curr.seconds(), diag, warnings);

  EXPECT_FALSE(ok);
  // The NaN gate is reached after the delay gate, so the delay gate is still marked passed.
  EXPECT_TRUE(diag.is_passed_delay_gate);
}

TEST_F(MeasurementUpdatePose, RejectsOnInf)
{
  const rclcpp::Time t_curr(100, 0, RCL_ROS_TIME);
  auto pose = make_pose(0.0, 0.0, 0.0, "map", t_curr);
  pose.pose.pose.position.y = std::numeric_limits<double>::infinity();

  std::vector<CoreWarning> warnings;
  EKFDiagnosticInfo diag;
  const bool ok = ekf_localizer_->measurement_update_pose(pose, t_curr.seconds(), diag, warnings);

  EXPECT_FALSE(ok);
}

TEST_F(MeasurementUpdatePose, RejectsOnMahalanobisGate)
{
  // Tighten the gate so a far-away measurement is rejected by the Mahalanobis distance check.
  params_.pose_gate_dist = 1e-6;
  reset_ekf_localizer();

  const rclcpp::Time t_curr(100, 0, RCL_ROS_TIME);
  auto pose = make_pose(1000.0, 1000.0, 0.0, "map", t_curr);

  std::vector<CoreWarning> warnings;
  EKFDiagnosticInfo diag;
  const bool ok = ekf_localizer_->measurement_update_pose(pose, t_curr.seconds(), diag, warnings);

  EXPECT_FALSE(ok);
  EXPECT_TRUE(diag.is_passed_delay_gate);
  EXPECT_FALSE(diag.is_passed_mahalanobis_gate);
  EXPECT_GT(diag.mahalanobis_distance, 0.0);
}

TEST_F(MeasurementUpdatePose, RejectsOnKalmanUpdateFailure)
{
  using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
  const rclcpp::Time t_curr(100, 0, RCL_ROS_TIME);

  // A NaN in the measurement covariance passes the delay, NaN/Inf (measurement vector only) and
  // Mahalanobis (EKF covariance only) gates, but makes the Kalman gain non-finite inside
  // updateWithDelay, so the update itself fails and must be treated as no update.
  auto pose = make_pose(1.0, 2.0, 0.0, "map", t_curr);
  pose.pose.covariance[COV_IDX::X_X] = std::numeric_limits<double>::quiet_NaN();

  const auto pose_before = ekf_localizer_->get_current_pose(false);
  const auto cov_before = ekf_localizer_->get_current_pose_covariance();

  std::vector<CoreWarning> warnings;
  EKFDiagnosticInfo diag;
  const bool ok = ekf_localizer_->measurement_update_pose(pose, t_curr.seconds(), diag, warnings);

  EXPECT_FALSE(ok);
  // The failure happens after the gates, so both gates are still marked passed.
  EXPECT_TRUE(diag.is_passed_delay_gate);
  EXPECT_TRUE(diag.is_passed_mahalanobis_gate);

  // The rejected measurement must leave the state and covariance untouched.
  const auto pose_after = ekf_localizer_->get_current_pose(false);
  EXPECT_DOUBLE_EQ(pose_after.pose.position.x, pose_before.pose.position.x);
  EXPECT_DOUBLE_EQ(pose_after.pose.position.y, pose_before.pose.position.y);
  EXPECT_DOUBLE_EQ(pose_after.pose.position.z, pose_before.pose.position.z);
  const auto cov_after = ekf_localizer_->get_current_pose_covariance();
  EXPECT_DOUBLE_EQ(cov_after[COV_IDX::X_X], cov_before[COV_IDX::X_X]);
  EXPECT_DOUBLE_EQ(cov_after[COV_IDX::Y_Y], cov_before[COV_IDX::Y_Y]);
  EXPECT_DOUBLE_EQ(cov_after[COV_IDX::YAW_YAW], cov_before[COV_IDX::YAW_YAW]);
}

// ---------------------------------------------------------------------------
// measurement_update_twist: success and safety-critical rejection branches
// ---------------------------------------------------------------------------
class MeasurementUpdateTwist : public ::testing::Test
{
protected:
  void SetUp() override
  {
    params_ = make_params();
    reset_ekf_localizer();
  }

  void reset_ekf_localizer()
  {
    ekf_localizer_ = make_ekf_localizer(params_);
    const rclcpp::Time t0(100, 0, RCL_ROS_TIME);
    auto initial_pose = make_pose(0.0, 0.0, 0.0, "map", t0);
    ekf_localizer_->initialize(initial_pose, identity_transform());
    for (size_t i = 0; i < params_.extend_state_step; ++i) {
      ekf_localizer_->accumulate_delay_time(params_.ekf_dt);
    }
    std::vector<CoreWarning> warnings;
    ekf_localizer_->predict_with_delay(params_.ekf_dt, warnings);
  }

  HyperParameters params_;
  std::shared_ptr<EKFLocalizer> ekf_localizer_;
};

TEST_F(MeasurementUpdateTwist, AcceptsValidMeasurement)
{
  using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
  const rclcpp::Time t_curr(100, 0, RCL_ROS_TIME);

  // Feed a velocity offset from the predicted state (vx == wz == 0) so the update is observable:
  // the velocity estimate must move toward the measurement and the velocity covariance shrink.
  auto twist = make_twist(3.0, 1.0, "base_link", t_curr);

  const auto twist_before = ekf_localizer_->get_current_twist();
  const auto cov_before = ekf_localizer_->get_current_twist_covariance();
  EXPECT_DOUBLE_EQ(twist_before.twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(twist_before.twist.angular.z, 0.0);

  std::vector<CoreWarning> warnings;
  EKFDiagnosticInfo diag;
  const bool ok = ekf_localizer_->measurement_update_twist(twist, t_curr.seconds(), diag, warnings);

  EXPECT_TRUE(ok);
  EXPECT_EQ(warnings.size(), 0u);  // No warning on valid measurement
  EXPECT_TRUE(diag.is_passed_delay_gate);
  EXPECT_TRUE(diag.is_passed_mahalanobis_gate);

  // Postcondition: the velocity estimate is blended toward the measurement, not snapped to it.
  const auto twist_after = ekf_localizer_->get_current_twist();
  EXPECT_GT(twist_after.twist.linear.x, 0.0);
  EXPECT_LT(twist_after.twist.linear.x, 3.0);
  EXPECT_GT(twist_after.twist.angular.z, 0.0);
  EXPECT_LT(twist_after.twist.angular.z, 1.0);

  // Postcondition: the velocity covariance (vx maps to twist covariance X_X) is reduced.
  const auto cov_after = ekf_localizer_->get_current_twist_covariance();
  EXPECT_LT(cov_after[COV_IDX::X_X], cov_before[COV_IDX::X_X]);
}

TEST_F(MeasurementUpdateTwist, RejectsOnDelayGate)
{
  const rclcpp::Time t_curr(1000, 0, RCL_ROS_TIME);
  const rclcpp::Time t_old(100, 0, RCL_ROS_TIME);
  auto twist = make_twist(0.0, 0.0, "base_link", t_old);

  std::vector<CoreWarning> warnings;
  EKFDiagnosticInfo diag;
  const bool ok = ekf_localizer_->measurement_update_twist(twist, t_curr.seconds(), diag, warnings);

  EXPECT_FALSE(ok);
  EXPECT_FALSE(diag.is_passed_delay_gate);
}

TEST_F(MeasurementUpdateTwist, RejectsOnNan)
{
  const rclcpp::Time t_curr(100, 0, RCL_ROS_TIME);
  auto twist = make_twist(0.0, 0.0, "base_link", t_curr);
  twist.twist.twist.linear.x = std::numeric_limits<double>::quiet_NaN();

  std::vector<CoreWarning> warnings;
  EKFDiagnosticInfo diag;
  const bool ok = ekf_localizer_->measurement_update_twist(twist, t_curr.seconds(), diag, warnings);

  EXPECT_FALSE(ok);
  EXPECT_TRUE(diag.is_passed_delay_gate);
}

TEST_F(MeasurementUpdateTwist, RejectsOnInf)
{
  const rclcpp::Time t_curr(100, 0, RCL_ROS_TIME);
  auto twist = make_twist(0.0, 0.0, "base_link", t_curr);
  twist.twist.twist.angular.z = std::numeric_limits<double>::infinity();

  std::vector<CoreWarning> warnings;
  EKFDiagnosticInfo diag;
  const bool ok = ekf_localizer_->measurement_update_twist(twist, t_curr.seconds(), diag, warnings);

  EXPECT_FALSE(ok);
}

TEST_F(MeasurementUpdateTwist, RejectsOnMahalanobisGate)
{
  params_.twist_gate_dist = 1e-6;
  reset_ekf_localizer();

  const rclcpp::Time t_curr(100, 0, RCL_ROS_TIME);
  auto twist = make_twist(1000.0, 1000.0, "base_link", t_curr);

  std::vector<CoreWarning> warnings;
  EKFDiagnosticInfo diag;
  const bool ok = ekf_localizer_->measurement_update_twist(twist, t_curr.seconds(), diag, warnings);

  EXPECT_FALSE(ok);
  EXPECT_TRUE(diag.is_passed_delay_gate);
  EXPECT_FALSE(diag.is_passed_mahalanobis_gate);
  EXPECT_GT(diag.mahalanobis_distance, 0.0);
}

TEST_F(MeasurementUpdateTwist, RejectsOnKalmanUpdateFailure)
{
  using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
  const rclcpp::Time t_curr(100, 0, RCL_ROS_TIME);

  // A NaN in the measurement covariance passes the delay, NaN/Inf (measurement vector only) and
  // Mahalanobis (EKF covariance only) gates, but makes the Kalman gain non-finite inside
  // updateWithDelay, so the update itself fails and must be treated as no update.
  auto twist = make_twist(3.0, 1.0, "base_link", t_curr);
  twist.twist.covariance[COV_IDX::X_X] = std::numeric_limits<double>::quiet_NaN();

  const auto twist_before = ekf_localizer_->get_current_twist();
  const auto cov_before = ekf_localizer_->get_current_twist_covariance();

  std::vector<CoreWarning> warnings;
  EKFDiagnosticInfo diag;
  const bool ok = ekf_localizer_->measurement_update_twist(twist, t_curr.seconds(), diag, warnings);

  EXPECT_FALSE(ok);
  // The failure happens after the gates, so both gates are still marked passed.
  EXPECT_TRUE(diag.is_passed_delay_gate);
  EXPECT_TRUE(diag.is_passed_mahalanobis_gate);

  // The rejected measurement must leave the state and covariance untouched.
  const auto twist_after = ekf_localizer_->get_current_twist();
  EXPECT_DOUBLE_EQ(twist_after.twist.linear.x, twist_before.twist.linear.x);
  EXPECT_DOUBLE_EQ(twist_after.twist.angular.z, twist_before.twist.angular.z);
  const auto cov_after = ekf_localizer_->get_current_twist_covariance();
  EXPECT_DOUBLE_EQ(cov_after[COV_IDX::X_X], cov_before[COV_IDX::X_X]);
  EXPECT_DOUBLE_EQ(cov_after[COV_IDX::YAW_YAW], cov_before[COV_IDX::YAW_YAW]);
}

}  // namespace autoware::ekf_localizer
