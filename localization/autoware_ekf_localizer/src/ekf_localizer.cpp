// Copyright 2018-2019 Autoware Foundation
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

#include "ekf_localizer.hpp"

#include "autoware/localization_util/covariance_ellipse.hpp"
#include "utils/covariance.hpp"
#include "utils/mahalanobis.hpp"
#include "utils/matrix_types.hpp"
#include "utils/measurement.hpp"
#include "utils/numeric.hpp"
#include "utils/state_index.hpp"
#include "utils/state_transition.hpp"
#include "utils/warning_message.hpp"

#include <autoware_utils_geometry/geometry.hpp>
#include <autoware_utils_geometry/msg/covariance.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>

#include <fmt/core.h>
#include <fmt/format.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::ekf_localizer
{

// clang-format off
#define DEBUG_PRINT_MAT(X) {if (params_.show_debug_info) {std::cout << #X << ": " << X << std::endl;}} // NOLINT
// clang-format on

namespace
{
template <typename Queue>
void drop_queue_overflow(
  const std::string & name, Queue & queue, std::deque<bool> & overflow_history,
  EKFDiagnosticInfo & diag_info, std::vector<CoreWarning> & warnings)
{
  // The staging queue holds at most max_queue_size measurements, so this drops only measurements
  // that earlier ticks have used.
  const size_t size = queue.size();
  const bool overflowed = queue.exceeded();
  while (queue.exceeded()) {
    queue.pop();
  }

  overflow_history.push_back(overflowed);
  if (overflow_history.size() > queue_overflow_window) {
    overflow_history.pop_front();
  }
  diag_info.queue_overflow_count =
    static_cast<size_t>(std::count(overflow_history.begin(), overflow_history.end(), true));
  if (!overflowed) {
    return;
  }

  const auto level = diag_info.queue_overflow_count >= queue_overflow_count_to_warn
                       ? CoreWarning::Level::WARN
                       : CoreWarning::Level::INFO;
  warnings.push_back(
    {fmt::format(
       "[EKF] {} queue size ({}) is exceeding max_queue_size ({}), in {} of the last {} ticks; "
       "dropped {} measurement(s) used fewer than smoothing_steps ({}) times. Consider "
       "increasing max_queue_size or reducing input frequency.",
       name, size, queue.max_queue_size(), diag_info.queue_overflow_count, overflow_history.size(),
       size - queue.max_queue_size(), queue.max_age()),
     2000, level});
}
}  // namespace

EKFLocalizer::EKFLocalizer(const HyperParameters & params)
: dim_x_(6),  // x, y, yaw, yaw_bias, vx, wz
  accumulated_delay_times_(params.extend_state_step, 1.0E15),
  params_(params),
  last_angular_velocity_(0.0, 0.0, 0.0),
  ekf_dt_(0.0),
  pose_queue_(params.pose_smoothing_steps, params.max_pose_queue_size),
  twist_queue_(params.twist_smoothing_steps, params.max_twist_queue_size)
{
  Eigen::MatrixXd x = Eigen::MatrixXd::Zero(dim_x_, 1);
  Eigen::MatrixXd p = Eigen::MatrixXd::Identity(dim_x_, dim_x_) * 1.0E15;  // for x & y
  p(IDX::YAW, IDX::YAW) = 50.0;                                            // for yaw
  if (params_.enable_yaw_bias_estimation) {
    p(IDX::YAWB, IDX::YAWB) = 50.0;  // for yaw bias
  }
  p(IDX::VX, IDX::VX) = 1000.0;  // for vx
  p(IDX::WZ, IDX::WZ) = 50.0;    // for wz

  kalman_filter_.init(x, p, static_cast<int>(params_.extend_state_step));
  z_filter_.set_proc_var(params_.z_filter_proc_dev * params_.z_filter_proc_dev);
  roll_filter_.set_proc_var(params_.roll_filter_proc_dev * params_.roll_filter_proc_dev);
  pitch_filter_.set_proc_var(params_.pitch_filter_proc_dev * params_.pitch_filter_proc_dev);
}

void EKFLocalizer::push_pose(const std::shared_ptr<const PoseWithCovariance> & pose)
{
  if (!is_activated_ || !is_set_initialpose_) {
    return;
  }

  auto pose_msg = std::make_shared<PoseWithCovariance>(*pose);

  size_t dropped = 0;
  {
    std::lock_guard<std::mutex> lock(pose_mtx_);
    pose_queue_tmp_.push(pose_msg);
    while (pose_queue_tmp_.size() > params_.max_pose_queue_size) {
      pose_queue_tmp_.pop();
      ++dropped;
    }
  }

  if (dropped > 0) {
    const auto warning = fmt::format(
      "[EKF] Pose staging queue is exceeding max_queue_size ({}); dropped {} oldest "
      "message(s). "
      "The timer callback may be starved. Consider increasing max_queue_size or reducing input "
      "frequency.",
      params_.max_pose_queue_size, dropped);
    std::lock_guard<std::mutex> lock(warning_mtx_);
    async_warnings_.push_back({warning, 2000});
  }
}

void EKFLocalizer::push_twist(const std::shared_ptr<const TwistWithCovariance> & twist)
{
  auto twist_msg = std::make_shared<TwistWithCovariance>(*twist);

  // Ignore twist if velocity is too small.
  // Note that this inequality must not include "equal".
  if (std::abs(twist_msg->twist.twist.linear.x) < params_.threshold_observable_velocity_mps) {
    twist_msg->twist.covariance[0 * 6 + 0] = 10000.0;
  }

  size_t dropped = 0;
  {
    std::lock_guard<std::mutex> lock(twist_mtx_);
    twist_queue_tmp_.push(twist_msg);
    while (twist_queue_tmp_.size() > params_.max_twist_queue_size) {
      twist_queue_tmp_.pop();
      ++dropped;
    }
  }

  if (dropped > 0) {
    const auto warning = fmt::format(
      "[EKF] Twist staging queue is exceeding max_queue_size ({}); dropped {} oldest "
      "message(s). "
      "The timer callback may be starved. Consider increasing max_queue_size or reducing input "
      "frequency.",
      params_.max_twist_queue_size, dropped);
    std::lock_guard<std::mutex> lock(warning_mtx_);
    async_warnings_.push_back({warning, 2000});
  }
}

void EKFLocalizer::activate(bool active)
{
  if (active) {
    {
      std::lock_guard<std::mutex> lock(pose_mtx_);
      pose_queue_tmp_ = {};
    }
    {
      std::lock_guard<std::mutex> lock(twist_mtx_);
      twist_queue_tmp_ = {};
    }

    pose_queue_.clear();
    twist_queue_.clear();
    pose_queue_overflow_history_.clear();
    twist_queue_overflow_history_.clear();
    last_predict_time_sec_ = std::nullopt;
    pose_diag_info_ = EKFDiagnosticInfo();
    twist_diag_info_ = EKFDiagnosticInfo();
    is_activated_ = true;
  } else {
    is_activated_ = false;
    is_set_initialpose_ = false;
  }
}

EKFUpdateResult EKFLocalizer::update_step(const rclcpp::Time & t_curr)
{
  EKFUpdateResult result;

  const double t_curr_sec = t_curr.seconds();

  // Drain async warnings FIRST, generated in push_* callbacks
  {
    std::lock_guard<std::mutex> lock(warning_mtx_);
    for (const auto & w : async_warnings_) {
      result.warnings.push_back(w);
    }
    async_warnings_.clear();
  }

  result.is_activated = is_activated_;
  result.is_set_initialpose = is_set_initialpose_;

  if (!is_activated_ || !is_set_initialpose_) {
    return result;  // Return early with flags so Node knows to emit errors
  }

  // Drain thread-safe temporary queues
  {
    std::lock_guard<std::mutex> lock(pose_mtx_);
    while (!pose_queue_tmp_.empty()) {
      pose_queue_.push(pose_queue_tmp_.front());
      pose_queue_tmp_.pop();
    }
  }
  {
    std::lock_guard<std::mutex> lock(twist_mtx_);
    while (!twist_queue_tmp_.empty()) {
      twist_queue_.push(twist_queue_tmp_.front());
      twist_queue_tmp_.pop();
    }
  }

  // 1. Init per-tick diagnostics
  // A tick without new measurements passes the gates: missing input is reported by no_update_count.
  pose_diag_info_.queue_size = pose_queue_.size();
  pose_diag_info_.is_passed_delay_gate = true;
  pose_diag_info_.delay_time = std::numeric_limits<double>::quiet_NaN();
  pose_diag_info_.delay_time_threshold = std::numeric_limits<double>::quiet_NaN();
  pose_diag_info_.is_passed_mahalanobis_gate = true;
  pose_diag_info_.mahalanobis_distance = std::numeric_limits<double>::quiet_NaN();

  twist_diag_info_.queue_size = twist_queue_.size();
  twist_diag_info_.is_passed_delay_gate = true;
  twist_diag_info_.delay_time = std::numeric_limits<double>::quiet_NaN();
  twist_diag_info_.delay_time_threshold = std::numeric_limits<double>::quiet_NaN();
  twist_diag_info_.is_passed_mahalanobis_gate = true;
  twist_diag_info_.mahalanobis_distance = std::numeric_limits<double>::quiet_NaN();

  // 2. Queue cap checks
  drop_queue_overflow(
    "Pose", pose_queue_, pose_queue_overflow_history_, pose_diag_info_, result.warnings);
  drop_queue_overflow(
    "Twist", twist_queue_, twist_queue_overflow_history_, twist_diag_info_, result.warnings);

  // 3. Time delta (dt) calculation
  if (last_predict_time_sec_) {
    if (t_curr_sec < *last_predict_time_sec_) {
      result.warnings.push_back({"Detected jump back in time", 0});
    } else {
      ekf_dt_ = t_curr_sec - *last_predict_time_sec_;
      if (ekf_dt_ > 10.0) {
        ekf_dt_ = 10.0;
        result.warnings.push_back({large_ekf_dt_waring_message(ekf_dt_), 0});
      } else if (ekf_dt_ > static_cast<double>(params_.pose_smoothing_steps) / params_.ekf_rate) {
        result.warnings.push_back({too_slow_ekf_dt_waring_message(ekf_dt_), 2000});
      }
      accumulate_delay_time(ekf_dt_);
    }
  }

  last_predict_time_sec_ = t_curr_sec;

  // 4. Prediction
  if (params_.show_debug_info) {
    result.debug_logs.emplace_back(
      "------------------------- start prediction -------------------------");
  }
  stop_watch_.tic();

  predict_with_delay(ekf_dt_, result.warnings);

  if (params_.show_debug_info) {
    result.debug_logs.push_back(
      fmt::format("[EKF] predictKinematicsModel calc time = {:f} [ms]", stop_watch_.toc()));
    result.debug_logs.emplace_back(
      "------------------------- end prediction -------------------------\n");
  }

  // 5. Update pose
  bool pose_is_updated = false;

  if (!pose_queue_.empty()) {
    if (params_.show_debug_info) {
      result.debug_logs.emplace_back(
        "------------------------- start Pose -------------------------");
    }
    stop_watch_.tic();

    const size_t n = pose_queue_.size();
    for (size_t i = 0; i < n; ++i) {
      const auto pose = pose_queue_.pop_increment_age();
      bool is_updated =
        measurement_update_pose(*pose, t_curr_sec, pose_diag_info_, result.warnings);
      pose_is_updated = pose_is_updated || is_updated;
    }

    if (params_.show_debug_info) {
      result.debug_logs.push_back(
        fmt::format("[EKF] measurement_update_pose calc time = {:f} [ms]", stop_watch_.toc()));
      result.debug_logs.emplace_back(
        "------------------------- end Pose -------------------------\n");
    }
  }

  pose_diag_info_.no_update_count = pose_is_updated ? 0 : (pose_diag_info_.no_update_count + 1);

  // 6. Update twist
  bool twist_is_updated = false;

  if (!twist_queue_.empty()) {
    if (params_.show_debug_info) {
      result.debug_logs.emplace_back(
        "------------------------- start Twist -------------------------");
    }
    stop_watch_.tic();

    const size_t n = twist_queue_.size();
    for (size_t i = 0; i < n; ++i) {
      const auto twist = twist_queue_.pop_increment_age();
      bool is_updated =
        measurement_update_twist(*twist, t_curr_sec, twist_diag_info_, result.warnings);
      twist_is_updated = twist_is_updated || is_updated;
    }

    if (params_.show_debug_info) {
      result.debug_logs.push_back(
        fmt::format("[EKF] measurement_update_twist calc time = {:f} [ms]", stop_watch_.toc()));
      result.debug_logs.emplace_back(
        "------------------------- end Twist -------------------------\n");
    }
  }

  twist_diag_info_.no_update_count = twist_is_updated ? 0 : (twist_diag_info_.no_update_count + 1);

  // 7. Result
  // Here packaging fully stamped ROS result struct
  result.pose = get_current_pose(false);
  result.pose.header.stamp = t_curr;
  result.pose.header.frame_id = params_.pose_frame_id;

  result.biased_pose = get_current_pose(true);
  result.biased_pose.header.stamp = t_curr;
  result.biased_pose.header.frame_id = params_.pose_frame_id;

  result.twist = get_current_twist();
  result.twist.header.stamp = t_curr;
  result.twist.header.frame_id = "base_link";

  result.pose_cov.header = result.pose.header;
  result.pose_cov.pose.pose = result.pose.pose;
  result.pose_cov.pose.covariance = get_current_pose_covariance();

  result.biased_pose_cov.header = result.biased_pose.header;
  result.biased_pose_cov.pose.pose = result.biased_pose.pose;
  result.biased_pose_cov.pose.covariance = get_current_pose_covariance();

  result.twist_cov.header = result.twist.header;
  result.twist_cov.twist.twist = result.twist.twist;
  result.twist_cov.twist.covariance = get_current_twist_covariance();

  result.yaw_bias_msg.stamp = result.twist.header.stamp;
  result.yaw_bias_msg.data = get_yaw_bias();

  result.odom.header = result.pose.header;
  result.odom.child_frame_id = "base_link";
  result.odom.pose = result.pose_cov.pose;
  result.odom.twist = result.twist_cov.twist;

  const autoware::localization_util::Ellipse ellipse =
    autoware::localization_util::calculate_xy_ellipse(result.pose_cov.pose, params_.ellipse_scale);
  result.ellipse_long_radius = ellipse.long_radius;
  result.ellipse_size_lateral_direction = ellipse.size_lateral_direction;

  result.pose_diag_info = pose_diag_info_;
  result.twist_diag_info = twist_diag_info_;

  return result;
}

void EKFLocalizer::initialize(
  const PoseWithCovariance & initial_pose, const geometry_msgs::msg::TransformStamped & transform)
{
  Eigen::MatrixXd x(dim_x_, 1);
  Eigen::MatrixXd p = Eigen::MatrixXd::Zero(dim_x_, dim_x_);

  x(IDX::X) = initial_pose.pose.pose.position.x + transform.transform.translation.x;
  x(IDX::Y) = initial_pose.pose.pose.position.y + transform.transform.translation.y;
  x(IDX::YAW) =
    tf2::getYaw(initial_pose.pose.pose.orientation) + tf2::getYaw(transform.transform.rotation);
  x(IDX::YAWB) = 0.0;
  x(IDX::VX) = 0.0;
  x(IDX::WZ) = 0.0;

  using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
  p(IDX::X, IDX::X) = initial_pose.pose.covariance[COV_IDX::X_X];
  p(IDX::Y, IDX::Y) = initial_pose.pose.covariance[COV_IDX::Y_Y];
  p(IDX::YAW, IDX::YAW) = initial_pose.pose.covariance[COV_IDX::YAW_YAW];

  if (params_.enable_yaw_bias_estimation) {
    p(IDX::YAWB, IDX::YAWB) = 0.0001;
  }
  p(IDX::VX, IDX::VX) = 0.01;
  p(IDX::WZ, IDX::WZ) = 0.01;

  kalman_filter_.init(x, p, static_cast<int>(params_.extend_state_step));

  const double z = initial_pose.pose.pose.position.z;

  const auto rpy = autoware_utils_geometry::get_rpy(initial_pose.pose.pose.orientation);

  const double z_var = initial_pose.pose.covariance[COV_IDX::Z_Z];
  const double roll_var = initial_pose.pose.covariance[COV_IDX::ROLL_ROLL];
  const double pitch_var = initial_pose.pose.covariance[COV_IDX::PITCH_PITCH];

  z_filter_.init(z, z_var);
  roll_filter_.init(rpy.x, roll_var);
  pitch_filter_.init(rpy.y, pitch_var);

  is_set_initialpose_ = true;
}

geometry_msgs::msg::PoseStamped EKFLocalizer::get_current_pose(bool get_biased_yaw) const
{
  const double z = z_filter_.get_x();
  const double roll = roll_filter_.get_x();
  const double pitch = pitch_filter_.get_x();

  const double x = kalman_filter_.getXelement(IDX::X);
  const double y = kalman_filter_.getXelement(IDX::Y);
  /*
    getXelement(IDX::YAW) is surely `biased_yaw`.
    Please note how `yaw` and `yaw_bias` are used in the state transition model and
    how the observed pose is handled in the measurement pose update.
  */
  const double biased_yaw = kalman_filter_.getXelement(IDX::YAW);
  const double yaw_bias = kalman_filter_.getXelement(IDX::YAWB);
  const double yaw = biased_yaw + yaw_bias;

  Pose current_ekf_pose;
  current_ekf_pose.pose.position = autoware_utils_geometry::create_point(x, y, z);
  if (get_biased_yaw) {
    current_ekf_pose.pose.orientation =
      autoware_utils_geometry::create_quaternion_from_rpy(roll, pitch, biased_yaw);
  } else {
    current_ekf_pose.pose.orientation =
      autoware_utils_geometry::create_quaternion_from_rpy(roll, pitch, yaw);
  }
  return current_ekf_pose;
}

geometry_msgs::msg::TwistStamped EKFLocalizer::get_current_twist() const
{
  const double vx = kalman_filter_.getXelement(IDX::VX);
  const double wz = kalman_filter_.getXelement(IDX::WZ);

  Twist current_ekf_twist;
  current_ekf_twist.twist.linear.x = vx;
  current_ekf_twist.twist.angular.z = wz;
  return current_ekf_twist;
}

std::array<double, 36> EKFLocalizer::get_current_pose_covariance() const
{
  std::array<double, 36> cov =
    ekf_covariance_to_pose_message_covariance(kalman_filter_.getLatestP());

  using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
  cov[COV_IDX::Z_Z] = z_filter_.get_var();
  cov[COV_IDX::ROLL_ROLL] = roll_filter_.get_var();
  cov[COV_IDX::PITCH_PITCH] = pitch_filter_.get_var();

  return cov;
}

std::array<double, 36> EKFLocalizer::get_current_twist_covariance() const
{
  return ekf_covariance_to_twist_message_covariance(kalman_filter_.getLatestP());
}

double EKFLocalizer::get_yaw_bias() const
{
  return kalman_filter_.getLatestX()(IDX::YAWB);
}

size_t EKFLocalizer::find_closest_delay_time_index(double target_value) const
{
  // Additive safety guard: accumulated_delay_times_ is sized to params_.extend_state_step in the
  // constructor. A misconfigured extend_state_step == 0 leaves the table empty, and the
  // accumulated_delay_times_.back() dereference below would be undefined behaviour. Treat an empty
  // table as "no delay slots", returning 0 (== size()) instead of crashing.
  if (accumulated_delay_times_.empty()) {
    return 0;
  }

  // If target_value is too large, return last index + 1
  if (target_value > accumulated_delay_times_.back()) {
    return accumulated_delay_times_.size();
  }

  auto lower = std::lower_bound(
    accumulated_delay_times_.begin(), accumulated_delay_times_.end(), target_value);

  // If the lower bound is the first element, return its index.
  // If the lower bound is beyond the last element, return the last index.
  // If else, take the closest element.
  if (lower == accumulated_delay_times_.begin()) {
    return 0;
  }
  if (lower == accumulated_delay_times_.end()) {
    return accumulated_delay_times_.size() - 1;
  }
  // Compare the target with the lower bound and the previous element.
  auto prev = lower - 1;
  bool is_closer_to_prev = (target_value - *prev) < (*lower - target_value);

  // Return the index of the closer element.
  return is_closer_to_prev ? std::distance(accumulated_delay_times_.begin(), prev)
                           : std::distance(accumulated_delay_times_.begin(), lower);
}

void EKFLocalizer::accumulate_delay_time(const double dt)
{
  // Shift the delay times to the right.
  std::copy_backward(
    accumulated_delay_times_.begin(), accumulated_delay_times_.end() - 1,
    accumulated_delay_times_.end());

  // Add a new element (=0) and, and add delay time to the previous elements.
  accumulated_delay_times_.front() = 0.0;
  for (size_t i = 1; i < accumulated_delay_times_.size(); ++i) {
    accumulated_delay_times_[i] += dt;
  }
}

void EKFLocalizer::predict_with_delay(const double dt, std::vector<CoreWarning> & warnings_out)
{
  const Vector6d x_curr = kalman_filter_.getLatestX();

  const double proc_cov_vx_d = std::pow(params_.proc_stddev_vx_c * dt, 2.0);
  const double proc_cov_wz_d = std::pow(params_.proc_stddev_wz_c * dt, 2.0);
  const double proc_cov_yaw_d = std::pow(params_.proc_stddev_yaw_c * dt, 2.0);

  const Vector6d x_next = predict_next_state(x_curr, dt);
  const Matrix6d a = create_state_transition_matrix(x_curr, dt);
  const Matrix6d q = process_noise_covariance(proc_cov_yaw_d, proc_cov_vx_d, proc_cov_wz_d);
  if (!kalman_filter_.predictWithDelay(x_next, a, q)) {
    warnings_out.push_back({"Kalman filter prediction failed.", 2000});
    return;
  }
  ekf_dt_ = dt;
}

bool EKFLocalizer::measurement_update_pose(
  const PoseWithCovariance & pose, const double t_curr_sec, EKFDiagnosticInfo & pose_diag_info,
  std::vector<CoreWarning> & warnings_out)
{
  if (pose.header.frame_id != params_.pose_frame_id) {
    warnings_out.push_back(
      {fmt::format(
         "pose frame_id is {}, but pose_frame is set as {}. They must be same.",
         pose.header.frame_id, params_.pose_frame_id),
       2000});
  }
  const Eigen::MatrixXd x_curr = kalman_filter_.getLatestX();
  DEBUG_PRINT_MAT(x_curr.transpose());

  constexpr int dim_y = 3;  // pos_x, pos_y, yaw, depending on Pose output

  /* Calculate delay step */
  const double stamp_sec = pose.header.stamp.sec + pose.header.stamp.nanosec * 1e-9;
  double delay_time = (t_curr_sec - stamp_sec) + params_.pose_additional_delay;
  if (delay_time < 0.0) {
    warnings_out.push_back({pose_delay_time_warning_message(delay_time), 1000});
  }

  delay_time = std::max(delay_time, 0.0);

  const size_t delay_step = find_closest_delay_time_index(delay_time);

  pose_diag_info.delay_time = std::max(delay_time, pose_diag_info.delay_time);
  pose_diag_info.delay_time_threshold = accumulated_delay_times_.back();
  // is_passed_delay_gate is initialized true before the first calling measurement_update_pose
  // every ekf_localizer call.
  if (delay_step >= params_.extend_state_step) {
    pose_diag_info.is_passed_delay_gate = false;
    warnings_out.push_back(
      {pose_delay_step_warning_message(
         pose_diag_info.delay_time, pose_diag_info.delay_time_threshold),
       2000});
    return false;
  }

  /* Since the kalman filter cannot handle the rotation angle directly,
    offset the yaw angle so that the difference from the yaw angle that ekf holds internally
    is less than 2 pi. */
  double yaw = tf2::getYaw(pose.pose.pose.orientation);
  const double ekf_yaw = kalman_filter_.getXelement(delay_step * dim_x_ + IDX::YAW);
  const double yaw_error = normalize_yaw(yaw - ekf_yaw);  // normalize the error not to exceed 2 pi
  yaw = yaw_error + ekf_yaw;

  /* Set measurement matrix */
  Eigen::MatrixXd y(dim_y, 1);
  y << pose.pose.pose.position.x, pose.pose.pose.position.y, yaw;

  if (has_nan(y) || has_inf(y)) {
    warnings_out.push_back(
      {"[EKF] pose measurement matrix includes NaN of Inf. ignore update. check pose message.",
       0});  // Here throttle = 0 means immediate execution
    return false;
  }

  /* Gate */
  const Eigen::Vector3d y_ekf(
    kalman_filter_.getXelement(delay_step * dim_x_ + IDX::X),
    kalman_filter_.getXelement(delay_step * dim_x_ + IDX::Y), ekf_yaw);
  const Eigen::MatrixXd p_curr = kalman_filter_.getLatestP();
  const Eigen::MatrixXd p_y = p_curr.block(0, 0, dim_y, dim_y);

  const double distance = mahalanobis(y_ekf, y, p_y);
  pose_diag_info.mahalanobis_distance = std::max(distance, pose_diag_info.mahalanobis_distance);
  // is_passed_mahalanobis_gate is initialized true before the first calling measurement_update_pose
  // every ekf_localizer call.
  if (distance > params_.pose_gate_dist) {
    pose_diag_info.is_passed_mahalanobis_gate = false;
    warnings_out.push_back({mahalanobis_warning_message(distance, params_.pose_gate_dist), 2000});
    warnings_out.push_back({"Ignore the measurement data.", 2000});
    return false;
  }

  DEBUG_PRINT_MAT(y.transpose());
  DEBUG_PRINT_MAT(y_ekf.transpose());
  DEBUG_PRINT_MAT((y - y_ekf).transpose());

  const Eigen::Matrix<double, 3, 6> c = pose_measurement_matrix();
  const Eigen::Matrix3d r =
    pose_measurement_covariance(pose.pose.covariance, params_.pose_smoothing_steps);

  if (!kalman_filter_.updateWithDelay(y, c, r, static_cast<int>(delay_step))) {
    warnings_out.push_back({"Kalman filter update failed. Ignore the measurement data.", 2000});
    return false;
  }

  // Update Simple 1D filter with considering change of roll, pitch and height (position z)
  // values due to measurement pose delay
  auto pose_with_rph_delay_compensation =
    compensate_rph_with_delay(pose, last_angular_velocity_, delay_time);
  update_simple_1d_filters(pose_with_rph_delay_compensation, params_.pose_smoothing_steps);

  // debug
  const Eigen::MatrixXd x_result = kalman_filter_.getLatestX();
  DEBUG_PRINT_MAT(x_result.transpose());
  DEBUG_PRINT_MAT((x_result - x_curr).transpose());

  return true;
}

geometry_msgs::msg::PoseWithCovarianceStamped EKFLocalizer::compensate_rph_with_delay(
  const PoseWithCovariance & pose, tf2::Vector3 last_angular_velocity, const double delay_time)
{
  tf2::Quaternion delta_orientation;
  if (last_angular_velocity.length() > 0.0) {
    delta_orientation.setRotation(
      last_angular_velocity.normalized(), last_angular_velocity.length() * delay_time);
  } else {
    delta_orientation.setValue(0.0, 0.0, 0.0, 1.0);
  }

  tf2::Quaternion prev_orientation = tf2::Quaternion(
    pose.pose.pose.orientation.x, pose.pose.pose.orientation.y, pose.pose.pose.orientation.z,
    pose.pose.pose.orientation.w);

  tf2::Quaternion curr_orientation;
  curr_orientation = prev_orientation * delta_orientation;
  curr_orientation.normalize();

  PoseWithCovariance pose_with_delay;
  pose_with_delay = pose;

  // Native timestamp addition to avoid rclcpp::Time dependency
  double new_time_sec = pose.header.stamp.sec + (pose.header.stamp.nanosec * 1e-9) + delay_time;
  pose_with_delay.header.stamp.sec = static_cast<int32_t>(std::floor(new_time_sec));
  pose_with_delay.header.stamp.nanosec =
    static_cast<uint32_t>((new_time_sec - std::floor(new_time_sec)) * 1e9);

  pose_with_delay.pose.pose.orientation.x = curr_orientation.x();
  pose_with_delay.pose.pose.orientation.y = curr_orientation.y();
  pose_with_delay.pose.pose.orientation.z = curr_orientation.z();
  pose_with_delay.pose.pose.orientation.w = curr_orientation.w();

  const auto rpy = autoware_utils_geometry::get_rpy(pose_with_delay.pose.pose.orientation);
  const double delta_z = kalman_filter_.getXelement(IDX::VX) * delay_time * std::sin(-rpy.y);
  pose_with_delay.pose.pose.position.z += delta_z;

  return pose_with_delay;
}

bool EKFLocalizer::measurement_update_twist(
  const TwistWithCovariance & twist, const double t_curr_sec, EKFDiagnosticInfo & twist_diag_info,
  std::vector<CoreWarning> & warnings_out)
{
  if (twist.header.frame_id != "base_link") {
    warnings_out.push_back({"twist frame_id must be base_link", 2000});
  }

  last_angular_velocity_ = tf2::Vector3(0.0, 0.0, 0.0);

  const Eigen::MatrixXd x_curr = kalman_filter_.getLatestX();
  DEBUG_PRINT_MAT(x_curr.transpose());

  constexpr int dim_y = 2;  // vx, wz

  /* Calculate delay step */
  const double stamp_sec = twist.header.stamp.sec + twist.header.stamp.nanosec * 1e-9;
  double delay_time = (t_curr_sec - stamp_sec) + params_.twist_additional_delay;
  if (delay_time < 0.0) {
    warnings_out.push_back({twist_delay_time_warning_message(delay_time), 1000});
  }
  delay_time = std::max(delay_time, 0.0);

  const size_t delay_step = find_closest_delay_time_index(delay_time);

  twist_diag_info.delay_time = std::max(delay_time, twist_diag_info.delay_time);
  twist_diag_info.delay_time_threshold = accumulated_delay_times_.back();
  // is_passed_delay_gate is initialized true before the first calling measurement_update_twist
  // every ekf_localizer call.
  if (delay_step >= params_.extend_state_step) {
    twist_diag_info.is_passed_delay_gate = false;
    warnings_out.push_back(
      {twist_delay_step_warning_message(
         twist_diag_info.delay_time, twist_diag_info.delay_time_threshold),
       2000});
    return false;
  }

  /* Set measurement matrix */
  Eigen::MatrixXd y(dim_y, 1);
  y << twist.twist.twist.linear.x, twist.twist.twist.angular.z;

  if (has_nan(y) || has_inf(y)) {
    warnings_out.push_back(
      {"[EKF] twist measurement matrix includes NaN of Inf. ignore update. check twist message.",
       0});
    return false;
  }

  const Eigen::Vector2d y_ekf(
    kalman_filter_.getXelement(delay_step * dim_x_ + IDX::VX),
    kalman_filter_.getXelement(delay_step * dim_x_ + IDX::WZ));
  const Eigen::MatrixXd p_curr = kalman_filter_.getLatestP();
  const Eigen::MatrixXd p_y = p_curr.block(4, 4, dim_y, dim_y);

  const double distance = mahalanobis(y_ekf, y, p_y);
  twist_diag_info.mahalanobis_distance = std::max(distance, twist_diag_info.mahalanobis_distance);
  // is_passed_mahalanobis_gate is initialized true before the first calling
  // measurement_update_twist every ekf_localizer call.
  if (distance > params_.twist_gate_dist) {
    twist_diag_info.is_passed_mahalanobis_gate = false;
    warnings_out.push_back({mahalanobis_warning_message(distance, params_.twist_gate_dist), 2000});
    warnings_out.push_back({"Ignore the measurement data.", 2000});
    return false;
  }

  DEBUG_PRINT_MAT(y.transpose());
  DEBUG_PRINT_MAT(y_ekf.transpose());
  DEBUG_PRINT_MAT((y - y_ekf).transpose());

  const Eigen::Matrix<double, 2, 6> c = twist_measurement_matrix();
  const Eigen::Matrix2d r =
    twist_measurement_covariance(twist.twist.covariance, params_.twist_smoothing_steps);

  if (!kalman_filter_.updateWithDelay(y, c, r, static_cast<int>(delay_step))) {
    warnings_out.push_back({"Kalman filter update failed. Ignore the measurement data.", 2000});
    return false;
  }

  last_angular_velocity_ = tf2::Vector3(
    twist.twist.twist.angular.x, twist.twist.twist.angular.y, twist.twist.twist.angular.z);

  // debug
  const Eigen::MatrixXd x_result = kalman_filter_.getLatestX();
  DEBUG_PRINT_MAT(x_result.transpose());
  DEBUG_PRINT_MAT((x_result - x_curr).transpose());

  return true;
}

void EKFLocalizer::update_simple_1d_filters(
  const geometry_msgs::msg::PoseWithCovarianceStamped & pose, const size_t smoothing_step)
{
  double z = pose.pose.pose.position.z;

  const auto rpy = autoware_utils_geometry::get_rpy(pose.pose.pose.orientation);

  using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
  double z_var = pose.pose.covariance[COV_IDX::Z_Z] * static_cast<double>(smoothing_step);
  double roll_var = pose.pose.covariance[COV_IDX::ROLL_ROLL] * static_cast<double>(smoothing_step);
  double pitch_var =
    pose.pose.covariance[COV_IDX::PITCH_PITCH] * static_cast<double>(smoothing_step);

  z_filter_.update(z, z_var, ekf_dt_);
  roll_filter_.update(rpy.x, roll_var, ekf_dt_);
  pitch_filter_.update(rpy.y, pitch_var, ekf_dt_);
}

}  // namespace autoware::ekf_localizer
