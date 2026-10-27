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
#ifndef GNSS_POSER_HPP_
#define GNSS_POSER_HPP_

#include <builtin_interfaces/msg/time.hpp>
#include <tl/expected.hpp>

#include <autoware_internal_debug_msgs/msg/bool_stamped.hpp>
#include <autoware_map_msgs/msg/map_projector_info.hpp>
#include <autoware_sensing_msgs/msg/gnss_ins_orientation.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <boost/circular_buffer.hpp>

#include <array>
#include <chrono>
#include <functional>
#include <optional>
#include <string>
#include <utility>

// The rclcpp-free part of the GNSS poser: it turns GNSS fixes into base_link poses. Everything
// here takes and returns message types but needs no node, clock, TF listener or publisher.
namespace autoware::gnss_poser
{
// How the published position is derived from the incoming fixes: the latest one as-is, or the
// average / component-wise median of the last `buff_epoch` ones.
enum class GnssPosePubMethod { Instant = 0, Average = 1, Median = 2 };

/// \brief Where the orientation of the published pose comes from.
enum class OrientationSource {
  Ins,     ///< the latest INS orientation
  Motion,  ///< the heading of the displacement between consecutive positions
  None,    ///< unknown: the identity (heading east) with the placeholder rmse
  /// The INS orientation once one has arrived, the identity with the placeholder rmse until then.
  /// Selected only by the deprecated use_gnss_ins_orientation = true, and goes away with it.
  InsOrNone,
};

/// \brief Configuration of GnssPoser, taken from the node parameters of the same names.
struct GnssPoserParams
{
  GnssPosePubMethod gnss_pose_pub_method = GnssPosePubMethod::Instant;
  int buff_epoch = 1;
  OrientationSource orientation_source = OrientationSource::None;
  /// frame_id of the published pose and of the transform to broadcast.
  std::string map_frame = "map";
  /// child_frame_id of the transform to broadcast.
  std::string gnss_base_frame = "gnss_base_link";
};

// Covariance values the poser claims when its input carries none. gnss_poser has used them
// unchanged since 2020 and no rationale for any of them is recorded; the maintainer wrote in
// autoware.universe issue #800 that "the default values were set without any verification". They
// are named here so that they can be seen and discussed in one place rather than read out of the
// arithmetic, and so that a test can state which of them it exercises.
constexpr std::array<double, 3> default_unknown_position_variances = {10.0, 10.0, 10.0};  // [m^2]
constexpr std::array<double, 3> default_motion_rotation_variances = {0.1, 0.1, 1.0};      // [rad^2]
constexpr double default_ins_placeholder_rmse = 1.0;                                      // [rad]

// How long after the first fix the antenna transform may be unavailable without being an issue:
// depending on the startup order, /tf_static may arrive after the first fixes. Measured by the fix
// header stamps, so that it follows the data, e.g. a rosbag replayed at another rate.
constexpr std::chrono::seconds antenna_transform_grace_period{5};

/// \brief The covariance values above, as GnssPoser takes them.
///
/// Not node parameters: GnssPoserNode constructs GnssPoser without them, so the values are the
/// ones above. They are injectable so that a test can show which value reaches the output, and so
/// that turning any of them into a parameter later needs no change here.
struct GnssPoserCovarianceDefaults
{
  /// Position variances used when the fix reports COVARIANCE_TYPE_UNKNOWN. [m^2]
  std::array<double, 3> unknown_position_variances = default_unknown_position_variances;
  /// Roll, pitch and yaw variances used while the orientation is derived from motion. [rad^2]
  std::array<double, 3> motion_rotation_variances = default_motion_rotation_variances;
  /// Rmse per axis claimed for the identity orientation that stands for an unknown one
  /// (OrientationSource::None, and InsOrNone before the first INS orientation). It is squared into
  /// the rotation variances like a real one, so 1.0 rad becomes 1.0 rad^2. [rad]
  double ins_placeholder_rmse = default_ins_placeholder_rmse;
};

/// \brief Turns GNSS fixes into base_link poses in the map frame.
///
/// Feed the map projector info and, when configured, the INS orientation through the setters, then
/// call input_fix() for every NavSatFix. The result says whether the fix produced a pose or why it
/// did not; what to publish and log for each outcome is the caller's decision.
class GnssPoser
{
public:
  /// \brief Why a TransformLookup could not provide the transform.
  enum class TransformLookupError {
    /// TF is not ready for the lookup yet: it has not received the frames, or not the transforms
    /// that connect them. Expected right after startup, until the transform is published.
    Unavailable,
    /// TF was ready for the lookup, but the lookup failed.
    Failed,
  };

  /// \brief Resolves the transform from the antenna frame named in the fix header to base_link,
  /// or the reason it cannot be resolved.
  ///
  /// The antenna is rigidly mounted on the vehicle, so this transform does not change over time
  /// and no stamp is passed; a moving antenna is out of scope. input_fix() calls the lookup only
  /// for a fix that passed the gates and the buffering, right before the pose is composed.
  /// Obtaining the transform (TF lookup, logging) is the caller's business; what to do when there
  /// is none is decided here.
  using TransformLookup =
    std::function<tl::expected<geometry_msgs::msg::Transform, TransformLookupError>(
      const std::string & antenna_frame)>;

  /// \param lookup_antenna_to_base_link see TransformLookup; kept for the lifetime of the object.
  /// \param covariance_defaults see GnssPoserCovarianceDefaults; the node leaves it at its
  /// defaults.
  /// \throw std::invalid_argument when params.buff_epoch is smaller than 1.
  GnssPoser(
    const GnssPoserParams & params, TransformLookup lookup_antenna_to_base_link,
    const GnssPoserCovarianceDefaults & covariance_defaults = {});

  /// \brief What input_fix() did with the fix.
  enum class Outcome {
    NoProjectorInfo,  ///< no map projector info received yet; nothing was derived from the fix
    LocalProjector,   ///< the map uses a local projector, so a GNSS fix cannot be converted
    NotFixed,         ///< the receiver reports no fix; its status is known but no pose is computed
    Buffering,        ///< the position buffer is not full yet (average and median methods)
    NoOrientation,    ///< orientation_source is ins and no INS orientation has arrived yet
    /// TransformLookup gave a TransformLookupError, of either kind.
    TransformLookupFailed,
    Published,  ///< a pose was computed, see Result::gnss_pose
  };

  /// \brief What the fix produced, as the messages to publish.
  ///
  /// The messages are filled in completely, headers included, so that the caller only has to hand
  /// them to a publisher: which frame a pose is in and which stamp it carries is part of the pose
  /// computation, not of the plumbing. What is empty is not published, so the caller never has to
  /// know which outcome produces which output; `outcome` is there to be logged and reported.
  struct Result
  {
    Outcome outcome;
    /// The receiver's fix status. Empty for a fix that was rejected before the fixed check,
    /// which says nothing about the receiver.
    std::optional<autoware_internal_debug_msgs::msg::BoolStamped> gnss_fixed = std::nullopt;
    /// The base_link pose in the map frame.
    std::optional<geometry_msgs::msg::PoseStamped> gnss_pose = std::nullopt;
    /// The same pose with its 6x6 covariance (only the diagonal is filled).
    std::optional<geometry_msgs::msg::PoseWithCovarianceStamped> gnss_pose_cov = std::nullopt;
    /// The same pose as a transform, map_frame -> gnss_base_frame, ready to broadcast.
    std::optional<geometry_msgs::msg::TransformStamped> transform = std::nullopt;
    /// Why the antenna transform is missing, at the fix where that is to be logged: the first
    /// Unavailable after the grace period from the first fix, or the first Failed. Each is set
    /// once, and again only after a fix has got the transform.
    std::optional<TransformLookupError> antenna_transform_error = std::nullopt;
  };

  void set_projector_info(const autoware_map_msgs::msg::MapProjectorInfo & projector_info);

  /// \brief Latch the INS orientation, used with OrientationSource::Ins and InsOrNone.
  void set_ins_orientation(const autoware_sensing_msgs::msg::GnssInsOrientation & orientation);

  /// \brief Process one fix: gate, project, buffer, orient, compose with the antenna transform and
  /// attach the covariance. A fix whose antenna transform cannot be resolved is dropped; it has
  /// still been observed, so the position buffer and the motion orientation take it into account.
  Result input_fix(const sensor_msgs::msg::NavSatFix & fix);

private:
  // Whether a fix stamped `stamp` whose antenna transform lookup failed with `error` reports it as
  // Result::antenna_transform_error: not Unavailable within the grace period from the first fix,
  // and not an error of a kind already reported since the transform was last obtained.
  bool should_report_transform_error(
    TransformLookupError error, const builtin_interfaces::msg::Time & stamp) const;
  // Record that `error` has been reported, so that its kind is not reported again until the
  // transform is obtained.
  void mark_transform_error_reported(TransformLookupError error);

  GnssPoserParams params_;
  TransformLookup lookup_antenna_to_base_link_;
  GnssPoserCovarianceDefaults covariance_defaults_;
  autoware_map_msgs::msg::MapProjectorInfo projector_info_;
  bool received_map_projector_info_ = false;
  boost::circular_buffer<geometry_msgs::msg::Point> position_buffer_;
  // Previous antenna position used to derive orientation from motion.
  geometry_msgs::msg::Point prev_position_;
  bool has_prev_position_ = false;
  autoware_sensing_msgs::msg::GnssInsOrientation ins_orientation_;
  bool received_ins_orientation_ = false;
  // The header stamp of the first fix, whatever its status, from which the grace period runs. Set
  // once, so a rosbag replayed in a loop gets the grace period only on its first pass.
  std::optional<std::chrono::nanoseconds> first_fix_stamp_;
  // Whether Result::antenna_transform_error has been set to Unavailable, and to Failed, since a
  // fix last got the transform: each kind is reported once.
  bool transform_unavailable_reported_ = false;
  bool transform_lookup_failed_reported_ = false;
};

}  // namespace autoware::gnss_poser

#endif  // GNSS_POSER_HPP_
