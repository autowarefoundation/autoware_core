// Copyright 2020 Tier IV, Inc.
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
#ifndef GNSS_POSER_NODE_HPP_
#define GNSS_POSER_NODE_HPP_

#include "gnss_poser.hpp"

#include <autoware/agnocast_wrapper/node.hpp>
#include <autoware/agnocast_wrapper/tf2.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/transform_datatypes.hpp>
#include <tl/expected.hpp>

#include <autoware_internal_debug_msgs/msg/bool_stamped.hpp>
#include <autoware_map_msgs/msg/map_projector_info.hpp>
#include <autoware_sensing_msgs/msg/gnss_ins_orientation_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <string>

namespace autoware::gnss_poser
{
// ROS layer of the GNSS poser: parameters, subscriptions, the antenna TF lookup, logging and
// publishing. The pose computation itself is GnssPoser (gnss_poser.hpp).
class GnssPoserNode : public autoware::agnocast_wrapper::Node
{
public:
  explicit GnssPoserNode(const rclcpp::NodeOptions & node_options);

private:
  GnssPoserParams declare_gnss_poser_params();
  OrientationSource declare_orientation_source();

  void callback_map_projector_info(
    const AUTOWARE_MESSAGE_CONST_SHARED_PTR(autoware_map_msgs::msg::MapProjectorInfo) & msg);
  void callback_nav_sat_fix(
    const AUTOWARE_MESSAGE_CONST_SHARED_PTR(sensor_msgs::msg::NavSatFix) & nav_sat_fix_msg_ptr);
  void callback_gnss_ins_orientation_stamped(
    const AUTOWARE_MESSAGE_CONST_SHARED_PTR(autoware_sensing_msgs::msg::GnssInsOrientationStamped) &
    msg);

  // The latest transform between the two frames, or why TF cannot provide it. The antenna sits
  // rigidly on the vehicle, so the transform is static and the latest one is the one that applies
  // to every fix.
  tl::expected<geometry_msgs::msg::Transform, GnssPoser::TransformLookupError> get_static_transform(
    const std::string & target_frame, const std::string & source_frame);
  // Publish the messages the pose computation produced.
  void publish_data(const GnssPoser::Result & result);
  // Log why the antenna transform is missing, at the fix where GnssPoser says to.
  void log_antenna_transform_error(
    const std::string & antenna_frame, GnssPoser::TransformLookupError error);

  // Declared before tf2_listener_, so that a missing or invalid parameter throws before the
  // listener starts its spin thread. If the listener is destroyed before that thread enters
  // spin(), the cancel is lost and the destructor waits forever in join()
  // (https://github.com/ros2/rclcpp/issues/3172).
  const std::string base_frame_;
  // Read from orientation_source, or from use_gnss_ins_orientation when only that is set.
  const OrientationSource orientation_source_;
  GnssPoser gnss_poser_;

  tf2::BufferCore tf2_buffer_;
  autoware::agnocast_wrapper::TransformListener tf2_listener_;
  autoware::agnocast_wrapper::TransformBroadcaster tf2_broadcaster_;

  AUTOWARE_SUBSCRIPTION_PTR(autoware_map_msgs::msg::MapProjectorInfo) sub_map_projector_info_;
  AUTOWARE_SUBSCRIPTION_PTR(sensor_msgs::msg::NavSatFix) nav_sat_fix_sub_;
  AUTOWARE_SUBSCRIPTION_PTR(autoware_sensing_msgs::msg::GnssInsOrientationStamped)
  autoware_orientation_sub_;

  AUTOWARE_PUBLISHER_PTR(geometry_msgs::msg::PoseStamped) pose_pub_;
  AUTOWARE_PUBLISHER_PTR(geometry_msgs::msg::PoseWithCovarianceStamped) pose_cov_pub_;
  AUTOWARE_PUBLISHER_PTR(autoware_internal_debug_msgs::msg::BoolStamped) fixed_pub_;
};
}  // namespace autoware::gnss_poser

#endif  // GNSS_POSER_NODE_HPP_
