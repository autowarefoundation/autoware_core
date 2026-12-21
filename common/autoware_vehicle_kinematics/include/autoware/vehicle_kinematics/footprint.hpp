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

#ifndef AUTOWARE__VEHICLE_KINEMATICS__FOOTPRINT_HPP_
#define AUTOWARE__VEHICLE_KINEMATICS__FOOTPRINT_HPP_

#include "autoware/vehicle_kinematics/ackermann.hpp"

#include <autoware_utils_geometry/boost_geometry.hpp>

#include <vector>

namespace autoware::vehicle_kinematics
{
struct FootprintMargin
{
  double lateral{};       // [m]
  double longitudinal{};  // [m]
};

/// @brief Footprint polygons of the vehicle at the state pose, one polygon per rigid body.
/// The Ackermann model returns one polygon whose outer ring has seven clockwise points.
[[nodiscard]] std::vector<autoware_utils_geometry::Polygon2d> footprints(
  const AckermannParams & p, const State & state, const FootprintMargin & margin = {});
}  // namespace autoware::vehicle_kinematics

#endif  // AUTOWARE__VEHICLE_KINEMATICS__FOOTPRINT_HPP_
