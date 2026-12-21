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

#ifndef AUTOWARE__VEHICLE_INFO_UTILS__VEHICLE_KINEMATICS_HPP_
#define AUTOWARE__VEHICLE_INFO_UTILS__VEHICLE_KINEMATICS_HPP_

#include <autoware/vehicle_info_utils/vehicle_info.hpp>
#include <autoware/vehicle_kinematics/ackermann.hpp>

namespace autoware::vehicle_kinematics
{
[[nodiscard]] AckermannParams from_vehicle_info(
  const vehicle_info_utils::VehicleInfo & info) noexcept;
}  // namespace autoware::vehicle_kinematics

#endif  // AUTOWARE__VEHICLE_INFO_UTILS__VEHICLE_KINEMATICS_HPP_
