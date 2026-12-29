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

#include "autoware/vehicle_info_utils/vehicle_kinematics.hpp"

namespace autoware::vehicle_kinematics
{
AckermannParams from_vehicle_info(const vehicle_info_utils::VehicleInfo & info) noexcept
{
  return {info.wheel_base_m,     info.max_steer_angle_rad, info.wheel_tread_m,
          info.front_overhang_m, info.rear_overhang_m,     info.left_overhang_m,
          info.right_overhang_m};
}
}  // namespace autoware::vehicle_kinematics
