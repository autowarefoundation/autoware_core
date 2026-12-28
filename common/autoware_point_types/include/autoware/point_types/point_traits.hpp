// Copyright 2026 The Autoware Contributors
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

#ifndef AUTOWARE__POINT_TYPES__POINT_TRAITS_HPP_
#define AUTOWARE__POINT_TYPES__POINT_TRAITS_HPP_

#include "autoware/point_types/types.hpp"

#include <point_cloud_view/schema.hpp>

#include <cstddef>
#include <cstdint>
#include <tuple>

namespace point_cloud_view
{
template <>
struct point_traits<autoware::point_types::PointXYZIRC>
{
  using Point = autoware::point_types::PointXYZIRC;
  static constexpr std::uint32_t point_step = sizeof(Point);
  static constexpr auto fields()
  {
    return std::make_tuple(
      member("x", &Point::x, offsetof(Point, x)), member("y", &Point::y, offsetof(Point, y)),
      member("z", &Point::z, offsetof(Point, z)),
      member("intensity", &Point::intensity, offsetof(Point, intensity)),
      member("return_type", &Point::return_type, offsetof(Point, return_type)),
      member("channel", &Point::channel, offsetof(Point, channel)));
  }
};

template <>
struct point_traits<autoware::point_types::PointXYZIRCT>
{
  using Point = autoware::point_types::PointXYZIRCT;
  static constexpr std::uint32_t point_step = sizeof(Point);
  static constexpr auto fields()
  {
    return std::make_tuple(
      member("x", &Point::x, offsetof(Point, x)), member("y", &Point::y, offsetof(Point, y)),
      member("z", &Point::z, offsetof(Point, z)),
      member("intensity", &Point::intensity, offsetof(Point, intensity)),
      member("return_type", &Point::return_type, offsetof(Point, return_type)),
      member("channel", &Point::channel, offsetof(Point, channel)),
      member("time_stamp", &Point::time_stamp, offsetof(Point, time_stamp)));
  }
};

template <>
struct point_traits<autoware::point_types::PointXYZIRADRT>
{
  using Point = autoware::point_types::PointXYZIRADRT;
  static constexpr std::uint32_t point_step = sizeof(Point);
  static constexpr auto fields()
  {
    return std::make_tuple(
      member("x", &Point::x, offsetof(Point, x)), member("y", &Point::y, offsetof(Point, y)),
      member("z", &Point::z, offsetof(Point, z)),
      member("intensity", &Point::intensity, offsetof(Point, intensity)),
      member("ring", &Point::ring, offsetof(Point, ring)),
      member("azimuth", &Point::azimuth, offsetof(Point, azimuth)),
      member("distance", &Point::distance, offsetof(Point, distance)),
      member("return_type", &Point::return_type, offsetof(Point, return_type)),
      member("time_stamp", &Point::time_stamp, offsetof(Point, time_stamp)));
  }
};

template <>
struct point_traits<autoware::point_types::PointXYZIRCAEDT>
{
  using Point = autoware::point_types::PointXYZIRCAEDT;
  static constexpr std::uint32_t point_step = sizeof(Point);
  static constexpr auto fields()
  {
    return std::make_tuple(
      member("x", &Point::x, offsetof(Point, x)), member("y", &Point::y, offsetof(Point, y)),
      member("z", &Point::z, offsetof(Point, z)),
      member("intensity", &Point::intensity, offsetof(Point, intensity)),
      member("return_type", &Point::return_type, offsetof(Point, return_type)),
      member("channel", &Point::channel, offsetof(Point, channel)),
      member("azimuth", &Point::azimuth, offsetof(Point, azimuth)),
      member("elevation", &Point::elevation, offsetof(Point, elevation)),
      member("distance", &Point::distance, offsetof(Point, distance)),
      member("time_stamp", &Point::time_stamp, offsetof(Point, time_stamp)));
  }
};

template <>
struct point_traits<autoware::point_types::PointXYZCPE>
{
  using Point = autoware::point_types::PointXYZCPE;
  static constexpr std::uint32_t point_step = sizeof(Point);
  static constexpr auto fields()
  {
    return std::make_tuple(
      member("x", &Point::x, offsetof(Point, x)), member("y", &Point::y, offsetof(Point, y)),
      member("z", &Point::z, offsetof(Point, z)),
      member("class_id", &Point::class_id, offsetof(Point, class_id)),
      member("probability", &Point::probability, offsetof(Point, probability)),
      member("entropy", &Point::entropy, offsetof(Point, entropy)));
  }
};
}  // namespace point_cloud_view

#endif  // AUTOWARE__POINT_TYPES__POINT_TRAITS_HPP_
