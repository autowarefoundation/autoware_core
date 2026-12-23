// Copyright 2025 Autoware Foundation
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

#include "test_util.hpp"

#include <autoware/ndt_scan_matcher/map_update_module.hpp>

#include <autoware_map_msgs/msg/point_cloud_map_cell_with_id.hpp>
#include <autoware_map_msgs/srv/get_differential_point_cloud_map.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

// These tests exercise the map-update logic that the refactoring extracted out of the ROS node.
// The ROS-dependent pcd load is injected as a plain std::function (PcdLoaderFunction), so the
// whole flow runs in-process with a fake loader and no ROS service / executor.

namespace autoware::ndt_scan_matcher
{
namespace
{
using GetDifferentialPointCloudMap = autoware_map_msgs::srv::GetDifferentialPointCloudMap;

geometry_msgs::msg::Point make_point(const double x, const double y)
{
  geometry_msgs::msg::Point point;
  point.x = x;
  point.y = y;
  point.z = 0.0;
  return point;
}

// A fake loader that always returns a single map cell built from the sample cubic pcd.
MapUpdateModule::PcdLoaderFunction make_loader_returning_cell()
{
  return [](const GetDifferentialPointCloudMap::Request::SharedPtr & /*request*/)
           -> GetDifferentialPointCloudMap::Response::SharedPtr {
    auto response = std::make_shared<GetDifferentialPointCloudMap::Response>();
    autoware_map_msgs::msg::PointCloudMapCellWithID cell;
    cell.cell_id = "0";
    pcl::toROSMsg(make_sample_half_cubic_pcd(), cell.pointcloud);
    response->new_pointcloud_with_ids.push_back(cell);
    response->header.frame_id = "map";
    return response;
  };
}

// A fake loader that returns `num_cells` map cells, each the sample cubic pcd shifted along x so
// the cells do not overlap. Exercises the multi-cell merge in merge_loaded_pcd_map().
MapUpdateModule::PcdLoaderFunction make_loader_returning_cells(const std::size_t num_cells)
{
  return [num_cells](const GetDifferentialPointCloudMap::Request::SharedPtr & /*request*/)
           -> GetDifferentialPointCloudMap::Response::SharedPtr {
    auto response = std::make_shared<GetDifferentialPointCloudMap::Response>();
    for (std::size_t i = 0; i < num_cells; ++i) {
      autoware_map_msgs::msg::PointCloudMapCellWithID cell;
      cell.cell_id = std::to_string(i);
      auto cloud = make_sample_half_cubic_pcd();
      for (auto & point : cloud.points) {
        point.x += static_cast<float>(i) * 20.0F;
      }
      pcl::toROSMsg(cloud, cell.pointcloud);
      response->new_pointcloud_with_ids.push_back(cell);
    }
    response->header.frame_id = "map";
    return response;
  };
}

// A fake loader that fails, as if the pcd_loader service were unavailable.
MapUpdateModule::PcdLoaderFunction make_failing_loader()
{
  return [](const GetDifferentialPointCloudMap::Request::SharedPtr & /*request*/)
           -> GetDifferentialPointCloudMap::Response::SharedPtr { return nullptr; };
}
}  // namespace

class MapUpdateModuleTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    dynamic_map_loading_parameters_.update_distance = 5.0;
    dynamic_map_loading_parameters_.map_radius = 30.0;
    dynamic_map_loading_parameters_.lidar_radius = 5.0;
    dynamic_map_loading_parameters_.publish_loaded_map = false;
  }

  HyperParameters::DynamicMapLoading dynamic_map_loading_parameters_{};
};

// The first update has no previous position, so it asks for a rebuild with the loaded cells.
TEST_F(MapUpdateModuleTest, FirstUpdateRequestsRebuildWithLoadedCells)  // NOLINT
{
  // Arrange
  MapUpdateModule module(dynamic_map_loading_parameters_, make_loader_returning_cell());

  // Act
  const auto result = module.update_map(make_point(0.0, 0.0));

  // Assert
  EXPECT_TRUE(result.map_updated);
  ASSERT_TRUE(result.ndt_update.has_value());
  EXPECT_TRUE(result.ndt_update->clear);
  ASSERT_NE(result.ndt_update->cells, nullptr);
  EXPECT_EQ(result.ndt_update->cells->new_pointcloud_with_ids.size(), 1U);
}

// Once the map has been built, the next update only applies the difference.
TEST_F(MapUpdateModuleTest, SecondUpdateRequestsDifferentialUpdate)  // NOLINT
{
  // Arrange
  MapUpdateModule module(dynamic_map_loading_parameters_, make_loader_returning_cell());
  ASSERT_TRUE(module.update_map(make_point(0.0, 0.0)).map_updated);

  // Act
  const auto result = module.update_map(make_point(10.0, 0.0));

  // Assert
  ASSERT_TRUE(result.ndt_update.has_value());
  EXPECT_FALSE(result.ndt_update->clear);
}

// The loader is told which cells are already loaded, so it only sends the difference.
TEST_F(MapUpdateModuleTest, RequestsWithIdsOfLoadedCells)  // NOLINT
{
  // Arrange
  std::vector<std::string> cached_ids;
  const auto loader = make_loader_returning_cell();
  MapUpdateModule module(
    dynamic_map_loading_parameters_,
    [&](const GetDifferentialPointCloudMap::Request::SharedPtr & request) {
      cached_ids = request->cached_ids;
      return loader(request);
    });
  ASSERT_TRUE(module.update_map(make_point(0.0, 0.0)).map_updated);

  // Act
  [[maybe_unused]] const auto result = module.update_map(make_point(10.0, 0.0));

  // Assert
  EXPECT_EQ(cached_ids, std::vector<std::string>{"0"});
}

// The module remembers where it last updated the map, which is what out_of_map_range compares
// against.
TEST_F(MapUpdateModuleTest, RemembersPositionOfLastUpdate)  // NOLINT
{
  // Arrange
  MapUpdateModule module(dynamic_map_loading_parameters_, make_loader_returning_cell());

  // Act
  [[maybe_unused]] const auto result = module.update_map(make_point(3.0, 4.0));

  // Assert
  ASSERT_TRUE(module.last_update_position().has_value());
  EXPECT_DOUBLE_EQ(module.last_update_position()->x, 3.0);
  EXPECT_DOUBLE_EQ(module.last_update_position()->y, 4.0);
}

TEST_F(MapUpdateModuleTest, OutOfMapRangeBeforeAnyUpdate)  // NOLINT
{
  // Arrange
  const auto position = make_point(0.0, 0.0);
  const std::optional<geometry_msgs::msg::Point> last_update_position = std::nullopt;

  // Act
  const bool is_out_of_map_range =
    out_of_map_range(position, last_update_position, dynamic_map_loading_parameters_);

  // Assert
  EXPECT_TRUE(is_out_of_map_range);
}

TEST_F(MapUpdateModuleTest, WithinMapRangeAtLastUpdatePosition)  // NOLINT
{
  // Arrange
  const auto position = make_point(0.0, 0.0);
  const auto last_update_position = make_point(0.0, 0.0);

  // Act
  const bool is_out_of_map_range =
    out_of_map_range(position, last_update_position, dynamic_map_loading_parameters_);

  // Assert
  EXPECT_FALSE(is_out_of_map_range);
}

// The lidar range reaches past the loaded map once the distance exceeds map_radius - lidar_radius.
TEST_F(MapUpdateModuleTest, OutOfMapRangeBeyondMapRadiusMinusLidarRadius)  // NOLINT
{
  // Arrange: 26 m away, and 26 + lidar_radius (5 m) > map_radius (30 m).
  const auto position = make_point(26.0, 0.0);
  const auto last_update_position = make_point(0.0, 0.0);

  // Act
  const bool is_out_of_map_range =
    out_of_map_range(position, last_update_position, dynamic_map_loading_parameters_);

  // Assert
  EXPECT_TRUE(is_out_of_map_range);
}

// update_map_if_moved skips the update when the vehicle has not moved farther than update_distance.
TEST_F(MapUpdateModuleTest, UpdateIfMovedSkipsWhenNotMovedFarEnough)  // NOLINT
{
  // Arrange
  MapUpdateModule module(dynamic_map_loading_parameters_, make_loader_returning_cell());
  ASSERT_TRUE(module.update_map(make_point(0.0, 0.0)).map_updated);

  // Act: moved 1 m < update_distance (5 m).
  const auto result = module.update_map_if_moved(make_point(1.0, 0.0));

  // Assert
  EXPECT_FALSE(result.map_updated);
  EXPECT_FALSE(result.ndt_update.has_value());
}

// A failing loader yields no update and an ERROR diagnostic mentioning the loader failure.
TEST_F(MapUpdateModuleTest, LoaderFailureReportsError)  // NOLINT
{
  // Arrange
  MapUpdateModule module(dynamic_map_loading_parameters_, make_failing_loader());

  // Act
  const auto result = module.update_map(make_point(0.0, 0.0));

  // Assert
  EXPECT_FALSE(result.map_updated);
  EXPECT_EQ(result.diagnostics.level, MapUpdateModule::DiagnosticLevel::ERROR);
  EXPECT_NE(
    result.diagnostics.message.find("pcd_loader service is not working."), std::string::npos);
}

// A rebuild that fetches nothing still asks the caller to clear its NDT, leaving it empty.
TEST_F(MapUpdateModuleTest, FailedRebuildRequestsEmptyNdt)  // NOLINT
{
  // Arrange
  MapUpdateModule module(dynamic_map_loading_parameters_, make_failing_loader());

  // Act
  const auto result = module.update_map(make_point(0.0, 0.0));

  // Assert
  ASSERT_TRUE(result.ndt_update.has_value());
  EXPECT_TRUE(result.ndt_update->clear);
  EXPECT_EQ(result.ndt_update->cells, nullptr);
}

// With publish_loaded_map enabled, a successful update returns the merged debug cloud in the "map"
// frame, stamped with the query position's timestamp (the stamp is set inside the module).
TEST_F(MapUpdateModuleTest, PublishesStampedLoadedMapWhenEnabled)  // NOLINT
{
  // Arrange
  dynamic_map_loading_parameters_.publish_loaded_map = true;
  MapUpdateModule module(dynamic_map_loading_parameters_, make_loader_returning_cell());

  // Act
  const auto result = module.update_map(make_point(0.0, 0.0));

  // Assert
  ASSERT_TRUE(result.map_updated);
  ASSERT_TRUE(result.loaded_pcd_map.has_value());
  EXPECT_EQ(result.loaded_pcd_map->header.frame_id, "map");
  EXPECT_GT(
    static_cast<std::size_t>(result.loaded_pcd_map->width) * result.loaded_pcd_map->height, 0U);
}

// The debug cloud is the concatenation of every loaded cell: its point count and its buffer size
// are the totals over the cells. Pins the in-place merge in merge_loaded_pcd_map().
TEST_F(MapUpdateModuleTest, MergesAllLoadedCellsIntoOneCloud)  // NOLINT
{
  // Arrange
  constexpr std::size_t num_cells = 3;
  dynamic_map_loading_parameters_.publish_loaded_map = true;
  MapUpdateModule module(dynamic_map_loading_parameters_, make_loader_returning_cells(num_cells));
  // The per-cell totals to compare against: every cell holds one sample cubic pcd.
  sensor_msgs::msg::PointCloud2 one_cell;
  pcl::toROSMsg(make_sample_half_cubic_pcd(), one_cell);

  // Act
  const auto result = module.update_map(make_point(0.0, 0.0));

  // Assert
  ASSERT_TRUE(result.map_updated);
  ASSERT_TRUE(result.loaded_pcd_map.has_value());
  EXPECT_EQ(result.loaded_pcd_map->height, 1U);  // merging makes the cloud unorganized
  EXPECT_EQ(
    static_cast<std::size_t>(result.loaded_pcd_map->width),
    num_cells * static_cast<std::size_t>(one_cell.width) * one_cell.height);
  EXPECT_EQ(result.loaded_pcd_map->data.size(), num_cells * one_cell.data.size());
  EXPECT_EQ(result.diagnostics.level, MapUpdateModule::DiagnosticLevel::OK);
}

// Without publish_loaded_map, no debug cloud is produced even on a successful update.
TEST_F(MapUpdateModuleTest, DoesNotProduceLoadedMapWhenDisabled)  // NOLINT
{
  // Arrange
  dynamic_map_loading_parameters_.publish_loaded_map = false;
  MapUpdateModule module(dynamic_map_loading_parameters_, make_loader_returning_cell());

  // Act
  const auto result = module.update_map(make_point(0.0, 0.0));

  // Assert
  ASSERT_TRUE(result.map_updated);
  EXPECT_FALSE(result.loaded_pcd_map.has_value());
}

// DiagnosticsReport accumulates like DiagnosticsInterface: an OK-level update neither raises the
// level nor appends a message. This is pure logic and needs no module instance.
TEST(MapUpdateModuleDiagnosticsReport, IgnoresOkLevelUpdate)  // NOLINT
{
  // Arrange
  MapUpdateModule::DiagnosticsReport report;

  // Act
  report.update_level_and_message(MapUpdateModule::DiagnosticLevel::OK, "ignored");

  // Assert
  EXPECT_EQ(report.level, MapUpdateModule::DiagnosticLevel::OK);
  EXPECT_TRUE(report.message.empty());
}

// The level only rises, and non-OK messages are joined with "; ".
TEST(MapUpdateModuleDiagnosticsReport, RaisesLevelAndJoinsMessages)  // NOLINT
{
  // Arrange
  MapUpdateModule::DiagnosticsReport report;

  // Act: the last, lower level must not lower the accumulated level.
  report.update_level_and_message(MapUpdateModule::DiagnosticLevel::WARN, "first");
  report.update_level_and_message(MapUpdateModule::DiagnosticLevel::ERROR, "second");
  report.update_level_and_message(MapUpdateModule::DiagnosticLevel::WARN, "third");

  // Assert
  EXPECT_EQ(report.level, MapUpdateModule::DiagnosticLevel::ERROR);
  EXPECT_EQ(report.message, "first; second; third");
}

}  // namespace autoware::ndt_scan_matcher
