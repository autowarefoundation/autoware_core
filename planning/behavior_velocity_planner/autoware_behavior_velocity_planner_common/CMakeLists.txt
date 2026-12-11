cmake_minimum_required(VERSION 3.14)
project(autoware_behavior_velocity_planner_common)

find_package(autoware_cmake REQUIRED)
autoware_package()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/scene_module_interface.cpp
  src/planner_data.cpp
  src/utilization/path_utilization.cpp
  src/utilization/trajectory_utils.cpp
  src/utilization/arc_lane_util.cpp
  src/utilization/boost_geometry_helper.cpp
  src/utilization/util.cpp
  src/utilization/debug.cpp
  src/experimental/scene_module_interface.cpp
)

# Allow internal (non-installed) headers under src/ to be included with a
# directory-qualified path (e.g. "utilization/util_internal.hpp") from any TU.
target_include_directories(${PROJECT_NAME} PRIVATE src)

if(BUILD_TESTING)
  file(GLOB TEST_SOURCES test/src/*.cpp)
  ament_add_ros_isolated_gtest(test_${PROJECT_NAME} ${TEST_SOURCES})
  target_link_libraries(test_${PROJECT_NAME}
    gtest_main
    ${PROJECT_NAME}
  )

  # Own binary: in the same process as the tests in test_trajectory_utils.cpp, the process
  # sometimes crashes at exit.
  ament_add_ros_isolated_gtest(test_scene_module_manager_interface
    test/scene_module_manager_interface/test_scene_module_manager_interface.cpp)
  target_link_libraries(test_scene_module_manager_interface
    gtest_main
    ${PROJECT_NAME}
  )
endif()

autoware_ament_auto_package(EXPORT_LIBRARY_TARGETS INSTALL_TO_SHARE
  config
)
