cmake_minimum_required(VERSION 3.14)
project(autoware_map_loader)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(PCL REQUIRED COMPONENTS common io filters)

ament_auto_add_library(pointcloud_map_loader_node SHARED
  src/pointcloud_map_loader/pointcloud_map_loader_node.cpp
  src/pointcloud_map_loader/pointcloud_map_loader.cpp
  src/pointcloud_map_loader/partial_map_loader.cpp
  src/pointcloud_map_loader/differential_map_loader.cpp
  src/pointcloud_map_loader/selected_map_loader.cpp
  src/pointcloud_map_loader/utils.cpp
)
target_link_libraries(pointcloud_map_loader_node ${PCL_LIBRARIES})

# yaml-cpp 0.7 (Ubuntu 22.04) defines only yaml-cpp, 0.8 defines yaml-cpp::yaml-cpp. The exported
# library must name the target that exists, because its consumers get it from find_package(yaml-cpp).
if(TARGET yaml-cpp::yaml-cpp)
  set(_yaml_cpp_target yaml-cpp::yaml-cpp)
else()
  set(_yaml_cpp_target yaml-cpp)
endif()

target_link_libraries(pointcloud_map_loader_node ${_yaml_cpp_target} fmt::fmt)

target_include_directories(pointcloud_map_loader_node
  SYSTEM PUBLIC
  ${PCL_INCLUDE_DIRS}
)

autoware_agnocast_wrapper_register_node(pointcloud_map_loader_node
  PLUGIN "autoware::map_loader::PointCloudMapLoaderNode"
  EXECUTABLE autoware_pointcloud_map_loader
  ROS2_EXECUTOR SingleThreadedExecutor
  AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor
)

ament_auto_add_library(lanelet2_map_loader_node SHARED
  src/lanelet2_map_loader/lanelet2_map_loader.cpp
  src/lanelet2_map_loader/lanelet2_map_loader_node.cpp
  src/lanelet2_map_loader/utils/lanelet2_map_loader_utils.cpp
  src/lanelet2_map_loader/utils/lanelet2_map_cell_metadata.cpp
  src/lanelet2_map_loader/lanelet2_selected_map_loader_module.cpp
)

autoware_agnocast_wrapper_register_node(lanelet2_map_loader_node
  PLUGIN "autoware::map_loader::Lanelet2MapLoaderNode"
  EXECUTABLE autoware_lanelet2_map_loader
  ROS2_EXECUTOR SingleThreadedExecutor
  AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor
)

if(BUILD_TESTING)
  if(NOT (DEFINED ENV{ENABLE_AGNOCAST} AND "$ENV{ENABLE_AGNOCAST}" STREQUAL "1"))
    add_launch_test(
      test/lanelet2_map_loader_launch.test.py
      TIMEOUT "30"
    )
    add_launch_test(
      test/pointcloud_map_loader_metadata_launch.test.py
      TIMEOUT "30"
    )
  endif()
  install(DIRECTORY
    test/data/
    DESTINATION share/${PROJECT_NAME}/test/data/
  )

  function(add_testcase filepath)
    get_filename_component(filename ${filepath} NAME)
    string(REGEX REPLACE ".cpp" "" test_name ${filename})
    ament_add_gmock(${test_name} ${filepath})
    target_include_directories(${test_name} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(${test_name} ${${PROJECT_NAME}_LIBRARIES})
    target_link_libraries(${test_name} yaml-cpp)
    ament_target_dependencies(${test_name} ${${PROJECT_NAME}_FOUND_BUILD_DEPENDS} ament_index_cpp)
  endfunction()

  find_package(ament_lint_auto REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  ament_lint_auto_find_test_dependencies()
  add_testcase(test/pointcloud_map_loader/test_cylinder_box_overlap.cpp)
  add_testcase(test/pointcloud_map_loader/test_replace_with_absolute_path.cpp)
  add_testcase(test/pointcloud_map_loader/test_load_pcd_metadata.cpp)
  add_testcase(test/pointcloud_map_loader/test_pointcloud_map_loader.cpp)
  add_testcase(test/pointcloud_map_loader/test_partial_map_loader.cpp)
  add_testcase(test/pointcloud_map_loader/test_differential_map_loader.cpp)
  add_testcase(test/pointcloud_map_loader/test_selected_map_loader.cpp)
  if(NOT "$ENV{ENABLE_AGNOCAST}" STREQUAL "1")
    add_testcase(test/pointcloud_map_loader/test_pointcloud_map_loader_node.cpp)
  endif()
  add_testcase(test/lanelet2_map_loader/test_lanelet2_map_loader_utils.cpp)
  add_testcase(test/lanelet2_map_loader/test_lanelet2_map_cell_metadata.cpp)
  # These node-based pub/sub and service tests are skipped when ENABLE_AGNOCAST=1.
  if(NOT (DEFINED ENV{ENABLE_AGNOCAST} AND "$ENV{ENABLE_AGNOCAST}" STREQUAL "1"))
    add_testcase(test/lanelet2_map_loader/test_lanelet2_selected_map_loader_module.cpp)
    add_testcase(test/lanelet2_map_loader/test_lanelet2_map_loader_integration.cpp)
  endif()
endif()

install(PROGRAMS
  script/map_hash_generator
  DESTINATION lib/${PROJECT_NAME}
)

autoware_ament_auto_package(
  EXPORT_LIBRARY_TARGETS
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE
  launch
  config
)
