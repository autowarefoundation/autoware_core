cmake_minimum_required(VERSION 3.14)
project(autoware_vehicle_info_utils)

find_package(autoware_cmake REQUIRED)
autoware_package()

ament_auto_add_library(vehicle_info_utils SHARED
  src/vehicle_info.cpp
  src/vehicle_info_utils.cpp
  src/vehicle_kinematics.cpp
)

if(BUILD_TESTING)
  file(GLOB_RECURSE test_files test/**/*.cpp)

  ament_add_ros_isolated_gtest(test_${PROJECT_NAME} test/test_vehicle_info_utils.cpp)

  target_link_libraries(test_${PROJECT_NAME}
    vehicle_info_utils
    ${autoware_utils_system_TARGETS}
  )

  # Pure (no-ROS) unit tests for the vehicle_info free functions and VehicleInfo methods.
  ament_auto_add_gtest(test_vehicle_info
    test/test_vehicle_info.cpp
    test/test_vehicle_kinematics.cpp
  )

  target_link_libraries(test_vehicle_info
    vehicle_info_utils
  )
endif()

install(PROGRAMS
  scripts/min_turning_radius_calculator.py
  DESTINATION lib/${PROJECT_NAME}
)

autoware_ament_auto_package(
  EXPORT_LIBRARY_TARGETS
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE
    config
    launch
)
