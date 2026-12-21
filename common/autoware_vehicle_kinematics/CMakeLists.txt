cmake_minimum_required(VERSION 3.14)
project(autoware_vehicle_kinematics)

find_package(autoware_cmake REQUIRED)
autoware_package()

ament_auto_add_library(autoware_vehicle_kinematics SHARED
  src/ackermann.cpp
)

if(BUILD_TESTING)
  ament_auto_add_gtest(test_ackermann test/test_ackermann.cpp)
  target_link_libraries(test_ackermann autoware_vehicle_kinematics)
endif()

autoware_ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
)
