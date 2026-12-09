cmake_minimum_required(VERSION 3.14)
project(autoware_test_utils)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(yaml-cpp REQUIRED)

# Ubuntu 22.04 ships yaml-cpp 0.7, which exports the target without a namespace.
# Ubuntu 24.04 ships 0.8, which exports yaml-cpp::yaml-cpp.
# The exported library must name the target that exists, because its consumers get it from
# find_package(yaml-cpp), not from a local alias.
if(TARGET yaml-cpp::yaml-cpp)
  set(_yaml_cpp_target yaml-cpp::yaml-cpp)
else()
  set(_yaml_cpp_target yaml-cpp)
endif()

ament_auto_add_library(autoware_test_utils SHARED
  src/autoware_test_utils.cpp
  src/mock_data_parser.cpp
)
target_link_libraries(autoware_test_utils
  ${_yaml_cpp_target}
)

if(NOT MSVC)
  target_compile_options(autoware_test_utils
    PRIVATE
      -Wno-deprecated-declarations
  )
endif()

ament_auto_add_executable(topic_snapshot_saver src/topic_snapshot_saver.cpp)

target_link_libraries(topic_snapshot_saver autoware_test_utils ${_yaml_cpp_target})

if(BUILD_TESTING)
  ament_auto_add_gtest(test_autoware_test_utils
    test/test_mock_data_parser.cpp
    test/test_autoware_test_manager.cpp
    test/test_autoware_test_utils.cpp
  )
endif()

ament_export_dependencies(yaml-cpp)
autoware_ament_auto_package(EXPORT_LIBRARY_TARGETS INSTALL_TO_SHARE
  config
  test_map
  test_data
  rviz
)
