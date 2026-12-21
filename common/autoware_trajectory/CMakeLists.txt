cmake_minimum_required(VERSION 3.14)

project(autoware_trajectory)

# cspell: ignore Warray, Wstringop, stringop
# Disable array bounds warnings for GCC 13+ as they appear to be false positives
# NOTE: workaround https://github.com/autowarefoundation/autoware_core/pull/644
# Delete in the future
if(((CMAKE_CXX_COMPILER_ID MATCHES "GNU") AND NOT MINGW AND NOT HAIKU) AND CMAKE_CXX_COMPILER_VERSION GREATER_EQUAL 13)
  message(STATUS "GCC13 or later detected, disabling \"-Warray-bounds and -Wstringop-overflow\" "
    "for interpolator/lane_ids_interpolator.cpp as it appears to be a false positive")
  set_source_files_properties(src/interpolator/lane_ids_interpolator.cpp PROPERTIES
      COMPILE_FLAGS "-Wno-array-bounds -Wno-stringop-overflow"
  )
endif()

find_package(autoware_cmake REQUIRED)
autoware_package()

# The examples are slow to compile, so they are built only on request, together with the tests:
# pass -DBUILD_EXAMPLES=ON, or set the environment variable BUILD_EXAMPLES=1 as the CI does.
if("$ENV{BUILD_EXAMPLES}" STREQUAL "1")
  set(build_examples_default ON)
else()
  set(build_examples_default OFF)
endif()
option(BUILD_EXAMPLES "Build the examples (requires BUILD_TESTING)" ${build_examples_default})

set(fmt_TARGETS fmt::fmt)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/threshold.cpp
  src/point.cpp
  src/pose.cpp
  src/path_point.cpp
  src/path_point_with_lane_id.cpp
  src/trajectory_point.cpp
  src/detail/logging.cpp
  src/detail/time_distance_mapping.cpp
  src/detail/types.cpp
  src/detail/util.cpp
  src/interpolator/akima_spline.cpp
  src/interpolator/cubic_spline.cpp
  src/interpolator/lane_ids_interpolator.cpp
  src/interpolator/linear.cpp
  src/interpolator/pchip.cpp
  src/interpolator/result.cpp
  src/interpolator/spherical_linear.cpp
  src/temporal_trajectory.cpp
  src/utils/closest.cpp
  src/utils/crossed.cpp
  src/utils/crop.cpp
  src/utils/find_if.cpp
  src/utils/find_intervals.cpp
  src/utils/find_nearest.cpp
  src/utils/footprint.cpp
  src/utils/align_orientation.cpp
  src/utils/pretty_build.cpp
  src/utils/reference_path.cpp
  src/utils/set_stopline.cpp
  src/utils/set_time_offset.cpp
  src/utils/shift.cpp
  src/utils/velocity.cpp
)

if(BUILD_TESTING)
  ament_auto_find_test_dependencies()

  find_package(
    Python3
    COMPONENTS Interpreter Development
    REQUIRED)
  list(APPEND ${PROJECT_NAME}_FOUND_TEST_DEPENDS
    Python3
  )
  set(Python3_TARGETS Python3::Python)
  set(yaml-cpp_TARGETS yaml-cpp::yaml-cpp)

  set(test_files
    test/test_main.cpp
    test/test_build.cpp
    test/test_crossed.cpp
    test/test_shift.cpp
    test/test_helpers.cpp
    test/test_interpolator.cpp
    test/test_pchip.cpp
    test/test_pretty_build.cpp
    test/test_reference_path.cpp
    test/test_reference_path_vm_10_spec.cpp
    test/test_reference_path_vm_10_spec_invalid.cpp
    test/test_trajectory_container.cpp
    test/test_trajectory_container_trajectory_point.cpp
    test/test_utils_find_nearest.cpp
    test/test_utils_lateral_metrics.cpp
    test/test_utils_footprint.cpp
    test/test_utils_velocity.cpp
    test/test_add_offset.cpp
    test/test_temporal_trajectory.cpp
    test/test_utils_temporal_trajectory.cpp
  )

  ament_auto_add_gtest(test_${PROJECT_NAME} ${test_files})

  target_compile_definitions(test_${PROJECT_NAME}
    PUBLIC PLOT
  )

  if(BUILD_EXAMPLES)
    set(example_files
      examples/example_find_if.cpp
      examples/example_find_intervals.cpp
      examples/example_interpolator.cpp
      examples/example_pchip_vs_cubic_spline.cpp
      examples/example_path_point.cpp
      examples/example_point.cpp
      examples/example_pose.cpp
      examples/example_pretty_build.cpp
      examples/example_readme.cpp
      examples/example_reference_path.cpp
      examples/example_shift.cpp
      examples/example_self_intersecting.cpp
      examples/example_lateral_metrics.cpp
      examples/example_footprint.cpp
      examples/example_crossed.cpp
      examples/example_add_offset.cpp
      examples/example_temporal_trajectory.cpp
      examples/example_temporal_crop.cpp
      examples/example_temporal_curvature.cpp
    )

    foreach(example_file ${example_files})
      get_filename_component(example_name ${example_file} NAME_WE)
      ament_auto_add_executable(${example_name}
        ${example_file}
      )
      target_link_libraries(${example_name}
        ${autoware_motion_utils_TARGETS}
        ${autoware_pyplot_TARGETS}
        ${autoware_test_utils_TARGETS}
        ${autoware_utils_system_TARGETS}
        Python3::Python
      )
    endforeach()
  endif()
endif()

autoware_ament_auto_package(EXPORT_LIBRARY_TARGETS INSTALL_TO_SHARE
  test_data
)
