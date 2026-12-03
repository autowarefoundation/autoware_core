cmake_minimum_required(VERSION 3.14)
project(autoware_qp_interface)

find_package(autoware_cmake REQUIRED)
autoware_package()

# osqp_vendor adds the plain name "osqp" to osqp_vendor_TARGETS, but no target has this name.
# On Lyrical, ament_cmake_auto passes it to the linker as a plain library name, and the link fails.
# This package links osqp::osqp below.
# TODO: remove this when the osqp_vendor fix is released: https://github.com/moveit/osqp_vendor/pull/4
list(REMOVE_ITEM osqp_vendor_TARGETS osqp)

find_package(Eigen3 REQUIRED)
find_package(proxsuite REQUIRED)

# proxsuite links cereal::cereal, and libcereal-dev 1.3.1 on Ubuntu 22.04 exports "/include" as its include directory
# TODO: remove this when proxsuite handles it or Humble support ends: https://github.com/Simple-Robotics/proxsuite/issues/503
if(TARGET cereal::cereal)
  get_target_property(_cereal_include_dirs cereal::cereal INTERFACE_INCLUDE_DIRECTORIES)
  if(_cereal_include_dirs STREQUAL "/include")
    set_target_properties(cereal::cereal PROPERTIES INTERFACE_INCLUDE_DIRECTORIES "/usr/include")
  endif()
endif()

# after find_package(osqp_vendor) in ament_auto_find_build_dependencies
find_package(osqp REQUIRED)
get_target_property(OSQP_INCLUDE_SUB_DIR osqp::osqp INTERFACE_INCLUDE_DIRECTORIES)
get_filename_component(OSQP_INCLUDE_DIR ${OSQP_INCLUDE_SUB_DIR} PATH)

set(QP_INTERFACE_LIB_SRC
  src/qp_interface.cpp
  src/osqp_interface.cpp
  src/osqp_csc_matrix_conv.cpp
  src/proxqp_interface.cpp
)

set(QP_INTERFACE_LIB_HEADERS
  include/autoware/qp_interface/qp_interface.hpp
  include/autoware/qp_interface/osqp_interface.hpp
  include/autoware/qp_interface/osqp_csc_matrix_conv.hpp
  include/autoware/qp_interface/proxqp_interface.hpp
)

ament_auto_add_library(${PROJECT_NAME} SHARED
  ${QP_INTERFACE_LIB_SRC}
  ${QP_INTERFACE_LIB_HEADERS}
)
target_compile_options(${PROJECT_NAME} PRIVATE -Wno-error=old-style-cast)

target_include_directories(${PROJECT_NAME}
  SYSTEM PUBLIC
    "${OSQP_INCLUDE_DIR}"
    "${EIGEN3_INCLUDE_DIR}"
)

target_link_libraries(${PROJECT_NAME}
  Eigen3::Eigen
  osqp::osqp
  proxsuite::proxsuite
)

# crucial so downstream package builds because osqp_interface exposes osqp.hpp
ament_export_include_directories("${OSQP_INCLUDE_DIR}")
# crucial so the linking order is correct in a downstream package: libosqp_interface.a should come before libosqp.a
ament_export_libraries(osqp::osqp)

if(BUILD_TESTING)
  set(TEST_SOURCES
    test/test_osqp_interface.cpp
    test/test_csc_matrix_conv.cpp
    test/test_proxqp_interface.cpp
    test/test_qp_interface.cpp
  )
  set(TEST_OSQP_INTERFACE_EXE test_osqp_interface)
  ament_add_ros_isolated_gtest(${TEST_OSQP_INTERFACE_EXE} ${TEST_SOURCES})
  target_link_libraries(${TEST_OSQP_INTERFACE_EXE} ${PROJECT_NAME})
endif()

autoware_ament_auto_package(INSTALL_TO_SHARE
)
