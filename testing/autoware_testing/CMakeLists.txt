cmake_minimum_required(VERSION 3.14)
project(autoware_testing)

find_package(autoware_cmake REQUIRED)
autoware_package()

# Planning scenario tests: rclcpp executors and composable nodes driven from Python
# (src/python_bindings.cpp, design/autoware_testing-design.md).
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11_vendor REQUIRED)
find_package(pybind11 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)

ament_python_install_package(${PROJECT_NAME})

pybind11_add_module(_planning_native src/python_bindings.cpp)
target_link_libraries(_planning_native PRIVATE
  rclcpp::rclcpp
  rclcpp_components::component_manager
)
install(TARGETS _planning_native DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}")

list(APPEND ${PROJECT_NAME}_CONFIG_EXTRAS
  "autoware_testing-extras.cmake"
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(std_msgs REQUIRED)
  # The bindings against a tiny in-tree component: no Autoware planner, no simulator.
  add_library(planning_io_test_component SHARED test/planning_io_test_component.cpp)
  target_link_libraries(planning_io_test_component
    rclcpp::rclcpp rclcpp_components::component ${std_msgs_TARGETS})
  rclcpp_components_register_nodes(planning_io_test_component
    "autoware::testing::planning::test::Doubler")
  install(TARGETS planning_io_test_component LIBRARY DESTINATION lib)
  ament_add_pytest_test(test_planning_native test/test_planning_native.py
    TIMEOUT 60
    APPEND_ENV PYTHONPATH=${CMAKE_INSTALL_PREFIX}/${PYTHON_INSTALL_DIR}
  )
  ament_add_pytest_test(test_planning_ground_truth test/test_planning_ground_truth.py
    TIMEOUT 60
    APPEND_ENV PYTHONPATH=${CMAKE_INSTALL_PREFIX}/${PYTHON_INSTALL_DIR}
  )
  ament_add_pytest_test(test_planning_launch_slice test/test_planning_launch_slice.py
    TIMEOUT 60
    APPEND_ENV PYTHONPATH=${CMAKE_INSTALL_PREFIX}/${PYTHON_INSTALL_DIR}
  )
  ament_add_pytest_test(test_planning_scenario_test test/test_planning_scenario_test.py
    TIMEOUT 60
    APPEND_ENV PYTHONPATH=${CMAKE_INSTALL_PREFIX}/${PYTHON_INSTALL_DIR}
  )
endif()

autoware_ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE cmake autoware_testing
)
