cmake_minimum_required(VERSION 3.14)
project(autoware_core_planning)

find_package(autoware_cmake REQUIRED)
autoware_package()

if(BUILD_TESTING)
  # Slices of launch/autoware_core_planning.launch.xml drive the ego of a scenario
  # (test/planning_scenario/core_planning_slices.py): the launch file's own parameters
  # and remappings, the mission planner cut out (the route is the scenario's).
  add_planning_scenario_test(planning_scenario_lane_driving_stop_sign
    POLICY core_planning_slices:lane_driving
    SCENARIO planning/stop_sign
    MAP eval_nishishinjuku
    TIMEOUT 300
  )
  add_planning_scenario_test(planning_scenario_behavior_stop_sign
    POLICY core_planning_slices:behavior
    SCENARIO planning/stop_sign
    MAP eval_nishishinjuku
    TIMEOUT 300
  )
endif()

autoware_ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
)
