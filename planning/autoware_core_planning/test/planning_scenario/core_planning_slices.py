# Copyright 2026 The Autoware Foundation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Slices of autoware_core_planning.launch.xml driving the ego of a scenario test.

Every node keeps the launch file's parameters and remappings; only what a slice cuts out
or rewires differs. The mission planner is always cut out: the scenario's route is the
ground truth (``/planning/route``).

- ``lane_driving``: everything but the mission planner (path_generator,
  behavior_velocity_planner, path_to_trajectory_converter, motion_velocity_planner,
  velocity_smoother).
- ``behavior``: behavior planning and the velocity smoother; motion_velocity_planner is
  cut out and the smoother reads the converted behavior path instead.
"""

import os

from ament_index_python.packages import get_package_share_directory
from autoware_testing.planning.carla_scenario import PlanningScenarioDriver
from autoware_testing.planning.carla_scenario import slice_driver
from autoware_testing.planning.launch_slice import LaunchSlice

PACKAGE = "autoware_core_planning"
LAUNCH_FILE = "autoware_core_planning.launch.xml"
MOTION_PLANNING = "/planning/scenario_planning/lane_driving/motion_planning"


def _vehicle_info() -> str:
    # The scenario's vehicle is not described as an Autoware vehicle yet: the test vehicle.
    return os.path.join(
        get_package_share_directory("autoware_test_utils"), "config", "test_vehicle_info.param.yaml"
    )


def _slice(**kwargs) -> LaunchSlice:
    return LaunchSlice(
        PACKAGE,
        LAUNCH_FILE,
        launch_arguments={"vehicle_param_file": _vehicle_info(), "is_simulation": "true"},
        global_parameter_files=[_vehicle_info()],
        **kwargs,
    )


def lane_driving() -> PlanningScenarioDriver:
    """Build the driver of every planner of the launch file but the mission planner."""
    return slice_driver(_slice(exclude=["mission_planner"]))


def behavior() -> PlanningScenarioDriver:
    """Build the driver of behavior planning and the smoother, motion planning cut out."""
    return slice_driver(
        _slice(
            include=[
                "path_generator",
                "behavior_velocity_planner",
                "path_to_trajectory_converter",
                "velocity_smoother",
            ],
            rewire={
                "velocity_smoother": {
                    "~/input/trajectory": f"{MOTION_PLANNING}/path_optimizer/trajectory"
                }
            },
        )
    )


def behavior_on_map_set() -> PlanningScenarioDriver:
    """Build :func:`behavior` on the runtime's map set: the world's OpenDRIVE, by roadgen.

    The scenario needs no Lanelet2 map of its own; run it with ``driver.map_dir``.
    """
    return slice_driver(
        _slice(
            include=[
                "path_generator",
                "behavior_velocity_planner",
                "path_to_trajectory_converter",
                "velocity_smoother",
            ],
            rewire={
                "velocity_smoother": {
                    "~/input/trajectory": f"{MOTION_PLANNING}/path_optimizer/trajectory"
                }
            },
        ),
        map_source="map_set",
    )
