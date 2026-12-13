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

"""The planners under test: Core's path -> behavior velocity (stop line) -> smoother chain.

Only what is specific to these planners lives here: the components, their parameters and
remappings, the executor order, and the inputs only they read. The scenario, the simulator, the
trajectory follower and the pass/fail conditions come from the scenario package.

    map_loader ─/map/vector_map─┬─> path_generator ─path_with_lane_id─> behavior_velocity_planner
                                └──────────────────────────────────────────────┘   │ path
                                                                           path_to_trajectory
                                                                                   │ trajectory
                                                                           velocity_smoother
                                                                                   │ trajectory
                                                                      (closed loop: the follower)
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from autoware_adapi_v1_msgs.msg import OperationModeState
from autoware_map_msgs.msg import MapProjectorInfo
from autoware_perception_msgs.msg import TrafficLightGroupArray
from autoware_planning_msgs.msg import Trajectory
from autoware_testing.planning import ComponentConfig
from autoware_testing.planning import PlannerConfig
from autoware_testing.planning import TopicSpec
from autoware_testing.planning.carla_scenario import PlanningScenarioDriver
from autoware_testing.planning.carla_scenario import ScenarioDriverConfig
from builtin_interfaces.msg import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header


def _share(package: str, *path: str) -> str:
    return os.path.join(get_package_share_directory(package), *path)


def _common_params() -> list[str]:
    return [
        _share("autoware_test_utils", "config", "test_common.param.yaml"),
        _share("autoware_test_utils", "config", "test_nearest_search.param.yaml"),
        _share("autoware_test_utils", "config", "test_vehicle_info.param.yaml"),
    ]


def planner_config(lanelet2_map_path: str) -> PlannerConfig:
    odometry = "/localization/kinematic_state"
    return PlannerConfig(
        components=[
            ComponentConfig(
                package="autoware_map_loader",
                plugin="autoware::map_loader::Lanelet2MapLoaderNode",
                name="lanelet2_map_loader",
                executor="map",
                parameter_files=[
                    _share("autoware_map_loader", "config", "lanelet2_map_loader.param.yaml")
                ],
                parameters={
                    "lanelet2_map_path": lanelet2_map_path,
                    "enable_selected_map_loading": False,
                    "lanelet2_map_metadata_path": "",
                },
                use_intra_process_comms=False,
            ),
            ComponentConfig(
                package="autoware_path_generator",
                plugin="autoware::path_generator::PathGenerator",
                name="path_generator",
                executor="path_generator",
                parameter_files=[
                    *_common_params(),
                    _share("autoware_path_generator", "config", "path_generator.param.yaml"),
                ],
                remappings={
                    "~/input/route": "/planning/mission_planning/route",
                    "~/input/vector_map": "/map/vector_map",
                    "~/input/odometry": odometry,
                    "~/output/path": "/planning/path_generator/path",
                },
                # Reads every input with InterProcessPollingSubscriber (take() from the RMW).
                use_intra_process_comms=False,
            ),
            ComponentConfig(
                package="autoware_behavior_velocity_planner",
                plugin="autoware::behavior_velocity_planner::BehaviorVelocityPlannerNode",
                name="behavior_velocity_planner",
                executor="behavior_velocity_planner",
                parameter_files=[
                    *_common_params(),
                    _share(
                        "autoware_velocity_smoother",
                        "config",
                        "default_velocity_smoother.param.yaml",
                    ),
                    _share("autoware_velocity_smoother", "config", "Analytical.param.yaml"),
                    _share(
                        "autoware_behavior_velocity_planner_common",
                        "config",
                        "behavior_velocity_planner_common.param.yaml",
                    ),
                    _share(
                        "autoware_behavior_velocity_planner",
                        "config",
                        "behavior_velocity_planner.param.yaml",
                    ),
                    _share(
                        "autoware_behavior_velocity_stop_line_module",
                        "config",
                        "stop_line.param.yaml",
                    ),
                ],
                parameters={
                    "launch_modules": ["autoware::behavior_velocity_planner::StopLineModulePlugin"],
                    "is_simulation": True,
                },
                remappings={
                    "~/input/path_with_lane_id": "/planning/path_generator/path",
                    "~/input/vector_map": "/map/vector_map",
                    "~/input/vehicle_odometry": odometry,
                    "~/input/accel": "/localization/acceleration",
                    "~/input/dynamic_objects": "/perception/object_recognition/objects",
                    "~/input/no_ground_pointcloud": "/perception/obstacle_segmentation/pointcloud",
                    "~/input/traffic_signals": "/perception/traffic_light_recognition/signals",
                    "~/output/path": "/planning/behavior_velocity_planner/path",
                },
                # Its trigger (the path) is a callback subscription, but the rest are polled.
                use_intra_process_comms=False,
            ),
            ComponentConfig(
                package="autoware_planning_topic_converter",
                plugin="autoware::planning_topic_converter::PathToTrajectory",
                name="path_to_trajectory",
                executor="behavior_velocity_planner",
                parameters={
                    "input_topic": "/planning/behavior_velocity_planner/path",
                    "output_topic": "/planning/scenario_planning/scenario_selector/trajectory",
                },
            ),
            ComponentConfig(
                package="autoware_velocity_smoother",
                plugin="autoware::velocity_smoother::VelocitySmootherNode",
                name="velocity_smoother",
                executor="velocity_smoother",
                parameter_files=[
                    *_common_params(),
                    _share("autoware_velocity_smoother", "config", "default_common.param.yaml"),
                    _share(
                        "autoware_velocity_smoother",
                        "config",
                        "default_velocity_smoother.param.yaml",
                    ),
                    _share("autoware_velocity_smoother", "config", "Analytical.param.yaml"),
                ],
                parameters={"algorithm_type": "Analytical", "publish_debug_trajs": False},
                remappings={
                    "~/input/trajectory": "/planning/scenario_planning/scenario_selector/trajectory",
                    "~/input/acceleration": "/localization/acceleration",
                    "~/input/operation_mode_state": "/system/operation_mode/state",
                    "~/input/external_velocity_limit_mps": "/planning/scenario_planning/max_velocity",
                    "~/output/trajectory": "/planning/trajectory",
                },
                use_intra_process_comms=False,
            ),
        ],
        execution_order=["map", "path_generator", "behavior_velocity_planner", "velocity_smoother"],
        inputs={
            "odometry": odometry,
            "acceleration": "/localization/acceleration",
            "predicted_objects": "/perception/object_recognition/objects",
            "route": "/planning/mission_planning/route",
        },
        outputs={
            "path_with_lane_id": "/planning/path_generator/path",
            "path": "/planning/behavior_velocity_planner/path",
            "trajectory": "/planning/trajectory",
        },
        extra_outputs={
            "behavior_trajectory": TopicSpec(
                "/planning/scenario_planning/scenario_selector/trajectory", Trajectory
            ),
        },
        extra_inputs={
            "map_projector_info": TopicSpec(
                "/map/map_projector_info", MapProjectorInfo, transient_local=True
            ),
            "no_ground_pointcloud": TopicSpec(
                "/perception/obstacle_segmentation/pointcloud", PointCloud2, reliable=False
            ),
            "traffic_signals": TopicSpec(
                "/perception/traffic_light_recognition/signals", TrafficLightGroupArray
            ),
            # The ego is under Autoware's control from the start (an operation mode input only
            # the velocity smoother reads).
            "operation_mode": TopicSpec(
                "/system/operation_mode/state", OperationModeState, transient_local=True
            ),
        },
        # The map loader publishes the map only once it has the projector info (first tick).
        required_connections=[
            "odometry",
            "acceleration",
            "predicted_objects",
            "route",
            "no_ground_pointcloud",
            "operation_mode",
            "path_with_lane_id",
            "path",
            "trajectory",
            "behavior_trajectory",
        ],
    )


def _extra_inputs(seconds: float, first: bool) -> dict:
    sec = int(seconds)
    stamp = Time(sec=sec, nanosec=int((seconds - sec) * 1e9))
    return {
        # No obstacle points in this scenario: an empty cloud, as the segmentation publishes.
        "no_ground_pointcloud": PointCloud2(header=Header(stamp=stamp, frame_id="base_link")),
        "traffic_signals": TrafficLightGroupArray(stamp=stamp),
        **(
            {
                "operation_mode": OperationModeState(
                    stamp=stamp,
                    mode=OperationModeState.AUTONOMOUS,
                    is_autoware_control_enabled=True,
                    is_in_transition=False,
                    is_stop_mode_available=True,
                    is_autonomous_mode_available=True,
                )
            }
            if first
            else {}
        ),
    }


def driver() -> PlanningScenarioDriver:
    """Build the policy the scenario runs: ``driver.policy=stop_line_pipeline:driver``."""
    return PlanningScenarioDriver(
        ScenarioDriverConfig(
            # Built per scenario from the map it loaded.
            planner=planner_config,
            closed_loop=os.environ.get("PLANNING_SCENARIO_OPEN_LOOP", "0") != "1",
            map_projector_info=MapProjectorInfo(projector_type=MapProjectorInfo.LOCAL),
            extra_inputs=_extra_inputs,
        )
    )
