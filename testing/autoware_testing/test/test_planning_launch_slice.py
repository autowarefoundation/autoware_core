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
"""Reading a launch file and planning a slice of it (no planner is loaded)."""

import os

from autoware_testing.planning.adapter import ComponentConfig
from autoware_testing.planning.launch_slice import DEFAULT_INPUTS
from autoware_testing.planning.launch_slice import LaunchSliceError
from autoware_testing.planning.launch_slice import plan_slice
from autoware_testing.planning.launch_slice import read_launch
import pytest

LAUNCH = os.path.join(os.path.dirname(__file__), "launch", "slice_test.launch.xml")
TRAJECTORY = "autoware_planning_msgs/msg/Trajectory"
PATH = "autoware_planning_msgs/msg/Path"
ODOMETRY = "nav_msgs/msg/Odometry"


def _names(nodes):
    return [n.fully_qualified_name for n in nodes]


def test_read_launch_evaluates_namespaces_remaps_and_conditions():
    nodes = read_launch("autoware_testing", LAUNCH)
    assert _names(nodes) == [
        "/planning/upstream",
        "/planning/motion/downstream",
        "/planning/uses_missing",
    ]
    upstream, downstream = nodes[0], nodes[1]
    assert (upstream.package, upstream.executable) == ("autoware_testing", "upstream_exe")
    assert upstream.remappings == [("~/output/echo", "/test/chain")]
    assert downstream.remappings == [("~/input/value", "/test/chain")]
    assert not upstream.use_intra_process_comms  # a process: rclcpp's default
    # <param name= value=> become a parameter file, as ros2 launch passes them.
    assert upstream.parameter_args[0] == "--params-file"


def test_read_launch_arguments_and_global_params(tmp_path):
    global_params = tmp_path / "vehicle.param.yaml"
    global_params.write_text("/**:\n  ros__parameters:\n    wheel_radius: 0.4\n")
    nodes = read_launch(
        "autoware_testing",
        LAUNCH,
        {"topic_prefix": "/other", "with_extra": "true"},
        [str(global_params)],
    )
    assert "/planning/extra" in _names(nodes)
    assert nodes[0].remappings == [("~/output/echo", "/other/chain")]
    assert nodes[0].parameter_args[:2] == ["--params-file", str(global_params)]


def test_an_argument_that_cannot_be_evaluated_only_marks_its_users():
    nodes = {n.name: n for n in read_launch("autoware_testing", LAUNCH)}
    assert not any("<unresolved" in a for a in nodes["upstream"].parameter_args)


def _component(name, namespace="/planning"):
    return ComponentConfig(
        package="p", plugin="p::N", name=name, namespace=namespace, executor=f"{namespace}/{name}"
    )


def _endpoints(**nodes):
    return {f"/planning/{name}": spec for name, spec in nodes.items()}


def test_plan_slice_inputs_output_and_order():
    # Declared out of order: the order comes from the topics, not the list.
    components = [_component("smoother"), _component("behavior")]
    endpoints = _endpoints(
        behavior=(
            {"/path": [PATH]},
            {
                "/odom": [ODOMETRY],
                "/pointcloud": ["sensor_msgs/msg/PointCloud2"],
                "/grid": ["nav_msgs/msg/OccupancyGrid"],
            },
        ),
        smoother=(
            {"/planning/trajectory": [TRAJECTORY], "/debug/x": [TRAJECTORY]},
            {"/path": [PATH], "/odom": [ODOMETRY]},
        ),
    )
    config, report, defaults = plan_slice([], components, endpoints, None, DEFAULT_INPUTS)
    assert config.execution_order == ["/planning/behavior", "/planning/smoother"]
    assert {k: v.topic for k, v in config.inputs.items()} == {"odometry": "/odom"}
    assert config.inputs["odometry"].transient_local  # reaches any subscriber QoS
    assert list(config.extra_inputs) == ["pointcloud"] and list(defaults) == ["pointcloud"]
    assert config.outputs["trajectory"].topic == "/planning/trajectory"
    assert report.inputs["/grid"] is None  # reported, not fed
    assert report.internal == ["/path"]


def test_plan_slice_needs_one_trajectory():
    components = [_component("a"), _component("b")]
    endpoints = _endpoints(a=({"/ta": [TRAJECTORY]}, {}), b=({"/tb": [TRAJECTORY]}, {}))
    with pytest.raises(LaunchSliceError, match="2 trajectories"):
        plan_slice([], components, endpoints, None, DEFAULT_INPUTS)
    config, _, _ = plan_slice([], components, endpoints, "/tb", DEFAULT_INPUTS)
    assert config.outputs["trajectory"].topic == "/tb"


def test_plan_slice_breaks_a_cycle_in_launch_order():
    components = [_component("a"), _component("b")]
    endpoints = _endpoints(
        a=({"/x": [PATH], "/planning/trajectory": [TRAJECTORY]}, {"/y": [PATH]}),
        b=({"/y": [PATH]}, {"/x": [PATH]}),
    )
    config, report, _ = plan_slice([], components, endpoints, None, DEFAULT_INPUTS)
    assert config.execution_order == ["/planning/a", "/planning/b"]
    assert report.cycles == ["/planning/a"]


def test_provided_topics_are_not_inputs():
    components = [_component("a")]
    endpoints = _endpoints(
        a=(
            {"/planning/trajectory": [TRAJECTORY]},
            {"/map/vector_map": ["autoware_map_msgs/msg/LaneletMapBin"]},
        )
    )
    _, report, _ = plan_slice(
        [],
        components,
        endpoints,
        None,
        DEFAULT_INPUTS,
        {"/map/vector_map": "autoware_map_msgs/msg/LaneletMapBin"},
    )
    assert "/map/vector_map" not in report.inputs
