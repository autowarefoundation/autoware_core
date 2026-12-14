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
"""Planners cut out of a real launch file, ticked as the scenario test's planners.

The launch file stays the one place the planners are described: which nodes, with which
parameters and remappings. A slice picks some of its nodes; this module reads the launch
file without starting anything, turns the picked nodes into components
(:class:`~autoware_testing.planning.adapter.ComponentConfig`), loads them once to read
from the ROS graph what each one publishes and subscribes to, and from that decides

- the slice's inputs: topics a node of the slice reads and none publishes. The scenario's
  ground truth feeds those it can (odometry, objects, route, map, ...), a default message
  feeds a few more (an empty pointcloud, the operation mode), and the rest are reported;
- the slice's output: the trajectory it ends in;
- the order the planners run in each tick: upstream first, from the topics they share.

A node a launch file starts as a process (``<node>``) has intra-process comms off; it is
loaded the same way. A composable node keeps its ``use_intra_process_comms`` unless the
slice turns it off (Autoware's polled readers do not hear intra-process publications).

    slice_ = LaunchSlice(
        "autoware_core_planning", "autoware_core_planning.launch.xml",
        launch_arguments={"vehicle_param_file": ...},
        include=["path_generator", "behavior_velocity_planner", ...],
    )
    planner_config = slice_.planner_config(lanelet2_map_path)
"""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
import logging
import os
from pathlib import Path
import re
import time
from typing import Any
from typing import Callable
from typing import Iterable
from typing import Mapping
from typing import Optional
from typing import Sequence

from ament_index_python.packages import get_package_prefix
from ament_index_python.packages import get_package_share_directory

from .adapter import ComponentConfig
from .adapter import PlannerConfig
from .interfaces import INPUT_TYPES
from .interfaces import TopicSpec

_LOG = logging.getLogger(__name__)

#: Topics every node has; never a slice's input or output.
_INFRASTRUCTURE_TOPICS = frozenset({"/rosout", "/parameter_events", "/clock"})
#: The PlanningInput fields the scenario's ground truth fills, by message type.
GROUND_TRUTH_INPUTS: dict[str, str] = {
    INPUT_TYPES[name]: name for name in ("odometry", "acceleration", "predicted_objects", "route")
}
TRAJECTORY_TYPE = "autoware_planning_msgs/msg/Trajectory"


# -- reading the launch file -------------------------------------------------------------------


@dataclass
class LaunchNode:
    """A node as the launch file starts it, its substitutions performed."""

    package: str
    name: str
    namespace: str
    #: The executable (``<node exec=...>``); None for a composable node.
    executable: Optional[str] = None
    #: The component plugin; for an executable, read from its build (:func:`resolve_plugin`).
    plugin: Optional[str] = None
    parameter_args: list[str] = field(default_factory=list)
    remappings: list[tuple[str, str]] = field(default_factory=list)
    use_intra_process_comms: bool = False

    @property
    def fully_qualified_name(self) -> str:
        return f"{self.namespace.rstrip('/')}/{self.name}"


class LaunchSliceError(RuntimeError):
    """The launch file or the slice cannot be turned into planners."""


def read_launch(
    package: str,
    launch_file: str,
    launch_arguments: Optional[Mapping[str, str]] = None,
    global_parameter_files: Sequence[str] = (),
) -> list[LaunchNode]:
    """Read every node the launch file would start, without starting anything.

    Arguments, groups, namespaces, includes and conditions are evaluated as ``ros2 launch``
    would. An argument whose default cannot be evaluated (a package that is not installed)
    is left unresolved: that is an error only for the nodes that use it.

    ``global_parameter_files`` go to every node first, as Autoware's top-level launch gives
    them (``global_params``: the vehicle info) through autoware_global_parameter_loader.
    """
    from launch import LaunchContext
    from launch.launch_description_sources import AnyLaunchDescriptionSource

    path = launch_file
    if not os.path.isabs(path):
        path = os.path.join(get_package_share_directory(package), "launch", launch_file)
    context = LaunchContext()
    context.launch_configurations.update(dict(launch_arguments or {}))
    if global_parameter_files:
        context.launch_configurations["global_params"] = [
            os.fspath(p) for p in global_parameter_files
        ]
    description = AnyLaunchDescriptionSource(path).get_launch_description(context)
    nodes: list[LaunchNode] = []
    _walk([description], context, nodes)
    return nodes


def _walk(entities: Iterable[Any], context: Any, nodes: list[LaunchNode]) -> None:
    from launch import Action
    from launch.actions import DeclareLaunchArgument
    from launch.actions import ExecuteProcess
    from launch_ros.actions import ComposableNodeContainer
    from launch_ros.actions import LoadComposableNodes
    from launch_ros.actions import Node

    for entity in entities:
        if isinstance(entity, Action) and entity.condition is not None:
            if not entity.condition.evaluate(context):
                continue
        if isinstance(entity, DeclareLaunchArgument):
            try:
                entity.visit(context)
            except Exception as error:  # noqa: B902 (any substitution failure)
                context.launch_configurations[entity.name] = f"<unresolved {entity.name}: {error}>"
            continue
        if isinstance(entity, ComposableNodeContainer):
            descriptions = entity._ComposableNodeContainer__composable_node_descriptions or []
            nodes.extend(_composable(d, context) for d in descriptions)
            continue
        if isinstance(entity, LoadComposableNodes):
            descriptions = entity._LoadComposableNodes__composable_node_descriptions or []
            nodes.extend(_composable(d, context) for d in descriptions)
            continue
        if isinstance(entity, Node):
            node = _process_node(entity, context)
            if node is not None:
                nodes.append(node)
            continue
        if isinstance(entity, ExecuteProcess):
            _LOG.info("launch: skipping a process that is not a ROS node: %s", entity)
            continue
        children = entity.visit(context)
        if children:
            _walk(children, context, nodes)


def _process_node(action: Any, context: Any) -> Optional[LaunchNode]:
    try:
        action._perform_substitutions(context)
    except Exception as error:  # noqa: B902
        _LOG.warning("launch: cannot evaluate node %s: %s", action.node_name, error)
        return None
    args: list[str] = []
    for argument, is_file in action._Node__expanded_parameter_arguments or []:
        args += ["--params-file", argument] if is_file else ["-p", argument]
    from launch.utilities import perform_substitutions

    return LaunchNode(
        package=perform_substitutions(context, action.node_package),
        executable=perform_substitutions(context, action.node_executable),
        name=action._Node__expanded_node_name,
        namespace=action._Node__expanded_node_namespace or "/",
        parameter_args=args,
        remappings=list(action._Node__expanded_remappings or []),
        # A process: rclcpp's default, intra-process off.
        use_intra_process_comms=False,
    )


def _composable(description: Any, context: Any) -> LaunchNode:
    from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
    from rclpy.parameter import parameter_value_to_python
    import yaml

    request = get_composable_node_load_request(description, context)
    args: list[str] = []
    for parameter in request.parameters:
        value = parameter_value_to_python(parameter.value)
        text = yaml.safe_dump(value, default_flow_style=True).strip()
        text = text.removesuffix("\n...").removesuffix("...").strip()
        args += ["-p", f"{parameter.name}:={text}"]
    ipc = any(
        p.name == "use_intra_process_comms" and parameter_value_to_python(p.value)
        for p in request.extra_arguments
    )
    return LaunchNode(
        package=request.package_name,
        plugin=request.plugin_name,
        name=request.node_name,
        namespace=request.node_namespace or "/",
        parameter_args=args,
        remappings=[tuple(rule.split(":=", 1)) for rule in request.remap_rules],
        use_intra_process_comms=ipc,
    )


_FACTORY = re.compile(rb"NodeFactoryTemplate<([A-Za-z_][A-Za-z0-9_:]*)>")


def resolve_plugin(package: str, executable: str) -> str:
    """Return the component an executable runs.

    ``rclcpp_components_register_node(... EXECUTABLE <exe>)`` builds an executable that loads
    its component by its ``NodeFactoryTemplate<plugin>`` class name; read it from the
    executable. A package that registers one component only needs no reading.
    """
    from ament_index_python.resources import get_resource

    content, _ = get_resource("rclcpp_components", package)
    registered = [line.split(";")[0] for line in content.splitlines() if line.strip()]
    if len(registered) == 1:
        return registered[0]
    binary = Path(get_package_prefix(package)) / "lib" / package / executable
    found = set(_FACTORY.findall(binary.read_bytes())) if binary.exists() else set()
    names = sorted(name.decode() for name in found if name.decode() in registered)
    if len(names) != 1:
        raise LaunchSliceError(
            f"{package}/{executable}: cannot tell which of its components {registered} it runs "
            f"(found {names}); name it in LaunchSlice(plugins={{'<node>': '<plugin>'}})"
        )
    return names[0]


# -- the slice ----------------------------------------------------------------------------------


@dataclass
class SliceReport:
    """What the slice reads, feeds and leaves out; logged at start and kept for the test."""

    nodes: list[str]
    execution_order: list[str]
    #: Slice inputs and what feeds them: a PlanningInput field, a default, or None (nothing).
    inputs: dict[str, Optional[str]]
    output: str
    internal: list[str]
    cycles: list[str] = field(default_factory=list)

    def describe(self) -> str:
        fed = {t: s for t, s in self.inputs.items() if s}
        unfed = sorted(t for t, s in self.inputs.items() if not s)
        lines = [
            f"slice: {' -> '.join(self.execution_order)}",
            f"  output: {self.output}",
            *(f"  input {t} <- {s}" for t, s in sorted(fed.items())),
            *(f"  input {t} <- nothing (no ground truth for it)" for t in unfed),
        ]
        if self.cycles:
            lines.append(f"  cycles (read one tick late): {', '.join(self.cycles)}")
        return "\n".join(lines)


#: Default messages for slice inputs no ground truth covers: type -> (stamp, first) -> msg.
DefaultInput = Callable[[Any, bool], Optional[Any]]


def _empty_pointcloud(stamp: Any, first: bool) -> Any:
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Header

    return PointCloud2(header=Header(stamp=stamp, frame_id="base_link"))


def _no_traffic_signals(stamp: Any, first: bool) -> Any:
    from autoware_perception_msgs.msg import TrafficLightGroupArray

    return TrafficLightGroupArray(stamp=stamp)


def _autonomous(stamp: Any, first: bool) -> Any:
    from autoware_adapi_v1_msgs.msg import OperationModeState

    if not first:
        return None
    return OperationModeState(
        stamp=stamp,
        mode=OperationModeState.AUTONOMOUS,
        is_autoware_control_enabled=True,
        is_in_transition=False,
        is_stop_mode_available=True,
        is_autonomous_mode_available=True,
    )


def _local_projector(stamp: Any, first: bool) -> Any:
    from autoware_map_msgs.msg import MapProjectorInfo

    return MapProjectorInfo(projector_type=MapProjectorInfo.LOCAL) if first else None


DEFAULT_INPUTS: dict[str, DefaultInput] = {
    "sensor_msgs/msg/PointCloud2": _empty_pointcloud,
    "autoware_perception_msgs/msg/TrafficLightGroupArray": _no_traffic_signals,
    "autoware_adapi_v1_msgs/msg/OperationModeState": _autonomous,
    "autoware_map_msgs/msg/MapProjectorInfo": _local_projector,
}


def lanelet2_map_loader(lanelet2_map_path: str) -> ComponentConfig:
    """Autoware's Lanelet2 map loader: publishes the scenario's map as ``/map/vector_map``."""
    return ComponentConfig(
        package="autoware_map_loader",
        plugin="autoware::map_loader::Lanelet2MapLoaderNode",
        name="lanelet2_map_loader",
        namespace="/map",
        executor="/map/lanelet2_map_loader",
        parameter_files=[
            os.path.join(
                get_package_share_directory("autoware_map_loader"),
                "config",
                "lanelet2_map_loader.param.yaml",
            )
        ],
        parameters={
            "lanelet2_map_path": lanelet2_map_path,
            "enable_selected_map_loading": False,
            "lanelet2_map_metadata_path": "",
        },
        # Its topics are the component interface's absolute names (/map/vector_map, ...).
        use_intra_process_comms=False,
    )


@dataclass
class LaunchSlice:
    """Some nodes of a launch file, as the planners of a scenario test."""

    package: str
    launch_file: str
    launch_arguments: Mapping[str, str] = field(default_factory=dict)
    #: Parameter files every node gets first, as from the top-level launch (``global_params``).
    global_parameter_files: Sequence[str] = ()
    #: Node names (or fully qualified names) to keep; None: every node of the launch file.
    include: Optional[Sequence[str]] = None
    exclude: Sequence[str] = ()
    #: Per node: remappings that override the launch file's (e.g. to bypass a cut-out node).
    rewire: Mapping[str, Mapping[str, str]] = field(default_factory=dict)
    #: Per node: parameters that override the launch file's.
    parameters: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)
    #: Per node: the plugin, where it cannot be read from the executable.
    plugins: Mapping[str, str] = field(default_factory=dict)
    #: The trajectory topic the slice ends in; None: the one trajectory no node of it reads.
    output_topic: Optional[str] = None
    #: Nodes outside the launch file that provide inputs (built from the scenario's map).
    providers: Callable[[str], Sequence[ComponentConfig]] = lambda path: [lanelet2_map_loader(path)]
    #: Topics the providers publish once running, though not yet when the slice is
    #: discovered: the map loader creates /map/vector_map when the projector info arrives.
    provided_topics: Mapping[str, str] = field(
        default_factory=lambda: {"/map/vector_map": INPUT_TYPES["vector_map"]}
    )
    default_inputs: Mapping[str, DefaultInput] = field(default_factory=lambda: dict(DEFAULT_INPUTS))
    discovery_timeout_s: float = 10.0
    report: Optional[SliceReport] = None
    _defaults: dict[str, DefaultInput] = field(default_factory=dict, repr=False)

    # -- building -----------------------------------------------------------------------

    def components(self) -> list[ComponentConfig]:
        """Turn the slice's nodes into components, each on an executor of its own."""
        nodes = read_launch(
            self.package, self.launch_file, self.launch_arguments, self.global_parameter_files
        )
        picked = [n for n in nodes if self._picked(n)]
        if self.include is not None:
            missing = [
                i
                for i in self.include
                if not any(i in (n.name, n.fully_qualified_name) for n in picked)
            ]
            if missing:
                raise LaunchSliceError(
                    f"{self.launch_file} starts no node named {missing}; "
                    f"it starts {[n.fully_qualified_name for n in nodes]}"
                )
        components = []
        for node in picked:
            for argument in node.parameter_args:
                if argument.startswith("<unresolved"):
                    raise LaunchSliceError(f"{node.fully_qualified_name}: {argument}")
            plugin = self.plugins.get(node.name) or node.plugin
            if plugin is None:
                plugin = resolve_plugin(node.package, node.executable or "")
            components.append(
                ComponentConfig(
                    package=node.package,
                    plugin=plugin,
                    name=node.name,
                    namespace=node.namespace,
                    executor=node.fully_qualified_name,
                    launch_parameter_args=node.parameter_args,
                    launch_remappings=node.remappings,
                    remappings=dict(self.rewire.get(node.name, {})),
                    parameters=dict(self.parameters.get(node.name, {})),
                    use_intra_process_comms=node.use_intra_process_comms,
                )
            )
        return components

    def _picked(self, node: LaunchNode) -> bool:
        names = (node.name, node.fully_qualified_name)
        if any(name in self.exclude for name in names):
            return False
        return self.include is None or any(name in self.include for name in names)

    def planner_config(self, lanelet2_map_path: str) -> PlannerConfig:
        """Load the slice once to read its topics, then describe it as the test's planners."""
        components = self.components()
        providers = list(self.providers(lanelet2_map_path))
        endpoints = discover_endpoints([*providers, *components], self.discovery_timeout_s)
        config, report, defaults = plan_slice(
            providers,
            components,
            endpoints,
            self.output_topic,
            self.default_inputs,
            self.provided_topics,
        )
        self.report, self._defaults = report, defaults
        _LOG.info("%s", report.describe())
        return config

    def extra_inputs(self, seconds: float, first: bool) -> dict[str, Any]:
        """Build the default messages of this tick, for ScenarioDriverConfig.extra_inputs."""
        from .interfaces import to_time

        stamp = to_time(seconds)
        out = {}
        for name, make in self._defaults.items():
            message = make(stamp, first)
            if message is not None:
                out[name] = message
        return out


# -- the graph ----------------------------------------------------------------------------------


Endpoints = dict[str, tuple[dict[str, list[str]], dict[str, list[str]]]]


def discover_endpoints(components: Sequence[ComponentConfig], timeout_s: float) -> Endpoints:
    """Load the components once and read each one's publishers and subscriptions."""
    from autoware_testing import _planning_native as native

    domain = int(os.environ["ROS_DOMAIN_ID"]) if os.environ.get("ROS_DOMAIN_ID") else None
    context = native.Context(["autoware_testing_slice_discovery"], domain)
    try:
        executor = native.SingleThreadedExecutor(context)
        io = native.IoNode(context, "planning_slice_discovery", False)
        executor.add_node(io.node_base())
        loader = native.ComponentLoader(context, "planning_slice_discovery_container")
        for component in components:
            try:
                loader.load(
                    executor,
                    component.package,
                    component.plugin,
                    component.name,
                    component.namespace,
                    component.ros_arguments(),
                    component.use_intra_process_comms,
                )
            except RuntimeError as error:
                raise LaunchSliceError(
                    f"cannot load {component.fully_qualified_name} ({component.plugin}): {error}"
                ) from error
        # The graph is local to the process, but it settles over a few rounds.
        deadline = time.monotonic() + timeout_s
        previous: Optional[Endpoints] = None
        while True:
            executor.spin_some(0.01)
            current = {
                c.fully_qualified_name: _strip(
                    io.node_endpoints(c.name, _namespace(c.fully_qualified_name))
                )
                for c in components
            }
            settled = all(pubs or subs for pubs, subs in current.values())
            if (settled and current == previous) or time.monotonic() > deadline:
                break
            previous = current
            time.sleep(0.05)
        loader.unload_all()
        return current
    finally:
        context.shutdown()


def _namespace(fully_qualified_name: str) -> str:
    return fully_qualified_name.rsplit("/", 1)[0] or "/"


def _strip(endpoints: Any) -> tuple[dict[str, list[str]], dict[str, list[str]]]:
    pubs, subs = endpoints
    keep = lambda t: t not in _INFRASTRUCTURE_TOPICS  # noqa: E731
    return (
        {t: list(v) for t, v in pubs.items() if keep(t)},
        {t: list(v) for t, v in subs.items() if keep(t)},
    )


def plan_slice(
    providers: Sequence[ComponentConfig],
    components: Sequence[ComponentConfig],
    endpoints: Endpoints,
    output_topic: Optional[str],
    default_inputs: Mapping[str, DefaultInput],
    provided_topics: Mapping[str, str] = {},  # noqa: B006 (read only)
) -> tuple[PlannerConfig, SliceReport, dict[str, DefaultInput]]:
    """Decide the slice's inputs, output and execution order from its nodes' endpoints."""
    everything = [*providers, *components]
    published: dict[str, str] = dict(provided_topics)
    for c in everything:
        for topic, types in endpoints[c.fully_qualified_name][0].items():
            published.setdefault(topic, types[0])
    read: dict[str, str] = {}
    for c in everything:
        for topic, types in endpoints[c.fully_qualified_name][1].items():
            read.setdefault(topic, types[0])

    # Inputs: read by the slice, published by none of it.
    inputs: dict[str, TopicSpec] = {}
    extra_inputs: dict[str, TopicSpec] = {}
    defaults: dict[str, DefaultInput] = {}
    fed_by: dict[str, Optional[str]] = {}
    for topic, type_name in sorted(read.items()):
        if topic in published:
            continue
        # Reliable and transient local: compatible with every subscriber's QoS, and a
        # message sent once (the operation mode) still reaches a late reader.
        spec = TopicSpec(topic, _message(type_name), depth=1, transient_local=True)
        field_name = GROUND_TRUTH_INPUTS.get(type_name)
        if field_name is not None and field_name not in inputs:
            inputs[field_name] = spec
            fed_by[topic] = f"ground truth ({field_name})"
        elif type_name in default_inputs:
            name = _input_name(topic)
            extra_inputs[name] = spec
            defaults[name] = default_inputs[type_name]
            fed_by[topic] = f"default {type_name.rsplit('/', 1)[-1]}"
        else:
            fed_by[topic] = None

    # Output: the trajectory the slice ends in.
    terminal = sorted(
        t
        for t, ty in published.items()
        if ty == TRAJECTORY_TYPE and t not in read and "/debug/" not in t
    )
    if output_topic is None:
        if "/planning/trajectory" in terminal:
            output_topic = "/planning/trajectory"
        elif len(terminal) == 1:
            output_topic = terminal[0]
        else:
            raise LaunchSliceError(
                f"the slice ends in {len(terminal)} trajectories {terminal}; "
                "name one with output_topic (or rewire a cut-out node)"
            )
    elif output_topic not in published:
        raise LaunchSliceError(f"no node of the slice publishes {output_topic}")

    order, cycles = _execution_order(everything, endpoints)
    config = PlannerConfig(
        components=everything,
        execution_order=order,
        inputs=inputs,
        outputs={"trajectory": TopicSpec(output_topic, _message(TRAJECTORY_TYPE))},
        extra_inputs=extra_inputs,
    )
    report = SliceReport(
        nodes=[c.fully_qualified_name for c in components],
        execution_order=order,
        inputs=fed_by,
        output=output_topic,
        internal=sorted(t for t in read if t in published),
        cycles=cycles,
    )
    return config, report, defaults


def _execution_order(
    components: Sequence[ComponentConfig], endpoints: Endpoints
) -> tuple[list[str], list[str]]:
    """Upstream first (by the topics the nodes share); launch order breaks ties and cycles."""
    names = [c.fully_qualified_name for c in components]
    upstream: dict[str, set[str]] = {n: set() for n in names}
    for reader in names:
        for topic in endpoints[reader][1]:
            for writer in names:
                if writer != reader and topic in endpoints[writer][0]:
                    upstream[reader].add(writer)
    order: list[str] = []
    cycles: list[str] = []
    remaining = list(names)
    while remaining:
        ready = [n for n in remaining if upstream[n] <= set(order)]
        if not ready:
            # A cycle: run the earliest in launch order; it reads the rest one tick late.
            ready = [remaining[0]]
            cycles.append(remaining[0])
        order.append(ready[0])
        remaining.remove(ready[0])
    return order, cycles


def _input_name(topic: str) -> str:
    return topic.strip("/").replace("/", "__")


def _message(type_name: str) -> type:
    from rosidl_runtime_py.utilities import get_message

    return get_message(type_name)
