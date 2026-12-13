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

"""PlannerAdapter: load Autoware composable nodes into this process and tick them.

The scenario test owns time. Each ``tick``:

1. forgets which outputs were updated,
2. publishes ``/clock`` at the input's stamp (every planner runs with ``use_sim_time``),
3. publishes the inputs that are not ``None``,
4. waits (wall-clock bounded) until every matched reliable reader has them,
5. spins each SingleThreadedExecutor once with ``spin_all``, in ``execution_order``,
6. spins the test's own I/O executor to receive the outputs,
7. returns them as a PlanningOutput.

Nothing spins between ticks. See design/autoware_testing-design.md for why each step is there.
"""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
import logging
import os
import time
from typing import Any
from typing import Mapping
from typing import Optional
from typing import Sequence
from typing import Union

from rclpy.serialization import deserialize_message
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock
from rosidl_runtime_py.utilities import get_message
import yaml

from .interfaces import INPUT_TYPES
from .interfaces import OUTPUT_TYPES
from .interfaces import PlanningInput
from .interfaces import PlanningOutput
from .interfaces import TRANSIENT_LOCAL_INPUTS
from .interfaces import TopicSpec
from .interfaces import to_seconds
from .interfaces import to_time

_LOG = logging.getLogger(__name__)

TopicRef = Union[str, TopicSpec]


class PlannerNotReadyError(RuntimeError):
    """The planners' topics did not connect to the test's before the setup timeout."""


@dataclass
class ComponentConfig:
    """One composable node, as a launch file's ComposableNode describes it."""

    package: str
    plugin: str
    name: str
    #: The executor (a name of PlannerConfig.execution_order) that spins this node.
    executor: str
    namespace: str = ""
    parameter_files: Sequence[str] = ()
    parameters: Mapping[str, Any] = field(default_factory=dict)
    remappings: Mapping[str, str] = field(default_factory=dict)
    #: Autoware planners that read their inputs with InterProcessPollingSubscriber (take() from
    #: the RMW) must not enable it: an intra-process subscription ignores local publications.
    use_intra_process_comms: bool = True
    #: A launch file's own parameter arguments, in its order (``--params-file <path>``,
    #: ``-p <name>:=<yaml>``); ``parameters`` and ``use_sim_time`` come after and win.
    launch_parameter_args: Sequence[str] = ()
    #: A launch file's own remappings, in its order. ``remappings`` come first: ROS applies
    #: the first rule that matches, so they win over these.
    launch_remappings: Sequence[tuple[str, str]] = ()

    def ros_arguments(self) -> list[str]:
        args: list[str] = []
        for path in self.parameter_files:
            args += ["--params-file", os.fspath(path)]
        args += list(self.launch_parameter_args)
        for key, value in {**self.parameters, "use_sim_time": True}.items():
            text = yaml.safe_dump(value, default_flow_style=True).strip()
            text = text.removesuffix("\n...").removesuffix("...").strip()
            args += ["-p", f"{key}:={text}"]
        for src, dst in [*self.remappings.items(), *self.launch_remappings]:
            args += ["-r", f"{src}:={dst}"]
        return args

    @property
    def fully_qualified_name(self) -> str:
        namespace = self.namespace.rstrip("/")
        if namespace and not namespace.startswith("/"):
            namespace = "/" + namespace
        return f"{namespace}/{self.name}"


@dataclass
class PlannerConfig:
    """The planners under test and the test's ends of their topics."""

    components: Sequence[ComponentConfig]
    #: Executors, spun in this order every tick. Several components may share one.
    execution_order: Sequence[str]
    #: PlanningInput field -> topic the planners read it on.
    inputs: Mapping[str, TopicRef] = field(default_factory=dict)
    #: PlanningOutput field -> topic the planners publish it on.
    outputs: Mapping[str, TopicRef] = field(default_factory=dict)
    #: Planner-specific inputs and outputs (PlanningInput.extra / PlanningOutput.extra).
    extra_inputs: Mapping[str, TopicSpec] = field(default_factory=dict)
    extra_outputs: Mapping[str, TopicSpec] = field(default_factory=dict)
    clock_topic: str = "/clock"
    #: The longest one executor may spin per tick (wall clock; a callback is never cut short).
    spin_max_duration_s: float = 1.0
    #: The longest the inputs of a tick may take to reach the planners' readers (wall clock).
    delivery_timeout_s: float = 1.0
    #: The longest setup may wait for every input and output topic to connect (wall clock).
    setup_timeout_s: float = 10.0
    #: Inputs and outputs that must be connected before the first tick; None: all of them.
    required_connections: Optional[Sequence[str]] = None
    domain_id: Optional[int] = None


def _resolve(name: str, ref: TopicRef, types: Mapping[str, str], publish: bool) -> TopicSpec:
    if isinstance(ref, TopicSpec):
        return ref
    return TopicSpec(
        topic=ref,
        msg_type=get_message(types[name]),
        transient_local=publish and name in TRANSIENT_LOCAL_INPUTS,
    )


class PlannerAdapter:
    """Autoware planners in this process, ticked by the scenario test.

    ``with PlannerAdapter(config) as planner: output = planner.tick(inputs)``
    """

    def __init__(self, config: PlannerConfig) -> None:
        unknown = {c.executor for c in config.components} - set(config.execution_order)
        if unknown:
            raise ValueError(f"executors {sorted(unknown)} are not in execution_order")
        for name in config.inputs:
            if name not in INPUT_TYPES:
                raise ValueError(f"{name!r} is not a PlanningInput field")
        for name in config.outputs:
            if name not in OUTPUT_TYPES:
                raise ValueError(f"{name!r} is not a PlanningOutput field")
        self.config = config
        self._inputs = {
            **{n: _resolve(n, r, INPUT_TYPES, True) for n, r in config.inputs.items()},
            **config.extra_inputs,
        }
        self._outputs = {
            **{n: _resolve(n, r, OUTPUT_TYPES, False) for n, r in config.outputs.items()},
            **config.extra_outputs,
        }
        self._closed = False
        self._latest: dict[str, Any] = {}
        self._received_at: dict[str, float] = {}
        self._time: Optional[float] = None
        #: Wall seconds each executor spent in its last tick, by name.
        self.last_spin_s: dict[str, float] = {}

    # -- lifecycle ------------------------------------------------------------------------

    def __enter__(self) -> "PlannerAdapter":
        self.start()
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    def start(self) -> None:
        from autoware_testing import _planning_native as native

        cfg = self.config
        domain_id = cfg.domain_id
        if domain_id is None and os.environ.get("ROS_DOMAIN_ID"):
            domain_id = int(os.environ["ROS_DOMAIN_ID"])
        self._context = native.Context(["autoware_testing_planning"], domain_id)
        self._executors = {
            name: native.SingleThreadedExecutor(self._context) for name in cfg.execution_order
        }
        self._io_executor = native.SingleThreadedExecutor(self._context)
        self._io = native.IoNode(self._context, "planning_scenario_test_io", False)
        self._io_executor.add_node(self._io.node_base())
        self._loader = native.ComponentLoader(self._context, "planning_scenario_test_container")
        try:
            for spec in (TopicSpec(cfg.clock_topic, Clock, reliable=False),):
                self._io.add_publisher(spec.topic, spec.type_name, 1, spec.reliable, False)
            for spec in self._inputs.values():
                self._io.add_publisher(
                    spec.topic, spec.type_name, spec.depth, spec.reliable, spec.transient_local
                )
            for spec in self._outputs.values():
                self._io.add_subscription(
                    spec.topic, spec.type_name, spec.depth, spec.reliable, spec.transient_local
                )
            for component in cfg.components:
                name = self._loader.load(
                    self._executors[component.executor],
                    component.package,
                    component.plugin,
                    component.name,
                    component.namespace,
                    component.ros_arguments(),
                    component.use_intra_process_comms,
                )
                _LOG.info(
                    "loaded %s (%s) on executor %r", name, component.plugin, component.executor
                )
            self._wait_connected()
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        loader = getattr(self, "_loader", None)
        if loader is not None:
            loader.unload_all()
        context = getattr(self, "_context", None)
        if context is not None:
            context.shutdown()

    def _wait_connected(self) -> None:
        """Wait until every topic of the test has a planner at its other end.

        A topic left unconnected is a remapping or a QoS that does not match: the test would
        otherwise run its whole scenario against a planner that never hears it.
        """
        required = self.config.required_connections
        pending = {
            name for name in [*self._inputs, *self._outputs] if required is None or name in required
        }
        deadline = time.monotonic() + self.config.setup_timeout_s
        while pending and time.monotonic() < deadline:
            for name in list(pending):
                if name in self._inputs:
                    connected = self._io.subscription_count(self._inputs[name].topic) > 0
                else:
                    connected = self._io.publisher_count(self._outputs[name].topic) > 0
                if connected:
                    pending.discard(name)
            self._spin_all(0.01)
            time.sleep(0.01)
        if pending:
            detail = ", ".join(
                f"{n} ({(self._inputs.get(n) or self._outputs[n]).topic})" for n in sorted(pending)
            )
            graph = self._io.topic_names_and_types()
            raise PlannerNotReadyError(
                f"not connected after {self.config.setup_timeout_s} s: {detail}. "
                f"Topics in the graph: {sorted(graph)}"
            )

    # -- ticking --------------------------------------------------------------------------

    def make_input(self, seconds: float, **messages: Any) -> PlanningInput:
        """Build a PlanningInput at ``seconds`` of sim time; unknown names go to ``extra``."""
        standard = {k: v for k, v in messages.items() if k in INPUT_TYPES}
        extra = {k: v for k, v in messages.items() if k not in INPUT_TYPES}
        return PlanningInput(stamp=to_time(seconds), extra=extra, **standard)

    def tick(self, inputs: PlanningInput) -> PlanningOutput:
        now = to_seconds(inputs.stamp)
        if self._time is not None and now < self._time:
            raise ValueError(f"time went backwards: {now} after {self._time}")
        # Messages a planner left on our readers since the last tick belong to the last tick.
        if self._time is not None:
            self._collect(self._time)
        self._time = now

        self._io.publish(self.config.clock_topic, serialize_message(Clock(clock=inputs.stamp)))
        published = []
        for name, msg in inputs.messages().items():
            if name not in self._inputs:
                raise KeyError(f"no topic configured for input {name!r}")
            spec = self._inputs[name]
            self._io.publish(spec.topic, serialize_message(msg))
            if spec.reliable:
                published.append(spec.topic)
        for topic in published:
            if not self._io.wait_for_all_acked(topic, self.config.delivery_timeout_s):
                _LOG.warning("input on %s was not acknowledged within the timeout", topic)

        for name in self.config.execution_order:
            start = time.perf_counter()
            self._executors[name].spin_all(self.config.spin_max_duration_s)
            self.last_spin_s[name] = time.perf_counter() - start
        self._io_executor.spin_all(self.config.spin_max_duration_s)
        updated = self._collect(now)
        return self._output(inputs, updated)

    def _spin_all(self, max_duration_s: float) -> None:
        for name in self.config.execution_order:
            self._executors[name].spin_some(max_duration_s)
        self._io_executor.spin_some(max_duration_s)

    def _collect(self, now: float) -> set[str]:
        updated = set()
        for name, spec in self._outputs.items():
            received = self._io.take(spec.topic)
            if received:
                self._latest[name] = deserialize_message(received[-1], spec.msg_type)
                self._received_at[name] = now
                updated.add(name)
        return updated

    def _output(self, inputs: PlanningInput, updated: set[str]) -> PlanningOutput:
        standard = {k: v for k, v in self._latest.items() if k in OUTPUT_TYPES}
        extra = {k: v for k, v in self._latest.items() if k not in OUTPUT_TYPES}
        return PlanningOutput(
            stamp=inputs.stamp,
            extra=extra,
            updated_fields=frozenset(updated),
            received_at=dict(self._received_at),
            **standard,
        )
