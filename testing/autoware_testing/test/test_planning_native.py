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

"""The bindings against a tiny component shaped like a planner (test/planning_io_test_component.cpp).

Each test checks one property the planning scenario tests rely on: components load through
rclcpp_components into an executor only the test spins, ROS time follows the /clock the test
publishes, and inputs reach both a callback subscription and a polled one within the tick.
"""

import math

from autoware_testing.planning import ComponentConfig
from autoware_testing.planning import PlannerAdapter
from autoware_testing.planning import PlannerConfig
from autoware_testing.planning import TopicSpec
import pytest
from std_msgs.msg import Float64
from std_msgs.msg import Float64MultiArray

PACKAGE = "autoware_testing"
PLUGIN = "autoware::testing::planning::test::Doubler"


def make_config(use_intra_process_comms: bool, rate_hz: float = 10.0) -> PlannerConfig:
    return PlannerConfig(
        components=[
            ComponentConfig(
                package=PACKAGE,
                plugin=PLUGIN,
                name="doubler",
                executor="doubler",
                parameters={"rate_hz": rate_hz},
                remappings={
                    "~/input/value": "/test/value",
                    "~/input/polled": "/test/polled",
                    "~/output/echo": "/test/echo",
                    "~/output/timer": "/test/timer",
                },
                use_intra_process_comms=use_intra_process_comms,
            )
        ],
        execution_order=["doubler"],
        extra_inputs={
            "value": TopicSpec("/test/value", Float64),
            "polled": TopicSpec("/test/polled", Float64),
        },
        extra_outputs={
            "echo": TopicSpec("/test/echo", Float64),
            "timer": TopicSpec("/test/timer", Float64MultiArray),
        },
    )


@pytest.mark.parametrize("use_intra_process_comms", [True, False])
def test_callback_subscription_answers_within_the_tick(use_intra_process_comms):
    with PlannerAdapter(make_config(use_intra_process_comms)) as planner:
        for i in range(5):
            output = planner.tick(planner.make_input(0.05 * i, value=Float64(data=float(i))))
            assert output.updated("echo"), f"no echo at tick {i}"
            assert output.extra["echo"].data == 2.0 * i


def test_timer_runs_on_the_published_sim_time():
    # 20 Hz simulation, 10 Hz planner: a fresh output every other tick, stamped with sim time.
    with PlannerAdapter(make_config(use_intra_process_comms=False)) as planner:
        updates = []
        for i in range(1, 21):
            t = 100.0 + 0.05 * i
            output = planner.tick(planner.make_input(t, polled=Float64(data=float(i))))
            if output.updated("timer"):
                stamp, doubled = output.extra["timer"].data
                assert stamp == pytest.approx(t)
                # The polled input of this very tick was taken by the timer of this tick.
                assert doubled == 2.0 * i
                updates.append(i)
        # The first tick jumps the clock from 0 to 100 s: the overdue timer fires at once.
        assert updates == [1, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20], updates


def chained_config(downstream_intra_process: bool) -> PlannerConfig:
    """Feed upstream's callback output into downstream's polled input, planner to planner."""
    remap = {"~/input/value": "/test/value", "~/output/echo": "/test/chain"}
    return PlannerConfig(
        components=[
            ComponentConfig(PACKAGE, PLUGIN, "upstream", "upstream", remappings=remap),
            ComponentConfig(
                PACKAGE,
                PLUGIN,
                "downstream",
                "downstream",
                remappings={"~/input/polled": "/test/chain", "~/output/timer": "/test/timer"},
                use_intra_process_comms=downstream_intra_process,
            ),
        ],
        execution_order=["upstream", "downstream"],
        extra_inputs={"value": TopicSpec("/test/value", Float64)},
        extra_outputs={"timer": TopicSpec("/test/timer", Float64MultiArray)},
    )


@pytest.mark.parametrize("downstream_intra_process", [True, False])
def test_planner_to_polled_planner(downstream_intra_process):
    # Between two planners, an intra-process publisher sends over the RMW only to readers that are
    # not intra-process. take() reads only the RMW, so a polled reader in a node with
    # intra-process comms never sees a planner of the same process. The test's own publishers
    # are generic (RMW) ones and reach it either way. Hence: a planner that reads its inputs with
    # InterProcessPollingSubscriber is loaded with use_intra_process_comms=False.
    with PlannerAdapter(chained_config(downstream_intra_process)) as planner:
        seen = []
        for i in range(1, 11):
            output = planner.tick(planner.make_input(0.05 * i, value=Float64(data=float(i))))
            if output.updated("timer"):
                seen.append(output.extra["timer"].data[1])
        assert seen
        if downstream_intra_process:
            assert all(math.isnan(v) for v in seen), seen
        else:
            # upstream doubles i, downstream doubles that, in the same tick.
            assert seen[-1] == 4.0 * 10, seen


def test_no_tick_no_work():
    # Nothing spins between ticks: a sim-time timer does not fire without a tick.
    with PlannerAdapter(make_config(use_intra_process_comms=False)) as planner:
        planner.tick(planner.make_input(1.0))
        output = planner.tick(planner.make_input(1.0))
        assert not output.updated("timer")
        output = planner.tick(planner.make_input(1.1))
        assert output.updated("timer")
