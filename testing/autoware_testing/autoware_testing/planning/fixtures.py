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
"""pytest fixtures for planning tests.

Use them from a test module or ``conftest.py``::

    pytest_plugins = ["autoware_testing.planning.fixtures"]

``planner_adapter`` drives planners tick by tick from the test itself (no scenario, no
simulator); ``planning_scenario`` runs a whole closed-loop scenario in the scenario
environment and returns its :class:`~autoware_testing.planning.scenario_test.ScenarioRun`.
"""

from __future__ import annotations

from pathlib import Path
from typing import Callable
from typing import Iterator
from typing import Optional
from typing import Sequence

import pytest

from .adapter import PlannerAdapter
from .adapter import PlannerConfig
from .scenario_test import ScenarioEnvironmentMissing
from .scenario_test import ScenarioRun
from .scenario_test import find_scenario_python
from .scenario_test import run_planning_scenario


@pytest.fixture
def planner_adapter() -> Iterator[Callable[[PlannerConfig], PlannerAdapter]]:
    """Start planners from a :class:`PlannerConfig`; every one started is closed after the test.

    Only one adapter runs at a time (they share the process's default rclcpp context).
    """
    started: list[PlannerAdapter] = []

    def start(config: PlannerConfig) -> PlannerAdapter:
        adapter = PlannerAdapter(config)
        adapter.start()
        started.append(adapter)
        return adapter

    yield start
    for adapter in reversed(started):
        adapter.close()


@pytest.fixture
def planning_scenario(tmp_path: Path, request: pytest.FixtureRequest) -> Callable[..., ScenarioRun]:
    """Run a scenario with a planner pipeline as the ego's driver.

    ``planning_scenario(policy, overrides, pythonpath=(), timeout_s=600)``; the test is
    skipped when the scenario environment is not installed.
    """
    try:
        python = find_scenario_python()
    except ScenarioEnvironmentMissing as missing:
        pytest.skip(str(missing))

    def run(
        policy: str,
        overrides: Sequence[str],
        pythonpath: Sequence[str] = (),
        timeout_s: float = 600.0,
        name: Optional[str] = None,
    ) -> ScenarioRun:
        test_name = name or request.node.name
        return run_planning_scenario(
            test_name,
            policy,
            overrides,
            tmp_path / test_name,
            pythonpath=pythonpath,
            timeout_s=timeout_s,
            python=python,
        )

    return run
