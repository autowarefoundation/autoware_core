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

"""Planning scenario tests: Autoware planners ticked in-process from a scenario test.

The one operation is ``output = planner.tick(inputs)``; see design/autoware_testing-design.md.
"""

from .adapter import ComponentConfig
from .adapter import PlannerAdapter
from .adapter import PlannerConfig
from .adapter import PlannerNotReadyError
from .interfaces import INPUT_TYPES
from .interfaces import OUTPUT_TYPES
from .interfaces import PlanningInput
from .interfaces import PlanningOutput
from .interfaces import TopicSpec
from .launch_slice import LaunchSlice
from .launch_slice import SliceReport

__all__ = [
    "ComponentConfig",
    "INPUT_TYPES",
    "LaunchSlice",
    "OUTPUT_TYPES",
    "PlannerAdapter",
    "PlannerConfig",
    "PlannerNotReadyError",
    "PlanningInput",
    "PlanningOutput",
    "SliceReport",
    "TopicSpec",
]
