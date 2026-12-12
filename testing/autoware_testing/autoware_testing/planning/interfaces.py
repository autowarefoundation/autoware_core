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

"""PlanningInput and PlanningOutput: the existing Autoware messages of one tick, as they are."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
from dataclasses import fields
from typing import Any
from typing import Optional

from builtin_interfaces.msg import Time

#: The ROS 2 type of each PlanningInput field.
INPUT_TYPES: dict[str, str] = {
    "odometry": "nav_msgs/msg/Odometry",
    "acceleration": "geometry_msgs/msg/AccelWithCovarianceStamped",
    "predicted_objects": "autoware_perception_msgs/msg/PredictedObjects",
    "traffic_signals": "autoware_perception_msgs/msg/TrafficLightGroupArray",
    "vector_map": "autoware_map_msgs/msg/LaneletMapBin",
    "route": "autoware_planning_msgs/msg/LaneletRoute",
    "path": "autoware_planning_msgs/msg/Path",
    "path_with_lane_id": "autoware_internal_planning_msgs/msg/PathWithLaneId",
    "trajectory": "autoware_planning_msgs/msg/Trajectory",
    "candidate_trajectories": "autoware_internal_planning_msgs/msg/CandidateTrajectories",
    "velocity_limit": "autoware_internal_planning_msgs/msg/VelocityLimit",
}

#: The ROS 2 type of each PlanningOutput field.
OUTPUT_TYPES: dict[str, str] = {
    "path": "autoware_planning_msgs/msg/Path",
    "path_with_lane_id": "autoware_internal_planning_msgs/msg/PathWithLaneId",
    "trajectory": "autoware_planning_msgs/msg/Trajectory",
    "candidate_trajectories": "autoware_internal_planning_msgs/msg/CandidateTrajectories",
    "scored_candidate_trajectories": (
        "autoware_internal_planning_msgs/msg/ScoredCandidateTrajectories"
    ),
    "planning_factors": "autoware_internal_planning_msgs/msg/PlanningFactorArray",
    "diagnostics": "diagnostic_msgs/msg/DiagnosticArray",
}

#: Inputs a planner subscribes with transient-local durability (Autoware's map and route).
TRANSIENT_LOCAL_INPUTS = frozenset({"vector_map", "route", "velocity_limit"})


def ros_type_name(msg_class: type) -> str:
    """``nav_msgs.msg._odometry.Odometry`` -> ``nav_msgs/msg/Odometry``."""
    package = msg_class.__module__.split(".")[0]
    return f"{package}/msg/{msg_class.__name__}"


@dataclass
class TopicSpec:
    """A topic the test publishes or reads, with the QoS of the planner's end of it."""

    topic: str
    msg_type: Any  # a ROS 2 message class
    depth: int = 1
    reliable: bool = True
    transient_local: bool = False

    @property
    def type_name(self) -> str:
        return ros_type_name(self.msg_type)


@dataclass
class PlanningInput:
    """What the planners are given at one tick.

    ``None`` publishes nothing this tick; an empty message (no objects, an empty trajectory) is
    published as given. Static inputs (map, route) are set on the tick they first appear or
    change, and left ``None`` otherwise: a planner keeps the last one, as it does in Autoware.
    """

    stamp: Time
    odometry: Optional[Any] = None
    acceleration: Optional[Any] = None
    predicted_objects: Optional[Any] = None
    traffic_signals: Optional[Any] = None
    vector_map: Optional[Any] = None
    route: Optional[Any] = None
    path: Optional[Any] = None
    path_with_lane_id: Optional[Any] = None
    trajectory: Optional[Any] = None
    candidate_trajectories: Optional[Any] = None
    velocity_limit: Optional[Any] = None
    #: Messages for the planner-specific topics of PlannerConfig.extra_inputs, by name.
    extra: dict[str, Any] = field(default_factory=dict)

    def messages(self) -> dict[str, Any]:
        """Return the named messages to publish this tick (standard fields, then extras)."""
        out = {
            f.name: getattr(self, f.name)
            for f in fields(self)
            if f.name in INPUT_TYPES and getattr(self, f.name) is not None
        }
        out.update(self.extra)
        return out


@dataclass
class PlanningOutput:
    """What the planners published, as the messages they published.

    Each field holds the newest message received on its topic so far, from this tick or an
    earlier one: a planner slower than the simulation does not publish every tick, and its last
    output is what a controller would track. ``updated`` names the fields received this tick, and
    ``received_at`` the sim time each was last received at.
    """

    stamp: Time
    path: Optional[Any] = None
    path_with_lane_id: Optional[Any] = None
    trajectory: Optional[Any] = None
    candidate_trajectories: Optional[Any] = None
    scored_candidate_trajectories: Optional[Any] = None
    planning_factors: Optional[Any] = None
    diagnostics: Optional[Any] = None
    extra: dict[str, Any] = field(default_factory=dict)
    updated_fields: frozenset[str] = frozenset()
    received_at: dict[str, float] = field(default_factory=dict)

    def updated(self, name: str) -> bool:
        """Whether ``name`` (a field or an extra output) was received during this tick."""
        return name in self.updated_fields

    def get(self, name: str) -> Optional[Any]:
        return self.extra.get(name) if name in self.extra else getattr(self, name, None)

    def age(self, name: str) -> Optional[float]:
        """Sim seconds since ``name`` was last received, or None if it never was."""
        if name not in self.received_at:
            return None
        return to_seconds(self.stamp) - self.received_at[name]


def to_seconds(stamp: Time) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def to_time(seconds: float) -> Time:
    sec = int(seconds // 1)
    nanosec = int(round((seconds - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec, nanosec = sec + 1, nanosec - 1_000_000_000
    return Time(sec=sec, nanosec=nanosec)
