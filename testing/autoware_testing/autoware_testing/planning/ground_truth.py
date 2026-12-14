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

"""Simulation ground truth as the Autoware messages a planner reads, and plans back.

Pure functions over plain numbers, so they are tested without a simulator:

- the ego's state -> nav_msgs/Odometry, geometry_msgs/AccelWithCovarianceStamped
- other road users -> autoware_perception_msgs/PredictedObjects (constant velocity)
- a lanelet sequence -> autoware_planning_msgs/LaneletRoute
- autoware_planning_msgs/Trajectory -> timed poses (what a trajectory follower tracks)

Frames: ``map`` is Autoware's map frame; the ego's pose is that of ``base_link`` (the rear
axle). Callers bring their simulator's frames to these (carla_scenario.py does for CARLA).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable
from typing import Optional
from typing import Sequence
import uuid

from autoware_perception_msgs.msg import ObjectClassification
from autoware_perception_msgs.msg import PredictedObject
from autoware_perception_msgs.msg import PredictedObjectKinematics
from autoware_perception_msgs.msg import PredictedObjects
from autoware_perception_msgs.msg import PredictedPath
from autoware_perception_msgs.msg import Shape
from autoware_planning_msgs.msg import LaneletPrimitive
from autoware_planning_msgs.msg import LaneletRoute
from autoware_planning_msgs.msg import LaneletSegment
from builtin_interfaces.msg import Duration
from builtin_interfaces.msg import Time
from geometry_msgs.msg import AccelWithCovarianceStamped
from geometry_msgs.msg import Point
from geometry_msgs.msg import Pose
from geometry_msgs.msg import Quaternion
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
from unique_identifier_msgs.msg import UUID

MAP_FRAME = "map"
BASE_LINK = "base_link"

#: uuid5 namespace of the objects a test makes from simulator actors.
_OBJECT_NAMESPACE = uuid.UUID("6f0b8f4e-4c55-4d0e-9a53-6b1d3e0c9a11")


def quaternion_from_yaw(yaw: float) -> Quaternion:
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def yaw_from_quaternion(q: Quaternion) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def make_pose(x: float, y: float, z: float, quat_xyzw: Sequence[float]) -> Pose:
    qx, qy, qz, qw = (float(v) for v in quat_xyzw)
    return Pose(
        position=Point(x=float(x), y=float(y), z=float(z)),
        orientation=Quaternion(x=qx, y=qy, z=qz, w=qw),
    )


def ego_odometry(
    stamp: Time,
    pose: Pose,
    linear_velocity: Sequence[float],
    angular_velocity: Sequence[float],
) -> Odometry:
    """Build the ego's odometry as localization publishes it: pose in ``map``, twist in ``base_link``."""
    msg = Odometry(header=Header(stamp=stamp, frame_id=MAP_FRAME), child_frame_id=BASE_LINK)
    msg.pose.pose = pose
    msg.twist.twist.linear = Vector3(
        x=float(linear_velocity[0]), y=float(linear_velocity[1]), z=float(linear_velocity[2])
    )
    msg.twist.twist.angular = Vector3(
        x=float(angular_velocity[0]), y=float(angular_velocity[1]), z=float(angular_velocity[2])
    )
    return msg


def ego_acceleration(
    stamp: Time, linear_acceleration: Sequence[float]
) -> AccelWithCovarianceStamped:
    """Build the ego's acceleration in ``base_link``, as ``autoware_twist2accel`` publishes it."""
    msg = AccelWithCovarianceStamped(header=Header(stamp=stamp, frame_id=BASE_LINK))
    msg.accel.accel.linear = Vector3(
        x=float(linear_acceleration[0]),
        y=float(linear_acceleration[1]),
        z=float(linear_acceleration[2]),
    )
    return msg


@dataclass
class ActorState:
    """One road user other than the ego, in ``map``."""

    actor_id: str
    type_id: str
    #: Centre of its bounding box.
    x: float
    y: float
    z: float
    yaw: float
    #: Full size of the box (not half): length, width, height.
    length: float
    width: float
    height: float
    #: Velocity in ``map``.
    vx: float
    vy: float
    vz: float = 0.0


def object_uuid(actor_id: str) -> UUID:
    """Return a UUID stable for an actor id across ticks and runs (never the raw id)."""
    return UUID(uuid=list(uuid.uuid5(_OBJECT_NAMESPACE, str(actor_id)).bytes))


def classify(type_id: str) -> int:
    label = ObjectClassification
    if type_id.startswith("walker."):
        return label.PEDESTRIAN
    if type_id.startswith("vehicle."):
        name = type_id.lower()
        if any(k in name for k in ("bh.crossbike", "diamondback", "gazelle")):
            return label.BICYCLE
        if any(k in name for k in ("harley", "kawasaki", "yamaha", "vespa")):
            return label.MOTORCYCLE
        if any(k in name for k in ("bus",)):
            return label.BUS
        if any(k in name for k in ("truck", "firetruck", "carlacola", "ambulance", "sprinter")):
            return label.TRUCK
        return label.CAR
    return label.UNKNOWN


def predicted_objects(
    stamp: Time,
    actors: Iterable[ActorState],
    horizon_s: float = 8.0,
    time_step_s: float = 0.5,
) -> PredictedObjects:
    """Ground-truth objects with one constant-velocity path each, all with probability 1."""
    msg = PredictedObjects(header=Header(stamp=stamp, frame_id=MAP_FRAME))
    steps = max(1, int(round(horizon_s / time_step_s)))
    for actor in actors:
        obj = PredictedObject(
            object_id=object_uuid(actor.actor_id),
            existence_probability=1.0,
            classification=[ObjectClassification(label=classify(actor.type_id), probability=1.0)],
            shape=Shape(
                type=Shape.BOUNDING_BOX,
                dimensions=Vector3(x=actor.length, y=actor.width, z=actor.height),
            ),
        )
        kin = PredictedObjectKinematics()
        kin.initial_pose_with_covariance.pose = make_pose(
            actor.x, actor.y, actor.z, _quat_xyzw(actor.yaw)
        )
        # Twist in the object's own frame, as Autoware's trackers publish it.
        c, s = math.cos(actor.yaw), math.sin(actor.yaw)
        kin.initial_twist_with_covariance.twist.linear = Vector3(
            x=c * actor.vx + s * actor.vy, y=-s * actor.vx + c * actor.vy, z=actor.vz
        )
        path = PredictedPath(time_step=_duration(time_step_s), confidence=1.0)
        for i in range(steps + 1):
            t = i * time_step_s
            path.path.append(
                make_pose(
                    actor.x + actor.vx * t, actor.y + actor.vy * t, actor.z, _quat_xyzw(actor.yaw)
                )
            )
        kin.predicted_paths = [path]
        obj.kinematics = kin
        msg.objects.append(obj)
    return msg


def lanelet_route(
    stamp: Time,
    start_pose: Pose,
    goal_pose: Pose,
    preferred_ids: Sequence[int],
    neighbors: Optional[Sequence[Sequence[int]]] = None,
    uuid_seed: str = "route",
) -> LaneletRoute:
    """Build a LaneletRoute over ``preferred_ids``, as the mission planner publishes it.

    ``neighbors[i]`` lists the lanelets the ego may change into beside ``preferred_ids[i]``
    (the preferred one is always among a segment's primitives).
    """
    route = LaneletRoute(
        header=Header(stamp=stamp, frame_id=MAP_FRAME),
        start_pose=start_pose,
        goal_pose=goal_pose,
        uuid=UUID(uuid=list(uuid.uuid5(_OBJECT_NAMESPACE, uuid_seed).bytes)),
        allow_modification=False,
    )
    for i, preferred in enumerate(preferred_ids):
        ids = [int(preferred), *[int(n) for n in (neighbors[i] if neighbors else ())]]
        route.segments.append(
            LaneletSegment(
                preferred_primitive=LaneletPrimitive(id=int(preferred), primitive_type="lane"),
                primitives=[
                    LaneletPrimitive(id=i_, primitive_type="lane") for i_ in dict.fromkeys(ids)
                ],
            )
        )
    return route


@dataclass
class TimedPose:
    """A pose to be at a time, in ``map`` (what a trajectory follower tracks)."""

    t: float
    x: float
    y: float
    z: float
    yaw: float


def trajectory_to_timed_poses(
    trajectory,
    start_time: float,
    min_speed_mps: float = 0.01,
    dwell_s: float = 2.0,
    time_step_s: float = 0.1,
    ego_xy: Optional[Sequence[float]] = None,
) -> list[TimedPose]:
    """Convert an Autoware Trajectory to poses at the times its speeds reach them.

    ``time_from_start`` is used when it increases; otherwise (path_to_trajectory and most
    planners leave it zero) each segment takes its length over its mean speed. At the first
    point whose speed is (near) zero the plan stops: the trajectory ends there and the last pose
    is held for ``dwell_s``, so a follower that reads speeds from positions and times sees a stop
    rather than the geometry past it.
    """
    points = list(trajectory.points)
    if ego_xy is not None and len(points) > 1:
        # Track from the point nearest the ego, as Autoware's controllers do: a planner's
        # trajectory starts behind the ego (backward_path_length).
        nearest = min(
            range(len(points)),
            key=lambda i: math.dist(
                (points[i].pose.position.x, points[i].pose.position.y), tuple(ego_xy[:2])
            ),
        )
        points = points[nearest:]
    if not points:
        return []
    use_tfs = all(
        _seconds(b.time_from_start) > _seconds(a.time_from_start)
        for a, b in zip(points, points[1:])
    )
    out = [_timed(points[0], start_time)]
    stopped = abs(points[0].longitudinal_velocity_mps) < min_speed_mps
    for prev, point in zip(points, points[1:]):
        if stopped:
            break
        if use_tfs:
            t = start_time + _seconds(point.time_from_start)
        else:
            v = 0.5 * (abs(prev.longitudinal_velocity_mps) + abs(point.longitudinal_velocity_mps))
            ds = math.dist(
                (prev.pose.position.x, prev.pose.position.y),
                (point.pose.position.x, point.pose.position.y),
            )
            if v < min_speed_mps:
                stopped = True
                break
            t = out[-1].t + ds / v
        out.append(_timed(point, t))
        stopped = abs(point.longitudinal_velocity_mps) < min_speed_mps
    out = _resample(out, time_step_s)
    if stopped:
        last = out[-1]
        n = max(1, int(round(dwell_s / time_step_s)))
        out += [
            TimedPose(last.t + (i + 1) * time_step_s, last.x, last.y, last.z, last.yaw)
            for i in range(n)
        ]
    return out


def _resample(poses: list[TimedPose], dt: float) -> list[TimedPose]:
    if len(poses) < 2:
        return poses
    out = [poses[0]]
    j = 0
    t = poses[0].t + dt
    while t <= poses[-1].t:
        while poses[j + 1].t < t:
            j += 1
        a, b = poses[j], poses[j + 1]
        r = (t - a.t) / (b.t - a.t) if b.t > a.t else 0.0
        yaw = a.yaw + r * math.remainder(b.yaw - a.yaw, 2.0 * math.pi)
        out.append(
            TimedPose(t, a.x + r * (b.x - a.x), a.y + r * (b.y - a.y), a.z + r * (b.z - a.z), yaw)
        )
        t += dt
    if poses[-1].t - out[-1].t > 1e-6:
        out.append(poses[-1])
    return out


def _timed(point, t: float) -> TimedPose:
    p = point.pose.position
    return TimedPose(t, p.x, p.y, p.z, yaw_from_quaternion(point.pose.orientation))


def _quat_xyzw(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def _duration(seconds: float) -> Duration:
    sec = int(seconds // 1)
    return Duration(sec=sec, nanosec=int(round((seconds - sec) * 1e9)))


def _seconds(d) -> float:
    return d.sec + d.nanosec * 1e-9
