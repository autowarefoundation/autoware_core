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
"""The ground truth -> Autoware message conversions (no ROS graph needed)."""

import math

from autoware_perception_msgs.msg import ObjectClassification
from autoware_planning_msgs.msg import Trajectory
from autoware_planning_msgs.msg import TrajectoryPoint
from autoware_testing.planning import ground_truth as gt
from builtin_interfaces.msg import Time
import pytest

STAMP = Time(sec=12, nanosec=500_000_000)


def _trajectory(xs, vs):
    traj = Trajectory()
    for x, v in zip(xs, vs):
        p = TrajectoryPoint(longitudinal_velocity_mps=float(v))
        p.pose = gt.make_pose(float(x), 0.0, 0.0, (0.0, 0.0, 0.0, 1.0))
        traj.points.append(p)
    return traj


@pytest.mark.parametrize("yaw", [0.0, 0.7, -2.5, math.pi - 1e-6])
def test_yaw_round_trip(yaw):
    assert gt.yaw_from_quaternion(gt.quaternion_from_yaw(yaw)) == pytest.approx(yaw)


def test_object_uuid_is_stable_and_distinct():
    assert list(gt.object_uuid("42").uuid) == list(gt.object_uuid("42").uuid)
    assert list(gt.object_uuid("42").uuid) != list(gt.object_uuid("43").uuid)


@pytest.mark.parametrize(
    "type_id,label",
    [
        ("walker.pedestrian.0001", ObjectClassification.PEDESTRIAN),
        ("vehicle.lincoln.mkz", ObjectClassification.CAR),
        ("vehicle.carlamotors.firetruck", ObjectClassification.TRUCK),
        ("vehicle.mitsubishi.fusorosa_bus", ObjectClassification.BUS),
        ("vehicle.yamaha.yzf", ObjectClassification.MOTORCYCLE),
        ("vehicle.gazelle.omafiets", ObjectClassification.BICYCLE),
        ("static.prop.cone", ObjectClassification.UNKNOWN),
    ],
)
def test_classify(type_id, label):
    assert gt.classify(type_id) == label


def test_predicted_objects_constant_velocity():
    actor = gt.ActorState(
        "7",
        "vehicle.lincoln.mkz",
        x=10.0,
        y=5.0,
        z=0.5,
        yaw=math.pi / 2,
        length=4.8,
        width=2.0,
        height=1.5,
        vx=0.0,
        vy=3.0,
    )
    msg = gt.predicted_objects(STAMP, [actor], horizon_s=2.0, time_step_s=0.5)
    assert msg.header.frame_id == "map" and msg.header.stamp == STAMP
    (obj,) = msg.objects
    assert obj.existence_probability == 1.0
    assert (obj.shape.dimensions.x, obj.shape.dimensions.y) == (4.8, 2.0)
    # Heading north at 3 m/s: forward in the object frame.
    twist = obj.kinematics.initial_twist_with_covariance.twist.linear
    assert (twist.x, twist.y) == pytest.approx((3.0, 0.0), abs=1e-9)
    (path,) = obj.kinematics.predicted_paths
    assert len(path.path) == 5
    assert path.path[-1].position.y == pytest.approx(5.0 + 3.0 * 2.0)
    assert path.path[-1].position.x == pytest.approx(10.0)


def test_lanelet_route_segments():
    pose = gt.make_pose(0, 0, 0, (0, 0, 0, 1))
    route = gt.lanelet_route(STAMP, pose, pose, [1, 2, 3], neighbors=[[11], [], [1, 3]])
    assert [s.preferred_primitive.id for s in route.segments] == [1, 2, 3]
    assert [[p.id for p in s.primitives] for s in route.segments] == [[1, 11], [2], [3, 1]]
    assert list(route.uuid.uuid) == list(gt.lanelet_route(STAMP, pose, pose, [1]).uuid.uuid)


def test_trajectory_to_timed_poses_constant_speed():
    poses = gt.trajectory_to_timed_poses(
        _trajectory(range(11), [2.0] * 11), start_time=3.0, dwell_s=0.0
    )
    assert poses[0].t == pytest.approx(3.0)
    assert poses[-1].t == pytest.approx(3.0 + 10 / 2.0)
    assert all(b.t - a.t == pytest.approx(0.1) for a, b in zip(poses, poses[1:]))
    assert poses[10].x == pytest.approx(2.0)


def test_trajectory_to_timed_poses_stops_and_dwells():
    # Moving at 1 m/s, stop at x=4: nothing past the stop, then hold it.
    poses = gt.trajectory_to_timed_poses(
        _trajectory(range(8), [1, 1, 1, 1, 0, 1, 1, 1]), start_time=0.0, dwell_s=1.0
    )
    assert max(p.x for p in poses) == pytest.approx(4.0)
    stop_time = next(p.t for p in poses if p.x == pytest.approx(4.0))
    held = [p for p in poses if p.t > stop_time]
    assert len(held) == 10 and all(p.x == pytest.approx(4.0) for p in held)


def test_trajectory_to_timed_poses_starts_at_the_ego():
    # The trajectory starts 5 m behind the ego (backward_path_length).
    poses = gt.trajectory_to_timed_poses(
        _trajectory(range(-5, 6), [1.0] * 11), start_time=0.0, dwell_s=0.0, ego_xy=(0.2, 0.0)
    )
    assert poses[0].x == pytest.approx(0.0)
    assert poses[-1].t == pytest.approx(5.0)
