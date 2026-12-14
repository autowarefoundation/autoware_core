# Planning scenario testing

`autoware_testing.planning` runs Autoware planners, as the stock composable nodes they are,
inside a scenario test's Python process, and steps them one tick at a time against a
simulated world. A closed-loop scenario test then drives the ego with the planners' own
trajectory and judges the run with the scenario framework's evaluators.

## Purpose / Use cases

- Closed-loop scenario tests for a planner (or a chain of planners) in the planner's own
  package, registered with one CMake call and run by `colcon test`.
- Open-loop tick-by-tick tests from pytest: build the inputs, `tick()`, check the outputs.
- Deterministic runs: no background thread spins a planner, time is simulated, and a tick
  returns only after every planner has handled the inputs of that tick.

## Design

```text
 scenario process (the pipx scenario environment, ROS Python + --system-site-packages)
 ┌──────────────────────────────────────────────────────────────────────────────────────┐
 │ autoware_carla_scenario runner (Hydra config, mini-carla / CARLA, evaluators)        │
 │   └─ carla_driver ego, transport=direct                                              │
 │        └─ driver.policy = <pkg>/test/planning_scenario/<pipeline>.py:driver          │
 │             PlanningScenarioDriver (autoware_testing.planning.carla_scenario)        │
 │               ground truth ─► PlanningInput ─► PlannerAdapter.tick() ─► PlanningOutput│
 │                                                  │                     │             │
 │               timed poses (rig frame) ◄──────────┼─────── trajectory ◄─┘             │
 │                                                  ▼                                   │
 │   _planning_native (pybind11)                                                        │
 │     rclcpp default Context ─ ComponentManager (factories only, no services)          │
 │     SingleThreadedExecutor per planner group ─ spin_all() only when tick() asks      │
 │     IoNode: GenericPublisher / GenericSubscription (CDR bytes from rclpy.serialization)│
 └──────────────────────────────────────────────────────────────────────────────────────┘
```

Everything is stock ROS 2: `rclcpp_components::ComponentManager` builds the nodes from their
`rclcpp_components` registrations (`get_component_resources` + `create_component_factory`,
the same calls its `LoadNode` service makes) and `rclcpp::executors::SingleThreadedExecutor`
runs them. There is no custom container, executor, scheduler, service or message.

### One tick

`PlannerAdapter.tick(inputs)`:

1. publishes `/clock` (`rosgraph_msgs/Clock`) with `inputs.stamp`; every planner runs with
   `use_sim_time:=true`, and the components are built with `use_clock_thread(false)`, so
   their timers see the new time on the next spin;
2. publishes every non-`None` input, then waits until every reliable subscriber acknowledged
   it (`wait_for_all_acked`): when `spin_all` runs, the inputs are in the planners' queues;
3. `spin_all` on each executor in `execution_order` (a planner group per executor, so a
   downstream planner sees what its upstream published in the same tick);
4. spins the I/O executor and returns the latest message of every output, with which of
   them were updated in this tick (`PlanningOutput.updated()`, `age()`).

Nothing runs between ticks: `test_no_tick_no_work` checks that a planner whose timer is due
publishes nothing until the next `tick()`.

### Messages between Python and C++

Inputs and outputs cross the boundary as CDR bytes: `rclpy.serialization.serialize_message`
on the Python side and `rclcpp::GenericPublisher` / `GenericSubscription` on the C++ side. A
new message type needs no binding.

### Ground truth

`autoware_testing.planning.ground_truth` turns simulator state into what Autoware's
upstream stack would publish:

| Input                | Type                                              | From                                                         |
| -------------------- | ------------------------------------------------- | ------------------------------------------------------------ |
| `/clock`             | `rosgraph_msgs/Clock`                             | the tick's sim time                                          |
| `odometry`           | `nav_msgs/Odometry` (`map`→`base_link`)           | the ego pose (rear axle), velocity in `base_link`            |
| `acceleration`       | `geometry_msgs/AccelWithCovarianceStamped`        | the ego's acceleration                                       |
| `predicted_objects`  | `autoware_perception_msgs/PredictedObjects`       | every other actor; constant-velocity path, uuid5 of actor id |
| `vector_map`         | `autoware_map_msgs/LaneletMapBin`                 | Autoware's own `map_loader` component, from the scenario map |
| `map_projector_info` | `autoware_map_msgs/MapProjectorInfo`              | `LOCAL` (map = Lanelet2 `local_x`/`local_y`)                 |
| `route`              | `autoware_planning_msgs/LaneletRoute`             | the scenario's route, map-matched onto the Lanelet2 map      |
| `traffic_signals`    | `autoware_perception_msgs/TrafficLightGroupArray` | empty (not yet mapped, see limits)                           |

The map frame is the Lanelet2 map's local frame. The scenario framework's own local frame is
the OpenDRIVE frame; `map = local + (MapManager.mgrs_offset, MapManager.z_offset)`.

### Where the map comes from

`ScenarioDriverConfig.map_source` picks the Lanelet2 map the planners load and routes are
matched on:

- `"scenario"` (default): the file the scenario's `MapManager` loaded, in its own frame
  (the offset above).
- `"map_set"`: the map set the scenario framework writes under `driver.map_dir` at scenario
  start (`ctx.map`): the world's OpenDRIVE converted to Lanelet2 by roadgen, or
  `driver.lanelet2_path` copied. roadgen writes it in the OpenDRIVE frame, so the offset is 0. The planners start on the first tick, when the set is known. This is the source for a
  map that is only an OpenDRIVE file; the scenario framework then places the scenario on the
  same roadgen conversion (its `MapManager` with no `map.lanelet2_path`), so the planners,
  the route and the conditions all read one map.

```bash
python3 -m autoware_testing.planning.scenario_test --name stop_sign_on_opendrive \
  --output-dir <out> --pythonpath <dir of core_planning_slices.py> \
  --policy core_planning_slices:behavior_on_map_set \
  scenario=... map=... map.lanelet2_path=null driver.map_dir=<dir>
```

The scenario environment needs roadgen 0.47.2 or later for it (`autoware-carla-scenario[map]`).

### Following the plan

The planned `Trajectory` (from the point nearest the ego on, since a planner's trajectory
starts `backward_path_length` behind it) becomes poses at the times its speeds reach them,
resampled at 0.1 s; at the first stop point it ends and holds the pose. The scenario
framework's trajectory follower tracks it (`driver.control.longitudinal_controller:
time_indexed`).

## PoC findings

Each one has a test in `test/test_planning_native.py` or was found by the closed-loop run.

| #   | Finding                                                                                                                                                                                                        | Consequence                                                                                       |
| --- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------- |
| 1   | `ComponentManager`'s public `get_component_resources` + `create_component_factory` build components without its services.                                                                                      | The stock manager, no services, no container process.                                             |
| 2   | `tf2_ros::TransformListener` (behavior_velocity_planner) uses the global default context.                                                                                                                      | The binding initialises the default context; one adapter per process at a time.                   |
| 3   | A timer on sim time with `use_clock_thread(false)` fires on the next spin after `/clock` passes it; the first tick fires every overdue timer.                                                                  | A 10 Hz planner at a 20 Hz tick runs every other tick.                                            |
| 4   | An RMW (generic) publisher reaches a polled `take()` subscriber even when the planner has intra-process comms on.                                                                                              | Test inputs work for every planner.                                                               |
| 5   | Planner → planner over intra-process comms into a polled reader (`InterProcessPollingSubscriber`) delivers nothing.                                                                                            | Such planners load with `use_intra_process_comms=False` (`test_planner_to_polled_planner`).       |
| 6   | pipx's shims start Python with `-E` (ignoring `PYTHONPATH`), and ROS's setup scripts put the ROS site-packages ahead of a venv's.                                                                              | The runner starts `<venv>/bin/python -m ...` with the venv's site-packages first on `PYTHONPATH`. |
| 7   | simple-lanelet2 (the scenario framework's Lanelet2 wheel) and ROS's `liblanelet2_core.so` load side by side in one process.                                                                                    | The planners and the scenario's Lanelet2 queries share the process.                               |
| 8   | The driver contract carries timed poses only; the framework's default `pid` follower re-derives speeds and stalls on a 0.25 m/s engage profile. `time_indexed` follows the poses' timing.                      | `+planning_test=default` selects `time_indexed`; see "Proposed framework extension".              |
| 9   | On mini-carla, the MKZ in first gear does not pull away at the default `throttle_deadband` of 0.3.                                                                                                             | `+planning_test=default` uses 0.4.                                                                |
| 10  | A plugin built from a newer source tree than the binaries it loads into (stop_line 1.10.0 into a 1.9.0 behavior_velocity_planner) breaks loading of a later component in the same process (velocity_smoother). | Build a planner chain from one source tree (as AWF CI does).                                      |

## Per-planner I/O

| Planner (component)                                                | Inputs                                                                                                                                                                                     | Outputs                             | Trigger                     |
| ------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ----------------------------------- | --------------------------- |
| `autoware::map_loader::Lanelet2MapLoaderNode`                      | `/map/map_projector_info` (transient local)                                                                                                                                                | `/map/vector_map` (transient local) | callback                    |
| `autoware::path_generator::PathGenerator`                          | polled: `~/input/route`, `~/input/vector_map`, `~/input/odometry`                                                                                                                          | `~/output/path` (`PathWithLaneId`)  | 10 Hz timer (`planning_hz`) |
| `autoware::behavior_velocity_planner::BehaviorVelocityPlannerNode` | callback: `~/input/path_with_lane_id`; polled: accel, dynamic objects, no-ground pointcloud, odometry, traffic signals, occupancy grid, vector map, external velocity limit; TF (listener) | `~/output/path` (`Path`)            | callback on the path        |
| `autoware::planning_topic_converter::PathToTrajectory`             | `input_topic`                                                                                                                                                                              | `output_topic` (`Trajectory`)       | callback                    |
| `autoware::velocity_smoother::VelocitySmootherNode`                | callback: `~/input/trajectory`; `/localization/kinematic_state`, acceleration, external velocity limit, operation mode state                                                               | `/planning/trajectory`              | callback on the trajectory  |

## Inputs / Outputs / API

### Tick by tick (pytest)

```python
from autoware_testing.planning import ComponentConfig, PlannerAdapter, PlannerConfig

config = PlannerConfig(
    components=[ComponentConfig(package="autoware_path_generator",
                                plugin="autoware::path_generator::PathGenerator",
                                name="path_generator", executor="path_generator",
                                parameter_files=[...], remappings={...},
                                use_intra_process_comms=False)],
    execution_order=["path_generator"],
    inputs={"odometry": TopicSpec("/localization/kinematic_state", INPUT_TYPES["odometry"]), ...},
    outputs={"path_with_lane_id": TopicSpec(...)},
)
with PlannerAdapter(config) as planner:
    out = planner.tick(planner.make_input(0.05, odometry=..., route=..., vector_map=...))
    assert out.updated("path_with_lane_id")
```

`pytest_plugins = ["autoware_testing.planning.fixtures"]` adds the `planner_adapter` and
`planning_scenario` fixtures.

### Closed loop (CMake)

`package.xml`:

```xml
<test_depend>autoware_testing</test_depend>
<test_depend>pipx</test_depend>
```

`CMakeLists.txt`, in `if(BUILD_TESTING)`:

```cmake
add_planning_scenario_test(planning_scenario_stop_sign
  POLICY stop_line_pipeline:driver      # test/planning_scenario/stop_line_pipeline.py
  SCENARIO planning/stop_sign           # from autoware-eval-scenarios
  MAP town10hd_opt
  TIMEOUT 300
)
```

The pipeline module builds a `PlanningScenarioDriver` from a `PlannerConfig` factory, which
is given the scenario's Lanelet2 map path (see
`autoware_behavior_velocity_stop_line_module/test/planning_scenario/stop_line_pipeline.py`).
The test writes a JUnit result (`<name>.xunit.xml`) and, in
`build/<pkg>/planning_scenario/<name>/`, the scenario's result JSON, a per-tick planner
record (`planning.jsonl`: what updated, spin time per planner, the plan's speeds) and a
`summary.json`.

A sweep runs as a batch: pass `--multirun` with the overrides that pick its cases
(`python3 -m autoware_testing.planning.scenario_test ... -- --multirun
'scenario=planning/stop_sign_sweep*' map=town10hd_opt`). The batch writes to
`batch/` under the output directory, and the test reads its `batch_results.json`. It
passes when there is at least one case and every case passes. The JUnit result has one
`<testcase>` per case, `<name>[<the case's overrides>]`.

It is skipped when the scenario environment is not installed;
`AUTOWARE_PLANNING_SCENARIO_REQUIRED=1` makes that a failure (for CI).

### Slices of a launch file

A hand-written pipeline (above) tests one planner fast; it does not test the planners as
they are deployed. A slice cuts some nodes out of a real launch file and runs them with
the launch file's own parameters and remappings, so the launch file stays the one
description of the planners:

```python
from autoware_testing.planning.carla_scenario import slice_driver
from autoware_testing.planning.launch_slice import LaunchSlice

def behavior():
    return slice_driver(LaunchSlice(
        "autoware_core_planning", "autoware_core_planning.launch.xml",
        launch_arguments={"vehicle_param_file": VEHICLE_INFO, "is_simulation": "true"},
        global_parameter_files=[VEHICLE_INFO],          # as autoware_global_parameter_loader
        include=["path_generator", "behavior_velocity_planner",
                 "path_to_trajectory_converter", "velocity_smoother"],
        # motion_velocity_planner is cut out: the smoother reads the converted path instead
        rewire={"velocity_smoother": {"~/input/trajectory": ".../path_optimizer/trajectory"}},
    ))
```

1. **Read** (`read_launch`): the launch file is evaluated as `ros2 launch` would (arguments,
   groups, namespaces, includes, conditions), but nothing is started. A `<node>` becomes
   its component: `rclcpp_components_register_node` builds an executable that loads its
   component by its `NodeFactoryTemplate<plugin>` name, which is read from the executable
   (`resolve_plugin`). A `<node>` is a process with intra-process comms off, and is loaded
   that way. An argument whose default cannot be evaluated (the uninstalled mission
   planner's) is an error only for the nodes that use it.
2. **Cut**: `include` / `exclude` by node name; `rewire` prepends remappings (ROS applies the
   first matching rule) to bypass a cut-out node; `parameters` override per node.
3. **Discover** (`discover_endpoints`): the slice and its providers (Autoware's Lanelet2 map
   loader, from the scenario's map) are loaded once and the ROS graph gives what each node
   publishes and subscribes to.
4. **Plan** (`plan_slice`): a topic the slice reads and none of it publishes is an input.
   The ground truth feeds those of its types (odometry, acceleration, objects, route), a
   default feeds a few more (empty pointcloud, no traffic signals, the operation mode, the
   map projector info), and the rest are reported. The trajectory no node of the slice reads
   is the output. Nodes run upstream first; a cycle is broken in launch order, read one tick
   late.

The plan is logged at the start of every scenario:

```text
slice: /map/lanelet2_map_loader -> .../path_generator -> .../behavior_velocity_planner
       -> .../path_to_trajectory_converter -> /planning/scenario_planning/velocity_smoother
  output: /planning/trajectory
  input /localization/kinematic_state <- ground truth (odometry)
  input /planning/route <- ground truth (route)
  input /system/operation_mode/state <- default OperationModeState
  input /perception/occupancy_grid_map/map <- nothing (no ground truth for it)
  ...
```

`autoware_core_planning` registers two slices of its launch file against the stop-sign
scenario (`test/planning_scenario/core_planning_slices.py`): `lane_driving` (everything but
the mission planner) and `behavior` (motion_velocity_planner cut out). A launch file in
another repository (autoware_launch) is sliced the same way.

### The scenario environment

```bash
# pipx comes from rosdep (`<test_depend>pipx</test_depend>`)
pipx install --python "$(command -v python3)" --system-site-packages \
  "autoware-carla-scenario[map]==<pinned>" --pip-args "-c constraints.txt"
pipx inject autoware-carla-scenario autoware-eval-scenarios==<pinned>
```

`--system-site-packages` on the ROS Python keeps `rclpy`, the message packages and
`autoware_testing` importable. `AUTOWARE_PLANNING_SCENARIO_PYTHON` points at another
environment's Python.

## Timing (stop-sign scenario, mini-carla, 20 Hz ticks)

| Planner group             | First tick | Mean after | Max after |
| ------------------------- | ---------- | ---------- | --------- |
| map_loader                | 0.63 s     | 0.2 ms     | 1.9 ms    |
| path_generator            | 0.36 s     | 3.8 ms     | 15 ms     |
| behavior_velocity_planner | 0.63 s     | 0.6 ms     | 2.2 ms    |
| velocity_smoother         | 4 ms       | 1.5 ms     | 9 ms      |

13 s of simulated time in 27 s of wall time (261 ticks), the scenario framework's own
start-up included.

The `lane_driving` slice of `autoware_core_planning.launch.xml` (its own parameters,
JerkFiltered smoother): 10.6 s of simulated time in 22.6 s of wall time (211 ticks).

| Node                         | First tick | Mean after | Max after |
| ---------------------------- | ---------- | ---------- | --------- |
| lanelet2_map_loader          | 0.41 s     | 0.2 ms     | 1.0 ms    |
| path_generator               | 0.29 s     | 3.7 ms     | 11 ms     |
| behavior_velocity_planner    | 0.55 s     | 0.4 ms     | 1.2 ms    |
| path_to_trajectory_converter | 3 ms       | 0.2 ms     | 0.9 ms    |
| motion_velocity_planner      | 0.59 s     | 1.1 ms     | 4.8 ms    |
| velocity_smoother            | 5 ms       | 1.7 ms     | 6.3 ms    |

## Assumptions / Known limits

- One `PlannerAdapter` per process at a time (the default rclcpp context, finding 2).
- Traffic lights are sent empty: mapping CARLA's traffic lights onto Lanelet2 traffic-light
  regulatory elements is not done yet.
- No TF is published; a planner that looks up `map`→`base_link` through TF needs it added.
- Vehicle info is `autoware_test_utils`'s test vehicle, not the scenario's vehicle.
- The route's segments carry the preferred lanelet only (no lane-change neighbours).
- A slice's inputs without a ground truth or default (occupancy grid, external velocity
  limits, TF) are reported and left unfed; a planner that waits for one of them will not
  plan.
- roadgen 0.47.2 or later is needed; autoware-carla-scenario's `map` extra requires it.
  Older versions fail in two ways:
  - Before 0.47.1, an OpenDRIVE stop sign with no stop line object becomes a
    `traffic_sign` element without a `ref_line`, and Autoware's stop_line module does
    not stop for it. (CARLA writes such a sign as a type 206 signal at the start of the
    connecting road.)
  - Before 0.47.2, a straight lanelet's bounds are written as only their two ends. The
    path generator then finds no vertex of a long straight lanelet near the ego and
    starts the path at the next lanelet, past a stop line at its start.

  With 0.47.2 the stop-sign scenario passes on an OpenDRIVE-only map as on the original
  Lanelet2 map, on Nishi-Shinjuku and on Town10HD_Opt.

- A scenario placed by lanelet ids runs on one Lanelet2 map only: roadgen's ids are not
  the published map's.
- A provider topic created only once the provider runs is declared (`provided_topics`:
  `/map/vector_map`), since discovery does not see it.

## Proposed framework extension

A planner already decides its speeds. Passing the trajectory's `longitudinal_velocity_mps`
through the in-process driver path into `TrajectoryFollower.step(plan_velocities_mps=...)`
(already there for the ROS 2 path and the MPC chain) would let the framework's default `pid`
follower track it, instead of re-deriving the speeds from timed poses (finding 8).

## Splitting into pull requests

1. `autoware_core`: `autoware_testing` — the native binding, `PlannerAdapter`, interfaces,
   `test_planning_native.py` (no scenario dependency).
2. `autoware_core`: `autoware_testing` — ground truth, `PlanningScenarioDriver`, the runner,
   fixtures, `add_planning_scenario_test()`.
3. `autoware-eval-scenarios` on PyPI (scenario package, maps, `+planning_test=default`).
4. `autoware_core`: the stop_line closed-loop test, then one per planner.
5. `autoware_core`: `launch_slice` (reading launch files, discovery, planning a slice) and
   the `autoware_core_planning` slice tests.
6. `autoware_launch`: slices of the deployed planning launch with its parameters.
7. `autoware_universe`: planner tests through the same CMake function.
8. `autoware_carla_scenario`: plan speeds through the driver path (extension above).
