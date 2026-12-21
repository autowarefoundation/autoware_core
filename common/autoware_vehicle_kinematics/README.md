# Vehicle kinematics

## Purpose

Shared Ackermann (kinematic bicycle) relations, prediction, and footprints.
The library does not use rclcpp and requires no ROS node.
The relations and prediction header depends only on the standard library.
Include `autoware/vehicle_kinematics/ackermann.hpp`; all functions and types are
in `autoware::vehicle_kinematics`. Include
`autoware/vehicle_kinematics/footprint.hpp` for footprint types and functions.

Lengths are in meters, angles in radians, velocities in meters per second,
and time intervals in seconds. The pose describes the rear axle center.
Positive steering and yaw are counterclockwise. Steering is not clamped.

## API

| Function                                                                   | Result                                                            |
| -------------------------------------------------------------------------- | ----------------------------------------------------------------- |
| `max_curvature(p)`                                                         | `curvature_from_steer_angle(p, p.max_steer_angle)`                |
| `min_turning_radius(p)`                                                    | `wheel_base / tan(max_steer_angle)`                               |
| `turning_radius_from_steer_angle(p, steer_angle)`                          | `wheel_base / tan(steer_angle)`                                   |
| `steer_angle_from_turning_radius(p, radius)`                               | `atan(wheel_base / radius)`                                       |
| `curvature_from_steer_angle(p, steer_angle)`                               | `tan(steer_angle) / wheel_base`                                   |
| `steer_angle_from_curvature(p, curvature)`                                 | `atan(wheel_base * curvature)`                                    |
| `yaw_rate_from_steer_angle(p, velocity, steer_angle)`                      | `velocity * tan(steer_angle) / wheel_base`                        |
| `lateral_acceleration_from_steer_angle(p, velocity, steer_angle)`          | `velocity * velocity * tan(steer_angle) / wheel_base`             |
| `steer_angle_from_lateral_acceleration(p, velocity, lateral_acceleration)` | `atan(lateral_acceleration * wheel_base / (velocity * velocity))` |
| `step(p, state, velocity, steer_angle, dt)`                                | Predicted state                                                   |
| `propagate(p, initial, inputs, dt)`                                        | Initial state followed by one state per input                     |
| `propagate(p, initial, inputs, dts)`                                       | Same, with one time interval per input                            |
| `footprints(p, state, margin = {})`                                        | List containing one polygon transformed by the state pose         |

`AckermannParams` contains `wheel_base`, `max_steer_angle`, `wheel_tread`,
`front_overhang`, `rear_overhang`, `left_overhang`, and `right_overhang`.
All members default to zero, so `AckermannParams{wheel_base}` initializes
the remaining members without missing-field warnings.
Only the wheel base is needed for the steady-state conversions and prediction.
Capability functions also use the maximum steering angle; footprints use the dimensions.

`State` contains a `Pose2D` (`x`, `y`, `yaw`) and `joint_angles`.
The latter is empty for a single rigid body and is preserved by prediction.
`Input` contains `velocity` and `steer_angle`.
`FootprintMargin` contains `lateral` and `longitudinal` inflation amounts.

The footprint outer ring has seven points in clockwise order:
front-left, front-right, center-right, rear-right, rear-left, center-left,
front-left. The center points are at half the wheel base. There are no holes.

## Edge behavior

- The functions evaluate the formulas as written and do not validate the parameters;
  a zero, negative or non-finite wheel base follows IEEE 754 arithmetic.
- For a positive finite wheel base, zero steering or curvature produces zero
  in the curvature and steering conversions; negative values preserve their sign.
- Steering near either side of the interval (-pi/2, pi/2) uses `tan` directly,
  without clipping.
- At zero velocity, converting nonzero lateral acceleration to steering gives
  signed pi/2. Zero lateral acceleration at zero velocity gives NaN.
- For a positive finite wheel base, zero steering gives signed infinity for
  `turning_radius_from_steer_angle`.
- Zero maximum steering gives positive infinity for the minimum turning radius.
- Prediction preserves joint angles and does not normalize yaw.
  Negative velocity supports reverse motion. Negative time intervals are accepted.
- Empty propagation inputs return only the initial state. Mismatched `inputs`
  and `dts` sizes return an empty vector.
- Footprint dimensions and margins are used as supplied without validation.
- The capability and steady-state functions are `noexcept`.

## Prediction

Each step uses a circular arc with a small-angle sinc approximation:

```text
yaw_rate = velocity * tan(steer_angle) / wheel_base
d_yaw    = yaw_rate * dt
half     = d_yaw / 2
sinc     = abs(half) < 1e-6 ? 1 : sin(half) / half
chord    = velocity * dt * sinc
x       += chord * cos(yaw + half)
y       += chord * sin(yaw + half)
yaw     += d_yaw
```

Both propagation overloads repeatedly apply this step and return N+1 states.

## Examples

With only a wheel base:

```cpp
#include <autoware/vehicle_kinematics/ackermann.hpp>

namespace kinematics = autoware::vehicle_kinematics;

const kinematics::AckermannParams params{2.7};
const double steering = kinematics::steer_angle_from_curvature(params, 0.1);
const kinematics::State initial{};
const auto next = kinematics::step(params, initial, 3.0, steering, 0.1);
const auto trajectory = kinematics::propagate(
  params, initial, std::vector<kinematics::Input>{{3.0, steering}, {2.0, 0.0}}, 0.1);
```

With a populated `VehicleInfo`, depend on `autoware_vehicle_info_utils` and use
its adapter (the kinematics library itself does not depend on that package):

```cpp
#include <autoware/vehicle_info_utils/vehicle_kinematics.hpp>
#include <autoware/vehicle_kinematics/footprint.hpp>

void predict(const autoware::vehicle_info_utils::VehicleInfo & info)
{
  namespace kinematics = autoware::vehicle_kinematics;
  const auto params = kinematics::from_vehicle_info(info);
  const auto next = kinematics::step(params, kinematics::State{}, 3.0, 0.2, 0.1);
  const auto polygons = kinematics::footprints(params, next, {0.1, 0.2});
  // Use polygons for spatial queries.
}
```
