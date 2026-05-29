# FR5 Quintic Trajectory Planner

This package provides a simple joint-space trajectory generation node for FR5.

It:
- subscribes `target_ik_q`
- subscribes `current_q`
- subscribes `current_dq`
- generates a quintic joint interpolation
- publishes `desired_q`

## Node

- Executable: `fr5_quintic_trajectory_node`

## Default topics

- Subscribe: `target_ik_q`
- Subscribe: `current_q`
- Subscribe: `current_dq`
- Publish: `desired_q`

Message type:

- `target_ik_q`: `std_msgs/msg/Float64MultiArray`
- `current_q`: `std_msgs/msg/Float64MultiArray`
- `current_dq`: `std_msgs/msg/Float64MultiArray`
- `desired_q`: `std_msgs/msg/Float64MultiArray`

Expected layout for joint-space topics:

```text
[j1, j2, j3, j4, j5, j6]
```

Angles are in radians.

## Important note

This implementation uses:

- current joint position from `current_q`
- current joint velocity from `current_dq`
- target joint position from `target_ik_q`
- zero terminal velocity/acceleration by default

to generate a joint-space quintic trajectory and publish `desired_q`.

If fresh `target_ik_q` stops arriving for `target_timeout`, the active quintic
trajectory is cancelled and `desired_q` is reset to `current_q`, so the robot
does not keep executing an old unfinished path after key release.

## Build

```bash
cd /home/machine-vision/Robotik
source /opt/ros/kilted/setup.bash
/usr/bin/colcon build --base-paths FR5_SIM/path_planner/trajectory_planner --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

## Run

```bash
cd /home/machine-vision/Robotik
source /opt/ros/kilted/setup.bash
source install/setup.bash
ros2 run fr5_trajectory_planner fr5_quintic_trajectory_node
```

## Useful parameters

- `target_topic`
- `target_ik_topic`
- `desired_topic`
- `publish_period`
- `trajectory_duration`
- `target_timeout`
- `home_q`
