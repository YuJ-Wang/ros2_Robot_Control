# FR5_SIM Execution

This package is the real-hardware execution layer for `FR5_SIM`.

It subscribes desired joint positions and forwards them to the official Fairino
`ServoJ` SDK interface, while publishing current joint state feedback back into ROS2.

## Node

- Executable: `fr5_servoj_executor_node`

## Default topics

- Subscribe: `desired_q`
- Publish: `current_q`
- Publish: `current_dq`

All topics use:

- `std_msgs/msg/Float64MultiArray`

Expected layout:

```text
[j1, j2, j3, j4, j5, j6]
```

with angles in **radians**.

## Important behavior

- This node connects directly to the controller IP through the official SDK.
- Internally it calls:
  - `RPC(...)`
  - `ServoMoveStart(...)`
  - repeated `ServoJ(...)`
  - `ServoMoveEnd(...)`
- The node limits each cycle's position step before sending `ServoJ`, so a sudden
  large `desired_q` does not jump all the way in one SDK call.

## Build

```bash
cd /home/machine-vision/Robotik
source /opt/ros/kilted/setup.bash
/usr/bin/colcon build --base-paths FR5_SIM/execution --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

## Run

```bash
cd /home/machine-vision/Robotik
source /opt/ros/kilted/setup.bash
source install/setup.bash
ros2 run fr5_sdk_execution fr5_servoj_executor_node --ros-args -p controller_ip:=192.168.58.2
```

## Useful parameters

- `controller_ip`
- `desired_topic`
- `current_q_topic`
- `current_dq_topic`
- `command_period`
- `feedback_period`
- `command_timeout`
- `max_step_per_cycle`
- `lower_limits`
- `upper_limits`
