# FR5 Teleop

This package contains keyboard teleoperation nodes for FR5.

## `fr5_keyboard_desired_q_node`

This node:

- subscribes `current_q`
- reads keyboard input from the terminal
- maintains boolean-like pressed-state flags for `w/a/s/d/q/e`
- computes the current end-effector pose from `current_q`
- every `0.01 s` (default), while a direction is active, moves the end-effector
  target pose along that direction by `cartesian_speed * command_period`
- publishes that end-effector target pose as `target_q`

Because a plain terminal does not provide a clean key-release event, the node infers
"key released" from a short repeat timeout (`key_hold_timeout`). While repeated key
events keep arriving, the corresponding boolean direction stays active.

### Default topics

- Subscribe: `current_q`
- Publish: `target_q`

### Default motion parameters

- `cartesian_speed = 1.0 m/s` (1000 mm/s)
- `command_period = 0.01 s`
- per-cycle Cartesian increment = `0.01 m` (10 mm)

### Keys

- `w / s`: `+x / -x`
- `a / d`: `+y / -y`
- `q / e`: `+z / -z`
- `r`: republish current end-effector pose as `target_q`
- `h`: help
- `x`: exit

### Build

```bash
cd /home/machine-vision/Robotik
source /opt/ros/kilted/setup.bash
/usr/bin/colcon build --base-paths FR5_SIM/teleop --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

### Run

```bash
cd /home/machine-vision/Robotik
source /opt/ros/kilted/setup.bash
source install/setup.bash
ros2 run fr5_teleop fr5_keyboard_desired_q_node
```

## `keyboard_control_statemachine`

This node is still present in the package for reference, but it is no longer used
by the current simulation launch chain.
# FR5 Teleop

当前包里提供两种终端键盘节点：

- `fr5_keyboard_desired_q_node`
  - 发布 `target_q`
  - 基于当前末端位姿做位置增量

- `fr5_keyboard_desired_q_node_rcm`
  - 发布 `camera_q`
  - 基于“当前相机原点在基座标系下的位置”做位置增量

## `fr5_keyboard_desired_q_node_rcm`

这条链路用于 RCM 前端输入：

```text
keyboard -> camera_q
```

默认话题：

- Publish: `camera_q`
- Subscribe: `current_q`

运行：

```bash
cd /home/machine-vision/Robotik
source /opt/ros/kilted/setup.bash
source install/setup.bash
ros2 run fr5_teleop fr5_keyboard_desired_q_node_rcm
```

关键参数：

- `camera_to_end_effector_translation_mm`
  - 相机原点相对末端坐标系的平移外参，单位 mm
- `cartesian_speed`
- `command_period`
- `key_hold_timeout`
