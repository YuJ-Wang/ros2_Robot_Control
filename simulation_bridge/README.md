# FR5_SIM Simulation Bridge

这个包是 `FR5_SIM` 的 ROS2 到 MuJoCo 执行层。

它提供两条仿真执行链：

- 力矩链：订阅 `joint_torque_cmd`，把力矩作用到 MuJoCo
- 位置链：订阅 `desired_q`，把 MuJoCo 关节位置直接设到目标关节角

同时它会把仿真中的关节状态重新发布回 ROS2。

现在 `fr5_mujoco_position_viewer_bridge_node` 还可以从 MuJoCo 模型里的固定相机离屏渲染 RGB 图像并发布到 ROS2。默认使用的相机是建在“棒末端”的 `pi0_tip_camera`，也就是 `endoscope_tip` 位置的杆端视角。

## Node

- Executable: `fr5_mujoco_torque_bridge_node`
- Executable: `fr5_mujoco_position_bridge_node`
- Executable: `fr5_mujoco_position_viewer_bridge_node`

## 默认话题

### `fr5_mujoco_torque_bridge_node`

- Subscribe: `joint_torque_cmd`
- Publish: `current_q`
- Publish: `current_dq`

### `fr5_mujoco_position_bridge_node`

- Subscribe: `desired_q`
- Publish: `current_q`
- Publish: `current_dq`

### `fr5_mujoco_position_viewer_bridge_node`

- Subscribe: `desired_q`
- Publish: `current_q`
- Publish: `current_dq`
- Publish: `camera/image_raw`（默认开启，来自 `pi0_tip_camera`）

三个节点里关节状态/目标关节角都使用：

- `std_msgs/msg/Float64MultiArray`

Expected layout:

```text
[j1, j2, j3, j4, j5, j6]
```

关节力矩命令使用：

```text
[tau1, tau2, tau3, tau4, tau5, tau6]
```

for the torque command topic.

关节目标位置使用：

```text
[q1, q2, q3, q4, q5, q6]
```

相机图像使用：

```text
sensor_msgs/msg/Image
encoding=rgb8
```

## 重要行为

- `fr5_mujoco_torque_bridge_node`
  - 是力矩执行链
  - 如果一段时间没有新的 `joint_torque_cmd`，输入力矩按 0 处理
- `fr5_mujoco_position_bridge_node`
  - 是无窗口的位置执行链
  - 收到 `desired_q` 后，直接把 MuJoCo 的 `qpos` 设为目标值
  - 不再使用 PD 跟踪
- `fr5_mujoco_position_viewer_bridge_node`
  - 是带窗口的位置执行链
  - 同样直接执行 `desired_q`
  - 会打开 MuJoCo GLFW viewer

## Build

```bash
cd /home/machine-vision/Robotik
export MUJOCO_ROOT=$HOME/anaconda3/envs/i2dl/lib/python3.11/site-packages/mujoco
export LD_LIBRARY_PATH=$MUJOCO_ROOT:${LD_LIBRARY_PATH}
source /opt/ros/kilted/setup.bash
/usr/bin/colcon build --base-paths FR5_SIM/simulation_bridge --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

## Run

```bash
cd /home/machine-vision/Robotik
export MUJOCO_ROOT=$HOME/anaconda3/envs/i2dl/lib/python3.11/site-packages/mujoco
export LD_LIBRARY_PATH=$MUJOCO_ROOT:${LD_LIBRARY_PATH}
source /opt/ros/kilted/setup.bash
source install/setup.bash
ros2 run fr5_simulation_bridge fr5_mujoco_torque_bridge_node
```

```bash
ros2 run fr5_simulation_bridge fr5_mujoco_position_bridge_node
```

```bash
ros2 run fr5_simulation_bridge fr5_mujoco_position_viewer_bridge_node
```

## Launch

当前提供两种仿真控制模式。

### 1. 相机原点目标模式

这条链路会把 MuJoCo 窗口键盘输入生成的 `target_q` 送给普通 IK 求解器：

```text
MuJoCo viewer keyboard
-> target_q
-> fr5_pose_ik_node
-> target_ik_q
-> fr5_quintic_trajectory_node
-> desired_q
-> fr5_mujoco_position_viewer_bridge_node
```

这个 launch 会启动：

- `fr5_mujoco_position_viewer_bridge_node`
- `fr5_pose_ik_node`
- `fr5_quintic_trajectory_node`

```bash
cd /home/machine-vision/Robotik
export MUJOCO_ROOT=$HOME/anaconda3/envs/i2dl/lib/python3.11/site-packages/mujoco
export LD_LIBRARY_PATH=$MUJOCO_ROOT:${LD_LIBRARY_PATH}
source /opt/ros/kilted/setup.bash
source install/setup.bash
ros2 launch fr5_simulation_bridge fr5_mujoco_viewer_with_planner.launch.py
```

说明：

- `fr5_mujoco_position_viewer_bridge_node` 默认 `use_camera_origin_for_target=true`
- `target_q` 由“当前相机原点在基座标系下的位置 + 键盘位移增量”构造
- viewer 里仍然会显示一个可视化的 RCM 参考点红球
- viewer 里还会显示一个蓝球，位置就是 MuJoCo 中 `pi0_tip_camera` 的实际相机位置，大小与红球一致
- 这个小球只用于定义和显示，不参与运动学求解

### 2. 普通末端位姿模式

这条链路恢复到之前的普通末端位姿控制，不使用相机原点，也不使用 RCM 约束：

```text
MuJoCo viewer keyboard
-> target_q
-> fr5_pose_ik_node
-> target_ik_q
-> fr5_quintic_trajectory_node
-> desired_q
-> fr5_mujoco_position_viewer_bridge_node
```

这个 launch 会启动：

- `fr5_mujoco_position_viewer_bridge_node`
- `fr5_pose_ik_node`
- `fr5_quintic_trajectory_node`

并且会把 `fr5_mujoco_position_viewer_bridge_node` 的：

- `use_camera_origin_for_target`

设成 `false`，也就是：

- 键盘控制基于当前末端位姿 `wrist3_link`
- 位置做小增量
- 姿态保持当前值不变

启动命令：

```bash
cd /home/machine-vision/Robotik
export MUJOCO_ROOT=$HOME/anaconda3/envs/i2dl/lib/python3.11/site-packages/mujoco
export LD_LIBRARY_PATH=$MUJOCO_ROOT:${LD_LIBRARY_PATH}
source /opt/ros/kilted/setup.bash
source install/setup.bash
ros2 launch fr5_simulation_bridge fr5_mujoco_viewer_with_pose_ik.launch.py
```

### 3. `pi0` 推理接入链

这条链会让 MuJoCo viewer bridge 发布杆端相机图像，同时启动一个 ROS2 推理节点，把：

```text
current_q + camera/image_raw
-> fr5_pi0_inference_node
-> desired_q
-> fr5_mujoco_position_viewer_bridge_node
```

这个推理节点默认通过 websocket 连接 `openpi` policy server，所以推荐把模型服务单独跑在 `openpi` 环境里。

先在 `openpi` 目录启动服务，例如：

```bash
cd /home/machine-vision/Robotik/VLA/openpi
uv run scripts/serve_policy.py policy:checkpoint --policy.config=YOUR_CONFIG --policy.dir=/path/to/checkpoint
```

再在 ROS2 这边启动仿真和推理：

```bash
cd /home/machine-vision/Robotik
export MUJOCO_ROOT=$HOME/anaconda3/envs/i2dl/lib/python3.11/site-packages/mujoco
export LD_LIBRARY_PATH=$MUJOCO_ROOT:${LD_LIBRARY_PATH}
source /opt/ros/kilted/setup.bash
source install/setup.bash
ros2 launch fr5_simulation_bridge fr5_mujoco_viewer_with_pi0.launch.py
```

说明：

- 默认相机话题是 `camera/image_raw`
- 默认固定相机名是 `pi0_tip_camera`
- `fr5_pi0_inference_node` 默认 `policy_mode=fr5_raw`
- 如果你只是临时复用 DROID / ALOHA 风格输入，也可以改它的 `policy_mode` 参数
- 但真正可用的控制效果，通常还是要配一个按 FR5 观测和动作空间训练/微调过的 checkpoint

### 3. 终端 teleop（保留）

如果你还想使用更早之前的终端键盘节点，也仍然可以单独运行：

```bash
ros2 run fr5_teleop fr5_keyboard_desired_q_node
```

但当前更推荐的是：

- 在 MuJoCo 窗口里直接按键
- 不再依赖终端输入焦点

### 4. 终端键盘 + `camera_q -> target_q` RCM 前端链

这条链是给新的终端 RCM 前端用的，后半段可以用一个 launch 全部拉起：

```text
fr5_keyboard_desired_q_node_rcm
-> camera_q
-> fr5_rcm_camera_to_target_node
-> target_q
-> fr5_pose_ik_node
-> target_ik_q
-> fr5_quintic_trajectory_node
-> desired_q
-> fr5_mujoco_position_viewer_bridge_node
```

注意：

- 这个 launch **不会**启动 `fr5_keyboard_desired_q_node_rcm`
- 因为终端键盘节点需要独占 stdin，更适合单独放一个终端

所以实际只需要 2 个终端。

终端 1：启动仿真窗口和后半段链路

```bash
cd /home/machine-vision/Robotik
export MUJOCO_ROOT=$HOME/anaconda3/envs/i2dl/lib/python3.11/site-packages/mujoco
export LD_LIBRARY_PATH=$MUJOCO_ROOT:${LD_LIBRARY_PATH}
export ROS_LOG_DIR=/tmp/ros_logs
mkdir -p /tmp/ros_logs
source /opt/ros/kilted/setup.bash
source install/setup.bash
ros2 launch fr5_simulation_bridge fr5_mujoco_viewer_with_terminal_rcm.launch.py
```

终端 2：启动终端键盘前端

```bash
cd /home/machine-vision/Robotik
source /opt/ros/kilted/setup.bash
source install/setup.bash
ros2 run fr5_teleop fr5_keyboard_desired_q_node_rcm
```

## 停止行为

当前主链路不再使用 `keyboard_control_statemachine`。

现在的停止逻辑是：

- 键盘输入在 MuJoCo GLFW 窗口内实时读取
- `fr5_pose_ik_node` 把 `target_q` 转成 `target_ik_q`
- `fr5_quintic_trajectory_node` 对 `target_ik_q` 做五次多项式插值并发布 `desired_q`
- 如果一段时间没有新的 `target_ik_q`
  - 轨迹规划节点会取消当前轨迹
  - 回到 `desired_q = current_q`

这样可以避免松开按键后还继续执行旧轨迹。

## 可能导致机械臂不运动的逻辑

- 没有启动 `fr5_pose_ik_node`
  - 这会导致 `target_q -> target_ik_q` 这一段断开
- `current_q` 没有正常发布
  - 键盘层和约束/IK 层都依赖它
- `target_q` 的位置增量太小
  - 当前 viewer 默认会按照 `cartesian_speed * control_period` 产生增量
- `orientation` 始终保持当前姿态
  - 这会让 IK 约束偏强
  - 某些姿态下可能导致 IK 变化很小甚至失败
- `target_timeout` 或 `command_timeout` 太短
  - 会让轨迹或仿真执行过早进入 hold/freeze

## 常用参数

- `model_path`
- `torque_topic`
- `desired_topic`
- `current_q_topic`
- `current_dq_topic`
- `control_period`
- `command_timeout`
- `torque_limits`
- `kp`
- `kd`
- `effort_limits`
- `max_step_per_cycle`
- `add_bias_compensation`
