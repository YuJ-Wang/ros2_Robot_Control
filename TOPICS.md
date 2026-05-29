# FR5_SIM 话题说明

本文档按照“**话题名**”进行整理，在每个话题下面汇总：

- 发布该话题的节点
- 订阅该话题的节点
- 该话题的用途

---

## `target_q`

- 消息类型：
  - `geometry_msgs/msg/PoseStamped`
- 发布节点：
  - `fr5_keyboard_desired_q_node`
  - `fr5_rcm_camera_to_target_node`
- 订阅节点：
  - `fr5_pose_ik_node`
- 用途：
  - 表示末端执行器的目标位姿
  - 由键盘控制节点根据当前末端位姿和键盘输入生成
  - 在 `base_link` 坐标系下表达

---

## `camera_q`

- 消息类型：
  - `geometry_msgs/msg/PoseStamped`
- 发布节点：
  - `fr5_pixel_delta_to_camera_q_node`
  - `fr5_keyboard_desired_q_node_rcm`
- 订阅节点：
  - `fr5_rcm_camera_to_target_node`
- 用途：
  - 表示相机坐标系原点在 `base_link` 坐标系下的目标位姿
  - 由像素前端节点根据“像素增量 + 深度 + current_q + 相机标定”生成
  - 也可由终端键盘 RCM 前端根据“当前相机原点位置 + 键盘增量”生成（旧调试链路）
  - 再由 RCM 转换节点把它转换成满足约束的机械臂末端 `target_q`

---

## `pixel_delta`

- 消息类型：
  - `std_msgs/msg/Float64MultiArray`
- 发布节点：
  - 上位机视觉/策略节点
- 订阅节点：
  - `fr5_pixel_delta_to_camera_q_node`
- 用途：
  - 表示基于像素坐标系的二维像素增量 `[du, dv]`
  - 由前端节点累积成目标像素点，再结合深度和当前关节角转换成 `camera_q`

---

## `camera_depth_mm`

- 消息类型：
  - `std_msgs/msg/Float64`
- 发布节点：
  - 深度估计节点 / 深度传感器节点（预留）
- 订阅节点：
  - `fr5_pixel_delta_to_camera_q_node`
- 用途：
  - 表示当前像素目标对应的深度值，单位 `mm`
  - 当前版本是预留接口；若未接入真实深度，可在前端节点用 `fixed_depth_mm` 参数占位

---

## `target_ik_q`

- 消息类型：
  - `std_msgs/msg/Float64MultiArray`
- 发布节点：
  - `fr5_pose_ik_node`
- 订阅节点：
  - `fr5_quintic_trajectory_node`
- 用途：
  - 表示通过 MoveIt 逆运动学求解得到的关节空间目标
  - 是五次多项式插值的终点输入

---

## `desired_q`

- 消息类型：
  - `std_msgs/msg/Float64MultiArray`
- 发布节点：
  - `fr5_quintic_trajectory_node`
- 订阅节点：
  - `fr5_mujoco_position_viewer_bridge_node`
  - `fr5_mujoco_position_bridge_node`
  - `fr5_servoj_executor_node`
  - `fr5_joint_pid_controller_node`
  - `keyboard_control_statemachine`（旧节点，当前主链路不使用）
- 用途：
  - 表示最终的关节空间期望轨迹点
  - 由五次多项式插值节点生成
  - 供仿真执行层、真机执行层或控制器使用

---

## `current_q`

- 消息类型：
  - `std_msgs/msg/Float64MultiArray`
- 发布节点：
  - `fr5_mujoco_position_viewer_bridge_node`
  - `fr5_mujoco_position_bridge_node`
  - `fr5_mujoco_torque_bridge_node`
  - `fr5_servoj_executor_node`
- 订阅节点：
  - `fr5_keyboard_desired_q_node`
  - `fr5_pose_ik_node`
  - `fr5_quintic_trajectory_node`
  - `fr5_joint_pid_controller_node`
- 用途：
  - 表示当前 6 个关节的关节角
  - 作为 teleop、IK、轨迹规划和控制器的反馈输入

---

## `current_dq`

- 消息类型：
  - `std_msgs/msg/Float64MultiArray`
- 发布节点：
  - `fr5_mujoco_position_viewer_bridge_node`
  - `fr5_mujoco_position_bridge_node`
  - `fr5_mujoco_torque_bridge_node`
  - `fr5_servoj_executor_node`
- 订阅节点：
  - `fr5_quintic_trajectory_node`
- 用途：
  - 表示当前 6 个关节的关节角速度
  - 作为五次多项式插值的起始速度输入

---

## `joint_torque_cmd`

- 消息类型：
  - `std_msgs/msg/Float64MultiArray`
- 发布节点：
  - `fr5_joint_pid_controller_node`
- 订阅节点：
  - `fr5_mujoco_torque_bridge_node`
- 用途：
  - 表示关节力矩控制命令
  - 用于力矩控制实验链路

---

## `estimated_dq`

- 消息类型：
  - `std_msgs/msg/Float64MultiArray`
- 发布节点：
  - `fr5_joint_pid_controller_node`
- 订阅节点：
  - 当前主链路没有节点订阅
- 用途：
  - 表示控制器内部估计得到的关节角速度
  - 主要用于调试和观测

---

## `keyboard_control_active`

- 消息类型：
  - `std_msgs/msg/Bool`
- 发布节点：
  - `keyboard_control_statemachine`
- 订阅节点：
  - 当前主链路没有节点订阅
- 用途：
  - 旧键盘状态机节点输出
  - 当前主链路中不再使用，仅保留作参考

---

## 当前主链路

```text
current_q
-> fr5_keyboard_desired_q_node
-> target_q
-> fr5_pose_ik_node
-> target_ik_q
-> fr5_quintic_trajectory_node
-> desired_q
-> fr5_mujoco_position_viewer_bridge_node
-> current_q / current_dq
```

---

## 当前 RCM 前端链路

```text
current_q
 + pixel_delta
 + camera_depth_mm (optional / reserved)
-> fr5_pixel_delta_to_camera_q_node
-> camera_q
-> fr5_rcm_camera_to_target_node
-> target_q
-> fr5_pose_ik_node
-> target_ik_q
-> fr5_quintic_trajectory_node
-> desired_q
-> fr5_mujoco_position_viewer_bridge_node
-> current_q / current_dq
```

---

## 键盘 RCM 调试链路（旧）

```text
current_q
-> fr5_keyboard_desired_q_node_rcm
-> camera_q
-> fr5_rcm_camera_to_target_node
-> target_q
-> fr5_pose_ik_node
-> target_ik_q
```

---

## 补充说明

- `target_q`
  - 末端目标位姿
- `camera_q`
  - 相机原点在 `base_link` 下的目标三维位置
- `target_ik_q`
  - 逆运动学求得的关节空间目标
- `desired_q`
  - 五次多项式插值后的关节轨迹点
- `pixel_delta`
  - 上位机发来的像素二维增量
- `current_q`
  - 当前关节角
- `current_dq`
  - 当前关节角速度
