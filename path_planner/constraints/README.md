# FR5 Constraints

这个包当前提供两个和 RCM 链路相关的节点：

- `fr5_pixel_delta_to_camera_q_node`
- `fr5_rcm_camera_to_target_node`

作用链路：

```text
pixel_delta (+ depth) -> fr5_pixel_delta_to_camera_q_node -> camera_q
camera_q -> fr5_rcm_camera_to_target_node -> target_q
```

含义：

- 输入 `pixel_delta`
  - 表示上位机在像素坐标系下发送的 `[du, dv]`
- `fr5_pixel_delta_to_camera_q_node` 内部结合
  - `current_q`
  - 深度值（当前为预留接口）
  - `camera_geometry_transformer_sdk`
  - 相机内外参
  - 把像素目标转换成 `camera_q`
- 输入 `camera_q`
  - 表示“相机坐标系原点在基座标系下的目标位置”
- 节点内部结合
  - `current_q`
  - 相机相对末端的固定外参
  - RCM 不动点
  - 内窥镜轴线近似
- 输出 `target_q`
  - 表示满足 RCM 约束的一步机械臂末端目标位姿

默认话题：

- Subscribe: `pixel_delta`
- Subscribe: `camera_depth_mm`（预留，可选）
- Subscribe: `current_q`
- Publish: `camera_q`
- Subscribe: `camera_q`
- Subscribe: `current_q`
- Publish: `target_q`

运行：

```bash
cd /home/machine-vision/Robotik
source /opt/ros/kilted/setup.bash
source install/setup.bash
ros2 run fr5_constraints fr5_pixel_delta_to_camera_q_node
ros2 run fr5_constraints fr5_rcm_camera_to_target_node
```

如果当前没有真实深度输入，可以先用固定深度占位测试：

```bash
ros2 run fr5_constraints fr5_pixel_delta_to_camera_q_node --ros-args -p fixed_depth_mm:=350.0
```
