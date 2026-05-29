# FR5 Kinematics

This package provides MoveIt-based inverse kinematics utilities for FR5.

## `fr5_pose_ik_node`

This node:

- subscribes `target_q` as `geometry_msgs/msg/PoseStamped`
- subscribes `current_q` as `std_msgs/msg/Float64MultiArray`
- solves inverse kinematics with MoveIt
- publishes `target_ik_q` as `std_msgs/msg/Float64MultiArray`

Default topics:

- Subscribe: `target_q`
- Subscribe: `current_q`
- Publish: `target_ik_q`

Build:

```bash
cd /home/machine-vision/Robotik
source /opt/ros/kilted/setup.bash
/usr/bin/colcon build --base-paths FR5_SIM/path_planner/kinematics --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

Run:

```bash
cd /home/machine-vision/Robotik
source /opt/ros/kilted/setup.bash
source install/setup.bash
ros2 run fr5_kinematics fr5_pose_ik_node
```
