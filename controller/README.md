# FR5_SIM Controller

This package now focuses only on the controller layer.

## Contents

- `JointPidController`
  A reusable joint-space PID controller class.
- `fr5_joint_pid_demo`
  A standalone demo that shows the PID controller can drive the simulated joint state toward a desired joint pose.
- `fr5_joint_pid_controller_node`
  A ROS2 node that subscribes to `desired_q` and `current_q`, estimates `current_dq`, runs PID, and publishes joint torque commands.

## Topics used by the controller node

- Subscribes: `desired_q`
- Subscribes: `current_q`
- Publishes: `joint_torque_cmd`
- Publishes: `estimated_dq`

All four topics use `std_msgs/msg/Float64MultiArray`.

The controller output is explicitly interpreted as:

```text
joint_torque_cmd = [tau1, tau2, tau3, tau4, tau5, tau6]
```

So if the PID gains are tuned with torque units, the published command can be applied directly as joint torque in the simulation layer.

## Build

```bash
cd /home/machine-vision/Robotik
export PATH=/usr/bin:/bin:/usr/sbin:/sbin:$PATH
unset PYTHONPATH
source /opt/ros/kilted/setup.bash
/usr/bin/colcon build --base-paths FR5_SIM/controller --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## Example: PID controller node

```bash
export ROS_LOG_DIR=/tmp/ros_logs
mkdir -p /tmp/ros_logs
ros2 run fr5_sim_controller fr5_joint_pid_controller_node
```

## Example: PID convergence demo

```bash
ros2 run fr5_sim_controller fr5_joint_pid_demo --ros-args \
  -p current_q:="[0.0, -1.57, 1.57, 0.0, 1.57, 0.0]" \
  -p target_q:="[0.3, -1.2, 1.0, 0.2, 1.2, -0.1]"
```
