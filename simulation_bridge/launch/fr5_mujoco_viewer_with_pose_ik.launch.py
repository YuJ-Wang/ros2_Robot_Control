from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            SetEnvironmentVariable("ROS_LOG_DIR", "/tmp/ros_logs"),
            Node(
                package="fr5_simulation_bridge",
                executable="fr5_mujoco_position_viewer_bridge_node",
                name="fr5_mujoco_position_viewer_bridge_node",
                output="screen",
                parameters=[
                    {
                        "use_camera_origin_for_target": False,
                    }
                ],
            ),
            Node(
                package="fr5_kinematics",
                executable="fr5_pose_ik_node",
                name="fr5_pose_ik_node",
                output="screen",
            ),
            Node(
                package="fr5_trajectory_planner",
                executable="fr5_quintic_trajectory_node",
                name="fr5_quintic_trajectory_node",
                output="screen",
            ),
        ]
    )
