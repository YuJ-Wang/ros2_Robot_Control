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
            ),
            Node(
                package="fr5_constraints",
                executable="fr5_rcm_camera_to_target_node",
                name="fr5_rcm_camera_to_target_node",
                output="screen",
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
