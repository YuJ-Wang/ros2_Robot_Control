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
                        "publish_camera_image": True,
                        "camera_image_topic": "camera/image_raw",
                        "policy_camera_name": "pi0_tip_camera",
                    }
                ],
            ),
            Node(
                package="fr5_simulation_bridge",
                executable="fr5_pi0_inference_node.py",
                name="fr5_pi0_inference_node",
                output="screen",
                parameters=[
                    {
                        "joint_topic": "current_q",
                        "image_topic": "camera/image_raw",
                        "action_topic": "desired_q",
                        "policy_mode": "fr5_raw",
                    }
                ],
            ),
        ]
    )
