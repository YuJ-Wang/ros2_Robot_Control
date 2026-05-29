#!/usr/bin/env python3

import pathlib
import sys
from collections import deque
from typing import Optional

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray


def _append_local_openpi_client_path() -> None:
    current = pathlib.Path(__file__).resolve()
    repo_root = current.parents[3]
    client_src = repo_root / "VLA" / "openpi" / "packages" / "openpi-client" / "src"
    if client_src.exists():
        sys.path.insert(0, str(client_src))


_append_local_openpi_client_path()

try:
    from openpi_client import image_tools  # noqa: E402
    from openpi_client import websocket_client_policy  # noqa: E402
except ModuleNotFoundError as exc:  # pragma: no cover
    raise ModuleNotFoundError(
        "openpi_client is unavailable. Install it from "
        "`VLA/openpi/packages/openpi-client` or keep this repository layout intact."
    ) from exc


class Fr5Pi0InferenceNode(Node):
    def __init__(self) -> None:
        super().__init__("fr5_pi0_inference_node")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 8000)
        self.declare_parameter("api_key", "")
        self.declare_parameter("prompt", "move carefully")
        self.declare_parameter("policy_mode", "fr5_raw")
        self.declare_parameter("action_topic", "desired_q")
        self.declare_parameter("joint_topic", "current_q")
        self.declare_parameter("image_topic", "camera/image_raw")
        self.declare_parameter("timer_period", 0.1)
        self.declare_parameter("action_is_delta", False)
        self.declare_parameter("delta_scale", 1.0)
        self.declare_parameter(
            "lower_limits",
            [-3.0543, -4.6251, -2.8274, -4.6251, -3.0543, -3.0543],
        )
        self.declare_parameter(
            "upper_limits",
            [3.0543, 1.4835, 2.8274, 1.4835, 3.0543, 3.0543],
        )

        host = self.get_parameter("host").get_parameter_value().string_value
        port = self.get_parameter("port").get_parameter_value().integer_value
        api_key = self.get_parameter("api_key").get_parameter_value().string_value or None
        self._prompt = self.get_parameter("prompt").get_parameter_value().string_value
        self._policy_mode = self.get_parameter("policy_mode").get_parameter_value().string_value
        self._action_is_delta = self.get_parameter("action_is_delta").get_parameter_value().bool_value
        self._delta_scale = self.get_parameter("delta_scale").get_parameter_value().double_value
        self._lower_limits = np.asarray(
            self.get_parameter("lower_limits").get_parameter_value().double_array_value,
            dtype=np.float64,
        )
        self._upper_limits = np.asarray(
            self.get_parameter("upper_limits").get_parameter_value().double_array_value,
            dtype=np.float64,
        )

        self._policy = websocket_client_policy.WebsocketClientPolicy(
            host=host,
            port=int(port),
            api_key=api_key,
        )
        self.get_logger().info(f"Connected to policy server metadata: {self._policy.get_server_metadata()}")

        self._latest_q: Optional[np.ndarray] = None
        self._latest_image: Optional[np.ndarray] = None
        self._action_buffer: deque[np.ndarray] = deque()

        action_topic = self.get_parameter("action_topic").get_parameter_value().string_value
        joint_topic = self.get_parameter("joint_topic").get_parameter_value().string_value
        image_topic = self.get_parameter("image_topic").get_parameter_value().string_value
        timer_period = self.get_parameter("timer_period").get_parameter_value().double_value

        self._publisher = self.create_publisher(Float64MultiArray, action_topic, 10)
        self.create_subscription(Float64MultiArray, joint_topic, self._joint_callback, 10)
        self.create_subscription(Image, image_topic, self._image_callback, 10)
        self.create_timer(timer_period, self._tick)

    def _joint_callback(self, msg: Float64MultiArray) -> None:
        self._latest_q = np.asarray(msg.data, dtype=np.float32)

    def _image_callback(self, msg: Image) -> None:
        if msg.encoding.lower() != "rgb8":
            self.get_logger().warning(f"Unsupported image encoding: {msg.encoding}")
            return
        image = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        self._latest_image = image.copy()

    def _tick(self) -> None:
        if self._latest_q is None or self._latest_image is None:
            return

        if not self._action_buffer:
            observation = self._build_observation(self._latest_q, self._latest_image)
            response = self._policy.infer(observation)
            actions = np.asarray(response["actions"], dtype=np.float32)
            if actions.ndim != 2 or actions.shape[1] < 6:
                raise RuntimeError(f"Expected action chunk with shape [T, >=6], got {actions.shape}")
            for action in actions:
                self._action_buffer.append(action[:6].copy())

        if not self._action_buffer:
            return

        action = self._action_buffer.popleft().astype(np.float64)
        if self._action_is_delta:
            target_q = self._latest_q.astype(np.float64) + self._delta_scale * action
        else:
            target_q = action
        target_q = np.clip(target_q, self._lower_limits, self._upper_limits)

        msg = Float64MultiArray()
        msg.data = target_q.tolist()
        self._publisher.publish(msg)

    def _build_observation(self, current_q: np.ndarray, image: np.ndarray) -> dict:
        resized = image_tools.convert_to_uint8(image_tools.resize_with_pad(image, 224, 224))
        chw = np.transpose(resized, (2, 0, 1))

        if self._policy_mode == "fr5_raw":
            return {
                "state": current_q.astype(np.float32),
                "images": {"cam_high": chw},
                "prompt": self._prompt,
            }

        if self._policy_mode == "droid":
            joint_position = np.zeros((7,), dtype=np.float32)
            joint_position[: min(6, current_q.shape[0])] = current_q[:6]
            return {
                "observation/exterior_image_1_left": resized,
                "observation/wrist_image_left": resized,
                "observation/joint_position": joint_position,
                "observation/gripper_position": np.zeros((1,), dtype=np.float32),
                "prompt": self._prompt,
            }

        if self._policy_mode == "aloha":
            state = np.zeros((14,), dtype=np.float32)
            state[:6] = current_q[:6]
            state[7:13] = current_q[:6]
            return {
                "state": state,
                "images": {
                    "cam_high": chw,
                    "cam_low": chw,
                    "cam_left_wrist": chw,
                    "cam_right_wrist": chw,
                },
                "prompt": self._prompt,
            }

        raise ValueError(f"Unsupported policy_mode: {self._policy_mode}")


def main() -> None:
    rclpy.init()
    node = Fr5Pi0InferenceNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
