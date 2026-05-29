#!/usr/bin/env python3
from __future__ import annotations

import sys
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray


FR5_SIM_ROOT = Path(__file__).resolve().parents[3]
SDK_SRC = FR5_SIM_ROOT / "camera_geometry_transformer_sdk" / "src"
if str(SDK_SRC) not in sys.path:
    sys.path.append(str(SDK_SRC))

from camera_geometry_transformer_sdk import CameraGeometrySdk  # noqa: E402


def get_or_declare_parameter(node: Node, name: str, default_value):
    if node.has_parameter(name):
        return node.get_parameter(name).value
    return node.declare_parameter(name, default_value).value


class Fr5PixelDeltaToCameraQNode(Node):
    def __init__(self) -> None:
        super().__init__("fr5_pixel_delta_to_camera_q_node")

        self.pixel_delta_topic = get_or_declare_parameter(self, "pixel_delta_topic", "pixel_delta")
        self.current_q_topic = get_or_declare_parameter(self, "current_q_topic", "current_q")
        self.camera_topic = get_or_declare_parameter(self, "camera_topic", "camera_q")
        self.depth_mm_topic = get_or_declare_parameter(self, "depth_mm_topic", "camera_depth_mm")
        self.base_frame_id = get_or_declare_parameter(self, "base_frame_id", "base_link")
        self.fixed_depth_mm = float(get_or_declare_parameter(self, "fixed_depth_mm", -1.0))
        self.publish_debug = bool(get_or_declare_parameter(self, "publish_debug", True))
        self.initial_target_pixel = list(get_or_declare_parameter(self, "initial_target_pixel", []))
        self.runtime_resolution = list(get_or_declare_parameter(self, "runtime_resolution", [0, 0]))
        self.camera_to_end_effector_translation_mm = list(
            get_or_declare_parameter(self, "camera_to_end_effector_translation_mm", [0.0, 0.0, 0.0])
        )

        if len(self.camera_to_end_effector_translation_mm) != 3:
            raise RuntimeError("camera_to_end_effector_translation_mm must contain exactly 3 values.")
        if len(self.runtime_resolution) != 2:
            raise RuntimeError("runtime_resolution must contain exactly 2 values.")
        if self.initial_target_pixel and len(self.initial_target_pixel) != 2:
            raise RuntimeError("initial_target_pixel must be empty or contain exactly 2 values.")

        calibration = CameraGeometrySdk.load_calibration()
        if calibration is None:
            raise RuntimeError("Failed to load camera calibration for camera_geometry_transformer_sdk.")

        self.sdk = CameraGeometrySdk(calibration)
        self.sdk.set_camera_to_end_effector_translation(self.camera_to_end_effector_translation_mm)
        width = int(self.runtime_resolution[0])
        height = int(self.runtime_resolution[1])
        if width > 0 and height > 0:
            self.sdk.set_runtime_resolution(width, height)
        elif calibration.calibration_width > 0 and calibration.calibration_height > 0:
            self.sdk.set_runtime_resolution(calibration.calibration_width, calibration.calibration_height)
            width = calibration.calibration_width
            height = calibration.calibration_height

        if self.initial_target_pixel:
            self.target_pixel = np.asarray(self.initial_target_pixel, dtype=np.float64)
        else:
            if width > 0 and height > 0:
                self.target_pixel = np.array([width / 2.0, height / 2.0], dtype=np.float64)
            else:
                self.target_pixel = np.array([0.0, 0.0], dtype=np.float64)

        self.image_width = width
        self.image_height = height
        self.latest_current_q: Optional[np.ndarray] = None
        self.latest_depth_mm: Optional[float] = None
        self._warned_missing_depth = False

        self.create_subscription(Float64MultiArray, self.pixel_delta_topic, self.pixel_delta_callback, 10)
        self.create_subscription(Float64MultiArray, self.current_q_topic, self.current_q_callback, 10)
        self.create_subscription(Float64, self.depth_mm_topic, self.depth_callback, 10)
        self.camera_pub = self.create_publisher(PoseStamped, self.camera_topic, 10)

        self.get_logger().info(
            "FR5 pixel-delta frontend ready. pixel_delta_topic=%s current_q_topic=%s depth_mm_topic=%s "
            "camera_topic=%s fixed_depth_mm=%.3f initial_target_pixel=[%.3f, %.3f]",
            self.pixel_delta_topic,
            self.current_q_topic,
            self.depth_mm_topic,
            self.camera_topic,
            self.fixed_depth_mm,
            self.target_pixel[0],
            self.target_pixel[1],
        )

    def current_q_callback(self, msg: Float64MultiArray) -> None:
        if len(msg.data) != 6:
            self.get_logger().warning("Received current_q with wrong dimension: %d", len(msg.data))
            return
        self.latest_current_q = np.asarray(msg.data, dtype=np.float64)

    def depth_callback(self, msg: Float64) -> None:
        depth_mm = float(msg.data)
        if not np.isfinite(depth_mm) or depth_mm <= 0.0:
            return
        self.latest_depth_mm = depth_mm

    def pixel_delta_callback(self, msg: Float64MultiArray) -> None:
        if len(msg.data) != 2:
            self.get_logger().warning("Received pixel_delta with wrong dimension: %d", len(msg.data))
            return

        self.target_pixel += np.asarray(msg.data, dtype=np.float64)
        self._clamp_target_pixel()
        self.publish_camera_target()

    def _clamp_target_pixel(self) -> None:
        if self.image_width > 0:
            self.target_pixel[0] = float(np.clip(self.target_pixel[0], 0.0, float(self.image_width - 1)))
        if self.image_height > 0:
            self.target_pixel[1] = float(np.clip(self.target_pixel[1], 0.0, float(self.image_height - 1)))

    def _resolve_depth_mm(self) -> Optional[float]:
        if self.fixed_depth_mm > 0.0:
            return self.fixed_depth_mm
        if self.latest_depth_mm is not None and self.latest_depth_mm > 0.0:
            return self.latest_depth_mm
        return None

    def publish_camera_target(self) -> None:
        if self.latest_current_q is None:
            self.get_logger().warning("Skipping pixel_delta because current_q has not been received yet.")
            return

        depth_mm = self._resolve_depth_mm()
        if depth_mm is None:
            if not self._warned_missing_depth:
                self._warned_missing_depth = True
                self.get_logger().warning(
                    "Depth is unavailable. Provide %s or set fixed_depth_mm > 0 to enable pixel-to-3D conversion.",
                    self.depth_mm_topic,
                )
            return
        self._warned_missing_depth = False

        camera_point_mm = self.sdk.pixel_to_camera_point(self.target_pixel, depth_mm)
        if camera_point_mm is None:
            self.get_logger().warning("Failed to convert pixel to camera point.")
            return

        base_point_mm = self.sdk.camera_to_base(camera_point_mm, self.latest_current_q)
        if base_point_mm is None:
            self.get_logger().warning("Failed to convert camera point to base point.")
            return

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame_id
        msg.pose.position.x = float(base_point_mm[0] * 1e-3)
        msg.pose.position.y = float(base_point_mm[1] * 1e-3)
        msg.pose.position.z = float(base_point_mm[2] * 1e-3)
        msg.pose.orientation.w = 1.0
        self.camera_pub.publish(msg)

        if self.publish_debug:
            self.get_logger().info(
                "pixel_delta integrated -> target_pixel=[%.3f, %.3f] depth_mm=%.3f "
                "camera_point_mm=[%.3f, %.3f, %.3f] base_point_m=[%.4f, %.4f, %.4f]",
                self.target_pixel[0],
                self.target_pixel[1],
                depth_mm,
                camera_point_mm[0],
                camera_point_mm[1],
                camera_point_mm[2],
                msg.pose.position.x,
                msg.pose.position.y,
                msg.pose.position.z,
            )


def main() -> None:
    rclpy.init()
    node = Fr5PixelDeltaToCameraQNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
