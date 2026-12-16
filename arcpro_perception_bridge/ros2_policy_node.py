#!/usr/bin/env python3
"""ROS 2 (`rclpy`) Jetson Orin Policy Deployment Node Publishing `AckermannDriveStamped`.

Subscribes to RealSense RGB, depth / `/arcpro/perception/range_scan_32`, odometry, and
optional mission/safety topics, runs `ARCProPolicyController` (ONNX Runtime or PyTorch),
and publishes `/drive` (`ackermann_msgs/msg/AckermannDriveStamped`) at 50 Hz.

Gracefully importable on pure-CPU dev hosts without ROS 2 installed.
"""

from __future__ import annotations

import argparse
import math
import time
from typing import Any, Dict, Sequence

import numpy as np

from .policy_controller import (
    AckermannCommand,
    AckermannControlConfig,
    ARCProPolicyController,
    OnnxRuntimePolicyBackend,
    TorchPolicyBackend,
)
from .range_scan import CANONICAL_TOPIC

try:
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped  # type: ignore[import-not-found]
    from nav_msgs.msg import Odometry  # type: ignore[import-not-found]
    from rclpy.node import Node as _RclpyNode
    from rclpy.qos import QoSPresetProfiles
    from sensor_msgs.msg import Image  # type: ignore[import-not-found]
    from std_msgs.msg import Bool, Float32  # type: ignore[import-not-found]

    ROS2_POLICY_AVAILABLE = True
except ImportError:
    rclpy = None  # type: ignore[assignment]
    AckermannDriveStamped = None  # type: ignore[assignment]
    Odometry = None  # type: ignore[assignment]
    _RclpyNode = object  # type: ignore[misc,assignment]
    QoSPresetProfiles = None  # type: ignore[assignment]
    Image = None  # type: ignore[assignment]
    Bool = None  # type: ignore[assignment]
    Float32 = None  # type: ignore[assignment]
    ROS2_POLICY_AVAILABLE = False


ROS2_POLICY_TOPICS: Dict[str, str] = {
    "rgb": "/camera/color/image_raw",
    "depth": "/camera/depth/image_rect_raw",
    "range_scan_32": CANONICAL_TOPIC,
    "odom": "/odom",
    "turn_token": "/arcpro/turn_token",
    "go_signal": "/arcpro/go_signal",
    "e_stop": "/arcpro/e_stop",
    "drive": "/drive",
}


def build_ackermann_drive_stamped_dict(
    cmd: AckermannCommand,
    stamp_sec: float,
    frame_id: str = "base_link",
) -> Dict[str, Any]:
    """Serialize `AckermannCommand` into a ROS 2 `AckermannDriveStamped`-compatible dict."""
    sec = int(math.floor(float(stamp_sec)))
    nanosec = int(round((float(stamp_sec) - sec) * 1e9))
    return {
        "header": {"stamp": {"sec": sec, "nanosec": nanosec}, "frame_id": str(frame_id)},
        "drive": {
            "steering_angle": float(cmd.steering_angle),
            "steering_angle_velocity": float(cmd.steering_angle_velocity),
            "speed": float(cmd.speed),
            "acceleration": float(cmd.acceleration),
            "jerk": float(cmd.jerk),
        },
        "meta": {
            "raw_steer": float(cmd.raw_steer),
            "raw_drive": float(cmd.raw_drive),
            "safe_stopped": bool(cmd.safe_stopped),
            "stop_reason": cmd.stop_reason,
        },
    }


def decode_ros_image_rgb(msg: Any) -> np.ndarray:
    """Decode `sensor_msgs/msg/Image` (`rgb8` or `bgr8`) into `(H, W, 3)` uint8 RGB without cv_bridge."""
    h, w = int(msg.height), int(msg.width)
    enc = str(getattr(msg, "encoding", "rgb8")).lower().strip()
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if enc in ("rgb8", "bgr8"):
        img = buf.reshape(h, w, 3)
        return img[..., ::-1].copy() if enc == "bgr8" else img.copy()
    if enc in ("rgba8", "bgra8"):
        img = buf.reshape(h, w, 4)[..., :3]
        return img[..., ::-1].copy() if enc == "bgra8" else img.copy()
    raise ValueError(f"Unsupported ROS RGB Image encoding '{enc}'")


def decode_ros_depth_image(msg: Any) -> np.ndarray:
    """Decode `sensor_msgs/msg/Image` (`16UC1` mm or `32FC1` m) into `(H, W)` array."""
    h, w = int(msg.height), int(msg.width)
    enc = str(getattr(msg, "encoding", "16UC1")).upper().strip()
    raw = bytes(msg.data)
    if enc == "16UC1":
        return np.frombuffer(raw, dtype=np.uint16).reshape(h, w).copy()
    if enc == "32FC1":
        return np.frombuffer(raw, dtype=np.float32).reshape(h, w).copy()
    raise ValueError(f"Unsupported ROS Depth Image encoding '{enc}'")


class ARCProPolicyRos2Node(_RclpyNode):  # type: ignore[misc]
    """Live ROS 2 node executing `ARCProPolicyController` at 50 Hz on Jetson Orin."""

    def __init__(
        self,
        controller: ARCProPolicyController,
        *,
        rate_hz: float = 50.0,
        frame_id: str = "base_link",
        topics: Dict[str, str] | None = None,
    ) -> None:
        if not ROS2_POLICY_AVAILABLE:
            raise RuntimeError("ROS 2 (`rclpy` + `ackermann_msgs` + `sensor_msgs` + `nav_msgs`) is not available.")
        super().__init__("arcpro_rl_policy_node")
        self.controller = controller
        self.frame_id = frame_id
        t = dict(ROS2_POLICY_TOPICS)
        if topics:
            t.update(topics)
        sensor_qos = QoSPresetProfiles.SENSOR_DATA.value

        self.create_subscription(Image, t["rgb"], self._on_rgb, sensor_qos)
        self.create_subscription(Image, t["depth"], self._on_depth, sensor_qos)
        self.create_subscription(Odometry, t["odom"], self._on_odom, sensor_qos)
        self.create_subscription(Float32, t["turn_token"], self._on_turn_token, 10)
        self.create_subscription(Float32, t["go_signal"], self._on_go_signal, 10)
        self.create_subscription(Bool, t["e_stop"], self._on_estop, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, t["drive"], 10)
        self.create_timer(1.0 / max(float(rate_hz), 1.0), self._on_control_tick)

    def _on_rgb(self, msg: Any) -> None:
        self.controller.update_rgb(decode_ros_image_rgb(msg), stamp_sec=time.monotonic())

    def _on_depth(self, msg: Any) -> None:
        self.controller.update_depth_image(decode_ros_depth_image(msg), stamp_sec=time.monotonic())

    def _on_odom(self, msg: Any) -> None:
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        wz = float(msg.twist.twist.angular.z)
        self.controller.update_odom(math.hypot(vx, vy), wz, stamp_sec=time.monotonic())

    def _on_turn_token(self, msg: Any) -> None:
        self.controller.set_commands(turn_token=float(msg.data))

    def _on_go_signal(self, msg: Any) -> None:
        self.controller.set_commands(go_signal=float(msg.data))

    def _on_estop(self, msg: Any) -> None:
        self.controller.set_commands(e_stop=bool(msg.data))

    def _on_control_tick(self) -> None:
        cmd = self.controller.step(now_sec=time.monotonic())
        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame_id
        out.drive.steering_angle = float(cmd.steering_angle)
        out.drive.steering_angle_velocity = float(cmd.steering_angle_velocity)
        out.drive.speed = float(cmd.speed)
        out.drive.acceleration = float(cmd.acceleration)
        out.drive.jerk = float(cmd.jerk)
        self.drive_pub.publish(out)


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="ARCPro RL Jetson Orin ROS 2 AckermannDriveStamped Policy Node.")
    p.add_argument("--model", type=str, required=True, help="Path to exported .onnx model or SKRL .pt checkpoint.")
    p.add_argument("--backend", type=str, choices=["onnx", "torch"], default="onnx")
    p.add_argument("--device", type=str, default="cpu", help="Torch device when --backend torch.")
    p.add_argument("--vision_mode", type=str, choices=["rgb", "yuv"], default="rgb")
    p.add_argument("--max_speed", type=float, default=1.50, help="Indoor physical speed cap [m/s].")
    p.add_argument("--max_steer", type=float, default=0.68, help="Max physical Ackermann steer angle [rad].")
    p.add_argument("--rate_hz", type=float, default=50.0)
    p.add_argument("--no_mask_map_telemetry", action="store_true", default=False)
    p.add_argument("--no_depth", action="store_true", default=False)
    return p


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    cfg = AckermannControlConfig(
        max_steering_angle_rad=float(args.max_steer),
        max_speed_mps=float(args.max_speed),
        control_dt_s=1.0 / max(float(args.rate_hz), 1.0),
        mask_map_telemetry=not args.no_mask_map_telemetry,
        require_depth=not args.no_depth,
    )
    if args.backend == "onnx":
        backend: Any = OnnxRuntimePolicyBackend(args.model)
    else:
        backend = TorchPolicyBackend(
            args.model, device=args.device, vision_mode=args.vision_mode, mask_map_telemetry=cfg.mask_map_telemetry,
        )
    controller = ARCProPolicyController(backend=backend, cfg=cfg)
    if not ROS2_POLICY_AVAILABLE:
        raise RuntimeError("ROS 2 (`rclpy` + `ackermann_msgs`) is required to run ARCProPolicyRos2Node.")
    rclpy.init()
    node = ARCProPolicyRos2Node(controller, rate_hz=args.rate_hz)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
