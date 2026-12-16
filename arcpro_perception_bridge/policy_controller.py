"""Pure-CPU Onboard Policy Inference & Ackermann Safety Controller for Physical F1Tenth / Jetson Orin.

Consumes ONLY onboard sensors (front-bumper RGB, 32-bin `/arcpro/perception/range_scan_32`,
wheel odometry speed & IMU yaw rate, plus optional high-level `turn_token`/`go_signal`),
enforces strict privileged/map-telemetry masking (`slots 5, 6, 7, 8, 9, 10, 11 == 0.0`),
and translates normalized `ARCProActor` `[steer, drive]` outputs into physical
`AckermannDriveStamped` commands guarded by E-stop and multi-sensor staleness watchdogs.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any, Callable, Protocol, Sequence

import cv2
import numpy as np

from .range_scan import NUM_BINS, STALENESS_WATCHDOG_S
from .ros2_node import PerceptionBridgePipeline

TELEMETRY_DIM: int = 12
ALWAYS_MASKED_SLOTS: tuple[int, ...] = (5, 6, 8, 9, 11)
INDOOR_MAP_MASKED_SLOTS: tuple[int, ...] = (7, 10)


@dataclass(frozen=True)
class AckermannControlConfig:
    """Physical F1Tenth kinematics & Jetson safety limits matching IsaacLab `actions.py`."""

    wheelbase_m: float = 0.33
    max_steering_angle_rad: float = 0.68
    wheel_radius_m: float = 0.05
    drive_scale_rad_s: float = 20.0
    drive_offset_rad_s: float = 20.0
    max_speed_mps: float = 1.50
    steer_rate_limit_rad_s: float = 4.50
    control_dt_s: float = 0.02
    camera_watchdog_s: float = 0.150
    depth_watchdog_s: float = STALENESS_WATCHDOG_S
    odom_watchdog_s: float = 0.200
    mask_map_telemetry: bool = True
    require_depth: bool = True
    require_odom: bool = True


@dataclass(frozen=True)
class AckermannCommand:
    """Pure-Python mirror of `ackermann_msgs/msg/AckermannDrive` + diagnostic state."""

    steering_angle: float
    steering_angle_velocity: float
    speed: float
    acceleration: float
    jerk: float
    raw_steer: float
    raw_drive: float
    safe_stopped: bool
    stop_reason: str = ""


class PolicyBackend(Protocol):
    """Inference protocol implemented by ONNX Runtime, PyTorch, or TensorRT backends."""

    def infer(self, rgb_01: np.ndarray, telemetry: np.ndarray, depth_bins: np.ndarray) -> tuple[float, float]: ...


def prepare_rgb_nchw_01(rgb_hwc: np.ndarray) -> np.ndarray:
    """Resize/convert raw camera RGB `(H, W, 3)` uint8 or float to `(1, 3, 224, 224)` float32 `[0, 1]`."""
    arr = np.asarray(rgb_hwc)
    if arr.ndim == 4:
        arr = arr[0]
    if arr.ndim != 3:
        raise ValueError(f"Expected 3D RGB image, got shape {arr.shape}")
    if arr.shape[0] == 3 and arr.shape[-1] != 3:
        arr = np.transpose(arr, (1, 2, 0))
    if arr.shape[-1] > 3:
        arr = arr[..., :3]
    if arr.shape[0] != 224 or arr.shape[1] != 224:
        arr = cv2.resize(arr, (224, 224), interpolation=cv2.INTER_AREA)
    f = arr.astype(np.float32, copy=False)
    if arr.dtype == np.uint8 or (f.size > 0 and float(np.nanmax(f)) > 1.5):
        f = f * (1.0 / 255.0)
    f = np.clip(np.nan_to_num(f, nan=0.0, posinf=1.0, neginf=0.0), 0.0, 1.0)
    return np.ascontiguousarray(np.transpose(f, (2, 0, 1))[None, ...], dtype=np.float32)


def build_onboard_telemetry(
    *,
    turn_token: float = 0.0,
    go_signal: float = 1.0,
    pass_cmd: float = 0.0,
    speed_mps: float = 0.0,
    yaw_rate_rad_s: float = 0.0,
    lat_vel_b: float = 0.0,
    lookahead_kappa: float = 0.0,
    mask_map_telemetry: bool = True,
) -> np.ndarray:
    """Build `(1, 12)` onboard telemetry with privileged (and indoor map) slots strictly zeroed."""
    tel = np.zeros((1, TELEMETRY_DIM), dtype=np.float32)
    tel[0, 0] = float(np.clip(turn_token, -1.0, 1.0))
    tel[0, 1] = 1.0 if float(go_signal) > 0.5 else 0.0
    tel[0, 2] = float(np.clip(pass_cmd, -1.0, 1.0))
    tel[0, 3] = float(max(0.0, speed_mps))
    tel[0, 4] = float(yaw_rate_rad_s)
    if not mask_map_telemetry:
        tel[0, 7] = float(np.clip(lat_vel_b, -2.0, 2.0))
        tel[0, 10] = float(lookahead_kappa)
    for idx in ALWAYS_MASKED_SLOTS:
        tel[0, idx] = 0.0
    if mask_map_telemetry:
        for idx in INDOOR_MAP_MASKED_SLOTS:
            tel[0, idx] = 0.0
    return np.nan_to_num(tel, nan=0.0, posinf=0.0, neginf=0.0)


def actions_to_ackermann(
    raw_steer: float,
    raw_drive: float,
    cfg: AckermannControlConfig,
    *,
    go_signal: float = 1.0,
    e_stop: bool = False,
    watchdog_healthy: bool = True,
    stop_reason: str = "",
    prev_steer_rad: float | None = None,
) -> AckermannCommand:
    """Map normalized `[-1, 1]` `[steer, drive]` to safe physical `AckermannCommand`."""
    if not (math.isfinite(raw_steer) and math.isfinite(raw_drive)):
        return AckermannCommand(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, True, "non_finite_action")

    rs = float(np.clip(raw_steer, -1.0, 1.0))
    rd = float(np.clip(raw_drive, -1.0, 1.0))
    target_steer = rs * float(cfg.max_steering_angle_rad)
    if prev_steer_rad is not None and cfg.steer_rate_limit_rad_s > 0.0 and cfg.control_dt_s > 0.0:
        max_delta = float(cfg.steer_rate_limit_rad_s) * float(cfg.control_dt_s)
        target_steer = float(np.clip(target_steer, prev_steer_rad - max_delta, prev_steer_rad + max_delta))
    target_steer = float(np.clip(target_steer, -cfg.max_steering_angle_rad, cfg.max_steering_angle_rad))
    steer_vel = 0.0 if prev_steer_rad is None else (target_steer - prev_steer_rad) / max(cfg.control_dt_s, 1e-4)

    if e_stop:
        return AckermannCommand(target_steer, steer_vel, 0.0, 0.0, 0.0, rs, -1.0, True, "e_stop")
    if not watchdog_healthy:
        return AckermannCommand(target_steer, steer_vel, 0.0, 0.0, 0.0, rs, -1.0, True, stop_reason or "sensor_stale")
    if float(go_signal) <= 0.5:
        return AckermannCommand(target_steer, steer_vel, 0.0, 0.0, 0.0, rs, -1.0, True, "red_go_signal")

    wheel_rad_s = max(0.0, float(cfg.drive_offset_rad_s) + float(cfg.drive_scale_rad_s) * rd)
    speed_mps = min(wheel_rad_s * float(cfg.wheel_radius_m), float(cfg.max_speed_mps))
    return AckermannCommand(
        steering_angle=target_steer,
        steering_angle_velocity=steer_vel,
        speed=float(max(0.0, speed_mps)),
        acceleration=0.0,
        jerk=0.0,
        raw_steer=rs,
        raw_drive=rd,
        safe_stopped=False,
        stop_reason="",
    )


class CallablePolicyBackend:
    """Lightweight backend wrapping any `(rgb_01, telemetry, depth_bins) -> (steer, drive)` callable."""

    def __init__(self, fn: Callable[[np.ndarray, np.ndarray, np.ndarray], Sequence[float]]) -> None:
        self._fn = fn

    def infer(self, rgb_01: np.ndarray, telemetry: np.ndarray, depth_bins: np.ndarray) -> tuple[float, float]:
        out = self._fn(rgb_01, telemetry, depth_bins)
        return float(out[0]), float(out[1])


class OnnxRuntimePolicyBackend:
    """ONNX Runtime inference backend (Jetson Orin CUDA/TensorRT EP or host CPU EP)."""

    def __init__(self, onnx_path: str, providers: Sequence[str] | None = None) -> None:
        import onnxruntime as ort  # type: ignore[import-not-found]

        avail = ort.get_available_providers()
        chosen = list(providers) if providers else [p for p in ("TensorrtExecutionProvider", "CUDAExecutionProvider", "CPUExecutionProvider") if p in avail] or ["CPUExecutionProvider"]
        self.session = ort.InferenceSession(onnx_path, providers=chosen)
        self.input_names = [i.name for i in self.session.get_inputs()]

    def infer(self, rgb_01: np.ndarray, telemetry: np.ndarray, depth_bins: np.ndarray) -> tuple[float, float]:
        feed: dict[str, np.ndarray] = {self.input_names[0]: rgb_01, self.input_names[1]: telemetry}
        if len(self.input_names) >= 3:
            feed[self.input_names[2]] = depth_bins.reshape(1, -1).astype(np.float32, copy=False)
        out = self.session.run(None, feed)[0]
        return float(out[0, 0]), float(out[0, 1])


class TorchPolicyBackend:
    """PyTorch fallback inference backend wrapping `ARCProDeployModule` directly from `.pt`."""

    def __init__(self, ckpt_path: str, *, device: str = "cpu", vision_mode: str = "rgb", mask_map_telemetry: bool = True) -> None:
        import torch
        from arcproLab.scripts.export_actor_onnx import build_deploy_module_from_checkpoint

        self._torch = torch
        self.device = device
        self.module, _, self.depth_bins = build_deploy_module_from_checkpoint(
            ckpt_path, vision_mode=vision_mode, mask_map_telemetry=mask_map_telemetry, device=device,
        )

    def infer(self, rgb_01: np.ndarray, telemetry: np.ndarray, depth_bins: np.ndarray) -> tuple[float, float]:
        t = self._torch
        with t.no_grad():
            r_t = t.from_numpy(rgb_01).to(self.device)
            tel_t = t.from_numpy(telemetry).to(self.device)
            if self.depth_bins > 0:
                d_t = t.from_numpy(depth_bins.reshape(1, -1)).to(self.device, dtype=t.float32)
                out = self.module(r_t, tel_t, d_t)
            else:
                out = self.module(r_t, tel_t)
        return float(out[0, 0].item()), float(out[0, 1].item())


class ARCProPolicyController:
    """Stateful real-time onboard controller combining sensor watchdogs, perception bridge & policy."""

    def __init__(
        self,
        backend: PolicyBackend,
        cfg: AckermannControlConfig | None = None,
        perception: PerceptionBridgePipeline | None = None,
    ) -> None:
        self.backend = backend
        self.cfg = cfg if cfg is not None else AckermannControlConfig()
        self.perception = perception if perception is not None else PerceptionBridgePipeline(watchdog_s=self.cfg.depth_watchdog_s)
        self._rgb_nchw: np.ndarray | None = None
        self._rgb_stamp: float | None = None
        self._speed_mps: float = 0.0
        self._yaw_rate_rad_s: float = 0.0
        self._odom_stamp: float | None = None
        self._turn_token: float = 0.0
        self._go_signal: float = 1.0
        self._pass_cmd: float = 0.0
        self._e_stop: bool = False
        self._prev_steer_rad: float | None = None

    def update_rgb(self, rgb_hwc: np.ndarray, stamp_sec: float | None = None) -> None:
        self._rgb_nchw = prepare_rgb_nchw_01(rgb_hwc)
        self._rgb_stamp = time.monotonic() if stamp_sec is None else float(stamp_sec)

    def update_depth_image(self, depth_img: np.ndarray, stamp_sec: float | None = None) -> None:
        self.perception.ingest_depth_image(depth_img, stamp_sec=stamp_sec)

    def update_range_scan(self, frame: Any) -> None:
        self.perception.watchdog.update(frame)

    def update_odom(self, speed_mps: float, yaw_rate_rad_s: float, stamp_sec: float | None = None) -> None:
        self._speed_mps = float(speed_mps)
        self._yaw_rate_rad_s = float(yaw_rate_rad_s)
        self._odom_stamp = time.monotonic() if stamp_sec is None else float(stamp_sec)

    def set_commands(self, *, turn_token: float | None = None, go_signal: float | None = None, pass_cmd: float | None = None, e_stop: bool | None = None) -> None:
        if turn_token is not None:
            self._turn_token = float(turn_token)
        if go_signal is not None:
            self._go_signal = float(go_signal)
        if pass_cmd is not None:
            self._pass_cmd = float(pass_cmd)
        if e_stop is not None:
            self._e_stop = bool(e_stop)

    def step(self, now_sec: float | None = None) -> AckermannCommand:
        ts = time.monotonic() if now_sec is None else float(now_sec)
        if self._e_stop:
            cmd = actions_to_ackermann(0.0, -1.0, self.cfg, e_stop=True, prev_steer_rad=self._prev_steer_rad)
            self._prev_steer_rad = cmd.steering_angle
            return cmd

        if self._rgb_nchw is None or self._rgb_stamp is None or (ts - self._rgb_stamp) > self.cfg.camera_watchdog_s:
            cmd = actions_to_ackermann(0.0, -1.0, self.cfg, watchdog_healthy=False, stop_reason="camera_stale", prev_steer_rad=self._prev_steer_rad)
            self._prev_steer_rad = cmd.steering_angle
            return cmd

        if self.cfg.require_odom and (self._odom_stamp is None or (ts - self._odom_stamp) > self.cfg.odom_watchdog_s):
            cmd = actions_to_ackermann(0.0, -1.0, self.cfg, watchdog_healthy=False, stop_reason="odom_stale", prev_steer_rad=self._prev_steer_rad)
            self._prev_steer_rad = cmd.steering_angle
            return cmd

        depth_ok, _, prox_32 = self.perception.get_policy_depth_input(now_sec=ts)
        if self.cfg.require_depth and not depth_ok:
            cmd = actions_to_ackermann(0.0, -1.0, self.cfg, watchdog_healthy=False, stop_reason="depth_stale", prev_steer_rad=self._prev_steer_rad)
            self._prev_steer_rad = cmd.steering_angle
            return cmd
        if not self.cfg.require_depth and not depth_ok:
            prox_32 = np.zeros((NUM_BINS,), dtype=np.float32)

        tel = build_onboard_telemetry(
            turn_token=self._turn_token,
            go_signal=self._go_signal,
            pass_cmd=self._pass_cmd,
            speed_mps=self._speed_mps,
            yaw_rate_rad_s=self._yaw_rate_rad_s,
            mask_map_telemetry=self.cfg.mask_map_telemetry,
        )
        raw_steer, raw_drive = self.backend.infer(self._rgb_nchw, tel, prox_32.reshape(1, NUM_BINS))
        cmd = actions_to_ackermann(
            raw_steer,
            raw_drive,
            self.cfg,
            go_signal=self._go_signal,
            e_stop=self._e_stop,
            watchdog_healthy=True,
            prev_steer_rad=self._prev_steer_rad,
        )
        self._prev_steer_rad = cmd.steering_angle
        return cmd
