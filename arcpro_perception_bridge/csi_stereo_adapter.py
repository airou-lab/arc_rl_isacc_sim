"""Dual MIPI CSI-2 Global-Shutter Stereo / Mono Adapter for Jetson Orin (`isaac_ros_argus_camera`).

Hardware profile calibration (from M007-SPEC Section 5):
  - Raw MIPI CSI-2 VI/DMA capture to Jetson Orin NVMM takes `< 2–3 ms`.
  - Full photon -> Argus ISP -> VPI / Isaac ROS ESS stereo disparity -> 32-bin corridor slicer
    runs in `~6–15 ms` end-to-end at `60–120 FPS` with zero CPU copies (NITROS/NVMM into TensorRT
    `ARCProActor`).
  - Converts rectified disparity maps (`Z = f_x * baseline_m / disparity`) or direct metric depth maps
    using the exact same chassis-frame slope-filtered 32-bin projection as `depth_corridor.py`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from .range_scan import (
    RANGE_MAX_M,
    SENSOR_CSI_STEREO,
    RangeScan32Frame,
)
from .realsense_adapter import RealSenseCorridorAdapter, RealSenseDepthConfig


@dataclass(frozen=True)
class CsiStereoConfig:
    """Rectified Dual MIPI CSI-2 stereo intrinsics, baseline, and mount geometry."""

    width: int = 424
    height: int = 240
    fx: float = 213.0
    fy: float = 213.0
    cx: float = 211.5
    cy: float = 119.5
    baseline_m: float = 0.060  # 60 mm stereo baseline (e.g. dual IMX296/AR0234)
    min_disparity_px: float = 1.5
    camera_height_ground_m: float = 0.257
    camera_pitch_rad: float = math.radians(15.0)
    frame_id: str = "csi_stereo_left_optical_frame"


class CsiStereoAdapter:
    """Converts Jetson Orin VPI/ESS disparity maps or metric depth tensors into `RangeScan32Frame`."""

    def __init__(self, cfg: Optional[CsiStereoConfig] = None) -> None:
        self.cfg = cfg or CsiStereoConfig()
        c = self.cfg
        self._slicer = RealSenseCorridorAdapter(
            RealSenseDepthConfig(
                width=c.width,
                height=c.height,
                fx=c.fx,
                fy=c.fy,
                cx=c.cx,
                cy=c.cy,
                depth_scale_m_per_unit=1.0,
                camera_height_ground_m=c.camera_height_ground_m,
                camera_pitch_rad=c.camera_pitch_rad,
                min_z_m=0.18,
                frame_id=c.frame_id,
            )
        )

    def disparity_to_depth(self, disparity_px: np.ndarray) -> np.ndarray:
        """Convert rectified disparity [px] to metric depth [m] (`Z = fx * B / d`), invalid -> 0.0."""
        c = self.cfg
        disp = np.asarray(disparity_px, dtype=np.float32)
        disp = np.nan_to_num(disp, nan=0.0, posinf=0.0, neginf=0.0)
        valid = disp >= float(c.min_disparity_px)
        depth_m = np.zeros_like(disp, dtype=np.float32)
        depth_m[valid] = (float(c.fx) * float(c.baseline_m)) / disp[valid]
        depth_m[depth_m > RANGE_MAX_M] = 0.0
        return depth_m

    def process_disparity(
        self, disparity_px: np.ndarray, stamp_sec: float
    ) -> RangeScan32Frame:
        """Convert rectified stereo disparity map `(H, W)` into `RangeScan32Frame(SENSOR_CSI_STEREO)`."""
        depth_m = self.disparity_to_depth(disparity_px)
        return self.process_depth(depth_m, stamp_sec=stamp_sec)

    def process_depth(self, depth_m: np.ndarray, stamp_sec: float) -> RangeScan32Frame:
        """Convert metric depth map `(H, W)` from NVMM/ESS into `RangeScan32Frame(SENSOR_CSI_STEREO)`."""
        frame = self._slicer.process_depth_image(depth_m, stamp_sec=stamp_sec)
        frame.sensor_source = SENSOR_CSI_STEREO
        frame.frame_id = self.cfg.frame_id
        return frame
