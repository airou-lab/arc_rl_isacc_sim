"""Optional ROS 2 (`rclpy`) Node Wrapper for ARCPro Perception Bridge.

Publishes `/arcpro/perception/range_scan_32` and RViz2 companion `/arcpro/perception/range_scan_32/scan`
using `SensorDataQoS` (`BEST_EFFORT`, `VOLATILE`, `KEEP_LAST`, `depth=1`) with the 100 ms staleness
watchdog. Gracefully importable on pure-CPU dev hosts without ROS 2 installed.
"""

from __future__ import annotations

import time
from typing import Any, Dict, Optional

import numpy as np

from .csi_stereo_adapter import CsiStereoAdapter
from .mmwave_radar_adapter import MmWaveRadarAdapter, fuse_realsense_and_radar
from .range_scan import (
    CANONICAL_TOPIC,
    COMPANION_SCAN_TOPIC,
    STALENESS_WATCHDOG_S,
    RangeScan32Frame,
    StalenessWatchdog,
)
from .realsense_adapter import RealSenseCorridorAdapter

try:
    import rclpy
    from rclpy.node import Node as _RclpyNode
    from rclpy.qos import QoSPresetProfiles

    ROS2_AVAILABLE = True
except ImportError:
    rclpy = None  # type: ignore[assignment]
    _RclpyNode = object  # type: ignore[misc,assignment]
    QoSPresetProfiles = None  # type: ignore[assignment]
    ROS2_AVAILABLE = False


SENSOR_DATA_QOS_SPEC: Dict[str, Any] = {
    "reliability": "BEST_EFFORT",
    "durability": "VOLATILE",
    "history": "KEEP_LAST",
    "depth": 1,
    "canonical_topic": CANONICAL_TOPIC,
    "companion_scan_topic": COMPANION_SCAN_TOPIC,
    "staleness_watchdog_s": STALENESS_WATCHDOG_S,
}


class PerceptionBridgePipeline:
    """Backend-agnostic controller orchestrating RealSense, mmWave Radar, CSI Stereo & Watchdog."""

    def __init__(
        self,
        backend: str = "realsense",
        enable_radar_fusion: bool = False,
        watchdog_s: float = STALENESS_WATCHDOG_S,
    ) -> None:
        self.backend = backend.lower().strip()
        self.enable_radar_fusion = bool(enable_radar_fusion)
        self.realsense = RealSenseCorridorAdapter()
        self.radar = MmWaveRadarAdapter()
        self.csi = CsiStereoAdapter()
        self.watchdog = StalenessWatchdog(max_age_s=watchdog_s)
        self._latest_radar: Optional[RangeScan32Frame] = None
        self._latest_frame: Optional[RangeScan32Frame] = None

    def ingest_radar_points(
        self, points_xyz_v_snr: np.ndarray, stamp_sec: Optional[float] = None
    ) -> RangeScan32Frame:
        ts = time.monotonic() if stamp_sec is None else float(stamp_sec)
        frame = self.radar.process_points(points_xyz_v_snr, stamp_sec=ts)
        self._latest_radar = frame
        if self.backend == "radar":
            self._latest_frame = frame
            self.watchdog.update(frame)
        return frame

    def ingest_depth_image(
        self, depth_img: np.ndarray, stamp_sec: Optional[float] = None
    ) -> RangeScan32Frame:
        ts = time.monotonic() if stamp_sec is None else float(stamp_sec)
        if self.backend == "csi_stereo":
            frame = self.csi.process_depth(depth_img, stamp_sec=ts)
        else:
            frame = self.realsense.process_depth_image(depth_img, stamp_sec=ts)
        if self.enable_radar_fusion and self._latest_radar is not None:
            frame = fuse_realsense_and_radar(frame, self._latest_radar)
        self._latest_frame = frame
        self.watchdog.update(frame)
        return frame

    def ingest_csi_disparity(
        self, disparity_px: np.ndarray, stamp_sec: Optional[float] = None
    ) -> RangeScan32Frame:
        ts = time.monotonic() if stamp_sec is None else float(stamp_sec)
        frame = self.csi.process_disparity(disparity_px, stamp_sec=ts)
        if self.enable_radar_fusion and self._latest_radar is not None:
            frame = fuse_realsense_and_radar(frame, self._latest_radar)
        self._latest_frame = frame
        self.watchdog.update(frame)
        return frame

    def get_policy_depth_input(
        self, now_sec: Optional[float] = None
    ) -> tuple[bool, float, np.ndarray]:
        """Return `(healthy, throttle_scale, proximity_32)` guarded by the 100 ms watchdog."""
        ts = time.monotonic() if now_sec is None else float(now_sec)
        return self.watchdog.evaluate(ts)
