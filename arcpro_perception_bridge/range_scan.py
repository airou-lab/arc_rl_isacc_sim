"""Canonical 32-bin RangeScan32 data model, proximity encoding, LaserScan export & staleness watchdog.

Matches `arcproLab/mdp/depth_corridor.py` constants and shifted-exponential proximity encoding
bit-for-bit so RealSense D435i/D455, TI IWR6843/IWR1843 mmWave radar, and Dual MIPI CSI-2 stereo
all feed the exact same 32-float input tensor into `ARCProActor` (108-dim head).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict

import numpy as np

SENSOR_REALSENSE_DEPTH: int = 0
SENSOR_MMWAVE_RADAR: int = 1
SENSOR_CSI_STEREO: int = 2
SENSOR_FUSED: int = 3

NUM_BINS: int = 32
HFOV_HALF_DEG: float = 42.0
ANGLE_MIN_RAD: float = -math.radians(HFOV_HALF_DEG)  # -0.7330382858 rad (left)
ANGLE_MAX_RAD: float = math.radians(HFOV_HALF_DEG)  # +0.7330382858 rad (right)
RANGE_MIN_M: float = 0.20
RANGE_MAX_M: float = 5.00
PROXIMITY_TAU_M: float = 1.00
STALENESS_WATCHDOG_S: float = 0.100  # 100 ms sensor drop safety timeout

CANONICAL_TOPIC: str = "/arcpro/perception/range_scan_32"
COMPANION_SCAN_TOPIC: str = "/arcpro/perception/range_scan_32/scan"


def encode_range_proximity_np(
    ranges_m: np.ndarray,
    d_min_m: float = RANGE_MIN_M,
    d_max_m: float = RANGE_MAX_M,
    tau_m: float = PROXIMITY_TAU_M,
) -> np.ndarray:
    """NumPy bit-exact equivalent of `depth_corridor.encode_range_proximity()`.

    Maps metric forward range [m] to shifted-exponential proximity in `[0.0, 1.0]`:
      - `d >= d_max_m` (clear road) -> `0.0`
      - `d <= d_min_m` (bumper contact / MinZ latch) -> `1.0`
    """
    r = np.asarray(ranges_m, dtype=np.float32)
    r = np.nan_to_num(r, nan=d_max_m, posinf=d_max_m, neginf=d_max_m)
    r = np.clip(r, d_min_m, d_max_m)
    e_min = math.exp(-d_min_m / tau_m)
    e_max = math.exp(-d_max_m / tau_m)
    denom = max(e_min - e_max, 1e-8)
    prox = (np.exp(-r / tau_m) - e_max) / denom
    return np.clip(prox, 0.0, 1.0).astype(np.float32)


def bin_centers_right_rad(num_bins: int = NUM_BINS) -> np.ndarray:
    """Return 32 bin-center azimuth angles [rad] in camera-right convention (`bin 0 = -42° left`)."""
    edges = np.linspace(ANGLE_MIN_RAD, ANGLE_MAX_RAD, num_bins + 1, dtype=np.float32)
    return 0.5 * (edges[:-1] + edges[1:])


@dataclass
class RangeScan32Frame:
    """Pure-Python/NumPy mirror of `arcpro_msgs/msg/RangeScan32.msg`."""

    stamp_sec: float
    frame_id: str
    sensor_source: int
    ranges: (
        np.ndarray
    )  # (32,) float32 [m], bin 0 = left (-42 deg), bin 31 = right (+42 deg)
    radial_vel: np.ndarray  # (32,) float32 [m/s] (+ = closing)
    valid_mask: np.ndarray  # (32,) bool
    has_doppler: bool = False
    angle_min: float = ANGLE_MIN_RAD
    angle_max: float = ANGLE_MAX_RAD
    range_min: float = RANGE_MIN_M
    range_max: float = RANGE_MAX_M

    def __post_init__(self) -> None:
        self.ranges = np.asarray(self.ranges, dtype=np.float32).reshape(NUM_BINS)
        self.radial_vel = np.asarray(self.radial_vel, dtype=np.float32).reshape(
            NUM_BINS
        )
        self.valid_mask = np.asarray(self.valid_mask, dtype=bool).reshape(NUM_BINS)

    def to_proximity(self) -> np.ndarray:
        """Encode 32-bin ranges to bounded `[0.0, 1.0]` proximity vector for `ARCProActor`."""
        eff = np.where(self.valid_mask, self.ranges, self.range_max).astype(np.float32)
        return encode_range_proximity_np(
            eff,
            d_min_m=self.range_min,
            d_max_m=self.range_max,
            tau_m=PROXIMITY_TAU_M,
        )

    def mirror_lr(self) -> "RangeScan32Frame":
        """Exact bilateral L/R mirror (`bin b <-> 31 - b`) matching `ARCProActor` equivariance."""
        return RangeScan32Frame(
            stamp_sec=self.stamp_sec,
            frame_id=self.frame_id,
            sensor_source=self.sensor_source,
            ranges=self.ranges[::-1].copy(),
            radial_vel=self.radial_vel[::-1].copy(),
            valid_mask=self.valid_mask[::-1].copy(),
            has_doppler=self.has_doppler,
            angle_min=self.angle_min,
            angle_max=self.angle_max,
            range_min=self.range_min,
            range_max=self.range_max,
        )

    def is_stale(self, now_sec: float, max_age_s: float = STALENESS_WATCHDOG_S) -> bool:
        """Return True if frame age exceeds `max_age_s` (100 ms default safety watchdog)."""
        return (float(now_sec) - float(self.stamp_sec)) > float(max_age_s)

    def to_laserscan_dict(self) -> Dict[str, Any]:
        """Serialize as REP-103 `sensor_msgs/LaserScan` dict (counter-clockwise right-to-left)."""
        # REP-103 yaw increases right (-42 deg) -> left (+42 deg), which reverses left-to-right bin order
        rep103_ranges = np.where(
            self.valid_mask[::-1], self.ranges[::-1], np.inf
        ).astype(np.float32)
        angle_inc = (self.angle_max - self.angle_min) / float(NUM_BINS)
        return {
            "header": {"stamp_sec": float(self.stamp_sec), "frame_id": self.frame_id},
            "angle_min": float(self.angle_min + 0.5 * angle_inc),
            "angle_max": float(self.angle_max - 0.5 * angle_inc),
            "angle_increment": float(angle_inc),
            "time_increment": 0.0,
            "scan_time": 0.02,
            "range_min": float(self.range_min),
            "range_max": float(self.range_max),
            "ranges": rep103_ranges.tolist(),
            "intensities": self.to_proximity()[::-1].tolist(),
        }


class StalenessWatchdog:
    """Safety deceleration watchdog enforcing <= 100 ms sensor freshness on Jetson Orin."""

    def __init__(self, max_age_s: float = STALENESS_WATCHDOG_S) -> None:
        self.max_age_s = float(max_age_s)
        self._last_frame: RangeScan32Frame | None = None

    def update(self, frame: RangeScan32Frame) -> None:
        if self._last_frame is None or frame.stamp_sec >= self._last_frame.stamp_sec:
            self._last_frame = frame

    def evaluate(self, now_sec: float) -> tuple[bool, float, np.ndarray]:
        """Return `(is_healthy, throttle_scale, proximity_32)`.

        When sensor data is missing or stale (> 100 ms), returns `(False, 0.0, ones(32))`
        so the downstream drive safety gate initiates an immediate controlled stop.
        """
        if self._last_frame is None or self._last_frame.is_stale(
            now_sec, self.max_age_s
        ):
            return False, 0.0, np.ones(NUM_BINS, dtype=np.float32)
        return True, 1.0, self._last_frame.to_proximity()
