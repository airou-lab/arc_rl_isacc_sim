"""Intel RealSense D435i / D455 16UC1 Depth-to-RangeScan32 Adapter with Temporal MinZ Latch.

Hardware profile calibration (from M007-SPEC Section 5):
  - D435i (50 mm baseline): HFOV ~87 deg, MinZ ~0.18 m @ 848x480 (`align_depth:=False`, `16UC1` mm).
  - D455  (95 mm baseline): HFOV ~86 deg, MinZ ~0.18 m @ 424x240 or ~0.35 m @ 848x480.
  - Uses chassis-frame unprojection + vertical surface slope filter (`dz > tan(45 deg)*|dx| + 0.008 m`)
    matching `arcproLab/mdp/depth_corridor.py` so both flat asphalt and ±26.7° hill ramps are rejected.
  - Temporal MinZ Latch: if angular bin `b` observed a valid obstacle `< min_z_m + 0.10 m` at `t - 1`
    and drops to `> 80%` invalid-zero pixels at `t` (object entered stereo blind zone), latches
    `ranges[b] = range_min` for up to `latch_hold_frames` frames so approaching obstacles never vanish.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from .range_scan import (
    HFOV_HALF_DEG,
    NUM_BINS,
    RANGE_MAX_M,
    RANGE_MIN_M,
    SENSOR_REALSENSE_DEPTH,
    RangeScan32Frame,
)


@dataclass(frozen=True)
class RealSenseDepthConfig:
    """Intrinsic + extrinsic parameters for RealSense D435i/D455 corridor slicing."""

    width: int = 424
    height: int = 240
    fx: float = 213.0  # ~87 deg HFOV at 424 px wide
    fy: float = 213.0
    cx: float = 211.5
    cy: float = 119.5
    depth_scale_m_per_unit: float = 0.001  # 16UC1 millimeters -> meters
    camera_height_ground_m: float = 0.257
    camera_pitch_rad: float = math.radians(15.0)
    min_z_m: float = 0.20  # 0.18m D435i / D455@424x240; 0.35m D455@848x480
    z_min_m: float = 0.04
    z_ceil_base_m: float = 0.30
    z_ceil_ramp_tan: float = math.tan(math.radians(28.0))
    slope_row_stride: int = (
        0  # 0 = auto-scale (~1.6 deg angular stride: max(2, round(fy * 0.028)))
    )
    slope_tan_thresh: float = 1.0  # tan(45 deg)
    slope_eps_z_m: float = 0.002
    order_stat_k: int = 2  # 2nd-smallest valid range per bin
    latch_margin_m: float = 0.10
    latch_zero_frac_thresh: float = 0.80
    latch_hold_frames: int = 10
    frame_id: str = "camera_depth_optical_frame"


class RealSenseCorridorAdapter:
    """Stateful RealSense D435i/D455 depth-to-RangeScan32 converter with Temporal MinZ Latch."""

    def __init__(self, cfg: Optional[RealSenseDepthConfig] = None) -> None:
        self.cfg = cfg or RealSenseDepthConfig()
        c = self.cfg
        self._stride = (
            int(c.slope_row_stride)
            if int(c.slope_row_stride) > 0
            else max(2, int(round(c.fy * 0.028)))
        )
        # Precompute 1D unprojection rays matching depth_corridor.py exactly
        rows = np.arange(c.height, dtype=np.float32)
        cols = np.arange(c.width, dtype=np.float32)
        alpha_x = (cols - c.cx) / c.fx  # + = image right
        alpha_y = (rows - c.cy) / c.fy  # + = image down
        cos_p = math.cos(c.camera_pitch_rad)
        sin_p = math.sin(c.camera_pitch_rad)
        self._a_x = (cos_p - alpha_y * sin_p).astype(np.float32)  # (H,)
        self._a_z = (sin_p + alpha_y * cos_p).astype(np.float32)  # (H,)
        self._alpha_x = alpha_x.astype(np.float32)  # (W,)

        # Precompute exact left-to-right azimuth bin map (H_eff, W)
        h_eff = c.height - self._stride
        a_x_eff = np.maximum(self._a_x[:h_eff, None], 1e-4)
        az = np.arctan2(self._alpha_x[None, :], a_x_eff)
        half_rad = math.radians(HFOV_HALF_DEG)
        in_fov = (az >= -half_rad) & (az <= half_rad)
        bin_map = np.floor((az + half_rad) / (2.0 * half_rad) * NUM_BINS).astype(
            np.int32
        )
        bin_map = np.clip(bin_map, 0, NUM_BINS - 1)
        self._bin_map = np.where(in_fov, bin_map, -1)
        # Precompute per-bin pixel indices for fast vectorized extraction
        flat_bins = self._bin_map.reshape(-1)
        self._bin_indices = [np.flatnonzero(flat_bins == b) for b in range(NUM_BINS)]

        # Temporal MinZ Latch state
        self._prev_ranges = np.full(NUM_BINS, RANGE_MAX_M, dtype=np.float32)
        self._prev_valid = np.zeros(NUM_BINS, dtype=bool)
        self._latch_rem = np.zeros(NUM_BINS, dtype=np.int32)

    def reset_latch(self) -> None:
        self._prev_ranges.fill(RANGE_MAX_M)
        self._prev_valid.fill(False)
        self._latch_rem.fill(0)

    def process_depth_image(
        self, depth_img: np.ndarray, stamp_sec: float
    ) -> RangeScan32Frame:
        """Convert a `(H, W)` `uint16` (16UC1 mm) or `float32` [m] depth image into `RangeScan32Frame`."""
        c = self.cfg
        arr = np.asarray(depth_img)
        if arr.ndim == 3 and arr.shape[-1] == 1:
            arr = arr[..., 0]
        if arr.shape != (c.height, c.width):
            raise ValueError(
                f"Expected depth shape {(c.height, c.width)}, got {arr.shape}"
            )
        if arr.dtype == np.uint16:
            d_m = arr.astype(np.float32) * float(c.depth_scale_m_per_unit)
        else:
            d_m = arr.astype(np.float32)
        d_m = np.nan_to_num(d_m, nan=0.0, posinf=0.0, neginf=0.0)

        s = self._stride
        valid_raw = (d_m > 0.05) & (d_m < RANGE_MAX_M)
        x_fwd = d_m * self._a_x[:, None]
        z_road = c.camera_height_ground_m - d_m * self._a_z[:, None]

        x_top = x_fwd[:-s, :]
        z_top = z_road[:-s, :]
        x_bot = x_fwd[s:, :]
        z_bot = z_road[s:, :]
        v_pair = valid_raw[:-s, :] & valid_raw[s:, :]

        dz = z_top - z_bot
        dx_abs = np.abs(x_top - x_bot)
        is_vertical = dz > (c.slope_tan_thresh * dx_abs + c.slope_eps_z_m)
        z_ceil = c.z_ceil_base_m + np.maximum(x_top, 0.0) * c.z_ceil_ramp_tan
        in_height = (z_top >= c.z_min_m) & (z_top <= z_ceil)
        obs_valid = v_pair & is_vertical & in_height & (x_top > 0.05)

        x_flat = np.where(obs_valid, x_top, RANGE_MAX_M).reshape(-1)
        zero_flat = (d_m[:-s, :] <= 0.05).reshape(-1)

        ranges = np.full(NUM_BINS, RANGE_MAX_M, dtype=np.float32)
        valid_mask = np.zeros(NUM_BINS, dtype=bool)
        k_ord = max(1, int(c.order_stat_k))

        for b, idxs in enumerate(self._bin_indices):
            if idxs.size == 0:
                continue
            vals = x_flat[idxs]
            valid_vals = vals[vals < RANGE_MAX_M]
            zero_frac = float(zero_flat[idxs].mean())
            if valid_vals.size >= k_ord:
                # 2nd-smallest order statistic rejects single-pixel stereo speckle
                part = np.partition(valid_vals, k_ord - 1)
                r_b = float(np.clip(part[k_ord - 1], RANGE_MIN_M, RANGE_MAX_M))
                ranges[b] = r_b
                valid_mask[b] = True
                self._latch_rem[b] = 0
            else:
                # Temporal MinZ Latch check
                was_near = self._prev_valid[b] and (
                    self._prev_ranges[b] < (c.min_z_m + c.latch_margin_m)
                )
                if (
                    was_near or self._latch_rem[b] > 0
                ) and zero_frac >= c.latch_zero_frac_thresh:
                    if self._latch_rem[b] <= 0:
                        self._latch_rem[b] = int(c.latch_hold_frames)
                    else:
                        self._latch_rem[b] -= 1
                    ranges[b] = RANGE_MIN_M
                    valid_mask[b] = True
                else:
                    self._latch_rem[b] = 0

        self._prev_ranges = ranges.copy()
        self._prev_valid = valid_mask.copy()
        return RangeScan32Frame(
            stamp_sec=float(stamp_sec),
            frame_id=c.frame_id,
            sensor_source=SENSOR_REALSENSE_DEPTH,
            ranges=ranges,
            radial_vel=np.zeros(NUM_BINS, dtype=np.float32),
            valid_mask=valid_mask,
            has_doppler=False,
        )
