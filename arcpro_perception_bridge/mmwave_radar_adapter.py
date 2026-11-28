"""TI IWR6843 (60–64 GHz) / IWR1843 (77 GHz) mmWave Radar Adapter & RealSense Late-Fusion.

Hardware profile calibration (from M007-SPEC Section 5):
  - TI IWR6843 operates in the 60–64 GHz industrial band (NOT 77 GHz; 77 GHz counterparts are
    IWR1843 / AWR1843). Azimuth 3 dB beamwidth is ~14.3–15.0 deg (~5.4x coarser than 2.625 deg/bin)
    with sparse CFAR detections (10–64 pts/frame @ 10–30 Hz, 35–60 ms latency).
  - Applies elevation gating (`z_road in [0.04, 0.38] m`), SNR clutter filtering (`snr_db >= 10 dB`),
    angular footprint splatting (`±half_beamwidth_deg` into overlapping bins), and 100 ms tracklet
    persistence so sparse detections stay temporally stable across 50 Hz RL steps.
  - Provides `fuse_realsense_and_radar()` (`SENSOR_FUSED`): retains sharp RealSense angular ranges
    while using Radar to override close-range MinZ dropouts and populate per-bin Doppler `radial_vel[32]`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from .range_scan import (
    ANGLE_MAX_RAD,
    ANGLE_MIN_RAD,
    NUM_BINS,
    RANGE_MAX_M,
    RANGE_MIN_M,
    SENSOR_FUSED,
    SENSOR_MMWAVE_RADAR,
    STALENESS_WATCHDOG_S,
    RangeScan32Frame,
    bin_centers_right_rad,
)


@dataclass(frozen=True)
class MmWaveRadarConfig:
    """TI IWR6843 (60-64 GHz) / IWR1843 (77 GHz) CFAR filtering and angular splatting parameters."""

    model_name: str = "TI_IWR6843_60GHz"
    carrier_ghz: float = 60.0  # 60-64 GHz for IWR6843; 77.0 for IWR1843/AWR1843
    azimuth_beamwidth_deg: float = 15.0  # ~14.3-15.0 deg 3dB azimuth beamwidth
    splat_half_width_deg: float = (
        5.5  # Spread sparse CFAR point across ~4-5 adjacent bins
    )
    mount_height_ground_m: float = 0.16
    z_min_m: float = 0.04
    z_max_m: float = 0.38
    min_snr_db: float = 10.0
    tracklet_ttl_s: float = 0.100  # 100 ms tracklet persistence across 10-30 Hz sweeps
    frame_id: str = "radar_link"


class MmWaveRadarAdapter:
    """Converts sparse mmWave CFAR pointclouds `(N, 5) = [x_fwd, y_left, z_sensor, v_radial, snr_db]` to RangeScan32."""

    def __init__(self, cfg: Optional[MmWaveRadarConfig] = None) -> None:
        self.cfg = cfg or MmWaveRadarConfig()
        self._bin_centers = bin_centers_right_rad(NUM_BINS)
        # Tracklet history list of (stamp_sec, points_filtered_N4[x, y, z_road, v_close])
        self._history: List[Tuple[float, np.ndarray]] = []

    def reset(self) -> None:
        self._history.clear()

    def process_points(
        self, points_xyz_v_snr: np.ndarray, stamp_sec: float
    ) -> RangeScan32Frame:
        """Filter, persist (100 ms tracklets), and angular-splat radar points into `RangeScan32Frame`.

        Input convention per row:
          - `x_fwd` [m]: forward distance (+ ahead)
          - `y_left` [m]: REP-103 lateral coordinate (+ left, - right)
          - `z_sensor` [m]: height relative to radar mount (+ up)
          - `v_close` [m/s]: closing Doppler radial velocity (+ approaching ego)
          - `snr_db` [dB]: CFAR signal-to-noise ratio
        """
        c = self.cfg
        pts = np.asarray(points_xyz_v_snr, dtype=np.float32)
        if pts.size == 0:
            filtered = np.zeros((0, 4), dtype=np.float32)
        else:
            if pts.ndim != 2 or pts.shape[1] < 5:
                raise ValueError(
                    f"Expected shape (N, 5) [x, y, z, v_close, snr_db], got {pts.shape}"
                )
            x_fwd = pts[:, 0]
            y_left = pts[:, 1]
            z_road = c.mount_height_ground_m + pts[:, 2]
            v_close = pts[:, 3]
            snr_db = pts[:, 4]

            az_right = np.arctan2(-y_left, np.maximum(x_fwd, 1e-4))
            keep = (
                (x_fwd >= 0.08)
                & (x_fwd <= RANGE_MAX_M)
                & (z_road >= c.z_min_m)
                & (z_road <= c.z_max_m)
                & (snr_db >= c.min_snr_db)
                & (az_right >= ANGLE_MIN_RAD - math.radians(c.splat_half_width_deg))
                & (az_right <= ANGLE_MAX_RAD + math.radians(c.splat_half_width_deg))
            )
            filtered = np.column_stack(
                [x_fwd[keep], az_right[keep], z_road[keep], v_close[keep]]
            ).astype(np.float32)

        now = float(stamp_sec)
        if filtered.shape[0] > 0:
            self._history.append((now, filtered))
        # Prune expired tracklets older than tracklet_ttl_s
        self._history = [
            (ts, arr) for (ts, arr) in self._history if (now - ts) <= c.tracklet_ttl_s
        ]

        ranges = np.full(NUM_BINS, RANGE_MAX_M, dtype=np.float32)
        radial_vel = np.zeros(NUM_BINS, dtype=np.float32)
        valid_mask = np.zeros(NUM_BINS, dtype=bool)

        if self._history:
            all_pts = np.vstack([arr for _, arr in self._history])
            splat_rad = math.radians(c.splat_half_width_deg)
            for row in all_pts:
                r_pt = float(np.clip(row[0], RANGE_MIN_M, RANGE_MAX_M))
                az_pt = float(row[1])
                v_pt = float(row[3])
                # Splat across all bins within ±splat_half_width_deg
                covered = np.abs(self._bin_centers - az_pt) <= splat_rad
                if not covered.any():
                    nearest_b = int(np.argmin(np.abs(self._bin_centers - az_pt)))
                    if abs(float(self._bin_centers[nearest_b]) - az_pt) <= math.radians(
                        c.azimuth_beamwidth_deg * 0.5
                    ):
                        covered[nearest_b] = True
                for b in np.flatnonzero(covered):
                    if (not valid_mask[b]) or (r_pt < ranges[b]):
                        ranges[b] = r_pt
                        radial_vel[b] = v_pt
                        valid_mask[b] = True

        return RangeScan32Frame(
            stamp_sec=now,
            frame_id=c.frame_id,
            sensor_source=SENSOR_MMWAVE_RADAR,
            ranges=ranges,
            radial_vel=radial_vel,
            valid_mask=valid_mask,
            has_doppler=True,
        )


def fuse_realsense_and_radar(
    rs_frame: RangeScan32Frame,
    radar_frame: Optional[RangeScan32Frame],
    max_skew_s: float = STALENESS_WATCHDOG_S,
    radar_close_override_m: float = 0.45,
) -> RangeScan32Frame:
    """Late-fuse sharp RealSense 32-bin geometry with TI mmWave Doppler & close-range backup.

    Rules:
      1. Retain crisp `2.625 deg` RealSense `ranges[b]` wherever RealSense has a valid return.
      2. If Radar detects a close-range obstacle (`< radar_close_override_m`, i.e. inside RealSense MinZ
         blind zone) or strictly closer valid return, take `min(rs_range, radar_range)`.
      3. Attach per-bin Radar Doppler `radial_vel[32]` whenever Radar is fresh (`|dt| <= max_skew_s`).
    """
    if (
        radar_frame is None
        or abs(rs_frame.stamp_sec - radar_frame.stamp_sec) > max_skew_s
    ):
        return rs_frame

    ranges = rs_frame.ranges.copy()
    valid = rs_frame.valid_mask.copy()
    radial_vel = np.zeros(NUM_BINS, dtype=np.float32)

    for b in range(NUM_BINS):
        if radar_frame.valid_mask[b]:
            r_rad = float(radar_frame.ranges[b])
            radial_vel[b] = float(radar_frame.radial_vel[b])
            if (not valid[b] and r_rad <= radar_close_override_m) or (
                valid[b] and r_rad < ranges[b] and r_rad <= radar_close_override_m
            ):
                ranges[b] = r_rad
                valid[b] = True

    return RangeScan32Frame(
        stamp_sec=max(rs_frame.stamp_sec, radar_frame.stamp_sec),
        frame_id=rs_frame.frame_id,
        sensor_source=SENSOR_FUSED,
        ranges=ranges,
        radial_vel=radial_vel,
        valid_mask=valid,
        has_doppler=bool(radar_frame.has_doppler),
    )
