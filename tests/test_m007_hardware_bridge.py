#!/usr/bin/env python3
"""Pure-CPU Contract Suite for M007 Phase 04: Sensor-Agnostic Hardware Bridge (`arcpro_perception_bridge/`)."""

from __future__ import annotations

import math
import os
import sys

import numpy as np
import pytest
import torch

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT_DIR not in sys.path:
    sys.path.insert(0, ROOT_DIR)

from arcpro_perception_bridge import (  # noqa: E402
    CANONICAL_TOPIC,
    NUM_BINS,
    RANGE_MAX_M,
    RANGE_MIN_M,
    SENSOR_CSI_STEREO,
    SENSOR_DATA_QOS_SPEC,
    SENSOR_FUSED,
    SENSOR_MMWAVE_RADAR,
    SENSOR_REALSENSE_DEPTH,
    CsiStereoAdapter,
    MmWaveRadarAdapter,
    PerceptionBridgePipeline,
    RealSenseCorridorAdapter,
    RealSenseDepthConfig,
    StalenessWatchdog,
    encode_range_proximity_np,
    fuse_realsense_and_radar,
)
from arcproLab.mdp.depth_corridor import encode_range_proximity  # noqa: E402

pytestmark = pytest.mark.cpu


def _synthesize_flat_and_box_depth_mm(
    cfg: RealSenseDepthConfig,
    box_dist_m: float | None = None,
    box_az_col_slice: slice = slice(195, 230),
) -> np.ndarray:
    """Synthesize realistic 16UC1 mm RealSense depth image of flat road + optional vertical opponent box."""
    rows = np.arange(cfg.height, dtype=np.float32)
    alpha_y = (rows - cfg.cy) / cfg.fy
    a_z = math.sin(cfg.camera_pitch_rad) + alpha_y * math.cos(cfg.camera_pitch_rad)
    # Flat asphalt: z_road = h_cam - d * a_z = 0  =>  d = h_cam / a_z (for a_z > 0)
    d_flat = np.where(
        a_z > 1e-3, cfg.camera_height_ground_m / np.maximum(a_z, 1e-3), 0.0
    )
    d_flat = np.where((d_flat > 0.05) & (d_flat < 8.0), d_flat, 0.0)
    depth_m = np.repeat(d_flat[:, None], cfg.width, axis=1).astype(np.float32)

    if box_dist_m is not None:
        # Place a 0.17m-tall vertical F1Tenth rear face at forward distance box_dist_m
        a_x = math.cos(cfg.camera_pitch_rad) - alpha_y * math.sin(cfg.camera_pitch_rad)
        d_box = box_dist_m / np.maximum(a_x, 1e-3)
        z_box = cfg.camera_height_ground_m - d_box * a_z
        row_mask = (z_box >= 0.04) & (z_box <= 0.21) & (a_x > 0.1)
        for r in np.flatnonzero(row_mask):
            depth_m[r, box_az_col_slice] = d_box[r]

    return np.clip(np.round(depth_m * 1000.0), 0, 65535).astype(np.uint16)


def test_proximity_encoder_bit_exact_parity_with_depth_corridor_and_msg_contract():
    """Verify RangeScan32 proximity encoding matches depth_corridor.encode_range_proximity bit-for-bit."""
    test_ranges = np.array(
        [0.05, 0.20, 0.35, 0.80, 1.50, 3.00, 5.00, 8.00], dtype=np.float32
    )
    prox_np = encode_range_proximity_np(test_ranges)
    prox_pt = encode_range_proximity(torch.from_numpy(test_ranges)).numpy()
    assert np.allclose(prox_np, prox_pt, atol=1e-6)
    assert prox_np[0] == pytest.approx(1.0, abs=1e-6)
    assert prox_np[1] == pytest.approx(1.0, abs=1e-6)
    assert prox_np[-2] == pytest.approx(0.0, abs=1e-6)
    assert prox_np[-1] == pytest.approx(0.0, abs=1e-6)

    # Verify RangeScan32.msg IDL exists and declares all required fields
    msg_path = os.path.join(
        ROOT_DIR, "arcpro_perception_bridge", "msg", "RangeScan32.msg"
    )
    assert os.path.isfile(msg_path)
    with open(msg_path, "r") as f:
        idl = f.read()
    for token in (
        "SENSOR_REALSENSE_DEPTH",
        "SENSOR_MMWAVE_RADAR",
        "SENSOR_CSI_STEREO",
        "SENSOR_FUSED",
        "float32[32] ranges",
        "float32[32] radial_vel",
        "bool[32] valid_mask",
        "bool has_doppler",
    ):
        assert token in idl
    assert SENSOR_DATA_QOS_SPEC["reliability"] == "BEST_EFFORT"
    assert SENSOR_DATA_QOS_SPEC["canonical_topic"] == CANONICAL_TOPIC


def test_realsense_adapter_flat_rejection_box_detection_and_temporal_minz_latch():
    """Verify RealSense 16UC1 adapter rejects flat road, detects F1Tenth box, and latches MinZ zero-dropouts."""
    cfg = RealSenseDepthConfig(min_z_m=0.22, latch_hold_frames=4)
    adapter = RealSenseCorridorAdapter(cfg)

    # 1. Empty flat road -> zero false detections
    flat_mm = _synthesize_flat_and_box_depth_mm(cfg, box_dist_m=None)
    f_flat = adapter.process_depth_image(flat_mm, stamp_sec=1.00)
    assert f_flat.sensor_source == SENSOR_REALSENSE_DEPTH
    assert not bool(f_flat.valid_mask.any())
    assert float(f_flat.to_proximity().max()) == 0.0

    # 2. Close F1Tenth opponent at 0.28m (< min_z + 0.10 = 0.32m) ahead center
    near_mm = _synthesize_flat_and_box_depth_mm(cfg, box_dist_m=0.28)
    f_near = adapter.process_depth_image(near_mm, stamp_sec=1.02)
    center_bins = np.arange(14, 18)
    assert bool(f_near.valid_mask[center_bins].any())
    assert float(f_near.ranges[center_bins].min()) == pytest.approx(0.28, abs=0.05)

    # 3. Opponent enters stereo blind spot -> all pixels in center drop to 0 (invalid)
    #    Temporal MinZ Latch MUST hold range_min (0.20m -> proximity 1.0) instead of vanishing!
    blind_mm = np.zeros((cfg.height, cfg.width), dtype=np.uint16)
    f_latch = adapter.process_depth_image(blind_mm, stamp_sec=1.04)
    latched_bins = np.flatnonzero(f_near.valid_mask)
    assert bool(f_latch.valid_mask[latched_bins].all())
    assert np.allclose(f_latch.ranges[latched_bins], RANGE_MIN_M)
    assert np.allclose(f_latch.to_proximity()[latched_bins], 1.0)

    # 4. Exact bilateral L/R mirror & RViz2 LaserScan export parity
    f_mir = f_near.mirror_lr()
    assert np.allclose(f_mir.to_proximity(), f_near.to_proximity()[::-1])
    ls = f_near.to_laserscan_dict()
    assert len(ls["ranges"]) == NUM_BINS
    assert len(ls["intensities"]) == NUM_BINS


def test_mmwave_radar_splatting_tracklet_and_realsense_late_fusion():
    """Verify TI IWR6843 (60-64 GHz) clutter rejection, angular splatting, 100ms tracklets, and SENSOR_FUSED late-fusion."""
    radar = MmWaveRadarAdapter()
    assert radar.cfg.carrier_ghz == pytest.approx(60.0)
    assert radar.cfg.azimuth_beamwidth_deg == pytest.approx(15.0)

    # Point 0: valid lead car on left side (x=1.2m, y=+0.30m left -> bin < 16), closing at +0.55 m/s, SNR 18 dB
    # Point 1: low-SNR clutter (4 dB) -> MUST BE REJECTED
    # Point 2: overhead ceiling reflection (z_sensor=+0.50 -> z_road=0.66m > 0.38m) -> MUST BE REJECTED
    pts = np.array(
        [
            [1.20, +0.30, 0.00, +0.55, 18.0],
            [0.60, 0.00, 0.00, +0.10, 4.0],
            [1.00, 0.00, +0.50, 0.00, 22.0],
        ],
        dtype=np.float32,
    )
    f_rad = radar.process_points(pts, stamp_sec=2.00)
    assert f_rad.sensor_source == SENSOR_MMWAVE_RADAR
    assert f_rad.has_doppler is True
    # Left-side object (y_left = +0.30 -> az_right = -14.0 deg) must populate left half bins (< 16)
    active_bins = np.flatnonzero(f_rad.valid_mask)
    assert (
        active_bins.size >= 3
    )  # Angular splatting widens sparse CFAR point across >= 3 bins
    assert bool((active_bins < 16).all())
    assert np.allclose(f_rad.radial_vel[active_bins], 0.55)

    # Tracklet persistence: empty sweep 50ms later (< 100ms TTL) still retains detection
    f_persist = radar.process_points(np.zeros((0, 5), dtype=np.float32), stamp_sec=2.05)
    assert np.array_equal(f_persist.valid_mask, f_rad.valid_mask)
    # Empty sweep 150ms later (> 100ms TTL) clears stale tracklet
    f_expired = radar.process_points(np.zeros((0, 5), dtype=np.float32), stamp_sec=2.15)
    assert not bool(f_expired.valid_mask.any())

    # Late-fusion: RealSense has blind-spot drop on center, Radar sees 0.30m obstacle with +0.40 m/s Doppler
    rs_adapter = RealSenseCorridorAdapter()
    f_rs_clear = rs_adapter.process_depth_image(
        np.zeros((240, 424), dtype=np.uint16), stamp_sec=3.00
    )
    f_rad_close = radar.process_points(
        np.array([[0.30, 0.0, 0.0, 0.40, 20.0]], dtype=np.float32), stamp_sec=3.01
    )
    fused = fuse_realsense_and_radar(f_rs_clear, f_rad_close)
    assert fused.sensor_source == SENSOR_FUSED
    assert fused.has_doppler is True
    assert bool(fused.valid_mask[15:17].all())
    assert float(fused.ranges[15]) == pytest.approx(0.30, abs=1e-4)
    assert float(fused.radial_vel[15]) == pytest.approx(0.40, abs=1e-4)


def test_csi_stereo_adapter_and_100ms_staleness_watchdog():
    """Verify Dual MIPI CSI-2 disparity->depth->RangeScan32 conversion and 100ms watchdog braking."""
    csi = CsiStereoAdapter()
    cfg_rs = RealSenseDepthConfig(width=csi.cfg.width, height=csi.cfg.height)
    depth_m = (
        _synthesize_flat_and_box_depth_mm(cfg_rs, box_dist_m=1.00).astype(np.float32)
        * 0.001
    )
    # Invert Z = fx * B / disp -> disp = fx * B / Z
    disp_px = np.where(
        depth_m > 0.1,
        (csi.cfg.fx * csi.cfg.baseline_m) / np.maximum(depth_m, 1e-3),
        0.0,
    ).astype(np.float32)

    f_csi = csi.process_disparity(disp_px, stamp_sec=5.00)
    assert f_csi.sensor_source == SENSOR_CSI_STEREO
    assert bool(f_csi.valid_mask[14:18].any())
    assert float(f_csi.ranges[14:18].min()) == pytest.approx(1.00, abs=0.08)

    # Pipeline + 100 ms staleness watchdog
    pipe = PerceptionBridgePipeline(backend="csi_stereo", enable_radar_fusion=False)
    pipe.ingest_csi_disparity(disp_px, stamp_sec=5.00)
    ok_fresh, scale_fresh, prox_fresh = pipe.get_policy_depth_input(now_sec=5.05)
    assert ok_fresh is True
    assert scale_fresh == 1.0
    assert prox_fresh.shape == (NUM_BINS,)

    ok_stale, scale_stale, prox_stale = pipe.get_policy_depth_input(now_sec=5.15)
    assert ok_stale is False
    assert scale_stale == 0.0
    assert np.allclose(prox_stale, 1.0)

    # Empty watchdog before any frame also fails safe
    wd = StalenessWatchdog(max_age_s=0.100)
    ok0, sc0, pr0 = wd.evaluate(0.0)
    assert ok0 is False and sc0 == 0.0 and np.allclose(pr0, 1.0)
    assert RANGE_MAX_M == 5.0
