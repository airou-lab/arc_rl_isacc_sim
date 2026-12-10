"""Pure-CPU/PyTorch 32-Bin Geometry-Aware Depth Corridor Slicer (Milestone M007 Phase 01).

Converts IsaacLab `TiledCamera` `"distance_to_image_plane"` (or Intel RealSense D435i/D455
rectified depth) into a 32-bin bounded proximity scan over `[-42.0 deg, +42.0 deg]` (`2.625 deg/bin`):
  1. Unprojects pixels in symmetric ROI `[72:128, 45:179]` to chassis-frame `(x_fwd, y_left, z_road)`.
  2. Applies a dual height-envelope + vertical surface slope filter (`dz > tan(45 deg) * |dx| + 0.008 m`)
     that rejects both flat asphalt (`0 deg`) and steep `OUTER` 3D hill ramps (`±26.7 deg`) with an
     `18.3 deg` safety margin while preserving vertical F1Tenth opponent chassis (`0.04–0.25 m`).
  3. Reduces each angular bin via exact mirror-symmetric 2nd-order-statistic pooling (`topk(k=2)`)
     so single-pixel stereo speckle never triggers phantom braking.
  4. Encodes bounded shifted-exponential proximity `p(d) in [0.0, 1.0]` (`0.0` clear road, `1.0` contact).

Zero `isaaclab` or `omni` imports — 100% testable under `pytest -m cpu`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple

import torch
import torch.nn as nn

try:
    from mdp.track_topology import (
        DEPTH_BINS_DIM,
        DEPTH_CAM_HEIGHT_GROUND_M,
        DEPTH_EXP_TAU_M,
        DEPTH_HFOV_HALF_DEG,
        DEPTH_MAX_M,
        DEPTH_MIN_M,
        DEPTH_ROI_COLS,
        DEPTH_ROI_ROWS,
        DEPTH_SLOPE_TAN_THRESH,
    )
except ImportError:
    from arcproLab.mdp.track_topology import (
        DEPTH_BINS_DIM,
        DEPTH_CAM_HEIGHT_GROUND_M,
        DEPTH_EXP_TAU_M,
        DEPTH_HFOV_HALF_DEG,
        DEPTH_MAX_M,
        DEPTH_MIN_M,
        DEPTH_ROI_COLS,
        DEPTH_ROI_ROWS,
        DEPTH_SLOPE_TAN_THRESH,
    )


@dataclass(frozen=True)
class DepthCorridorConfig:
    """Pinhole geometry, slope-filter thresholds, and RealSense DR parameters."""

    img_width: int = 224
    img_height: int = 224
    focal_length: float = 1.93
    horizontal_aperture: float = 6.06
    camera_height_ground_m: float = DEPTH_CAM_HEIGHT_GROUND_M
    camera_pitch_rad: float = 2.0 * math.atan2(0.1305, 0.9914)  # 15.0 deg down
    roi_rows: Tuple[int, int] = DEPTH_ROI_ROWS
    roi_cols: Tuple[int, int] = DEPTH_ROI_COLS
    num_bins: int = DEPTH_BINS_DIM
    hfov_half_deg: float = DEPTH_HFOV_HALF_DEG
    z_min_m: float = 0.04
    z_ceil_base_m: float = 0.30
    z_ceil_ramp_tan: float = math.tan(math.radians(28.0))
    slope_row_stride: int = 2
    slope_tan_thresh: float = DEPTH_SLOPE_TAN_THRESH
    slope_eps_z_m: float = 0.008
    d_min_m: float = DEPTH_MIN_M
    d_max_m: float = DEPTH_MAX_M
    exp_tau_m: float = DEPTH_EXP_TAU_M
    valid_near_m: float = 0.05
    order_stat_k: int = 2  # 2nd-smallest valid range per bin (rejects 1-px speckle)
    # Training-only RealSense D435i/D455 domain randomization
    noise_alpha_range: Tuple[float, float] = (0.0015, 0.0050)
    dropout_prob_range: Tuple[float, float] = (0.02, 0.06)
    min_z_rand_range: Tuple[float, float] = (0.18, 0.38)
    pitch_jitter_deg: float = 1.5


def encode_range_proximity(
    ranges_m: torch.Tensor,
    d_min_m: float = DEPTH_MIN_M,
    d_max_m: float = DEPTH_MAX_M,
    tau_m: float = DEPTH_EXP_TAU_M,
) -> torch.Tensor:
    """Map finite metric ranges [m] to bounded shifted-exponential proximity in [0.0, 1.0].

    Guarantees exact `0.0` at `d >= d_max_m` (clear road) and exact `1.0` at `d <= d_min_m`.
    Shared between IsaacLab GPU slicing (Phase 01) and ROS 2 hardware bridge (Phase 04).
    """
    d = torch.nan_to_num(ranges_m, nan=d_max_m, posinf=d_max_m, neginf=d_max_m)
    d = torch.clamp(d, min=d_min_m, max=d_max_m)
    e_min = math.exp(-d_min_m / tau_m)
    e_max = math.exp(-d_max_m / tau_m)
    denom = max(e_min - e_max, 1e-8)
    prox = (torch.exp(-d / tau_m) - e_max) / denom
    return torch.clamp(prox, min=0.0, max=1.0)


class DepthCorridorSlicer(nn.Module):
    """Vectorized GPU/CPU 32-bin depth corridor slicer with exact L/R mirror symmetry."""

    def __init__(self, cfg: DepthCorridorConfig | None = None):
        super().__init__()
        self.cfg = cfg or DepthCorridorConfig()
        c = self.cfg

        fx = (c.img_width * c.focal_length) / c.horizontal_aperture
        fy = (c.img_height * c.focal_length) / c.horizontal_aperture
        cx = 0.5 * c.img_width
        cy = 0.5 * c.img_height

        r0, r1 = c.roi_rows
        c0, c1 = c.roi_cols
        # Centered pixel coordinates ensure exact symmetry: (c + 0.5 - W/2) flips sign under c -> W - 1 - c
        rows = torch.arange(r0, r1, dtype=torch.float32) + 0.5
        cols = torch.arange(c0, c1, dtype=torch.float32) + 0.5
        alpha_y = (rows - cy) / fy  # (H_roi,)
        alpha_x = (cols - cx) / fx  # (W_roi,)

        cos_p = math.cos(c.camera_pitch_rad)
        sin_p = math.sin(c.camera_pitch_rad)
        a_x = cos_p - alpha_y * sin_p  # (H_roi,)
        a_z = sin_p + alpha_y * cos_p  # (H_roi,)

        self.register_buffer("alpha_y", alpha_y, persistent=False)
        self.register_buffer("alpha_x", alpha_x, persistent=False)
        self.register_buffer("a_x", a_x, persistent=False)
        self.register_buffer("a_z", a_z, persistent=False)

        # Static azimuth bin lookup over slope-filtered grid (H_eff = H_roi - stride, W_roi)
        # Note: y_left / x_fwd = -alpha_x(c) / a_x(r) is completely independent of depth Z_c!
        stride = c.slope_row_stride
        h_eff = (r1 - r0) - stride
        a_x_eff = a_x[:h_eff].unsqueeze(1)  # (H_eff, 1)
        ax_grid = alpha_x.unsqueeze(0)  # (1, W_roi)
        # Convention: bin 0 = left (-hfov_half_deg in image-right angle), bin 31 = right (+hfov_half_deg)
        az_rad = torch.atan2(ax_grid, torch.clamp(a_x_eff, min=1e-4))
        half_rad = math.radians(c.hfov_half_deg)
        in_fov = (az_rad >= -half_rad) & (az_rad <= half_rad)
        norm_bin = (az_rad + half_rad) / (2.0 * half_rad) * c.num_bins
        bin_id = torch.clamp(torch.floor(norm_bin).long(), 0, c.num_bins - 1)
        bin_id = torch.where(in_fov, bin_id, torch.full_like(bin_id, -1))

        # Precompute padded per-bin flat pixel gather table (num_bins, max_pix) for zero-loop topk
        flat_ids = bin_id.reshape(-1)
        per_bin_lists = [
            torch.nonzero(flat_ids == b, as_tuple=False).view(-1)
            for b in range(c.num_bins)
        ]
        max_pix = max((int(t.numel()) for t in per_bin_lists), default=1)
        max_pix = max(max_pix, c.order_stat_k)
        gather_idx = torch.zeros((c.num_bins, max_pix), dtype=torch.long)
        gather_mask = torch.zeros((c.num_bins, max_pix), dtype=torch.bool)
        for b, idxs in enumerate(per_bin_lists):
            n_b = int(idxs.numel())
            if n_b > 0:
                gather_idx[b, :n_b] = idxs
                gather_mask[b, :n_b] = True

        self.register_buffer("bin_id_map", bin_id, persistent=False)
        self.register_buffer("bin_gather_idx", gather_idx, persistent=False)
        self.register_buffer("bin_gather_mask", gather_mask, persistent=False)

    def _apply_realsense_dr(
        self, d_roi: torch.Tensor
    ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """Inject training-only RealSense D435i/D455 quadratic noise, dropouts, and pitch jitter."""
        c = self.cfg
        B = d_roi.shape[0]
        dev = d_roi.device
        dtype = d_roi.dtype

        # 1. Per-env quadratic stereo range noise: sigma_z = alpha * Z^2
        a_lo, a_hi = c.noise_alpha_range
        alpha = a_lo + torch.rand((B, 1, 1), device=dev, dtype=dtype) * (a_hi - a_lo)
        noise = torch.randn_like(d_roi) * (alpha * d_roi * d_roi)
        d_noisy = torch.where(
            (d_roi > c.valid_near_m) & (d_roi < c.d_max_m), d_roi + noise, d_roi
        )

        # 2. Random invalid-zero dropout + sharp depth-discontinuity stereo edge shadows
        p_lo, p_hi = c.dropout_prob_range
        p_drop = p_lo + torch.rand((B, 1, 1), device=dev, dtype=dtype) * (p_hi - p_lo)
        drop_mask = torch.rand_like(d_noisy) < p_drop
        edge_jump = torch.zeros_like(drop_mask)
        edge_jump[:, :, 1:] = (d_noisy[:, :, 1:] - d_noisy[:, :, :-1]).abs() > 0.25
        edge_drop = edge_jump & (torch.rand_like(d_noisy) < 0.35)
        d_noisy = torch.where(drop_mask | edge_drop, torch.zeros_like(d_noisy), d_noisy)

        # 3. Random MinZ blind-spot cutoff
        mz_lo, mz_hi = c.min_z_rand_range
        min_z = mz_lo + torch.rand((B, 1, 1), device=dev, dtype=dtype) * (mz_hi - mz_lo)
        d_noisy = torch.where(d_noisy < min_z, torch.zeros_like(d_noisy), d_noisy)

        # 4. Per-env camera pitch jitter (+/- 1.5 deg) modeling braking squat/dive
        j_rad = math.radians(c.pitch_jitter_deg)
        dp = (torch.rand((B, 1), device=dev, dtype=dtype) * 2.0 - 1.0) * j_rad
        pitch = c.camera_pitch_rad + dp  # (B, 1)
        ay = self.alpha_y.to(device=dev, dtype=dtype).unsqueeze(0)  # (1, H_roi)
        a_x = torch.cos(pitch) - ay * torch.sin(pitch)  # (B, H_roi)
        a_z = torch.sin(pitch) + ay * torch.cos(pitch)  # (B, H_roi)
        return d_noisy, a_x.unsqueeze(-1), a_z.unsqueeze(-1)

    def extract_ranges_m(
        self, depth_raw: torch.Tensor, training: bool = False
    ) -> torch.Tensor:
        """Compute metric forward ranges [m] of shape `(B, 32)` clamped to `[d_min_m, d_max_m]`."""
        c = self.cfg
        if depth_raw.dim() == 4:
            d = depth_raw[..., 0]
        elif depth_raw.dim() == 2:
            d = depth_raw.unsqueeze(0)
        else:
            d = depth_raw

        d = d.to(dtype=torch.float32)
        r0, r1 = c.roi_rows
        c0, c1 = c.roi_cols
        d_roi = d[:, r0:r1, c0:c1]
        d_roi = torch.nan_to_num(
            d_roi, nan=c.d_max_m, posinf=c.d_max_m, neginf=c.d_max_m
        )

        if training:
            d_roi, a_x, a_z = self._apply_realsense_dr(d_roi)
        else:
            a_x = self.a_x.to(device=d_roi.device, dtype=d_roi.dtype).view(1, -1, 1)
            a_z = self.a_z.to(device=d_roi.device, dtype=d_roi.dtype).view(1, -1, 1)

        valid_raw = (d_roi > c.valid_near_m) & (d_roi < c.d_max_m)
        x_fwd = d_roi * a_x
        z_road = c.camera_height_ground_m - d_roi * a_z

        s = c.slope_row_stride
        x_top = x_fwd[:, :-s, :]
        z_top = z_road[:, :-s, :]
        x_bot = x_fwd[:, s:, :]
        z_bot = z_road[:, s:, :]
        valid_pair = valid_raw[:, :-s, :] & valid_raw[:, s:, :]

        # Height clearance envelope: clears flat ground (0.04m) and accepts cars on <=28 deg ramps
        in_height = (z_top >= c.z_min_m) & (
            z_top <= c.z_ceil_base_m + x_top * c.z_ceil_ramp_tan
        )
        # Vertical surface slope filter: rejects flat road (0 deg) & 26.7 deg OUTER hills
        dz = z_top - z_bot
        dx = (x_top - x_bot).abs()
        eps_z = torch.clamp(0.015 * x_top, min=0.001, max=c.slope_eps_z_m)
        is_vertical = dz > (c.slope_tan_thresh * dx + eps_z)

        is_obstacle = valid_pair & in_height & is_vertical & (x_top > c.valid_near_m)
        obs_range = torch.where(
            is_obstacle,
            torch.clamp(x_top, min=c.d_min_m, max=c.d_max_m),
            torch.full_like(x_top, c.d_max_m),
        )

        # Gather into (B, 32, max_pix) and take order_stat_k-th smallest valid range per bin
        B = obs_range.shape[0]
        flat = obs_range.reshape(B, -1)
        g_idx = self.bin_gather_idx.to(device=flat.device)
        g_mask = self.bin_gather_mask.to(device=flat.device)
        gathered = flat[:, g_idx]  # (B, 32, max_pix)
        gathered = torch.where(
            g_mask.unsqueeze(0), gathered, torch.full_like(gathered, c.d_max_m)
        )
        k = min(c.order_stat_k, gathered.shape[-1])
        vals, _ = torch.topk(gathered, k=k, dim=-1, largest=False)
        return vals[:, :, k - 1]

    def forward(self, depth_raw: torch.Tensor, training: bool = False) -> torch.Tensor:
        """Return bounded 32-bin proximity tensor `(B, 32)` in `[0.0, 1.0]`."""
        ranges_m = self.extract_ranges_m(depth_raw, training=training)
        return encode_range_proximity(
            ranges_m,
            d_min_m=self.cfg.d_min_m,
            d_max_m=self.cfg.d_max_m,
            tau_m=self.cfg.exp_tau_m,
        )


def extract_depth_corridor_bins(
    depth_raw: torch.Tensor,
    cfg: DepthCorridorConfig | None = None,
    training: bool = False,
) -> torch.Tensor:
    """Stateless convenience wrapper around `DepthCorridorSlicer`."""
    slicer = DepthCorridorSlicer(cfg=cfg).to(device=depth_raw.device)
    return slicer(depth_raw, training=training)
