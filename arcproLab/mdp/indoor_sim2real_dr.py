"""Indoor Sim-to-Real Visual, Telemetry & Actuator Domain Randomization (Milestone M010 Prep).

CRITICAL: Zero top-level `isaaclab`, `omni`, `pxr`, or `carb` imports so pure-CPU tests
and offline tooling execute cleanly without Isaac Sim. All features are opt-in and default
OFF for 100% bit-exact parity with M005-M009 baselines.
"""

from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass
from typing import Any

import torch
import torch.nn.functional as F

INDOOR_EXTRA_MASKED_TELEMETRY_INDICES: tuple[int, ...] = (7, 10)  # lat_vel_b, lookahead_kappa


def _env_flag(name: str, default: bool = False) -> bool:
    raw = os.environ.get(name, "").strip().lower()
    if not raw:
        return default
    return raw in ("1", "true", "yes", "on")


def is_indoor_visual_dr_enabled() -> bool:
    """Return True iff `ARCPRO_ENABLE_INDOOR_VISUAL_DR` is enabled."""
    return _env_flag("ARCPRO_ENABLE_INDOOR_VISUAL_DR", False)


def is_indoor_physics_dr_enabled() -> bool:
    """Return True iff `ARCPRO_INDOOR_PHYSICS_DR` is enabled."""
    return _env_flag("ARCPRO_INDOOR_PHYSICS_DR", False)


def is_map_telemetry_masked() -> bool:
    """Return True iff `ARCPRO_MASK_MAP_TELEMETRY` masks Actor slots (7, 10)."""
    return _env_flag("ARCPRO_MASK_MAP_TELEMETRY", False)


def get_tire_friction_pair() -> tuple[float, float]:
    """Return `(static_friction, dynamic_friction)` from `ARCPRO_TIRE_FRICTION` (default 3.0, 3.0)."""
    raw = os.environ.get("ARCPRO_TIRE_FRICTION", "").strip()
    if not raw:
        return (3.0, 3.0)
    try:
        sf = max(0.30, min(4.0, float(raw)))
    except ValueError:
        return (3.0, 3.0)
    df = max(0.25, min(sf, sf * 0.85))
    return (sf, df)


@dataclass(frozen=True)
class IndoorSim2RealConfig:
    """Bounds for indoor ceiling clutter, carpet tone, FOV crop, and F1Tenth actuator DR."""

    ceiling_prob: float = 0.80
    carpet_prob: float = 0.70
    fov_crop_prob: float = 0.35
    fov_zoom_range: tuple[float, float] = (0.84, 1.00)
    pitch_shift_px: float = 3.0
    carpet_scale_range: tuple[float, float] = (0.32, 0.95)
    steer_gain_range: tuple[float, float] = (0.66, 1.00)
    steer_trim_range: tuple[float, float] = (-0.035, 0.035)
    throttle_gain_range: tuple[float, float] = (0.84, 1.04)
    max_delay_steps: int = 2


def _rand(shape: tuple[int, ...], device: torch.device, dtype: torch.dtype, gen: torch.Generator | None) -> torch.Tensor:
    if gen is not None and gen.device != device:
        return torch.rand(shape, dtype=dtype, generator=gen).to(device=device)
    return torch.rand(shape, device=device, dtype=dtype, generator=gen)


def _randn(shape: tuple[int, ...], device: torch.device, dtype: torch.dtype, gen: torch.Generator | None) -> torch.Tensor:
    if gen is not None and gen.device != device:
        return torch.randn(shape, dtype=dtype, generator=gen).to(device=device)
    return torch.randn(shape, device=device, dtype=dtype, generator=gen)


def apply_indoor_visual_dr(
    img: torch.Tensor,
    enabled: bool | None = None,
    cfg: IndoorSim2RealConfig | None = None,
    generator: torch.Generator | None = None,
) -> torch.Tensor:
    """Apply indoor ceiling/wall clutter, carpet/concrete surface tone & RealSense FOV DR."""
    if enabled is False or (enabled is None and not is_indoor_visual_dr_enabled()):
        return img
    if img.ndim != 4 or img.shape[1] != 3:
        raise ValueError(f"Expected 4D (B, 3, H, W) tensor, got shape {tuple(img.shape)}")
    c = cfg if cfg is not None else IndoorSim2RealConfig()
    B, _, H, W = img.shape
    dev, dtype = img.device, img.dtype
    out = img.clone()

    # 1. Above-horizon indoor ceiling, wall, truss & fluorescent light clutter (sky pixels only)
    c_max = out.amax(dim=1, keepdim=True)
    c_min = out.amin(dim=1, keepdim=True)
    c_mean = out.mean(dim=1, keepdim=True)
    yy = torch.linspace(0.0, 1.0, H, device=dev, dtype=dtype).view(1, 1, H, 1)
    xx = torch.linspace(-1.0, 1.0, W, device=dev, dtype=dtype).view(1, 1, 1, W)
    is_sky = (yy < 0.45) & ((c_max - c_min) < 0.08) & (c_mean > 0.65)

    ceil_prob = 0.0 if (cfg is None and _env_flag("ARCPRO_INDOOR_MIMIC_ENV", False)) else c.ceiling_prob
    p_ceil = _rand((B, 1, 1, 1), dev, dtype, generator) < ceil_prob
    if bool(p_ceil.any().item()):
        u = _rand((B, 8, 1, 1), dev, dtype, generator)
        wall_lo = 0.08 + 0.24 * u[:, 0:1]
        wall_hi = 0.30 + 0.42 * u[:, 1:2]
        ceil_b = 0.14 + 0.34 * u[:, 2:3]
        freq_x = 3.0 + 10.0 * u[:, 3:4]
        phase_x = 2.0 * math.pi * u[:, 4:5]
        freq_y = 6.0 + 14.0 * u[:, 5:6]
        split_y = 0.28 + 0.08 * u[:, 6:7]
        truss_y = 0.13 + 0.08 * u[:, 7:8]

        bg_lum = torch.where(yy >= split_y, wall_lo, torch.where(yy >= truss_y, wall_hi, ceil_b))
        pillars = 0.10 * torch.sin(freq_x * math.pi * xx + phase_x) * (yy < split_y).to(dtype)
        trusses = -0.14 * (torch.sin(freq_y * math.pi * yy) > 0.65).to(dtype) * (yy < truss_y).to(dtype)
        lights = 0.48 * ((torch.cos(freq_x * 0.6 * math.pi * xx + phase_x) > 0.88) & (yy < truss_y * 0.9)).to(dtype)
        tint = 0.88 + 0.24 * _rand((B, 3, 1, 1), dev, dtype, generator)
        grain = _randn((B, 1, H, W), dev, dtype, generator) * 0.03
        indoor_bg = torch.clamp((bg_lum + pillars + trusses + lights + grain) * tint, 0.02, 0.98)
        out = torch.where(is_sky & p_ceil, indoor_bg, out)

    # 2. Roadbed dark charcoal carpet / sealed warehouse epoxy shift (preserves white/yellow tape)
    p_carp = _rand((B, 1, 1, 1), dev, dtype, generator) < c.carpet_prob
    if bool(p_carp.any().item()):
        sat = out.amax(dim=1, keepdim=True) - out.amin(dim=1, keepdim=True)
        lum = out.mean(dim=1, keepdim=True)
        is_yellow = (out[:, 0:1] - out[:, 2:3]) > 0.18
        is_white_paint = (lum > 0.78) & (sat < 0.15)
        is_roadbed = (yy >= 0.42) & (~is_sky) & (~is_yellow) & (~is_white_paint) & (sat < 0.18) & (lum > 0.14)
        scale = c.carpet_scale_range[0] + (c.carpet_scale_range[1] - c.carpet_scale_range[0]) * _rand((B, 1, 1, 1), dev, dtype, generator)
        road_tint = 0.94 + 0.12 * _rand((B, 3, 1, 1), dev, dtype, generator)
        weave = _randn((B, 1, H, W), dev, dtype, generator) * 0.025
        shifted = torch.clamp(out * (scale * road_tint) + weave, 0.02, 1.0)
        out = torch.where(is_roadbed & p_carp, shifted, out)

    # 3. Symmetric RealSense FOV zoom & small camera mount pitch jitter
    p_fov = _rand((B,), dev, dtype, generator) < c.fov_crop_prob
    if bool(p_fov.any().item()):
        zoom = torch.where(
            p_fov,
            c.fov_zoom_range[0] + (c.fov_zoom_range[1] - c.fov_zoom_range[0]) * _rand((B,), dev, dtype, generator),
            torch.ones((B,), device=dev, dtype=dtype),
        ).view(B, 1, 1)
        dy = torch.where(
            p_fov,
            (_rand((B,), dev, dtype, generator) * 2.0 - 1.0) * (2.0 * c.pitch_shift_px / max(H, 1)),
            torch.zeros((B,), device=dev, dtype=dtype),
        ).view(B, 1, 1)
        gx = xx.squeeze(1).expand(B, H, W) * zoom
        gy = yy.squeeze(1).mul(2.0).sub(1.0).expand(B, H, W) * zoom + dy
        grid = torch.stack((gx, gy), dim=-1)
        out = F.grid_sample(out, grid, mode="bilinear", padding_mode="border", align_corners=False)

    return torch.clamp(out, 0.0, 1.0)


class IndoorActuatorDR:
    """Per-agent indoor carpet steering scale/trim, throttle drag & discrete latency DR."""

    def __init__(self, num_agents_total: int, device: torch.device | str, cfg: IndoorSim2RealConfig | None = None):
        self.batch = max(1, int(num_agents_total))
        self.device = torch.device(device)
        self.cfg = cfg if cfg is not None else IndoorSim2RealConfig()
        self.hist_len = max(1, int(self.cfg.max_delay_steps) + 1)
        self.steer_gain = torch.ones((self.batch,), device=self.device, dtype=torch.float32)
        self.steer_trim = torch.zeros((self.batch,), device=self.device, dtype=torch.float32)
        self.throttle_gain = torch.ones((self.batch,), device=self.device, dtype=torch.float32)
        self.delay_steps = torch.zeros((self.batch,), device=self.device, dtype=torch.long)
        self._history = torch.zeros((self.batch, self.hist_len, 2), device=self.device, dtype=torch.float32)
        self._has_step = torch.zeros((self.batch,), device=self.device, dtype=torch.bool)
        self.reset()

    def reset(self, done_mask: torch.Tensor | None = None, generator: torch.Generator | None = None) -> None:
        if done_mask is None:
            idx = torch.arange(self.batch, device=self.device, dtype=torch.long)
        else:
            m = done_mask.to(device=self.device, dtype=torch.bool).reshape(-1)
            idx = torch.nonzero(m, as_tuple=False).squeeze(-1)
        if idx.numel() == 0:
            return
        n = int(idx.numel())
        c = self.cfg
        u = _rand((n, 4), self.device, torch.float32, generator)
        self.steer_gain[idx] = c.steer_gain_range[0] + (c.steer_gain_range[1] - c.steer_gain_range[0]) * u[:, 0]
        self.steer_trim[idx] = c.steer_trim_range[0] + (c.steer_trim_range[1] - c.steer_trim_range[0]) * u[:, 1]
        self.throttle_gain[idx] = c.throttle_gain_range[0] + (c.throttle_gain_range[1] - c.throttle_gain_range[0]) * u[:, 2]
        self.delay_steps[idx] = torch.clamp((u[:, 3] * float(self.hist_len)).long(), 0, self.hist_len - 1)
        self._history[idx] = 0.0
        self._has_step[idx] = False

    def apply(self, actions: torch.Tensor, enabled: bool | None = None) -> torch.Tensor:
        if enabled is False or (enabled is None and not is_indoor_physics_dr_enabled()):
            return actions
        act = actions.to(device=self.device, dtype=torch.float32).clone()
        if act.shape[0] != self.batch:
            raise ValueError(f"Expected batch {self.batch}, got {act.shape[0]}")
        first = ~self._has_step
        self._history = torch.roll(self._history, shifts=1, dims=1)
        self._history[:, 0, :] = act
        if bool(first.any().item()):
            self._history[first] = act[first].unsqueeze(1).expand(-1, self.hist_len, -1)
            self._has_step[first] = True
        b_idx = torch.arange(self.batch, device=self.device, dtype=torch.long)
        delayed = self._history[b_idx, self.delay_steps, :].clone()
        delayed[:, 0] = torch.clamp(delayed[:, 0] * self.steer_gain + self.steer_trim, -1.0, 1.0)
        # Preserve brake commands (<= 0) cleanly while scaling positive carpet forward drive
        drv = delayed[:, 1]
        delayed[:, 1] = torch.where(drv > 0.0, torch.clamp(drv * self.throttle_gain, -1.0, 1.0), drv)
        return delayed


def add_indoor_sim2real_cli_args(parser: Any) -> Any:
    """Attach opt-in indoor sim-to-real DR flags to `train_marl.py`."""
    parser.add_argument("--enable_light_dr", "--enable-light-dr", dest="enable_light_dr", action="store_true", default=False)
    parser.add_argument("--indoor_sim2real", "--indoor-sim2real", dest="indoor_sim2real", action="store_true", default=False)
    parser.add_argument("--enable_indoor_visual_dr", dest="enable_indoor_visual_dr", action="store_true", default=False)
    parser.add_argument("--enable_indoor_physics_dr", dest="enable_indoor_physics_dr", action="store_true", default=False)
    parser.add_argument("--mask_map_telemetry", dest="mask_map_telemetry", action="store_true", default=False)
    parser.add_argument("--tire_friction", dest="tire_friction", type=float, default=None)
    return parser


def apply_indoor_sim2real_cli_env(args_cli: Any) -> bool:
    """Export indoor sim-to-real CLI flags to env vars; return True if any indoor DR is active."""
    bundle = bool(getattr(args_cli, "indoor_sim2real", False))
    light = bundle or bool(getattr(args_cli, "enable_light_dr", False))
    vis = bundle or bool(getattr(args_cli, "enable_indoor_visual_dr", False))
    phys = bundle or bool(getattr(args_cli, "enable_indoor_physics_dr", False))
    mask_map = bundle or bool(getattr(args_cli, "mask_map_telemetry", False))
    fric = getattr(args_cli, "tire_friction", None)
    if fric is None and bundle:
        fric = 1.05
    if light:
        os.environ["ARCPRO_ENABLE_LIGHT_DR"] = "1"
    if vis:
        os.environ["ARCPRO_ENABLE_INDOOR_VISUAL_DR"] = "1"
    if phys:
        os.environ["ARCPRO_INDOOR_PHYSICS_DR"] = "1"
    if mask_map:
        os.environ["ARCPRO_MASK_MAP_TELEMETRY"] = "1"
    if fric is not None:
        os.environ["ARCPRO_TIRE_FRICTION"] = str(float(fric))
    return light or vis or phys or mask_map or (fric is not None)


sys.modules.setdefault("mdp.indoor_sim2real_dr", sys.modules[__name__])
sys.modules.setdefault("arcproLab.mdp.indoor_sim2real_dr", sys.modules[__name__])
