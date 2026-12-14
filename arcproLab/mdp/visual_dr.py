"""RTX 3060-Safe Lighting & Camera Exposure Domain Randomization (Milestone M005.5 Phase 02).

Pure-CPU importable (zero top-level `isaaclab`, `omni`, or `pxr` imports); gated behind `ARCPRO_ENABLE_LIGHT_DR=1`.
"""

from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass
from typing import Any

import torch


def is_light_dr_enabled() -> bool:
    """Return True iff `ARCPRO_ENABLE_LIGHT_DR` is explicitly enabled."""
    return os.environ.get("ARCPRO_ENABLE_LIGHT_DR", "0").strip().lower() in ("1", "true", "yes", "on")


@dataclass(frozen=True)
class LightDRConfig:
    """Bounds for global USD lighting and camera photometric exposure/glare/shadow DR."""

    sun_intensity_range: tuple[float, float] = (800.0, 2600.0)
    sun_elevation_deg_range: tuple[float, float] = (25.0, 80.0)
    sun_azimuth_deg_range: tuple[float, float] = (0.0, 360.0)
    sun_kelvin_range: tuple[float, float] = (4500.0, 7500.0)
    dome_intensity_range: tuple[float, float] = (300.0, 900.0)
    exposure_gain_range: tuple[float, float] = (0.78, 1.25)
    glare_strength_range: tuple[float, float] = (0.0, 0.18)
    shadow_strength_range: tuple[float, float] = (0.0, 0.25)


def kelvin_to_rgb(kelvin: float) -> tuple[float, float, float]:
    """Convert correlated color temperature (K) to smooth clamped RGB in `[0.0, 1.0]^3`."""
    t = max(1000.0, min(40000.0, float(kelvin))) / 100.0
    if t <= 66.0:
        r, g = 255.0, 99.4708025861 * math.log(t) - 161.1195681661
        b = 0.0 if t <= 19.0 else 138.5177312231 * math.log(t - 10.0) - 305.0447927307
    else:
        r = 329.698727446 * ((t - 60.0) ** -0.1332047592)
        g = 288.1221695283 * ((t - 60.0) ** -0.0755148492)
        b = 255.0
    return (max(0.0, min(1.0, r / 255.0)), max(0.0, min(1.0, g / 255.0)), max(0.0, min(1.0, b / 255.0)))


def sample_light_dr_params(cfg: LightDRConfig | None = None, generator: torch.Generator | None = None) -> dict[str, Any]:
    """Sample global sun/dome light parameters within `cfg` bounds."""
    c = cfg if cfg is not None else LightDRConfig()
    u = torch.rand((5,), generator=generator).tolist()
    lo_hi = (c.sun_intensity_range, c.sun_elevation_deg_range, c.sun_azimuth_deg_range, c.sun_kelvin_range, c.dome_intensity_range)
    vals = [float(b[0] + (b[1] - b[0]) * alpha) for b, alpha in zip(lo_hi, u)]
    return {
        "sun_intensity": vals[0],
        "sun_elevation_deg": vals[1],
        "sun_azimuth_deg": vals[2],
        "sun_kelvin": vals[3],
        "sun_color": kelvin_to_rgb(vals[3]),
        "dome_intensity": vals[4],
    }


def _set_prim_attr(prim: Any, name: str, value: Any) -> bool:
    if prim is None or (hasattr(prim, "IsValid") and not prim.IsValid()):
        return False
    attr = prim.GetAttribute(name) if hasattr(prim, "GetAttribute") else None
    if attr is None or (hasattr(attr, "IsValid") and not attr.IsValid()):
        return False
    attr.Set(value)
    return True


def apply_stage_light_dr(
    stage: Any, params: dict[str, Any] | None = None, cfg: LightDRConfig | None = None, generator: torch.Generator | None = None
) -> dict[str, Any]:
    """Apply lighting DR parameters to `/World/light` and `/World/domeLight` on a USD or mock stage."""
    p = sample_light_dr_params(cfg=cfg, generator=generator) if params is None else dict(params)
    if stage is None or not hasattr(stage, "GetPrimAtPath"):
        return p
    try:
        from pxr import Gf, UsdGeom
    except Exception:
        Gf = UsdGeom = None

    rot_xyz = (90.0 - float(p["sun_elevation_deg"]), 0.0, float(p["sun_azimuth_deg"]))
    sun_prim = stage.GetPrimAtPath("/World/light")
    if sun_prim is not None and (not hasattr(sun_prim, "IsValid") or bool(sun_prim.IsValid())):
        _set_prim_attr(sun_prim, "inputs:intensity", float(p["sun_intensity"]))
        color = tuple(float(v) for v in p["sun_color"])
        try:
            _set_prim_attr(sun_prim, "inputs:color", Gf.Vec3f(*color) if Gf is not None else color)
        except Exception:
            _set_prim_attr(sun_prim, "inputs:color", color)
        rotated = False
        if UsdGeom is not None and Gf is not None:
            try:
                xf = UsdGeom.Xformable(sun_prim)
                ops = [op for op in xf.GetOrderedXformOps() if op.GetOpType() == UsdGeom.XformOp.TypeRotateXYZ]
                if ops:
                    ops[0].Set(Gf.Vec3f(*rot_xyz))
                else:
                    xf.ClearXformOpOrder()
                    xf.AddRotateXYZOp().Set(Gf.Vec3f(*rot_xyz))
                rotated = True
            except Exception:
                rotated = False
        if not rotated:
            _set_prim_attr(sun_prim, "xformOp:rotateXYZ", rot_xyz)

    _set_prim_attr(stage.GetPrimAtPath("/World/domeLight"), "inputs:intensity", float(p["dome_intensity"]))
    return p


def randomize_lighting_event(env: Any, env_ids: Any = None, cfg: LightDRConfig | None = None) -> dict[str, Any] | None:
    """IsaacLab reset-event hook randomizing global USD sun/dome lighting when enabled."""
    if not is_light_dr_enabled():
        return None
    del env_ids
    stage = getattr(getattr(env, "scene", None), "stage", None) or getattr(getattr(getattr(env, "unwrapped", None), "scene", None), "stage", None)
    if stage is None:
        try:
            import omni.usd

            stage = omni.usd.get_context().get_stage()
        except Exception:
            stage = None
    return apply_stage_light_dr(stage, cfg=cfg)


def apply_exposure_glare_shadow_dr(
    img: torch.Tensor,
    enabled: bool | None = None,
    cfg: LightDRConfig | None = None,
    generator: torch.Generator | None = None,
    mirror_symmetric: bool = False,
) -> torch.Tensor:
    """Apply per-sample exposure gain, top-horizon glare, and road shadow band perturbation."""
    if enabled is False or (enabled is None and not is_light_dr_enabled()):
        return img
    if img.ndim != 4:
        raise ValueError(f"Expected 4D (B, C, H, W) tensor, got shape {tuple(img.shape)}")
    c = cfg if cfg is not None else LightDRConfig()
    B, _, H, W = img.shape
    dev, dtype, n_u = img.device, img.dtype, (6 if mirror_symmetric else 8)
    u = (
        torch.rand((B, n_u), dtype=dtype, generator=generator).to(device=dev)
        if (generator is not None and generator.device != dev)
        else torch.rand((B, n_u), device=dev, dtype=dtype, generator=generator)
    ).view(B, n_u, 1, 1)

    gain = c.exposure_gain_range[0] + (c.exposure_gain_range[1] - c.exposure_gain_range[0]) * u[:, 0:1]
    glare_str = c.glare_strength_range[0] + (c.glare_strength_range[1] - c.glare_strength_range[0]) * u[:, 1:2]
    glare_y0 = 0.12 + 0.33 * u[:, 2:3]
    shadow_str = c.shadow_strength_range[0] + (c.shadow_strength_range[1] - c.shadow_strength_range[0]) * u[:, 3:4]
    sh_y0, sh_w = 0.35 + 0.55 * u[:, 4:5], 0.08 + 0.14 * u[:, 5:6]

    yy = torch.linspace(0.0, 1.0, H, device=dev, dtype=dtype).view(1, 1, H, 1)
    x_raw = torch.linspace(-1.0, 1.0, W, device=dev, dtype=dtype)
    glare_y = torch.exp(-0.5 * ((yy - glare_y0) / 0.18) ** 2)
    if mirror_symmetric:
        x_abs = 0.5 * (x_raw.abs() + torch.flip(x_raw.abs(), dims=[0])).view(1, 1, 1, W)
        glare_x = torch.exp(-0.5 * (x_abs / 0.85) ** 2)
        shadow_mask = torch.exp(-0.5 * ((yy - sh_y0) / sh_w) ** 2)
    else:
        x_odd = 0.5 * (x_raw - torch.flip(x_raw, dims=[0])).view(1, 1, 1, W)
        glare_x0, sh_slope = -0.80 + 1.60 * u[:, 6:7], -0.35 + 0.70 * u[:, 7:8]
        glare_x = torch.exp(-0.5 * ((x_odd - glare_x0) / 0.70) ** 2)
        shadow_mask = torch.exp(-0.5 * ((yy + sh_slope * x_odd - sh_y0) / sh_w) ** 2)

    return torch.clamp(img * (gain * (1.0 - shadow_str * shadow_mask)) + glare_str * glare_y * glare_x, 0.0, 1.0)


sys.modules.setdefault("mdp.visual_dr", sys.modules[__name__])
sys.modules.setdefault("arcproLab.mdp.visual_dr", sys.modules[__name__])
