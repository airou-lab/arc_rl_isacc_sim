"""Pure-CPU 3D Indoor Mimic Hall Environment Builder & Material DR (Milestone M010).

Spawns a visual-only, zero-collision indoor hall enclosure (floor apron, two-tone perimeter
walls, structural columns, open ceiling truss grid, overhead fluorescent strips, and HDRI dome)
around the 1.0x USD track. Zero top-level `isaaclab`, `omni`, `pxr`, or `carb` imports.
"""

from __future__ import annotations

import os
import sys
from typing import Any

import torch

TRACK_PAVEMENT_X: tuple[float, float] = (-30.494, 14.246)
TRACK_PAVEMENT_Y: tuple[float, float] = (-19.010, 23.889)
HALL_CENTER_XY: tuple[float, float] = (-8.12, 2.44)

DEFAULT_HDRI_CANDIDATES: tuple[str, ...] = (
    "/home/arika/isaac-sim-5.1.0/extscache/omni.kit.widget.material_preview-1.0.16/data/photo_studio_01_4k.hdr",
    "/home/arika/isaac-sim-5.1.0/extscache/omni.kit.stage_templates-2.0.0+69cbf6ad/data/CarLight_512x256.hdr",
)

INDOOR_MATERIAL_NAMES: tuple[str, ...] = (
    "IndoorFloorMat", "IndoorWallUpperMat", "IndoorWallLowerMat",
    "IndoorColumnMat", "IndoorTrussMat", "IndoorLightMat",
)


def _m(diff: tuple[float, float, float], rough: float, met: float = 0.0, em: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> dict[str, Any]:
    return {"diffuse_color": diff, "roughness": rough, "metallic": met, "emissive_color": em}


# Realistic indoor palettes; floor RGB stays bounded so white/yellow lane tape retains high contrast.
INDOOR_MATERIAL_PALETTES: dict[str, tuple[dict[str, Any], ...]] = {
    "IndoorFloorMat": (
        _m((0.18, 0.19, 0.21), 0.90), _m((0.22, 0.24, 0.27), 0.86),
        _m((0.32, 0.32, 0.31), 0.78), _m((0.28, 0.30, 0.31), 0.58, 0.05), _m((0.37, 0.35, 0.32), 0.82),
    ),
    "IndoorWallUpperMat": (
        _m((0.74, 0.72, 0.68), 0.82), _m((0.76, 0.78, 0.80), 0.80),
        _m((0.64, 0.66, 0.68), 0.85), _m((0.70, 0.65, 0.58), 0.84), _m((0.58, 0.60, 0.62), 0.88),
    ),
    "IndoorWallLowerMat": (
        _m((0.26, 0.28, 0.31), 0.72), _m((0.24, 0.30, 0.38), 0.70),
        _m((0.36, 0.33, 0.29), 0.75), _m((0.40, 0.41, 0.42), 0.80), _m((0.28, 0.33, 0.31), 0.74),
    ),
    "IndoorColumnMat": (
        _m((0.24, 0.26, 0.29), 0.48, 0.45), _m((0.36, 0.38, 0.40), 0.52, 0.35),
        _m((0.48, 0.49, 0.50), 0.78, 0.05), _m((0.26, 0.32, 0.38), 0.45, 0.40),
    ),
    "IndoorTrussMat": (
        _m((0.19, 0.20, 0.22), 0.50, 0.50), _m((0.44, 0.46, 0.48), 0.42, 0.60),
        _m((0.26, 0.27, 0.29), 0.55, 0.45), _m((0.54, 0.56, 0.58), 0.60, 0.25),
    ),
    "IndoorLightMat": (
        _m((0.96, 0.95, 0.92), 0.24, 0.0, (0.96, 0.95, 0.90)), _m((0.96, 0.92, 0.84), 0.25, 0.0, (0.98, 0.90, 0.76)),
        _m((0.92, 0.96, 0.98), 0.22, 0.0, (0.88, 0.94, 1.00)), _m((0.94, 0.97, 1.00), 0.20, 0.0, (0.92, 0.96, 1.00)),
    ),
}

_DIFFUSE_BOUNDS: dict[str, tuple[float, float]] = {
    "IndoorFloorMat": (0.10, 0.46), "IndoorWallUpperMat": (0.45, 0.86), "IndoorWallLowerMat": (0.18, 0.50),
    "IndoorColumnMat": (0.15, 0.58), "IndoorTrussMat": (0.12, 0.65), "IndoorLightMat": (0.84, 1.00),
}


def is_indoor_mimic_env_enabled() -> bool:
    """Return True iff `ARCPRO_INDOOR_MIMIC_ENV` env var is enabled."""
    return os.environ.get("ARCPRO_INDOOR_MIMIC_ENV", "").strip().lower() in ("1", "true", "yes", "on")


def resolve_indoor_hdri_path() -> str | None:
    """Return the first existing HDRI path from `ARCPRO_INDOOR_HDRI_PATH` or `DEFAULT_HDRI_CANDIDATES`."""
    override = os.environ.get("ARCPRO_INDOOR_HDRI_PATH", "").strip()
    for path in ((override, *DEFAULT_HDRI_CANDIDATES) if override else DEFAULT_HDRI_CANDIDATES):
        if path and os.path.isfile(path):
            return path
    return None


def _rand_floats(count: int, generator: Any = None) -> list[float]:
    if generator is not None and hasattr(generator, "random") and callable(generator.random):
        return [float(generator.random()) for _ in range(count)]
    return [float(v) for v in torch.rand((count,), generator=generator).tolist()]


def sample_indoor_material_params(generator: Any = None) -> dict[str, dict[str, Any]]:
    """Sample realistic bounded `{diffuse_color, roughness, metallic, emissive_color}` for all 6 materials."""
    out: dict[str, dict[str, Any]] = {}
    for mat_name in INDOOR_MATERIAL_NAMES:
        presets = INDOOR_MATERIAL_PALETTES[mat_name]
        u = _rand_floats(8, generator)
        base = presets[min(len(presets) - 1, int(u[0] * len(presets)))]
        lo, hi = _DIFFUSE_BOUNDS[mat_name]
        diffuse = tuple(max(lo, min(hi, float(c) + (u[1 + i] - 0.5) * 0.06)) for i, c in enumerate(base["diffuse_color"]))
        roughness = max(0.15, min(0.98, float(base["roughness"]) + (u[4] - 0.5) * 0.10))
        metallic = max(0.0, min(0.85, float(base["metallic"])))
        emissive = (
            tuple(max(0.72, min(1.0, float(c) + (u[5 + i] - 0.5) * 0.06)) for i, c in enumerate(base["emissive_color"]))
            if mat_name == "IndoorLightMat" else (0.0, 0.0, 0.0)
        )
        out[mat_name] = {"diffuse_color": diffuse, "roughness": roughness, "metallic": metallic, "emissive_color": emissive}
    return out


def _cuboid(name: str, size: tuple[float, float, float], pos: tuple[float, float, float], mat: str, no_shadow: bool = True) -> dict[str, Any]:
    return {"name": name, "size": size, "translation": pos, "material": mat, "do_not_cast_shadows": no_shadow}


def build_indoor_mimic_primitives() -> list[dict[str, Any]]:
    """Return deterministic visual-only indoor hall cuboid specs centered at `HALL_CENTER_XY`."""
    cx, cy = HALL_CENTER_XY
    prims: list[dict[str, Any]] = [
        # Floor apron: top strictly at Z = -0.015 m (below Z=0 track road surface)
        _cuboid("floor_apron", (56.4, 54.5, 0.04), (cx, cy, -0.035), "IndoorFloorMat", no_shadow=False),
        # 4 perimeter walls (height=7.0, thickness=0.30, z_c=3.485 -> bottom -0.015 m, top 6.985 m)
        _cuboid("wall_west", (0.30, 55.10, 7.0), (-36.45, cy, 3.485), "IndoorWallUpperMat"),
        _cuboid("wall_east", (0.30, 55.10, 7.0), (20.25, cy, 3.485), "IndoorWallUpperMat"),
        _cuboid("wall_south", (57.00, 0.30, 7.0), (cx, -24.95, 3.485), "IndoorWallUpperMat"),
        _cuboid("wall_north", (57.00, 0.30, 7.0), (cx, 29.85, 3.485), "IndoorWallUpperMat"),
        # 4 lower wainscoting bands (height=1.40, z_c=0.685, protruding 0.04 m inward along inner walls)
        _cuboid("wainscot_west", (0.04, 54.50, 1.40), (-36.28, cy, 0.685), "IndoorWallLowerMat"),
        _cuboid("wainscot_east", (0.04, 54.50, 1.40), (20.08, cy, 0.685), "IndoorWallLowerMat"),
        _cuboid("wainscot_south", (56.40, 0.04, 1.40), (cx, -24.78, 0.685), "IndoorWallLowerMat"),
        _cuboid("wainscot_north", (56.40, 0.04, 1.40), (cx, 29.68, 0.685), "IndoorWallLowerMat"),
    ]
    # Perimeter columns (inner face >= 5.50 m outside track), open trusses (Z=7.0 m, no solid roof), lights (Z=6.72 m)
    col_ys = (cy - 22.0, cy - 11.0, cy, cy + 11.0, cy + 22.0)
    col_xs = (cx - 22.0, cx - 11.0, cx, cx + 11.0, cx + 22.0)
    for i, y in enumerate(col_ys):
        prims.append(_cuboid(f"col_west_{i}", (0.30, 0.30, 7.0), (-36.20, y, 3.485), "IndoorColumnMat"))
        prims.append(_cuboid(f"col_east_{i}", (0.30, 0.30, 7.0), (20.00, y, 3.485), "IndoorColumnMat"))
        prims.append(_cuboid(f"truss_ew_{i}", (56.4, 0.28, 0.35), (cx, y, 7.0), "IndoorTrussMat"))
        prims.append(_cuboid(f"light_strip_{i}", (48.0, 0.32, 0.08), (cx, y, 6.72), "IndoorLightMat"))
    for i, x in enumerate(col_xs):
        prims.append(_cuboid(f"col_south_{i}", (0.30, 0.30, 7.0), (x, -24.70, 3.485), "IndoorColumnMat"))
        prims.append(_cuboid(f"col_north_{i}", (0.30, 0.30, 7.0), (x, 29.60, 3.485), "IndoorColumnMat"))
    for i, x in enumerate((cx - 14.0, cx, cx + 14.0)):
        prims.append(_cuboid(f"truss_ns_{i}", (0.24, 54.5, 0.28), (x, cy, 7.0), "IndoorTrussMat"))
    return prims


def build_indoor_dome_light_cfg(sim_utils_mod: Any, indoor_enabled: bool) -> Any:
    """Build baseline or indoor-HDRI `DomeLightCfg` using the supplied `sim_utils` module."""
    if indoor_enabled:
        hdr = resolve_indoor_hdri_path()
        if hdr:
            return sim_utils_mod.DomeLightCfg(intensity=550.0, color=(0.98, 0.97, 0.95), texture_file=hdr, texture_format="latlong")
    return sim_utils_mod.DomeLightCfg(intensity=600.0, color=(0.98, 0.96, 0.94))


def _prim_valid(stage: Any, path: str) -> bool:
    if stage is None or not hasattr(stage, "GetPrimAtPath"):
        return False
    prim = stage.GetPrimAtPath(path)
    return prim is not None and (not hasattr(prim, "IsValid") or bool(prim.IsValid()))


def spawn_indoor_mimic_env(scene: Any, cfg: Any) -> int:
    """Spawn visual-only 3D indoor mimic enclosure into `env_0` before environment cloning."""
    if (
        not bool(getattr(cfg, "indoor_mimic_env", False))
        or str(getattr(cfg, "track_backend", "usd") or "usd").strip().lower() == "nurec"
        or bool(str(getattr(cfg, "track_visual_usd", "") or "").strip())
    ):
        return 0

    import isaaclab.sim as sim_utils  # type: ignore[import-not-found]
    from pxr import Sdf, UsdGeom  # type: ignore[import-not-found]

    stage = getattr(scene, "stage", None) or (sim_utils.get_current_stage() if hasattr(sim_utils, "get_current_stage") else None)
    if not _prim_valid(stage, "/World/Looks"):
        sim_utils.create_prim("/World/Looks", "Scope", stage=stage)

    for mat_name in INDOOR_MATERIAL_NAMES:
        mat_path = f"/World/Looks/{mat_name}"
        if not _prim_valid(stage, mat_path):
            p = INDOOR_MATERIAL_PALETTES[mat_name][0]
            m_cfg = sim_utils.PreviewSurfaceCfg(
                diffuse_color=p["diffuse_color"], emissive_color=p["emissive_color"],
                roughness=p["roughness"], metallic=p["metallic"],
            )
            m_cfg.func(mat_path, m_cfg)

    env0, primitives = scene.env_prim_paths[0], build_indoor_mimic_primitives()
    for prim in primitives:
        prim_path = f"{env0}/IndoorMimic/{prim['name']}"
        cuboid_cfg = sim_utils.CuboidCfg(size=prim["size"], visual_material=None)
        cuboid_cfg.func(prim_path, cuboid_cfg, translation=prim["translation"])
        sim_utils.bind_visual_material(prim_path, f"/World/Looks/{prim['material']}", stronger_than_descendants=True)
        if prim["do_not_cast_shadows"] and stage is not None and hasattr(stage, "GetPrimAtPath"):
            mesh_prim = stage.GetPrimAtPath(f"{prim_path}/geometry/mesh")
            if mesh_prim is not None and (not hasattr(mesh_prim, "IsValid") or bool(mesh_prim.IsValid())):
                try:
                    UsdGeom.PrimvarsAPI(mesh_prim).CreatePrimvar("doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(True)
                except (AttributeError, RuntimeError, TypeError):
                    if hasattr(mesh_prim, "CreateAttribute"):
                        mesh_prim.CreateAttribute("primvars:doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(True)
    return len(primitives)


def _set_shader_attr(prim: Any, attr_name: str, value: Any) -> bool:
    attr = prim.GetAttribute(attr_name) if hasattr(prim, "GetAttribute") else None
    if attr is None or (hasattr(attr, "IsValid") and not attr.IsValid()):
        return False
    attr.Set(value)
    return True


def _set_vec3_attr(prim: Any, attr_name: str, rgb: tuple[float, float, float], gf_mod: Any) -> bool:
    color = (float(rgb[0]), float(rgb[1]), float(rgb[2]))
    if gf_mod is not None:
        try:
            return _set_shader_attr(prim, attr_name, gf_mod.Vec3f(*color))
        except (AttributeError, RuntimeError, TypeError):
            return _set_shader_attr(prim, attr_name, color)
    return _set_shader_attr(prim, attr_name, color)


def randomize_indoor_mimic_materials(
    stage: Any, params: dict[str, dict[str, Any]] | None = None, generator: Any = None,
) -> dict[str, dict[str, Any]]:
    """Update `/World/Looks/{mat_name}/Shader` attrs from sampled or explicit material params."""
    chosen = sample_indoor_material_params(generator=generator) if params is None else params
    if stage is None or not hasattr(stage, "GetPrimAtPath"):
        return chosen
    try:
        from pxr import Gf  # type: ignore[import-not-found]
    except ImportError:
        Gf = None
    for mat_name, mat_p in chosen.items():
        shader = stage.GetPrimAtPath(f"/World/Looks/{mat_name}/Shader")
        if shader is None or (hasattr(shader, "IsValid") and not shader.IsValid()):
            continue
        if "diffuse_color" in mat_p:
            _set_vec3_attr(shader, "inputs:diffuseColor", mat_p["diffuse_color"], Gf)
        if "roughness" in mat_p:
            _set_shader_attr(shader, "inputs:roughness", float(mat_p["roughness"]))
        if "emissive_color" in mat_p:
            _set_vec3_attr(shader, "inputs:emissiveColor", mat_p["emissive_color"], Gf)
    return chosen


sys.modules.setdefault("mdp.indoor_mimic_env", sys.modules[__name__])
sys.modules.setdefault("arcproLab.mdp.indoor_mimic_env", sys.modules[__name__])
