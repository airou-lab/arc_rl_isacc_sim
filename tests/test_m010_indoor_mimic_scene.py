"""Pure-CPU Contract Suite for Milestone M010 Opt-In 3D Indoor Mimic Environment."""

from __future__ import annotations

import ast
import math
import os
import sys
from typing import Any

import pytest
import torch

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARCPRO_LAB_DIR = os.path.join(ROOT_DIR, "arcproLab")
SCRIPTS_DIR = os.path.join(ARCPRO_LAB_DIR, "scripts")
for _p in (ROOT_DIR, ARCPRO_LAB_DIR, SCRIPTS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import mdp.indoor_mimic_env as mimic_alias
import play_marl
import train_marl

import arcproLab.arcpro_marl_env_cfg as marl_cfg_mod
import arcproLab.mdp.indoor_mimic_env as mimic_pkg
from arcproLab.arcpro_marl_env_cfg import ARCProMARLEnvCfg, build_marl_track_spawns
from arcproLab.mdp import training_presets as tp
from arcproLab.mdp.depth_corridor import DepthCorridorConfig, DepthCorridorSlicer
from arcproLab.mdp.indoor_mimic_env import (
    HALL_CENTER_XY,
    INDOOR_MATERIAL_NAMES,
    INDOOR_MATERIAL_PALETTES,
    TRACK_PAVEMENT_X,
    TRACK_PAVEMENT_Y,
    build_indoor_dome_light_cfg,
    build_indoor_mimic_primitives,
    is_indoor_mimic_env_enabled,
    randomize_indoor_mimic_materials,
    resolve_indoor_hdri_path,
    sample_indoor_material_params,
    spawn_indoor_mimic_env,
)
from arcproLab.mdp.indoor_sim2real_dr import (
    IndoorSim2RealConfig,
    apply_indoor_visual_dr,
)

pytestmark = pytest.mark.cpu


def _assert_no_sim_imports(py_path: str) -> str:
    with open(py_path, encoding="utf-8") as fp:
        src = fp.read()
    tree = ast.parse(src, filename=py_path)
    forbidden = ("isaaclab", "omni", "pxr", "carb")
    for stmt in tree.body:
        if isinstance(stmt, ast.Import):
            for alias in stmt.names:
                assert not alias.name.startswith(forbidden), f"Forbidden import {alias.name} in {py_path}"
        elif isinstance(stmt, ast.ImportFrom) and stmt.module:
            assert not stmt.module.startswith(forbidden), f"Forbidden import {stmt.module} in {py_path}"
    return src


def _synth_floor_and_wall_depth(
    cfg: DepthCorridorConfig,
    floor_z_m: float = -0.015,
    wall_x_m: float = 5.50,
    wall_z_top_m: float = 7.0,
    car_box: tuple[float, float, float, float, float] | None = None,
) -> torch.Tensor:
    """Synthesize pinhole distance_to_image_plane (1, 224, 224, 1) for floor + perimeter wall."""
    H, W = cfg.img_height, cfg.img_width
    fx = (W * cfg.focal_length) / cfg.horizontal_aperture
    fy = (H * cfg.focal_length) / cfg.horizontal_aperture
    cx, cy = 0.5 * W, 0.5 * H
    rows = (torch.arange(H, dtype=torch.float32) + 0.5).unsqueeze(1)
    cols = (torch.arange(W, dtype=torch.float32) + 0.5).unsqueeze(0)
    ay = (rows - cy) / fy
    ax = (cols - cx) / fx
    cos_p, sin_p = math.cos(cfg.camera_pitch_rad), math.sin(cfg.camera_pitch_rad)
    a_x = cos_p - ay * sin_p
    a_z = sin_p + ay * cos_p

    z_floor = torch.where(
        a_z > 1e-4,
        (cfg.camera_height_ground_m - floor_z_m) / torch.clamp(a_z, min=1e-4),
        torch.full_like(a_z, float("inf")),
    )
    z_wall = wall_x_m / torch.clamp(a_x, min=1e-4)
    z_wall_world = cfg.camera_height_ground_m - z_wall * a_z
    hit_wall = (a_x > 1e-4) & (z_wall_world >= floor_z_m) & (z_wall_world <= wall_z_top_m) & (z_wall < z_floor)
    z_img = torch.where(hit_wall, z_wall, z_floor).expand(H, W).clone()

    if car_box is not None:
        x_box, y_c, half_w, z_bot, z_top = car_box
        z_c = x_box / torch.clamp(a_x, min=1e-4)
        z_world = cfg.camera_height_ground_m - z_c * a_z
        y_left = -z_c * ax
        hit_car = (
            (a_x > 1e-4)
            & (z_world >= z_bot)
            & (z_world <= z_top)
            & ((y_left - y_c).abs() <= half_w)
            & (z_c < z_img)
        )
        z_img = torch.where(hit_car, z_c.expand(H, W), z_img)
    return z_img.unsqueeze(0).unsqueeze(-1)


def _aabb_xy_distance(
    prim_xy_bounds: tuple[float, float, float, float],
    ref_x: tuple[float, float],
    ref_y: tuple[float, float],
) -> float:
    x0, x1, y0, y1 = prim_xy_bounds
    dx = max(0.0, ref_x[0] - x1, x0 - ref_x[1])
    dy = max(0.0, ref_y[0] - y1, y0 - ref_y[1])
    return math.hypot(dx, dy)


def test_indoor_mimic_hygiene_alias_and_default_off_zero_regression(monkeypatch, tmp_path):
    """Verify zero top-level sim imports, LOC caps, dual module alias, and OFF zero-regression."""
    forbidden_loaded = [m for m in sys.modules if m.startswith(("isaaclab", "omni", "pxr", "carb"))]
    assert not forbidden_loaded, f"Sim modules leaked on pure-CPU import: {forbidden_loaded}"

    mimic_path = os.path.join(ARCPRO_LAB_DIR, "mdp", "indoor_mimic_env.py")
    src = _assert_no_sim_imports(mimic_path)
    assert len(src.splitlines()) < 280, f"indoor_mimic_env.py exceeded 280 LOC: {len(src.splitlines())}"
    assert mimic_alias is mimic_pkg
    assert mimic_alias.spawn_indoor_mimic_env is spawn_indoor_mimic_env

    # Verify MARL env & play_marl LOC caps and wiring hooks
    with open(os.path.join(ARCPRO_LAB_DIR, "arcpro_marl_env.py"), encoding="utf-8") as fp:
        marl_env_src = fp.read()
    assert len(marl_env_src.splitlines()) < 450
    for token in (
        "build_indoor_dome_light_cfg",
        "spawn_indoor_mimic_env",
        "randomize_indoor_mimic_materials",
        "70.0 if self.cfg.indoor_mimic_env else 10.0",
    ):
        assert token in marl_env_src
    with open(os.path.join(SCRIPTS_DIR, "play_marl.py"), encoding="utf-8") as fp:
        play_src = fp.read()
    assert len(play_src.splitlines()) < 260

    monkeypatch.delenv("ARCPRO_INDOOR_MIMIC_ENV", raising=False)
    monkeypatch.delenv("ARCPRO_INDOOR_HDRI_PATH", raising=False)
    monkeypatch.delenv("ARCPRO_TRACK_BACKEND", raising=False)
    monkeypatch.delenv("ARCPRO_TRACK_VISUAL_USD", raising=False)

    assert is_indoor_mimic_env_enabled() is False
    cfg_off = ARCProMARLEnvCfg()
    assert cfg_off.indoor_mimic_env is False
    assert len(build_marl_track_spawns(cfg_off)) == 1
    assert spawn_indoor_mimic_env(None, cfg_off) == 0

    dome_off = build_indoor_dome_light_cfg(marl_cfg_mod.sim_utils, False)
    assert getattr(dome_off, "texture_file", None) is None
    assert dome_off.intensity == pytest.approx(600.0)

    # Opt-in ON: env flag propagates into ARCProMARLEnvCfg & HDRI dome light resolves cleanly
    fake_hdr = str(tmp_path / "studio_test.hdr")
    with open(fake_hdr, "wb") as fp:
        fp.write(b"#?RADIANCE\n")
    monkeypatch.setenv("ARCPRO_INDOOR_MIMIC_ENV", "1")
    monkeypatch.setenv("ARCPRO_INDOOR_HDRI_PATH", fake_hdr)
    assert is_indoor_mimic_env_enabled() is True
    assert resolve_indoor_hdri_path() == fake_hdr
    cfg_on = ARCProMARLEnvCfg()
    assert cfg_on.indoor_mimic_env is True
    assert len(build_marl_track_spawns(cfg_on)) == 1

    dome_on = build_indoor_dome_light_cfg(marl_cfg_mod.sim_utils, True)
    assert dome_on.texture_file == fake_hdr
    assert dome_on.texture_format == "latlong"

    # NuRec / visual-USD split mode auto-skips procedural indoor mimic spawning
    cfg_nurec = ARCProMARLEnvCfg(indoor_mimic_env=True, track_backend="nurec")
    assert spawn_indoor_mimic_env(None, cfg_nurec) == 0
    cfg_vis = ARCProMARLEnvCfg(indoor_mimic_env=True, track_visual_usd="/tmp/twin.usdz")
    assert spawn_indoor_mimic_env(None, cfg_vis) == 0


def test_indoor_mimic_geometry_clearances_and_depth_corridor_safety():
    """Verify enclosure geometry clearances, shadow flags, and zero DepthCorridorSlicer false triggers."""
    prims = build_indoor_mimic_primitives()
    by_name = {p["name"]: p for p in prims}
    assert "floor_apron" in by_name
    assert len(HALL_CENTER_XY) == 2

    # 1. Floor apron: top face == -0.015 m, covers track pavement, fits inside env_spacing=60m
    floor = by_name["floor_apron"]
    fx, fy, fz = floor["size"]
    tx, ty, tz = floor["translation"]
    assert tz + 0.5 * fz == pytest.approx(-0.015, abs=1e-6)
    assert tx - 0.5 * fx <= TRACK_PAVEMENT_X[0] and tx + 0.5 * fx >= TRACK_PAVEMENT_X[1]
    assert ty - 0.5 * fy <= TRACK_PAVEMENT_Y[0] and ty + 0.5 * fy >= TRACK_PAVEMENT_Y[1]
    assert fx < 60.0 and fy < 60.0
    assert floor["material"] in INDOOR_MATERIAL_NAMES

    # 2. Walls, wainscoting bands & columns: >= 5.50 m outside track pavement and < 59.0 m footprint
    perimeter = [p for p in prims if p["name"].startswith(("wall_", "wainscot_", "col_"))]
    assert sum(p["name"].startswith("wall_") for p in perimeter) >= 4
    assert sum(p["name"].startswith("wainscot_") for p in perimeter) >= 4
    assert sum(p["name"].startswith("col_") for p in perimeter) >= 8

    min_x, max_x, min_y, max_y = float("inf"), float("-inf"), float("inf"), float("-inf")
    for p in perimeter:
        sx, sy, _ = p["size"]
        px, py, _ = p["translation"]
        x0, x1 = px - 0.5 * sx, px + 0.5 * sx
        y0, y1 = py - 0.5 * sy, py + 0.5 * sy
        min_x, max_x = min(min_x, x0), max(max_x, x1)
        min_y, max_y = min(min_y, y0), max(max_y, y1)
        dist = _aabb_xy_distance((x0, x1, y0, y1), TRACK_PAVEMENT_X, TRACK_PAVEMENT_Y)
        assert dist >= 5.50 - 1e-6, f"{p['name']} clearance {dist:.3f} m < 5.50 m"
        assert p["material"] in INDOOR_MATERIAL_NAMES
    assert (max_x - min_x) < 59.0 and (max_y - min_y) < 59.0

    # 3. Ceiling trusses & overhead light strips: z >= 6.5 m and do_not_cast_shadows is True
    overhead = [p for p in prims if p["name"].startswith(("truss_", "light_strip_"))]
    assert sum(p["name"].startswith("truss_") for p in overhead) >= 4
    assert sum(p["name"].startswith("light_strip_") for p in overhead) >= 3
    for p in overhead:
        _, _, sz = p["size"]
        _, _, pz = p["translation"]
        assert pz >= 6.5 and (pz - 0.5 * sz) >= 6.5, f"{p['name']} too low: z={pz}, sz={sz}"
        assert p["do_not_cast_shadows"] is True
        assert p["material"] in INDOOR_MATERIAL_NAMES

    # 4. Pinhole depth of flush -0.015 m floor + 5.50 m perimeter wall -> strict 0.0 proximity
    d_cfg = DepthCorridorConfig()
    slicer = DepthCorridorSlicer(d_cfg)
    scene_depth = _synth_floor_and_wall_depth(d_cfg, floor_z_m=-0.015, wall_x_m=5.50)

    prox_eval = slicer(scene_depth, training=False)
    assert prox_eval.shape == (1, 32)
    assert float(prox_eval.max().item()) == 0.0, f"Eval phantom trigger: {prox_eval.max().item()}"

    torch.manual_seed(2026)
    prox_train = slicer(scene_depth.expand(64, -1, -1, -1).contiguous(), training=True)
    assert prox_train.shape == (64, 32)
    assert float(prox_train.max().item()) == 0.0, f"Train(64) phantom trigger: {prox_train.max().item()}"

    # Positive control: an F1Tenth opponent at 1.50 m in front of the same floor+wall IS detected
    car_depth = _synth_floor_and_wall_depth(
        d_cfg, floor_z_m=-0.015, wall_x_m=5.50, car_box=(1.50, 0.0, 0.1425, 0.04, 0.20)
    )
    assert float(slicer(car_depth, training=False).max().item()) > 0.25


def test_indoor_mimic_auto_skips_2d_sky_noise_while_keeping_carpet_and_probe_override(monkeypatch):
    """Verify ARCPRO_INDOOR_MIMIC_ENV=1 skips 2D sky replacement when cfg=None, keeps carpet DR & explicit override."""
    img = torch.zeros((8, 3, 224, 224), dtype=torch.float32)
    img[:, :, :96, :] = 0.84  # Uniform bright sky above horizon
    img[:, :, 96:, :] = 0.50  # Neutral roadbed asphalt below horizon
    img[:, 0, 110:, 88:96] = 0.95  # Double-yellow tape
    img[:, 1, 110:, 88:96] = 0.82
    img[:, 2, 110:, 88:96] = 0.10
    img[:, :, 110:, 180:190] = 0.96  # Crisp white outer line

    monkeypatch.setenv("ARCPRO_INDOOR_MIMIC_ENV", "1")
    out_auto = apply_indoor_visual_dr(img, enabled=True, cfg=None, generator=torch.Generator().manual_seed(17))
    assert out_auto.shape == img.shape and torch.isfinite(out_auto).all()
    # Step 1 sky replacement skipped -> upper sky remains uniform 0.84 even under FOV zoom
    sky_patch = out_auto[:, :, :55, :]
    assert float((sky_patch - 0.84).abs().max().item()) < 1e-4
    assert float(sky_patch.std().item()) < 1e-4
    # Step 2 carpet darkening still applied to roadbed while preserving yellow tape
    assert float(out_auto[:, :, 155:205, 115:165].mean().item()) < 0.44
    assert float((out_auto[:, 0, 155:205, 90:94] - out_auto[:, 2, 155:205, 90:94]).mean().item()) > 0.65

    # Explicit cfg=IndoorSim2RealConfig(ceiling_prob=1.0) still overrides sky for offline probe
    probe_cfg = IndoorSim2RealConfig(ceiling_prob=1.0, carpet_prob=0.0, fov_crop_prob=0.0)
    out_probe = apply_indoor_visual_dr(img, enabled=True, cfg=probe_cfg, generator=torch.Generator().manual_seed(17))
    assert float(out_probe[:, :, :75, :].std().item()) > 0.08


def test_indoor_mimic_material_dr_mock_stage_and_cli_parsers(monkeypatch):
    """Verify mock-stage material DR updates all 6 shaders and train_marl/play_marl accept --indoor_mimic_env."""
    assert len(INDOOR_MATERIAL_NAMES) == 6
    for mat_name in INDOOR_MATERIAL_NAMES:
        assert mat_name in INDOOR_MATERIAL_PALETTES and len(INDOOR_MATERIAL_PALETTES[mat_name]) >= 1

    class _MockAttr:
        def __init__(self) -> None:
            self.value: Any = None

        def IsValid(self) -> bool:
            return True

        def Set(self, val: Any) -> None:
            self.value = val

    class _MockPrim:
        def __init__(self) -> None:
            self.attrs = {
                "inputs:diffuseColor": _MockAttr(),
                "inputs:roughness": _MockAttr(),
                "inputs:emissiveColor": _MockAttr(),
            }

        def IsValid(self) -> bool:
            return True

        def GetAttribute(self, name: str) -> Any:
            return self.attrs.get(name)

    class _MockStage:
        def __init__(self) -> None:
            self.prims = {f"/World/Looks/{m}/Shader": _MockPrim() for m in INDOOR_MATERIAL_NAMES}

        def GetPrimAtPath(self, path: str) -> Any:
            return self.prims.get(path)

    stage = _MockStage()
    sampled = sample_indoor_material_params(generator=torch.Generator().manual_seed(99))
    assert set(sampled.keys()) == set(INDOOR_MATERIAL_NAMES)
    assert max(sampled["IndoorFloorMat"]["diffuse_color"]) <= 0.46 + 1e-6
    assert min(sampled["IndoorLightMat"]["emissive_color"]) >= 0.72 - 1e-6

    applied = randomize_indoor_mimic_materials(stage, generator=torch.Generator().manual_seed(99))
    assert set(applied.keys()) == set(INDOOR_MATERIAL_NAMES)
    for mat_name in INDOOR_MATERIAL_NAMES:
        shader = stage.prims[f"/World/Looks/{mat_name}/Shader"]
        assert shader.attrs["inputs:diffuseColor"].value == pytest.approx(applied[mat_name]["diffuse_color"])
        assert shader.attrs["inputs:roughness"].value == pytest.approx(applied[mat_name]["roughness"])
        assert shader.attrs["inputs:emissiveColor"].value == pytest.approx(applied[mat_name]["emissive_color"])
    # Safe no-op on stage=None
    assert set(randomize_indoor_mimic_materials(None).keys()) == set(INDOOR_MATERIAL_NAMES)

    # CLI parsers for train_marl.py and play_marl.py accept --indoor_mimic_env & --indoor-mimic-env
    monkeypatch.delenv("ARCPRO_HIGH_FIDELITY", raising=False)
    monkeypatch.delenv("ARCPRO_INDOOR_MIMIC_ENV", raising=False)

    t_parser = train_marl.build_arg_parser(include_app_launcher=False)
    assert t_parser.parse_args([]).indoor_mimic_env is False
    t_on = t_parser.parse_args(["--indoor_mimic_env"])
    assert t_on.indoor_mimic_env is True
    assert t_parser.parse_args(["--indoor-mimic-env"]).indoor_mimic_env is True
    assert tp.apply_high_fidelity_env(t_on) is False
    assert os.environ.get("ARCPRO_INDOOR_MIMIC_ENV") == "1"

    p_parser = play_marl.build_arg_parser(include_app_launcher=False)
    assert p_parser.parse_args([]).indoor_mimic_env is False
    assert p_parser.parse_args(["--indoor_mimic_env"]).indoor_mimic_env is True
    assert p_parser.parse_args(["--indoor-mimic-env"]).indoor_mimic_env is True
