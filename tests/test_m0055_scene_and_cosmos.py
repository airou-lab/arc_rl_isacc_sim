"""Pure-CPU Contract Suite for Milestone M005.5:
Phase 01: Track Backend & Collision Proxy Split (track_collision_only_1x.usda, ARCProEnvCfg, ARCProMARLEnvCfg)
Phase 02: RTX 3060-Safe Lighting & Exposure Domain Randomization (arcproLab/mdp/visual_dr.py, SKRLFlattenWrapper)
Phase 03: Single & MARL Multimodal Cosmos / HDF5 Recorder & Prompt Templates (cosmos_recorder.py, arcpro_cosmos_templates.json)
"""

from __future__ import annotations

import ast
import importlib.util
import json
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest
import torch

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARCPRO_LAB_DIR = os.path.join(ROOT_DIR, "arcproLab")
SCRIPTS_DIR = os.path.join(ARCPRO_LAB_DIR, "scripts")
for _p in (ROOT_DIR, ARCPRO_LAB_DIR, SCRIPTS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import cosmos_recorder as cr
import mdp.visual_dr as vdr_alias
from arcproLab.agents.skrl_wrappers import SKRLFlattenWrapper
from arcproLab.arcpro_env_cfg import ARCProEnvCfg
from arcproLab.arcpro_env_cfg import resolve_track_usd_path as resolve_single_track
from arcproLab.arcpro_marl_env_cfg import (
    ARCProMARLEnvCfg,
    build_marl_camera_data_types,
    build_marl_track_spawns,
)
from arcproLab.arcpro_marl_env_cfg import resolve_track_usd_path as resolve_marl_track
from arcproLab.mdp.visual_dr import (
    LightDRConfig,
    apply_exposure_glare_shadow_dr,
    apply_stage_light_dr,
    is_light_dr_enabled,
    kelvin_to_rgb,
    randomize_lighting_event,
    sample_light_dr_params,
)

pytestmark = pytest.mark.cpu


class _MockAttr:
    def __init__(self) -> None:
        self.value = None

    def IsValid(self) -> bool:
        return True

    def Set(self, val) -> None:
        self.value = val


class _MockPrim:
    def __init__(self) -> None:
        self.attrs: dict[str, _MockAttr] = {}

    def IsValid(self) -> bool:
        return True

    def GetAttribute(self, name: str) -> _MockAttr:
        return self.attrs.setdefault(name, _MockAttr())


class _MockStage:
    def __init__(self) -> None:
        self.prims: dict[str, _MockPrim] = {"/World/light": _MockPrim(), "/World/domeLight": _MockPrim()}

    def GetPrimAtPath(self, path: str) -> _MockPrim | None:
        return self.prims.get(path)


class _MockH5Group:
    def __init__(self) -> None:
        self.children: dict[str, object] = {}
        self.attrs: dict[str, object] = {}

    def create_group(self, name: str) -> _MockH5Group:
        grp = _MockH5Group()
        self.children[name] = grp
        return grp

    def create_dataset(self, name: str, data: np.ndarray, **kwargs) -> np.ndarray:
        del kwargs
        arr = np.asarray(data).copy()
        self.children[name] = arr
        return arr

    def __getitem__(self, key: str):
        cur: object = self
        for part in key.strip("/").split("/"):
            cur = cur.children[part]  # type: ignore[attr-defined]
        return cur


class _MockH5File(_MockH5Group):
    def __init__(self, path: str, mode: str = "w") -> None:
        super().__init__()
        self.path, self.mode = path, mode

    def __enter__(self) -> _MockH5File:
        return self

    def __exit__(self, exc_type, exc, tb) -> bool:
        return False


def test_phase01_collision_usd_and_backend_split(monkeypatch):
    """Verify track_collision_only_1x.usda and zero-regression USD vs NuRec split on single & MARL cfgs."""
    col_usd = os.path.join(ROOT_DIR, "openStreetUSD", "track_collision_only_1x.usda")
    assert os.path.isfile(col_usd)
    with open(col_usd, encoding="utf-8") as fp:
        usd_txt = fp.read()
    for token in ('defaultPrim = "Track"', 'upAxis = "Z"', "(0.125, 0.125, 0.125)", "@./no_graph_sim_clean_1x.usda@", 'purpose = "guide"', 'visibility = "invisible"', "active = false"):
        assert token in usd_txt, f"Missing required USD token: {token}"

    for k in ("ARCPRO_TRACK_BACKEND", "ARCPRO_TRACK_VISUAL_USD", "ARCPRO_ENABLE_LIGHT_DR"):
        monkeypatch.delenv(k, raising=False)

    assert resolve_single_track("usd", "").endswith("track_1x_wrapper.usda")
    assert resolve_single_track("nurec", "").endswith("track_collision_only_1x.usda")
    assert resolve_marl_track("usd", "/tmp/twin.usdz").endswith("track_collision_only_1x.usda")

    # Default USD mode must be bit-exact zero-regression
    scfg_def = ARCProEnvCfg()
    assert scfg_def.track_backend == "usd" and scfg_def.track_visual_usd == ""
    assert scfg_def.enable_light_dr is False
    assert scfg_def.scene.track.spawn.usd_path.endswith("track_1x_wrapper.usda")
    assert not hasattr(scfg_def.scene, "visual_track")
    assert not hasattr(scfg_def.events, "randomize_lighting")

    mcfg_def = ARCProMARLEnvCfg()
    m_spawns_def = build_marl_track_spawns(mcfg_def, "/World/envs/env_.*")
    assert len(m_spawns_def) == 1
    assert m_spawns_def[0][0].endswith("/Track")
    assert m_spawns_def[0][1].usd_path.endswith("track_1x_wrapper.usda")
    assert build_marl_camera_data_types(mcfg_def) == ["rgb", "distance_to_image_plane"]

    # NuRec / split mode + extra camera data types + lighting DR
    monkeypatch.setenv("ARCPRO_TRACK_BACKEND", "nurec")
    monkeypatch.setenv("ARCPRO_TRACK_VISUAL_USD", "/tmp/arcpro_nurec_twin.usdz")
    monkeypatch.setenv("ARCPRO_ENABLE_LIGHT_DR", "1")
    scfg_nr = ARCProEnvCfg()
    scfg_nr.extra_camera_data_types = ("rgb", "normals", "semantic_segmentation")
    scfg_nr.__post_init__()
    assert scfg_nr.scene.track.spawn.usd_path.endswith("track_collision_only_1x.usda")
    assert hasattr(scfg_nr.scene, "visual_track")
    assert scfg_nr.scene.visual_track.spawn.usd_path == "/tmp/arcpro_nurec_twin.usdz"
    assert scfg_nr.scene.visual_track.spawn.collision_props.collision_enabled is False
    assert scfg_nr.scene.visual_track.spawn.rigid_props.rigid_body_enabled is False
    assert "normals" in scfg_nr.scene.tiled_camera.data_types
    assert "semantic_segmentation" in scfg_nr.scene.tiled_camera.data_types
    assert hasattr(scfg_nr.events, "randomize_lighting")

    mcfg_nr = ARCProMARLEnvCfg()
    mcfg_nr.extra_camera_data_types = ("normals", "semantic_segmentation")
    mcfg_nr.__post_init__()
    m_spawns_nr = build_marl_track_spawns(mcfg_nr, "/World/envs/env_.*")
    assert len(m_spawns_nr) == 2
    assert m_spawns_nr[0][1].usd_path.endswith("track_collision_only_1x.usda")
    assert m_spawns_nr[1][0].endswith("/VisualTrack")
    assert m_spawns_nr[1][1].usd_path == "/tmp/arcpro_nurec_twin.usdz"
    assert m_spawns_nr[1][1].collision_props.collision_enabled is False
    assert m_spawns_nr[1][1].rigid_props.rigid_body_enabled is False
    assert build_marl_camera_data_types(mcfg_nr) == ["rgb", "distance_to_image_plane", "normals", "semantic_segmentation"]

    with open(os.path.join(ARCPRO_LAB_DIR, "arcpro_marl_env.py"), encoding="utf-8") as fp:
        marl_env_lines = len(fp.read().splitlines())
    assert marl_env_lines < 450, f"arcpro_marl_env.py exceeded 450 LOC: {marl_env_lines}"


def test_phase02_visual_dr_pure_cpu_equivariance_and_zero_overhead(monkeypatch):
    """Verify visual_dr.py LOC/import hygiene, Kelvin/stage bounds, mirror equivariance & wrapper zero-overhead default."""
    vdr_path = os.path.join(ARCPRO_LAB_DIR, "mdp", "visual_dr.py")
    with open(vdr_path, encoding="utf-8") as fp:
        src = fp.read()
    assert len(src.splitlines()) < 180, f"visual_dr.py exceeded 180 LOC: {len(src.splitlines())}"
    tree = ast.parse(src, filename=vdr_path)
    for stmt in tree.body:
        if isinstance(stmt, ast.Import):
            for a in stmt.names:
                assert not a.name.startswith(("isaaclab", "omni", "pxr"))
        elif isinstance(stmt, ast.ImportFrom) and stmt.module:
            assert not stmt.module.startswith(("isaaclab", "omni", "pxr"))
    assert vdr_alias.apply_stage_light_dr is apply_stage_light_dr

    warm, cool = kelvin_to_rgb(4500.0), kelvin_to_rgb(7500.0)
    assert warm[0] > warm[2] and cool[2] > cool[0]
    assert all(0.0 <= c <= 1.0 for c in (*warm, *cool))

    cfg = LightDRConfig()
    g = torch.Generator().manual_seed(42)
    for _ in range(16):
        p = sample_light_dr_params(cfg, generator=g)
        assert cfg.sun_intensity_range[0] <= p["sun_intensity"] <= cfg.sun_intensity_range[1]
        assert cfg.sun_elevation_deg_range[0] <= p["sun_elevation_deg"] <= cfg.sun_elevation_deg_range[1]
        assert cfg.sun_azimuth_deg_range[0] <= p["sun_azimuth_deg"] <= cfg.sun_azimuth_deg_range[1]
        assert cfg.sun_kelvin_range[0] <= p["sun_kelvin"] <= cfg.sun_kelvin_range[1]
        assert cfg.dome_intensity_range[0] <= p["dome_intensity"] <= cfg.dome_intensity_range[1]

    stage = _MockStage()
    monkeypatch.setenv("ARCPRO_ENABLE_LIGHT_DR", "0")
    assert is_light_dr_enabled() is False
    assert randomize_lighting_event(SimpleNamespace(scene=SimpleNamespace(stage=stage))) is None
    assert stage.prims["/World/light"].attrs == {}

    monkeypatch.setenv("ARCPRO_ENABLE_LIGHT_DR", "1")
    assert is_light_dr_enabled() is True
    applied = randomize_lighting_event(SimpleNamespace(scene=SimpleNamespace(stage=stage)))
    assert applied is not None
    assert stage.prims["/World/light"].attrs["inputs:intensity"].value == pytest.approx(applied["sun_intensity"])
    assert stage.prims["/World/domeLight"].attrs["inputs:intensity"].value == pytest.approx(applied["dome_intensity"])
    assert "xformOp:rotateXYZ" in stage.prims["/World/light"].attrs
    assert apply_stage_light_dr(None, applied)["sun_intensity"] == pytest.approx(applied["sun_intensity"])

    # Exposure/glare/shadow DR: identity when disabled & bit-exact flip equivariance when mirror_symmetric=True
    img = torch.rand((2, 3, 32, 32), generator=torch.Generator().manual_seed(11))
    assert apply_exposure_glare_shadow_dr(img, enabled=False) is img
    out_orig = apply_exposure_glare_shadow_dr(img, enabled=True, generator=torch.Generator().manual_seed(99), mirror_symmetric=True)
    out_flip = apply_exposure_glare_shadow_dr(torch.flip(img, dims=[-1]), enabled=True, generator=torch.Generator().manual_seed(99), mirror_symmetric=True)
    assert float((out_flip - torch.flip(out_orig, dims=[-1])).abs().max().item()) == 0.0
    assert float(out_orig.min().item()) >= 0.0 and float(out_orig.max().item()) <= 1.0

    # SKRLFlattenWrapper zero-overhead default check when ARCPRO_ENABLE_LIGHT_DR=0 vs active when =1
    stub = object.__new__(SKRLFlattenWrapper)
    monkeypatch.setenv("ARCPRO_ENABLE_LIGHT_DR", "0")
    torch.manual_seed(123)
    w_off_1 = SKRLFlattenWrapper._apply_visual_domain_randomization(stub, img.clone())
    torch.manual_seed(123)
    w_off_2 = SKRLFlattenWrapper._apply_visual_domain_randomization(stub, img.clone())
    assert torch.equal(w_off_1, w_off_2)
    monkeypatch.setenv("ARCPRO_ENABLE_LIGHT_DR", "1")
    torch.manual_seed(123)
    w_on = SKRLFlattenWrapper._apply_visual_domain_randomization(stub, img.clone())
    assert not torch.equal(w_off_1, w_on)


def test_phase03_cosmos_recorder_and_templates_cpu(tmp_path):
    """Verify cosmos_recorder.py LOC/import/eval hygiene, HDF5 schema, and IsaacLab cosmos_prompt_gen.py compatibility."""
    rec_path = os.path.join(SCRIPTS_DIR, "cosmos_recorder.py")
    with open(rec_path, encoding="utf-8") as fp:
        src = fp.read()
    assert len(src.splitlines()) < 340, f"cosmos_recorder.py exceeded 340 LOC: {len(src.splitlines())}"
    tree = ast.parse(src, filename=rec_path)
    for stmt in tree.body:
        if isinstance(stmt, ast.Import):
            for a in stmt.names:
                assert not a.name.startswith(("isaaclab", "omni", "pxr", "h5py"))
        elif isinstance(stmt, ast.ImportFrom) and stmt.module:
            assert not stmt.module.startswith(("isaaclab", "omni", "pxr", "h5py"))
    assert "training=False, augment=False" in src
    main_fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "main")
    finally_blocks = [n.finalbody for n in ast.walk(main_fn) if isinstance(n, ast.Try) and n.finalbody]
    assert any(
        isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute) and c.func.attr == "close"
        and isinstance(c.func.value, ast.Name) and c.func.value.id == "env"
        for fb in finally_blocks for stmt in fb for c in ast.walk(stmt)
    )

    ns = cr.build_arg_parser(include_app_launcher=False).parse_args(["--mode", "single", "--steps", "50", "--enable_light_dr"])
    assert ns.mode == "single" and ns.steps == 50 and ns.enable_light_dr is True and ns.headed is False

    # Pure-CPU modality formatting & Lambertian shading
    normals = cr.normalize_normals_to_01(np.array([[[-1.0, 0.0, 1.0], [0.0, 0.0, -1.0]]], dtype=np.float32))
    assert normals.shape == (1, 2, 3) and normals.dtype == np.float32
    assert float(normals[0, 0, 2]) == pytest.approx(1.0) and float(normals[0, 1, 2]) == pytest.approx(0.0)

    seg_rgba = cr.format_segmentation_rgba(np.array([[0, 3]], dtype=np.int32))
    assert seg_rgba.shape == (1, 2, 4) and seg_rgba.dtype == np.uint8 and int(seg_rgba[0, 1, 3]) == 255
    shaded = cr.compute_shaded_segmentation(seg_rgba, normals)
    assert shaded.shape == (1, 2, 4) and shaded.dtype == np.uint8
    assert np.all(shaded[0, 1, :3] == (seg_rgba[0, 1, :3] * 0.5).astype(np.uint8))

    dep = cr.format_depth_hw1(np.array([[np.nan, np.inf, -1.0, 2.5]], dtype=np.float32), max_depth=10.0)
    assert dep.shape == (1, 4, 1) and dep.dtype == np.float32
    assert dep[0, :, 0].tolist() == pytest.approx([10.0, 10.0, 0.0, 2.5])

    # Write mock HDF5 verifying exact IsaacLab schema & auto shaded_segmentation derivation
    holder: dict[str, _MockH5File] = {}

    def _mock_open(path: str, mode: str = "w") -> _MockH5File:
        f = _MockH5File(path, mode)
        holder["f"] = f
        return f

    demo = {
        "obs": {
            "front_cam": np.zeros((4, 8, 8, 3), dtype=np.uint8),
            "front_cam_depth": np.ones((4, 8, 8, 1), dtype=np.float32),
            "front_cam_normals": np.full((4, 8, 8, 3), 0.5, dtype=np.float32),
            "front_cam_segmentation": np.full((4, 8, 8, 4), 200, dtype=np.uint8),
            "agent_1_front_cam": np.zeros((4, 8, 8, 3), dtype=np.uint8),
            "telemetry": np.zeros((4, 3, 12), dtype=np.float32),
        },
        "actions": np.zeros((4, 3, 2), dtype=np.float32),
    }
    out_h5 = str(tmp_path / "demo.hdf5")
    cr.write_cosmos_hdf5(out_h5, [demo], metadata={"mode": "marl"}, h5py_mod=SimpleNamespace(File=_mock_open))
    h5f = holder["f"]
    for key in ("front_cam", "front_cam_depth", "front_cam_normals", "front_cam_segmentation", "front_cam_shaded_segmentation", "agent_1_front_cam", "telemetry"):
        assert key in h5f["data/demo_0/obs"].children
    assert h5f["data/demo_0/actions"].shape == (4, 3, 2)
    assert h5f["data"].attrs["total"] == 4
    assert json.loads(h5f["data"].attrs["env_args"])["mode"] == "marl"

    # Verify arcpro_cosmos_templates.json schema & live IsaacLab cosmos_prompt_gen.py compatibility
    tpl_path = os.path.join(ARCPRO_LAB_DIR, "assets", "cosmos", "arcpro_cosmos_templates.json")
    assert os.path.isfile(tpl_path)
    with open(tpl_path, encoding="utf-8") as fp:
        tpl = json.load(fp)
    assert isinstance(tpl, dict) and len(tpl) >= 4
    assert all(isinstance(v, list) and len(v) > 0 and all(isinstance(s, str) for s in v) for v in tpl.values())
    pgen_path = "/home/arika/IsaacLab/scripts/tools/cosmos/cosmos_prompt_gen.py"
    if os.path.isfile(pgen_path):
        spec = importlib.util.spec_from_file_location("isaaclab_cosmos_prompt_gen", pgen_path)
        assert spec is not None and spec.loader is not None
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        prompt = mod.generate_prompt(tpl_path)
        assert isinstance(prompt, str) and len(prompt) > 60
