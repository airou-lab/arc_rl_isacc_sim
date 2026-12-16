"""Pure-CPU Contract Suite for M010 Indoor Sim-to-Real Visual, Telemetry & Actuator DR."""

from __future__ import annotations

import ast
import os
import sys

import gymnasium as gym
import numpy as np
import pytest
import torch

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARCPRO_LAB_DIR = os.path.join(ROOT_DIR, "arcproLab")
SCRIPTS_DIR = os.path.join(ARCPRO_LAB_DIR, "scripts")
for _p in (ROOT_DIR, ARCPRO_LAB_DIR, SCRIPTS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import mdp.indoor_sim2real_dr as indoor_alias
import train_marl
from arcproLab.agents.skrl_models import ARCProActor, ARCProCritic
from arcproLab.mdp.indoor_sim2real_dr import (
    INDOOR_EXTRA_MASKED_TELEMETRY_INDICES,
    IndoorActuatorDR,
    IndoorSim2RealConfig,
    apply_indoor_sim2real_cli_env,
    apply_indoor_visual_dr,
    get_tire_friction_pair,
    is_indoor_physics_dr_enabled,
    is_indoor_visual_dr_enabled,
    is_map_telemetry_masked,
)
from arcproLab.mdp.track_topology import TELEMETRY_DIM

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


def test_indoor_dr_module_hygiene_and_default_off_zero_regression(monkeypatch):
    """Verify zero sim imports, LOC cap <260, dual alias, and bit-exact OFF defaults."""
    mod_path = os.path.join(ARCPRO_LAB_DIR, "mdp", "indoor_sim2real_dr.py")
    src = _assert_no_sim_imports(mod_path)
    assert len(src.splitlines()) < 260, f"indoor_sim2real_dr.py exceeded 260 LOC: {len(src.splitlines())}"
    assert indoor_alias.apply_indoor_visual_dr is apply_indoor_visual_dr

    for var in (
        "ARCPRO_ENABLE_INDOOR_VISUAL_DR",
        "ARCPRO_INDOOR_PHYSICS_DR",
        "ARCPRO_MASK_MAP_TELEMETRY",
        "ARCPRO_TIRE_FRICTION",
    ):
        monkeypatch.delenv(var, raising=False)

    assert is_indoor_visual_dr_enabled() is False
    assert is_indoor_physics_dr_enabled() is False
    assert is_map_telemetry_masked() is False
    assert get_tire_friction_pair() == (3.0, 3.0)

    img = torch.rand((2, 3, 224, 224), dtype=torch.float32)
    assert apply_indoor_visual_dr(img) is img

    dr = IndoorActuatorDR(4, "cpu")
    act = torch.tensor([[0.5, 0.8], [-0.4, -0.2], [0.0, 1.0], [-1.0, 0.3]], dtype=torch.float32)
    assert dr.apply(act) is act


def test_indoor_visual_dr_replaces_sky_preserves_peer_car_and_lane_tape():
    """Verify ceiling clutter replaces sky, spares colored peer cars & lane tape, and stays bounded."""
    img = torch.zeros((4, 3, 224, 224), dtype=torch.float32)
    # Uniform light gray USD sky above horizon (rows 0..95)
    img[:, :, :96, :] = 0.84
    # Neutral road asphalt below horizon (rows 96..224)
    img[:, :, 96:, :] = 0.50
    # Vivid orange peer F1Tenth poking above horizon at rows 84..96, cols 102..122
    img[:, 0, 84:96, 102:122] = 0.92
    img[:, 1, 84:96, 102:122] = 0.34
    img[:, 2, 84:96, 102:122] = 0.06
    # Vivid double-yellow centerline + crisp white outer stripe
    img[:, 0, 110:, 88:96] = 0.95
    img[:, 1, 110:, 88:96] = 0.82
    img[:, 2, 110:, 88:96] = 0.10
    img[:, :, 110:, 180:190] = 0.96

    cfg = IndoorSim2RealConfig(ceiling_prob=1.0, carpet_prob=1.0, fov_crop_prob=0.0, carpet_scale_range=(0.35, 0.45))
    gen = torch.Generator(device="cpu").manual_seed(123)
    out = apply_indoor_visual_dr(img, enabled=True, cfg=cfg, generator=gen)

    assert out.shape == img.shape and torch.isfinite(out).all()
    assert float(out.min()) >= 0.0 and float(out.max()) <= 1.0
    # Sky region should gain strong indoor contrast/variation instead of uniform 0.84
    assert float(out[:, :, :80, :90].std()) > 0.08
    # Orange peer car above horizon must remain intact (not overwritten by ceiling clutter)
    peer_out = out[:, :, 86:94, 104:120]
    assert float((peer_out[:, 0] - peer_out[:, 2]).mean()) > 0.75
    # Road asphalt darkened toward charcoal carpet while yellow & white markings stayed bright
    assert float(out[:, :, 150:200, 120:160].mean()) < 0.30
    assert float((out[:, 0, 150:200, 89:95] - out[:, 2, 150:200, 89:95]).mean()) > 0.70
    assert float(out[:, :, 150:200, 182:188].mean()) > 0.90

    # Also verify FOV crop + pitch shift runs cleanly with exact shape and finite pixels
    cfg_fov = IndoorSim2RealConfig(ceiling_prob=0.5, carpet_prob=0.5, fov_crop_prob=1.0)
    out_fov = apply_indoor_visual_dr(img, enabled=True, cfg=cfg_fov, generator=gen)
    assert out_fov.shape == img.shape and torch.isfinite(out_fov).all()


def test_map_telemetry_mask_and_actuator_dr_and_cli_wiring(monkeypatch):
    """Verify Actor masks (7, 10) while Critic stays privileged, ActuatorDR lag/bounds, and train_marl CLI."""
    assert INDOOR_EXTRA_MASKED_TELEMETRY_INDICES == (7, 10)
    obs_sp = gym.spaces.Box(low=-np.inf, high=np.inf, shape=(25088 + TELEMETRY_DIM + 32,), dtype=np.float32)
    act_sp = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,), dtype=np.float32)
    actor = ARCProActor(obs_sp, act_sp, device="cpu", equivariant=True, vision_mode="rgb", depth_bins=32)
    critic = ARCProCritic(gym.spaces.Box(low=-np.inf, high=np.inf, shape=(24,), dtype=np.float32), act_sp, device="cpu")

    raw_tel = torch.ones((2, TELEMETRY_DIM), dtype=torch.float32)
    monkeypatch.delenv("ARCPRO_MASK_MAP_TELEMETRY", raising=False)
    m_off = actor._mask_actor_telemetry(raw_tel)
    assert float(m_off[:, 7].abs().max()) == 1.0 and float(m_off[:, 10].abs().max()) == 1.0

    monkeypatch.setenv("ARCPRO_MASK_MAP_TELEMETRY", "1")
    m_on = actor._mask_actor_telemetry(raw_tel)
    for slot in (5, 6, 7, 8, 9, 10, 11):
        assert float(m_on[:, slot].abs().max()) == 0.0
    for slot in (0, 1, 2, 3, 4):
        assert float(m_on[:, slot].abs().min()) == 1.0
    # Original input tensor must never be mutated, and Critic still reads full privileged state
    assert float(raw_tel[:, 7].min()) == 1.0 and float(raw_tel[:, 10].min()) == 1.0
    c_val, _ = critic.compute({"states": torch.ones((2, 24), dtype=torch.float32)})
    assert torch.isfinite(c_val).all()

    # Actuator DR: verify exact 1-step & 2-step lag, brake preservation, bounds, and zero input mutation
    dr = IndoorActuatorDR(3, "cpu")
    dr.steer_gain[:] = torch.tensor([0.8, 0.7, 1.0])
    dr.steer_trim[:] = torch.tensor([0.02, -0.02, 0.0])
    dr.throttle_gain[:] = torch.tensor([0.9, 0.85, 1.0])
    dr.delay_steps[:] = torch.tensor([0, 1, 2])
    a0 = torch.tensor([[0.5, 0.6], [0.5, -0.8], [0.4, 0.5]], dtype=torch.float32)
    a0_ref = a0.clone()
    y0 = dr.apply(a0, enabled=True)
    assert torch.equal(a0, a0_ref)
    assert y0[0, 0].item() == pytest.approx(0.5 * 0.8 + 0.02, abs=1e-5)
    assert y0[1, 1].item() == pytest.approx(-0.8, abs=1e-5)  # Negative brake preserved!

    a1 = torch.tensor([[-0.5, 0.2], [-0.5, 0.4], [-0.4, 0.9]], dtype=torch.float32)
    y1 = dr.apply(a1, enabled=True)
    # Env 1 (delay=1) still executes a0; Env 2 (delay=2) still executes a0; Env 0 (delay=0) executes a1
    assert y1[0, 0].item() == pytest.approx(-0.5 * 0.8 + 0.02, abs=1e-5)
    assert y1[1, 0].item() == pytest.approx(0.5 * 0.7 - 0.02, abs=1e-5)
    assert y1[2, 0].item() == pytest.approx(0.4, abs=1e-5)
    dr.reset(torch.tensor([False, True, False]))
    assert bool(dr._has_step[1].item()) is False and bool(dr._has_step[0].item()) is True

    # CLI flags & env export in train_marl.py (and verify LOC cap <360)
    with open(os.path.join(SCRIPTS_DIR, "train_marl.py"), encoding="utf-8") as fp:
        assert len(fp.read().splitlines()) < 360
    parsed = train_marl.build_arg_parser(include_app_launcher=False).parse_args(["--indoor_sim2real"])
    assert apply_indoor_sim2real_cli_env(parsed) is True
    assert os.environ["ARCPRO_ENABLE_LIGHT_DR"] == "1"
    assert os.environ["ARCPRO_ENABLE_INDOOR_VISUAL_DR"] == "1"
    assert os.environ["ARCPRO_INDOOR_PHYSICS_DR"] == "1"
    assert os.environ["ARCPRO_MASK_MAP_TELEMETRY"] == "1"
    assert get_tire_friction_pair()[0] == pytest.approx(1.05, abs=1e-5)
