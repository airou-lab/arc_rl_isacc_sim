#!/usr/bin/env python3
"""Pure-CPU Adversarial Contract Suite for Milestone M007 Phase 01:
32-Bin Geometry-Aware Depth Corridor & Exact-Equivariant Vision-Depth Actor-Critic.
"""

from __future__ import annotations

import math
import os
import sys

import gymnasium as gym
import pytest
import torch

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARCPRO_LAB_DIR = os.path.join(ROOT_DIR, "arcproLab")
for _p in (ROOT_DIR, ARCPRO_LAB_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from agents.skrl_models import ARCProActor, ARCProCritic  # noqa: E402
from agents.skrl_wrappers import SKRLFlattenWrapper  # noqa: E402
from agents.telemetry_ppo import mirror_observation_batch  # noqa: E402
from mdp.depth_corridor import (  # noqa: E402
    DepthCorridorConfig,
    DepthCorridorSlicer,
    encode_range_proximity,
)
from mdp.track_topology import (  # noqa: E402
    ACTION_MIRROR_SIGNS,
    ACTOR_MASKED_TELEMETRY_INDICES,
    CRITIC_TRAFFIC_DIM,
    CRITIC_TRAFFIC_MIRROR_SIGNS,
    DEPTH_BINS_DIM,
    TELEMETRY_DIM,
    TELEMETRY_MIRROR_SIGNS,
)

pytestmark = pytest.mark.cpu


def _synth_pinhole_depth(
    cfg: DepthCorridorConfig,
    ramp_deg: float = 0.0,
    ramp_start_x: float = 0.4,
    boxes: list[tuple[float, float, float, float, float]] | None = None,
) -> torch.Tensor:
    """Synthesize analytic pinhole distance_to_image_plane (1, 224, 224, 1).

    `boxes`: list of `(x_fwd, y_center_left, half_width, z_bot, z_top)` vertical faces.
    """
    H, W = cfg.img_height, cfg.img_width
    fx = (W * cfg.focal_length) / cfg.horizontal_aperture
    fy = (H * cfg.focal_length) / cfg.horizontal_aperture
    cx, cy = 0.5 * W, 0.5 * H
    rows = (torch.arange(H, dtype=torch.float32) + 0.5).unsqueeze(1)
    cols = (torch.arange(W, dtype=torch.float32) + 0.5).unsqueeze(0)
    ay = (rows - cy) / fy
    ax = (cols - cx) / fx
    cos_p, sin_p = math.cos(cfg.camera_pitch_rad), math.sin(cfg.camera_pitch_rad)
    a_x = cos_p - ay * sin_p  # forward ray component per unit Z_c
    a_z = sin_p + ay * cos_p  # downward ray component per unit Z_c

    # Flat road plane z_road = 0 => h_cam - Z_c * a_z = 0 => Z_c = h_cam / a_z
    z_ground = torch.where(
        a_z > 1e-4,
        cfg.camera_height_ground_m / torch.clamp(a_z, min=1e-4),
        torch.full_like(a_z, float("inf")),
    )
    z_img = z_ground.expand(H, W).clone()

    # Optional uphill ramp plane: z_road = tan(ramp_deg) * (x_fwd - ramp_start_x) for x_fwd >= ramp_start_x
    if ramp_deg > 0.0:
        m = math.tan(math.radians(ramp_deg))
        # h_cam - Z_c * a_z = m * (Z_c * a_x - ramp_start_x) => Z_c * (a_z + m * a_x) = h_cam + m * ramp_start_x
        denom = a_z + m * a_x
        z_ramp = torch.where(
            denom > 1e-4,
            (cfg.camera_height_ground_m + m * ramp_start_x)
            / torch.clamp(denom, min=1e-4),
            torch.full_like(denom, float("inf")),
        )
        x_ramp = z_ramp * a_x
        use_ramp = (x_ramp >= ramp_start_x) & (z_ramp > 0.05) & (z_ramp < z_img)
        z_img = torch.where(use_ramp.expand(H, W), z_ramp.expand(H, W), z_img)

    if boxes:
        for x_box, y_c, half_w, z_bot, z_top in boxes:
            z_c = x_box / torch.clamp(a_x, min=1e-4)  # (H, 1)
            z_world = cfg.camera_height_ground_m - z_c * a_z  # (H, 1)
            y_left = -z_c * ax  # (H, W)
            hit = (
                (a_x > 1e-4)
                & (z_world >= z_bot)
                & (z_world <= z_top)
                & ((y_left - y_c).abs() <= half_w)
                & (z_c < z_img)
            )
            z_img = torch.where(hit, z_c.expand(H, W), z_img)

    return z_img.unsqueeze(0).unsqueeze(-1)


def test_depth_slicer_rejects_flat_road_and_26_7_deg_outer_hill_ramps():
    """Prove zero false obstacles on flat asphalt and steepest 26.7 deg OUTER 3D hill ramps."""
    forbidden = [
        m for m in sys.modules if m.startswith("isaaclab") or m.startswith("omni")
    ]
    assert not forbidden, f"Forbidden sim modules loaded: {forbidden}"

    cfg = DepthCorridorConfig()
    slicer = DepthCorridorSlicer(cfg)

    # 1. Pure flat road with sky=inf & NaN corner pixels must return exact 0.0 across all 32 bins
    flat = _synth_pinhole_depth(cfg, ramp_deg=0.0)
    flat[0, 0:10, :, 0] = float("nan")
    prox_flat = slicer(flat, training=False)
    assert prox_flat.shape == (1, DEPTH_BINS_DIM)
    assert torch.allclose(prox_flat, torch.zeros_like(prox_flat), atol=1e-6), (
        f"Flat road triggered phantom obstacle! max={prox_flat.max().item():.4f}"
    )

    # 2. Steepest OUTER 3D hill concave ramp (26.7 deg) rising ABOVE flat horizon must return exact 0.0
    ramp = _synth_pinhole_depth(cfg, ramp_deg=26.7, ramp_start_x=0.4)
    prox_ramp = slicer(ramp, training=False)
    assert torch.allclose(prox_ramp, torch.zeros_like(prox_ramp), atol=1e-6), (
        f"26.7 deg OUTER hill ramp triggered phantom obstacle! max={prox_ramp.max().item():.4f}"
    )


def test_depth_slicer_detects_opponent_chassis_speckle_immunity_and_exact_mirror():
    """Verify F1Tenth box detection on flat + hill, 1-px noise rejection, and bit-exact L/R symmetry."""
    cfg = DepthCorridorConfig()
    slicer = DepthCorridorSlicer(cfg)

    # Opponent F1Tenth (width 0.285m, height 0.04..0.18m) dead ahead at d = 1.20m
    car_ahead = _synth_pinhole_depth(
        cfg, boxes=[(1.20, 0.0, 0.1425, 0.04, 0.18)]
    )
    ranges = slicer.extract_ranges_m(car_ahead, training=False)
    prox = slicer(car_ahead, training=False)
    # Center bins 15 and 16 should detect ~1.20m while far edges stay 5.0m (prox=0.0)
    assert abs(float(ranges[0, 15].item()) - 1.20) < 0.05
    assert abs(float(ranges[0, 16].item()) - 1.20) < 0.05
    assert float(prox[0, 0].item()) == 0.0 and float(prox[0, 31].item()) == 0.0
    assert float(prox[0, 15].item()) > 0.30

    # Opponent standing ON TOP of the 26.7 deg hill at d = 1.50m (ramp base z = tan(26.7)*(1.5-0.4) = 0.553m)
    z_base = math.tan(math.radians(26.7)) * (1.50 - 0.40)
    car_on_hill = _synth_pinhole_depth(
        cfg,
        ramp_deg=26.7,
        ramp_start_x=0.4,
        boxes=[(1.50, 0.0, 0.1425, z_base + 0.02, z_base + 0.20)],
    )
    ranges_hill = slicer.extract_ranges_m(car_on_hill, training=False)
    assert abs(float(ranges_hill[0, 15].item()) - 1.50) < 0.06
    assert float(ranges_hill[0, 2].item()) == pytest.approx(cfg.d_max_m)

    # Single-pixel salt-and-pepper artifact on empty road must be rejected by order_stat_k=2
    speckle = _synth_pinhole_depth(cfg, ramp_deg=0.0)
    speckle[0, 95, 112, 0] = 0.40
    assert float(slicer(speckle, training=False).max().item()) == 0.0

    # Asymmetric left-side obstacle: exact horizontal mirror symmetry (0.000000 error)
    car_left = _synth_pinhole_depth(
        cfg, boxes=[(1.10, +0.35, 0.14, 0.04, 0.18)]
    )
    car_right = torch.flip(car_left, dims=[2])
    prox_l = slicer(car_left, training=False)
    prox_r = slicer(car_right, training=False)
    assert float(prox_l[0, :16].max().item()) > 0.35
    assert float(prox_l[0, 16:].max().item()) == 0.0
    assert torch.allclose(prox_r, torch.flip(prox_l, dims=[-1]), atol=1e-6)

    # Training-only RealSense DR stays strictly bounded in [0, 1] with zero NaNs
    prox_dr = slicer(car_ahead.repeat(8, 1, 1, 1), training=True)
    assert torch.isfinite(prox_dr).all()
    assert (prox_dr >= 0.0).all() and (prox_dr <= 1.0).all()
    assert encode_range_proximity(torch.tensor([0.20, 5.00])).tolist() == pytest.approx(
        [1.0, 0.0], abs=1e-6
    )


def test_actor_108_equivariance_zero_shock_warmstart_and_live_depth_gradients():
    """Verify 76->108 zero-shock warm-start, exact L/R equivariance, and masked telemetry isolation."""
    torch.manual_seed(7)
    act_space = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,))
    obs_76 = gym.spaces.Box(low=-1e6, high=1e6, shape=(25100,))
    obs_108 = gym.spaces.Box(low=-1e6, high=1e6, shape=(25132,))

    actor_m006 = ARCProActor(obs_76, act_space, "cpu", equivariant=True)
    actor_m007 = ARCProActor(obs_108, act_space, "cpu", equivariant=True)
    assert actor_m006.depth_bins == 0
    assert actor_m007.depth_bins == 32
    assert actor_m007.policy_head[0].weight.shape == (64, 108)

    # 1. Zero-shock warm-start from M006 76-dim state_dict into M007 108-dim model
    actor_m007.load_state_dict(actor_m006.state_dict(), strict=True)
    vis = torch.randn(4, 25088)
    tel = torch.randn(4, TELEMETRY_DIM)
    depth = torch.rand(4, DEPTH_BINS_DIM)
    state_76 = torch.cat([vis, tel], dim=-1)
    state_108 = torch.cat([vis, tel, depth], dim=-1)

    with torch.no_grad():
        mu_76 = actor_m006.compute({"states": state_76})[0]
        mu_108 = actor_m007.compute({"states": state_108})[0]
    assert torch.allclose(mu_76, mu_108, atol=1e-6), (
        f"Warm-start 76->108 produced policy shock: max diff={(mu_76 - mu_108).abs().max().item()}"
    )

    # 2. First minibatch gradient on newly added depth columns 76..107 must be strictly non-zero,
    #    while masked Actor telemetry slots [5,6,8,9,11] must remain exact 0.0!
    state_req = state_108.clone().requires_grad_(True)
    mu_g = actor_m007.compute({"states": state_req})[0]
    mu_g.sum().backward()
    depth_w_grad = actor_m007.policy_head[0].weight.grad[:, 76:].abs().sum().item()
    assert depth_w_grad > 1e-4, "Zero-init depth columns trapped in saddle point!"
    tel_grad = state_req.grad[:, 25088:25100]
    for masked_idx in ACTOR_MASKED_TELEMETRY_INDICES:
        assert float(tel_grad[:, masked_idx].abs().max().item()) == 0.0

    # 3. Exact L/R mirror equivariance with non-zero random weights on depth columns + mirror_observation_batch
    with torch.no_grad():
        actor_m007.policy_head[0].weight[:, 76:].normal_(0.0, 0.2)
    tel_signs = torch.tensor(TELEMETRY_MIRROR_SIGNS, dtype=torch.float32)
    act_signs = torch.tensor(ACTION_MIRROR_SIGNS, dtype=torch.float32)
    state_mir = mirror_observation_batch(state_108, tel_signs)
    assert torch.allclose(state_mir[:, 25100:], torch.flip(depth, dims=[-1]))
    with torch.no_grad():
        mu_pos = actor_m007.compute({"states": state_108})[0]
        mu_neg = actor_m007.compute({"states": state_mir})[0]
    err = (mu_neg - mu_pos * act_signs).abs().max().item()
    assert err < 1e-5, f"108-dim Actor mirror equivariance broken: err={err:.6e}"


def test_critic_25132_telemetry_slicing_and_12d_to_18d_warmstart():
    """Verify Critic ignores trailing 32 depth bins on 25132-D states and supports 12D->18D warm-start."""
    torch.manual_seed(11)
    act_space = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,))
    obs_12 = gym.spaces.Box(low=-1e6, high=1e6, shape=(25132,))
    obs_18 = gym.spaces.Box(low=-1e6, high=1e6, shape=(TELEMETRY_DIM + CRITIC_TRAFFIC_DIM,))

    critic_12 = ARCProCritic(obs_12, act_space, "cpu")
    assert critic_12.telemetry_dim == TELEMETRY_DIM

    vis = torch.zeros(3, 25088)
    tel = torch.randn(3, TELEMETRY_DIM)
    garbage_depth = torch.full((3, DEPTH_BINS_DIM), 999.0)
    state_25100 = torch.cat([vis, tel], dim=-1)
    state_25132 = torch.cat([vis, tel, garbage_depth], dim=-1)

    with torch.no_grad():
        v_clean = critic_12.compute({"states": state_25100})[0]
        v_with_depth = critic_12.compute({"states": state_25132})[0]
    assert torch.allclose(v_clean, v_with_depth, atol=1e-6), (
        "CRITICAL: ARCProCritic ingested trailing depth bins instead of telemetry [25088:25100]!"
    )

    # 12D -> 18D privileged traffic Critic warm-start must produce 0.0 value shock + exact L/R symmetry
    critic_18 = ARCProCritic(obs_18, act_space, "cpu")
    assert critic_18.telemetry_dim == 18
    critic_18.load_state_dict(critic_12.state_dict(), strict=True)
    traffic_extra = torch.randn(3, CRITIC_TRAFFIC_DIM)
    tel_18 = torch.cat([tel, traffic_extra], dim=-1)
    with torch.no_grad():
        v_18 = critic_18.compute({"states": tel_18})[0]
    assert torch.allclose(v_clean, v_18, atol=1e-6)

    # Verify exact L/R symmetry with active slot 17 (nearest_opp_lat_signed sign = -1.0)
    with torch.no_grad():
        critic_18.critic_head[0].weight[:, 12:].normal_(0.0, 0.2)
    signs_18 = torch.tensor(
        TELEMETRY_MIRROR_SIGNS + CRITIC_TRAFFIC_MIRROR_SIGNS, dtype=torch.float32
    )
    tel_left = tel_18[:1].clone()
    tel_left[0, 0] = -1.0
    tel_right = tel_left * signs_18.unsqueeze(0)
    with torch.no_grad():
        vl = critic_18.compute({"states": tel_left})[0]
        vr = critic_18.compute({"states": tel_right})[0]
    assert abs(float(vl.item() - vr.item())) < 1e-5


def test_skrl_flatten_wrapper_ping_pong_non_aliasing_with_depth_enabled():
    """Verify SKRLFlattenWrapper(enable_depth=True) packs 25132 dims with ping-pong non-aliasing."""

    class _DummyCfg:
        enable_cameras = True
        enable_depth = True

    class _DummyCamData:
        def __init__(self, depth_img: torch.Tensor):
            self.output = {
                "rgb": torch.zeros((2, 224, 224, 3), dtype=torch.uint8),
                "distance_to_image_plane": depth_img,
            }

    class _DummyCam:
        def __init__(self, depth_img: torch.Tensor):
            self.data = _DummyCamData(depth_img)

    class _DummyEnv:
        def __init__(self, depth_img: torch.Tensor):
            self.cfg = _DummyCfg()
            self.device = "cpu"
            self.num_envs = 2
            self.unwrapped = self
            self.extras = {}
            self.scene = type(
                "S", (), {"sensors": {"tiled_camera": _DummyCam(depth_img)}}
            )()
            self.observation_space = gym.spaces.Box(-1.0, 1.0, shape=(12,))
            self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(2,))
            self.state_space = self.observation_space

        def reset(self):
            return {"policy": {"telemetry": torch.zeros((2, 12))}}, {}

        def step(self, action):
            return (
                {"policy": {"telemetry": torch.ones((2, 12))}},
                torch.zeros((2, 1)),
                torch.zeros((2, 1), dtype=torch.bool),
                torch.zeros((2, 1), dtype=torch.bool),
                {},
            )

    cfg = DepthCorridorConfig()
    depth_batch = _synth_pinhole_depth(
        cfg, boxes=[(1.0, 0.0, 0.1425, 0.04, 0.18)]
    ).repeat(2, 1, 1, 1)
    env = _DummyEnv(depth_batch)
    wrapper = SKRLFlattenWrapper(env, training=False, augment=False, enable_depth=True)
    # Bypass heavy torchvision download in pure unit check via zero-overhead dummy conv
    wrapper.resnet_conv = torch.nn.Sequential(
        torch.nn.AdaptiveAvgPool2d((7, 7)),
        torch.nn.Conv2d(3, 512, kernel_size=1, bias=False),
    )

    assert wrapper.observation_space.shape == (25132,)
    obs0, _ = wrapper.reset()
    obs1, _, _, _, _ = wrapper.step(torch.zeros((2, 2)))
    assert obs0.shape == (2, 25132) and obs1.shape == (2, 25132)
    assert obs0.data_ptr() != obs1.data_ptr(), "Ping-pong buffer aliasing regression!"
    assert float(obs0[0, 25100 + 15].item()) > 0.40
    assert float(obs0[0, 25100 + 0].item()) == 0.0
