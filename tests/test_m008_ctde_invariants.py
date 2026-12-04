#!/usr/bin/env python3
"""Pure-CPU Contract Suite for Milestone M008 Phase 03:
24D Critic Zero-Shock Warm-Start (12D->24D, 18D->24D), 24D Mirror Canonicalization,
Batch-Stacked Equivariant CTDE SKRLMARLFlattenWrapper, Fault/Innocent GAE Bootstrapping,
and End-to-End TelemetryPPO Smoke Update.
"""

from __future__ import annotations

import ast
import math
import os
import sys
from types import SimpleNamespace

import gymnasium as gym
import pytest
import torch
from skrl.memories.torch import RandomMemory
from skrl.resources.preprocessors.torch import RunningStandardScaler

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARCPRO_LAB_DIR = os.path.join(ROOT_DIR, "arcproLab")
for _p in (ROOT_DIR, ARCPRO_LAB_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from agents.skrl_marl_wrapper import SKRLMARLFlattenWrapper  # noqa: E402
from agents.skrl_models import (  # noqa: E402
    CRITIC_MARL_DIM,
    MARL_CRITIC_EXTRA_DIM,
    MARL_CRITIC_MIRROR_SIGNS,
    ARCProActor,
    ARCProCritic,
)
from agents.telemetry_ppo import (  # noqa: E402
    PPO_DEFAULT_CONFIG,
    TelemetryPPO,
    mirror_observation_batch,
)
from mdp.depth_corridor import DepthCorridorConfig  # noqa: E402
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
    boxes: list[tuple[float, float, float, float, float]] | None = None,
) -> torch.Tensor:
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
    z_img = torch.where(
        a_z > 1e-4,
        cfg.camera_height_ground_m / torch.clamp(a_z, min=1e-4),
        torch.full_like(a_z, float("inf")),
    ).expand(H, W).clone()
    if boxes:
        for x_box, y_c, half_w, z_bot, z_top in boxes:
            z_c = x_box / torch.clamp(a_x, min=1e-4)
            z_world = cfg.camera_height_ground_m - z_c * a_z
            y_left = -z_c * ax
            hit = (
                (a_x > 1e-4)
                & (z_world >= z_bot)
                & (z_world <= z_top)
                & ((y_left - y_c).abs() <= half_w)
                & (z_c < z_img)
            )
            z_img = torch.where(hit, z_c.expand(H, W), z_img)
    return z_img.unsqueeze(0).unsqueeze(-1)


class _MockSensor:
    def __init__(self, rgb: torch.Tensor, depth: torch.Tensor | None):
        out = {"rgb": rgb}
        if depth is not None:
            out["distance_to_image_plane"] = depth
        self.data = SimpleNamespace(output=out)


class _MockDirectMARLEnv:
    """Pure-CPU DirectMARLEnv mock supporting multi-camera, pre-stacked, and fault/innocent dones."""

    def __init__(
        self,
        num_envs: int = 4,
        num_agents: int = 3,
        enable_cameras: bool = True,
        enable_depth: bool = True,
        critic_dim: int = 24,
        cam_in_obs: bool = False,
        pre_stacked: bool = False,
        use_fast_rgb_shape: bool = True,
    ):
        self.num_envs = num_envs
        self.num_agents = num_agents
        self.possible_agents = [f"agent_{i}" for i in range(num_agents)]
        self.device = "cpu"
        self.unwrapped = self
        self.cfg = SimpleNamespace(
            enable_cameras=enable_cameras,
            enable_depth=enable_depth,
            num_agents=num_agents,
            critic_state_dim=critic_dim,
        )
        self.observation_space = {
            aid: gym.spaces.Box(-float("inf"), float("inf"), shape=(TELEMETRY_DIM,))
            for aid in self.possible_agents
        }
        self.single_action_space = gym.spaces.Box(-1.0, 1.0, shape=(2,))
        self.action_space = gym.spaces.Dict(
            {aid: self.single_action_space for aid in self.possible_agents}
        )
        self.state_space = gym.spaces.Box(-float("inf"), float("inf"), shape=(critic_dim,))
        self.critic_dim = critic_dim
        self.cam_in_obs = cam_in_obs
        self.pre_stacked = pre_stacked
        self.extras: dict = {}
        self.step_count = 0
        self.last_action_dict: dict[str, torch.Tensor] | None = None
        self.next_fault_terminated: torch.Tensor | None = None
        self.next_innocent_truncated: torch.Tensor | None = None
        self.next_time_out: torch.Tensor | None = None

        H, W = (224, 224) if use_fast_rgb_shape else (64, 64)
        self._H, self._W = H, W
        d_cfg = DepthCorridorConfig()
        base_depth = _synth_pinhole_depth(d_cfg, boxes=[(1.0, 0.0, 0.1425, 0.04, 0.18)])
        self._rgb_per_agent: list[torch.Tensor] = []
        self._depth_per_agent: list[torch.Tensor] = []
        sensors = {}
        for i in range(num_agents):
            rgb_i = torch.zeros((num_envs, H, W, 3), dtype=torch.uint8)
            for e in range(num_envs):
                rgb_i[e, :, :, 0] = (e * 20 + i * 50 + 10) % 255
                rgb_i[e, :, :, 1] = (e * 15 + i * 30 + 25) % 255
                rgb_i[e, :, :, 2] = 40
            dep_i = base_depth.repeat(num_envs, 1, 1, 1) * (1.0 + 0.15 * i)
            self._rgb_per_agent.append(rgb_i)
            self._depth_per_agent.append(dep_i)
            if enable_cameras and not cam_in_obs and not pre_stacked:
                sensors[f"tiled_camera_{i}"] = _MockSensor(
                    rgb_i, dep_i if enable_depth else None
                )
        self.scene = SimpleNamespace(sensors=sensors)
        self._state_buf = torch.zeros((num_envs, num_agents, critic_dim), dtype=torch.float32)

    def _build_obs_and_state(self, step_val: float):
        E, N = self.num_envs, self.num_agents
        tel = torch.zeros((E, N, TELEMETRY_DIM), dtype=torch.float32)
        c_st = torch.zeros((E, N, self.critic_dim), dtype=torch.float32)
        for e in range(E):
            for i in range(N):
                sentinel = float(e * N + i + 1) + 0.01 * step_val
                tel[e, i, 0] = -1.0 if ((e + i) % 2 == 0) else 1.0
                tel[e, i, 1] = 1.0
                tel[e, i, 3] = 0.4 + 0.05 * sentinel
                tel[e, i, 5] = 0.12 * sentinel
                tel[e, i, 8] = -0.05 * sentinel
                tel[e, i, 10] = 0.02 * sentinel
                tel[e, i, 11] = 3.0 * sentinel
                c_st[e, i, :TELEMETRY_DIM] = tel[e, i]
                if self.critic_dim >= 18:
                    c_st[e, i, 12] = 1.0
                    c_st[e, i, 13] = 0.2 + 0.03 * i
                    c_st[e, i, 17] = -0.15 * (1.0 if i % 2 == 0 else -1.0)
                if self.critic_dim >= 24:
                    c_st[e, i, 18] = 0.55 + 0.04 * (e * N + i)
                    c_st[e, i, 19] = 0.25 + 0.02 * i
                    c_st[e, i, 20] = -0.30 + 0.10 * i
                    c_st[e, i, 21] = 0.50
                    c_st[e, i, 22] = 0.40
                    c_st[e, i, 23] = 1.0 if i == 0 else 0.0
        self._state_buf = c_st

        if self.pre_stacked:
            obs: dict = {"policy": tel, "critic": c_st}
            if self.cfg.enable_cameras:
                obs["rgb"] = torch.stack(self._rgb_per_agent, dim=1)
                if self.cfg.enable_depth:
                    obs["distance_to_image_plane"] = torch.stack(self._depth_per_agent, dim=1)
            return obs

        obs_dict: dict = {}
        for i, aid in enumerate(self.possible_agents):
            if self.cam_in_obs and self.cfg.enable_cameras:
                item: dict = {"telemetry": tel[:, i, :], "rgb": self._rgb_per_agent[i]}
                if self.cfg.enable_depth:
                    item["distance_to_image_plane"] = self._depth_per_agent[i]
                obs_dict[aid] = item
            else:
                obs_dict[aid] = {"telemetry": tel[:, i, :]}
        return obs_dict

    def state(self) -> torch.Tensor:
        return self._state_buf

    def reset(self):
        self.step_count = 0
        obs = self._build_obs_and_state(0.0)
        return obs, {}

    def step(self, action_dict: dict[str, torch.Tensor]):
        self.step_count += 1
        self.last_action_dict = {k: v.clone() for k, v in action_dict.items()}
        obs = self._build_obs_and_state(float(self.step_count))
        E, N = self.num_envs, self.num_agents
        rew_vals = torch.tensor(
            [[float(e * N + i + 1) * 0.5 for i in range(N)] for e in range(E)],
            dtype=torch.float32,
        )
        term_vals = torch.zeros((E, N), dtype=torch.bool)
        trunc_vals = torch.zeros((E, N), dtype=torch.bool)
        info: dict = {}
        if self.next_fault_terminated is not None:
            info["fault_terminated"] = self.next_fault_terminated.clone()
        if self.next_innocent_truncated is not None:
            info["innocent_truncated"] = self.next_innocent_truncated.clone()
        if self.next_time_out is not None:
            info["time_out"] = self.next_time_out.clone()

        if self.pre_stacked:
            return obs, rew_vals, term_vals, trunc_vals, info
        return (
            obs,
            {aid: rew_vals[:, i] for i, aid in enumerate(self.possible_agents)},
            {aid: term_vals[:, i] for i, aid in enumerate(self.possible_agents)},
            {aid: trunc_vals[:, i] for i, aid in enumerate(self.possible_agents)},
            info,
        )


def test_agent_modules_have_zero_isaac_or_omni_imports():
    """Verify skrl_models.py and skrl_marl_wrapper.py never import isaaclab/omni/pxr at runtime or AST."""
    for rel in ("agents/skrl_models.py", "agents/skrl_marl_wrapper.py"):
        path = os.path.join(ARCPRO_LAB_DIR, rel)
        with open(path, "r", encoding="utf-8") as f:
            tree = ast.parse(f.read(), filename=path)
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    assert not alias.name.startswith(("isaaclab", "omni", "pxr"))
            elif isinstance(node, ast.ImportFrom) and node.module:
                assert not node.module.startswith(("isaaclab", "omni", "pxr"))
    forbidden = [m for m in sys.modules if m.startswith(("isaaclab", "omni", "pxr"))]
    assert not forbidden, f"Forbidden sim modules loaded: {forbidden}"


def test_critic_24d_warmstart_12_to_24_and_18_to_24_mirror_and_gradients():
    """Verify 12->24 and 18->24 zero-shock warm-start, exact 24D mirror invariance (slot 20=-1), and live grads."""
    torch.manual_seed(2026)
    act_space = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,))
    obs_12 = gym.spaces.Box(low=-float("inf"), high=float("inf"), shape=(25132,))
    obs_18 = gym.spaces.Box(low=-float("inf"), high=float("inf"), shape=(TELEMETRY_DIM + CRITIC_TRAFFIC_DIM,))
    obs_24 = gym.spaces.Box(low=-float("inf"), high=float("inf"), shape=(CRITIC_MARL_DIM,))

    c12 = ARCProCritic(obs_12, act_space, device="cpu")
    c18 = ARCProCritic(obs_18, act_space, device="cpu")
    c24_from_12 = ARCProCritic(obs_24, act_space, device="cpu")
    c24_from_18 = ARCProCritic(obs_24, act_space, device="cpu")

    assert c12.telemetry_dim == 12
    assert c18.telemetry_dim == 18
    assert c24_from_12.telemetry_dim == 24
    assert MARL_CRITIC_EXTRA_DIM == 6

    expected_signs_24 = (
        list(TELEMETRY_MIRROR_SIGNS)
        + list(CRITIC_TRAFFIC_MIRROR_SIGNS)
        + list(MARL_CRITIC_MIRROR_SIGNS)
    )
    assert c24_from_12.telemetry_mirror_signs.tolist() == pytest.approx(expected_signs_24)
    assert float(c24_from_12.telemetry_mirror_signs[20].item()) == -1.0
    for inv_idx in (18, 19, 21, 22, 23):
        assert float(c24_from_12.telemetry_mirror_signs[inv_idx].item()) == 1.0
    assert c24_from_12._min_obs_var[12:18].tolist() == pytest.approx([0.25] * 6)
    assert c24_from_12._min_obs_var[18:24].tolist() == pytest.approx([0.25] * 6)

    # Populate non-default running stats in c12 and c18
    tel_12 = torch.randn((8, 12), dtype=torch.float32)
    tel_12[:, 11] = torch.linspace(0.0, 80.0, steps=8)
    tel_18 = torch.cat([tel_12, torch.randn((8, 6))], dim=-1)
    tel_24 = torch.cat([tel_18, torch.randn((8, 6))], dim=-1)
    c12.update_telemetry_stats(tel_12)
    c18.update_telemetry_stats(tel_18)

    # Corrupt destination c24 buffers prior to warm-start to confirm clean overwrite
    c24_from_12.update_telemetry_stats(tel_24 * 3.0 + 1.5)
    c24_from_18.update_telemetry_stats(tel_24 * 3.0 + 1.5)

    # 1. 12D -> 24D and 18D -> 24D zero-shock warm-start under strict=True
    c24_from_12.load_state_dict(c12.state_dict(), strict=True)
    c24_from_18.load_state_dict(c18.state_dict(), strict=True)

    assert float(c24_from_12.critic_head[0].weight[:, 12:].abs().max().item()) == 0.0
    assert torch.equal(c24_from_12.obs_running_mean[12:], torch.zeros(12))
    assert torch.equal(c24_from_12.obs_running_var[12:], torch.ones(12))
    assert torch.allclose(c24_from_12.obs_running_mean[:12], c12.obs_running_mean)
    assert torch.allclose(c24_from_12.obs_running_var[:12], c12.obs_running_var)

    assert float(c24_from_18.critic_head[0].weight[:, 18:].abs().max().item()) == 0.0
    assert torch.equal(c24_from_18.obs_running_mean[18:], torch.zeros(6))
    assert torch.equal(c24_from_18.obs_running_var[18:], torch.ones(6))
    assert torch.allclose(c24_from_18.obs_running_mean[:18], c18.obs_running_mean)
    assert torch.allclose(c24_from_18.obs_running_var[:18], c18.obs_running_var)

    with torch.no_grad():
        v12 = c12.compute({"states": tel_12})[0]
        v24_12 = c24_from_12.compute({"states": tel_24})[0]
        v18 = c18.compute({"states": tel_18})[0]
        v24_18 = c24_from_18.compute({"states": tel_24})[0]
    assert (v24_12 - v12).abs().max().item() < 1e-6
    assert (v24_18 - v18).abs().max().item() < 1e-6

    # Also test legacy 18D checkpoint (no running stats keys) -> 24D under strict=True
    legacy_18 = {
        k: v.clone()
        for k, v in c18.state_dict().items()
        if k not in ("obs_running_mean", "obs_running_var", "obs_count")
    }
    c24_leg = ARCProCritic(obs_24, act_space, device="cpu")
    incompat = c24_leg.load_state_dict(legacy_18, strict=True)
    assert incompat.missing_keys == [] and incompat.unexpected_keys == []
    assert torch.equal(c24_leg.obs_running_mean, torch.zeros(24))
    assert torch.equal(c24_leg.obs_running_var, torch.ones(24))

    # 2. Live gradients on newly added slots 18..23 (zero-init columns escape saddle point immediately)
    c24_from_18.zero_grad()
    tel_req = tel_24.clone().requires_grad_(True)
    loss_g = c24_from_18.compute({"states": tel_req})[0].pow(2).mean()
    loss_g.backward()
    w_grad_18_24 = c24_from_18.critic_head[0].weight.grad[:, 18:24].abs().sum().item()
    assert w_grad_18_24 > 1e-5, f"Expected live gradients on slots 18..23, got {w_grad_18_24}"

    # 3. Exact critic_lr_diff == 0.0 on 24D mirrored inputs with non-zero weights on slots 18..23
    with torch.no_grad():
        c24_from_18.critic_head[0].weight[:, 18:24].normal_(0.0, 0.3)
    signs_24 = c24_from_18.telemetry_mirror_signs
    s_left = tel_24[:2].clone()
    s_left[:, 0] = -1.0
    s_left[:, 20] = 0.35
    s_right = s_left * signs_24.unsqueeze(0)
    # Specifically verify slot 20 flipped while slots 18, 19, 21, 22, 23 stayed invariant
    assert torch.allclose(s_right[:, 20], -s_left[:, 20])
    assert torch.allclose(s_right[:, [18, 19, 21, 22, 23]], s_left[:, [18, 19, 21, 22, 23]])

    with torch.no_grad():
        v_l = c24_from_18.compute({"states": s_left})[0]
        v_r = c24_from_18.compute({"states": s_right})[0]
    critic_lr_diff = (v_l - v_r).abs().max().item()
    assert critic_lr_diff == 0.0, f"Expected exact critic_lr_diff == 0.0, got {critic_lr_diff}"

    # Verify failing to flip slot 20 breaks mirror invariance
    s_right_unflipped_20 = s_right.clone()
    s_right_unflipped_20[:, 20] = s_left[:, 20]
    with torch.no_grad():
        v_r_bad = c24_from_18.compute({"states": s_right_unflipped_20})[0]
    assert (v_l - v_r_bad).abs().max().item() > 1e-3

    # Verify 24D Critic ignores trailing 32 depth bins on 25132-D states
    vis_zero = torch.zeros((2, 25088), dtype=torch.float32)
    s_25100 = torch.cat([vis_zero, tel_12[:2]], dim=-1)
    s_25132_garb = torch.cat([vis_zero, tel_12[:2], torch.full((2, 32), 999.0)], dim=-1)
    with torch.no_grad():
        assert torch.allclose(
            c24_from_18.compute({"states": s_25100})[0],
            c24_from_18.compute({"states": s_25132_garb})[0],
            atol=1e-6,
        )


def test_skrl_marl_wrapper_stacking_ping_pong_actor_isolation_and_equivariance():
    """Verify E=4, N=3 -> B=12 stacking, ping-pong buffers, masked grads, and <1e-5 Actor equivariance."""
    torch.manual_seed(13)
    E, N = 4, 3
    B = E * N

    # Test telemetry-only (enable_cameras=False), camera-no-depth (25100), and camera+depth (25132)
    env_tel = _MockDirectMARLEnv(num_envs=E, num_agents=N, enable_cameras=False, enable_depth=False)
    w_tel = SKRLMARLFlattenWrapper(env_tel, training=False, augment=False)
    assert w_tel.observation_space.shape == (12,)
    assert w_tel.state_space.shape == (24,)
    assert w_tel.num_envs == B and w_tel.base_num_envs == E and w_tel.num_agents == 1 and w_tel.fleet_num_agents == N
    o0, i0 = w_tel.reset()
    o1, _, _, _, i1 = w_tel.step(torch.zeros((B, 2)))
    assert o0.shape == (B, 12) and o1.shape == (B, 12)
    assert o0.data_ptr() != o1.data_ptr()
    assert i0["critic_states"].data_ptr() != i1["next_critic_states"].data_ptr()

    # Regression: N=2 with per-agent state_space=(24,) must keep 24D (not 24 // 2 == 12)
    env_n2 = _MockDirectMARLEnv(num_envs=E, num_agents=2, enable_cameras=False, enable_depth=False, critic_dim=24)
    w_n2 = SKRLMARLFlattenWrapper(env_n2, training=False, augment=False)
    assert w_n2.state_space.shape == (24,) and w_n2.num_agents == 1 and w_n2.fleet_num_agents == 2

    env_rgb = _MockDirectMARLEnv(num_envs=E, num_agents=N, enable_cameras=True, enable_depth=False)
    w_rgb = SKRLMARLFlattenWrapper(env_rgb, training=False, augment=False)
    assert w_rgb.observation_space.shape == (25100,)

    # Full camera + depth DirectMARLEnv mock (E=4, N=3 -> B=12)
    env = _MockDirectMARLEnv(num_envs=E, num_agents=N, enable_cameras=True, enable_depth=True, cam_in_obs=False)
    wrapper = SKRLMARLFlattenWrapper(env, training=False, augment=False, equivariant=True, enable_depth=True)
    # Also verify obs[agent_i]["rgb"] fallback wrapper produces identical stacked shapes
    env_obs_cam = _MockDirectMARLEnv(num_envs=E, num_agents=N, enable_cameras=True, enable_depth=True, cam_in_obs=True)
    w_obs_cam = SKRLMARLFlattenWrapper(env_obs_cam, training=False, augment=False, equivariant=True, enable_depth=True)
    w_obs_cam.resnet_conv = wrapper.resnet_conv
    obs_fallback, _ = w_obs_cam.reset()
    assert obs_fallback.shape == (B, 25132)

    assert wrapper.observation_space.shape == (25132,)
    assert wrapper.state_space.shape == (24,)
    assert wrapper.action_space.shape == (2,)

    obs_0, info_0 = wrapper.reset()
    st_0 = wrapper.state()
    assert st_0 is not None and wrapper.get_critic_states().data_ptr() == st_0.data_ptr()
    assert obs_0.shape == (B, 25132) and st_0.shape == (B, 24)
    assert info_0["critic_states"].data_ptr() == st_0.data_ptr()
    obs_0_snap = obs_0.clone()
    st_0_snap = st_0.clone()

    # Verify deterministic env-major (e * N + i) order across obs, states, actions, rewards
    for e in range(E):
        for i in range(N):
            idx = e * N + i
            sentinel = float(idx + 1)
            assert float(obs_0[idx, 25088 + 11].item()) == pytest.approx(3.0 * sentinel)
            assert float(st_0[idx, 18].item()) == pytest.approx(0.55 + 0.04 * idx)

    actions_in = torch.arange(B * 2, dtype=torch.float32).view(B, 2) / 30.0
    obs_1, rew_1, term_1, trunc_1, info_1 = wrapper.step(actions_in)
    st_1 = wrapper.state()
    assert st_1 is not None
    assert obs_1.shape == (B, 25132) and st_1.shape == (B, 24)
    assert rew_1.shape == (B, 1) and term_1.shape == (B, 1) and trunc_1.shape == (B, 1)

    # Ping-pong non-aliasing assertions
    assert obs_0.data_ptr() != obs_1.data_ptr()
    assert st_0.data_ptr() != st_1.data_ptr()
    assert info_1["critic_states"].data_ptr() == st_0.data_ptr()
    assert info_1["next_critic_states"].data_ptr() == st_1.data_ptr()
    assert torch.equal(obs_0, obs_0_snap)
    assert torch.equal(st_0, st_0_snap)

    # Verify unstacked action dict matches exact (e * N + i) ordering
    assert env.last_action_dict is not None
    for i, aid in enumerate(env.possible_agents):
        for e in range(E):
            assert torch.allclose(env.last_action_dict[aid][e], actions_in[e * N + i])
            assert float(rew_1[e * N + i, 0].item()) == pytest.approx(float(e * N + i + 1) * 0.5)

    obs_2, _, _, _, _ = wrapper.step(actions_in)
    st_2 = wrapper.state()
    assert obs_2.data_ptr() == obs_0.data_ptr() and obs_2.data_ptr() != obs_1.data_ptr()
    assert st_2.data_ptr() == st_0.data_ptr() and st_2.data_ptr() != st_1.data_ptr()

    # Actor masked telemetry isolation & zero access to Critic slots 12..23
    act_space = wrapper.action_space
    actor = ARCProActor(wrapper.observation_space, act_space, device="cpu", equivariant=True)
    with torch.no_grad():
        actor.policy_head[0].weight[:, 76:].normal_(0.0, 0.15)
    obs_req = obs_1.clone().detach().requires_grad_(True)
    mu = actor.compute({"states": obs_req})[0]
    mu.sum().backward()
    tel_grad = obs_req.grad[:, 25088 : 25088 + TELEMETRY_DIM]
    for masked_idx in ACTOR_MASKED_TELEMETRY_INDICES:
        assert float(tel_grad[:, masked_idx].abs().max().item()) == 0.0
    assert float(obs_req.grad[:, 25088 + 10].abs().sum().item()) > 0.0
    assert float(obs_req.grad[:, 25100:].abs().sum().item()) > 0.0

    # Verify Actor mirror equivariance < 1e-5 on stacked (E*N, 25132) obs
    tel_signs = torch.tensor(TELEMETRY_MIRROR_SIGNS, dtype=torch.float32)
    act_signs = torch.tensor(ACTION_MIRROR_SIGNS, dtype=torch.float32)
    obs_mir = mirror_observation_batch(obs_1, tel_signs)
    with torch.no_grad():
        mu_orig = actor.compute({"states": obs_1})[0]
        mu_mir = actor.compute({"states": obs_mir})[0]
    equiv_err = (mu_mir - mu_orig * act_signs).abs().max().item()
    assert equiv_err < 1e-5, f"Stacked (E*N, 25132) Actor equivariance err={equiv_err:.3e}"

    # Verify end-to-end mirrored RGB + Depth + Telemetry through SKRLMARLFlattenWrapper -> ARCProActor
    asym_rgb = torch.randint(0, 255, (E, 224, 224, 3), dtype=torch.uint8)
    asym_depth = _synth_pinhole_depth(DepthCorridorConfig(), boxes=[(1.10, +0.35, 0.14, 0.04, 0.18)]).repeat(E, 1, 1, 1)
    asym_tel = torch.randn((E, TELEMETRY_DIM), dtype=torch.float32)
    raw_l = {aid: {"telemetry": asym_tel, "rgb": asym_rgb, "distance_to_image_plane": asym_depth} for aid in env.possible_agents}
    raw_r = {
        aid: {
            "telemetry": asym_tel * tel_signs.unsqueeze(0),
            "rgb": torch.flip(asym_rgb, dims=[2]),
            "distance_to_image_plane": torch.flip(asym_depth, dims=[2]),
        }
        for aid in env.possible_agents
    }
    flat_l = w_obs_cam._flatten_obs(raw_l).clone()
    flat_r = w_obs_cam._flatten_obs(raw_r).clone()
    with torch.no_grad():
        mu_el = actor.compute({"states": flat_l})[0]
        mu_er = actor.compute({"states": flat_r})[0]
    e2e_err = (mu_er - mu_el * act_signs).abs().max().item()
    assert e2e_err < 1e-5, f"End-to-end MARL wrapper->actor equivariance err={e2e_err:.3e}"


def test_marl_fault_vs_innocent_done_mapping_and_telemetry_ppo_smoke_update():
    """Verify fault_terminated vs innocent_truncated mapping + 2-step TelemetryPPO CPU smoke update with L_sym and GAE bootstrap."""
    torch.manual_seed(99)
    E, N = 4, 3
    B = E * N

    env = _MockDirectMARLEnv(
        num_envs=E,
        num_agents=N,
        enable_cameras=True,
        enable_depth=True,
        pre_stacked=True,
    )
    wrapper = SKRLMARLFlattenWrapper(env, training=False, augment=False, equivariant=True, enable_depth=True)

    # 1. Verify fault_terminated vs innocent_truncated + time_out mapping
    wrapper.reset()
    fault = torch.zeros((E, N), dtype=torch.bool)
    innocent = torch.zeros((E, N), dtype=torch.bool)
    timeout = torch.zeros((E,), dtype=torch.bool)
    fault[0, 1] = True  # env 0, agent 1 at-fault crash
    innocent[0, 0] = True  # env 0, agent 0 innocent peer
    innocent[0, 2] = True  # env 0, agent 2 innocent peer
    timeout[2] = True  # env 2 episode timeout
    env.next_fault_terminated = fault
    env.next_innocent_truncated = innocent
    env.next_time_out = timeout

    _, _, term_m, trunc_m, _ = wrapper.step(torch.zeros((B, 2)))
    assert bool(term_m[1, 0].item()) is True and bool(trunc_m[1, 0].item()) is False  # fault
    assert bool(term_m[0, 0].item()) is False and bool(trunc_m[0, 0].item()) is True  # innocent
    assert bool(term_m[2, 0].item()) is False and bool(trunc_m[2, 0].item()) is True  # innocent
    for j in range(N):
        assert bool(term_m[2 * N + j, 0].item()) is False
        assert bool(trunc_m[2 * N + j, 0].item()) is True  # timeout
        assert bool(term_m[3 * N + j, 0].item()) is False
        assert bool(trunc_m[3 * N + j, 0].item()) is False  # active

    # 2. 2-step TelemetryPPO record_transition + post_interaction CPU smoke update with 18D->24D warm-start
    env.next_fault_terminated = None
    env.next_innocent_truncated = None
    env.next_time_out = None
    actor = ARCProActor(wrapper.observation_space, wrapper.action_space, device="cpu", equivariant=True)
    critic_18 = ARCProCritic(
        gym.spaces.Box(-float("inf"), float("inf"), shape=(18,)),
        wrapper.action_space,
        device="cpu",
    )
    critic = ARCProCritic(wrapper.state_space, wrapper.action_space, device="cpu")
    assert critic.telemetry_dim == 24
    critic.load_state_dict(critic_18.state_dict(), strict=True)

    memory = RandomMemory(memory_size=2, num_envs=B, device="cpu")
    cfg = dict(PPO_DEFAULT_CONFIG)
    cfg.update(
        {
            "rollouts": 2,
            "learning_epochs": 1,
            "mini_batches": 2,
            "learning_rate": 3e-4,
            "value_preprocessor": RunningStandardScaler,
            "value_preprocessor_kwargs": {"size": 1, "device": "cpu"},
            "mirror_symmetry_weight": 0.5,
            "time_limit_bootstrap": True,
            "learning_rate_scheduler": None,
        }
    )
    cfg["experiment"] = dict(PPO_DEFAULT_CONFIG["experiment"], write_interval=0, checkpoint_interval=0)

    agent = TelemetryPPO(
        models={"policy": actor, "value": critic},
        memory=memory,
        cfg=cfg,
        observation_space=wrapper.observation_space,
        action_space=wrapper.action_space,
        device="cpu",
        num_envs=B,
    )
    agent.init()
    assert agent._use_critic_states is True
    assert agent._time_limit_bootstrap is True
    assert "critic_states" in memory.get_tensor_names()

    obs, _ = wrapper.reset()
    for step in range(2):
        if step == 1:
            env.next_fault_terminated = fault
            env.next_innocent_truncated = innocent
        with torch.no_grad():
            act_res = agent.act(obs, timestep=step, timesteps=2)
            actions = act_res[0]
        next_obs, rewards, terminated, truncated, info = wrapper.step(actions)
        agent.record_transition(
            states=obs,
            actions=actions,
            rewards=rewards,
            next_states=next_obs,
            terminated=terminated,
            truncated=truncated,
            infos=info,
            timestep=step,
            timesteps=2,
        )
        agent.post_interaction(timestep=step, timesteps=2)
        obs = next_obs

    pol_losses = agent.tracking_data.get("Loss / Policy loss", [])
    val_losses = agent.tracking_data.get("Loss / Value loss", [])
    sym_losses = agent.tracking_data.get("Loss / Mirror symmetry", [])
    assert pol_losses and val_losses and sym_losses
    assert math.isfinite(pol_losses[-1]) and math.isfinite(val_losses[-1])
    assert math.isfinite(sym_losses[-1]) and sym_losses[-1] > 0.0
    assert float(critic.obs_running_mean[18].item()) > 0.40
    assert critic.critic_head[0].weight.grad is not None
    assert float(critic.critic_head[0].weight.grad[:, 18:24].abs().sum().item()) > 0.0

    # 3. Verify exact GAE time_limit_bootstrap=True math on innocent_truncated vs fault_terminated
    env.next_fault_terminated = None
    env.next_innocent_truncated = None
    critic_boot = ARCProCritic(wrapper.state_space, wrapper.action_space, device="cpu")
    with torch.no_grad():
        critic_boot.critic_head[-1].bias.fill_(2.0)
    mem_boot = RandomMemory(memory_size=2, num_envs=B, device="cpu")
    cfg_boot = dict(cfg)
    cfg_boot["value_preprocessor"] = False
    cfg_boot["clip_predicted_values"] = False
    agent_boot = TelemetryPPO(
        models={"policy": actor, "value": critic_boot},
        memory=mem_boot,
        cfg=cfg_boot,
        observation_space=wrapper.observation_space,
        action_space=wrapper.action_space,
        device="cpu",
        num_envs=B,
    )
    agent_boot.init()
    obs_b, _ = wrapper.reset()
    rew_step1 = None
    for step in range(2):
        if step == 1:
            env.next_fault_terminated = fault
            env.next_innocent_truncated = innocent
        with torch.no_grad():
            actions_b = agent_boot.act(obs_b, timestep=step, timesteps=2)[0]
        next_obs_b, rew_b, term_b, trunc_b, info_b = wrapper.step(actions_b)
        if step == 1:
            rew_step1 = rew_b.clone()
        agent_boot.record_transition(
            states=obs_b,
            actions=actions_b,
            rewards=rew_b,
            next_states=next_obs_b,
            terminated=term_b,
            truncated=trunc_b,
            infos=info_b,
            timestep=step,
            timesteps=2,
        )
        agent_boot.post_interaction(timestep=step, timesteps=2)
        obs_b = next_obs_b

    returns_step1 = mem_boot.get_tensor_by_name("returns")[1, :, 0]
    assert rew_step1 is not None
    boot_delta_innocent = float(returns_step1[0].item() - rew_step1[0, 0].item())
    boot_delta_fault = float(returns_step1[1].item() - rew_step1[1, 0].item())
    assert boot_delta_innocent > 1.5, f"Innocent peer failed to bootstrap gamma*V: {boot_delta_innocent}"
    assert abs(boot_delta_fault) < 1e-4, f"Fault agent wrongly bootstrapped future value: {boot_delta_fault}"
