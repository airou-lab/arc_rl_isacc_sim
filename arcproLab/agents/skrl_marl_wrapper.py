from __future__ import annotations

import gc
from typing import Any

import gymnasium as gym
import numpy as np
import torch
from skrl.envs.wrappers.torch import Wrapper

try:
    from agents.skrl_models import CRITIC_MARL_DIM, VISUAL_FEATURE_DIM, load_resnet18_backbone, preprocess_camera_tensor
    from agents.skrl_wrappers import SKRLFlattenWrapper
    from mdp.depth_corridor import DepthCorridorSlicer
    from mdp.indoor_sim2real_dr import IndoorActuatorDR, is_indoor_physics_dr_enabled
    from mdp.track_topology import DEPTH_BINS_DIM, TELEMETRY_DIM
except ImportError:
    from arcproLab.agents.skrl_models import CRITIC_MARL_DIM, VISUAL_FEATURE_DIM, load_resnet18_backbone, preprocess_camera_tensor
    from arcproLab.agents.skrl_wrappers import SKRLFlattenWrapper
    from arcproLab.mdp.depth_corridor import DepthCorridorSlicer
    from arcproLab.mdp.indoor_sim2real_dr import IndoorActuatorDR, is_indoor_physics_dr_enabled
    from arcproLab.mdp.track_topology import DEPTH_BINS_DIM, TELEMETRY_DIM


def _infer_critic_dim(env: Any, unwrapped: Any, cfg: Any, num_agents: int, override: int | None) -> int:
    if override is not None:
        return int(override)
    if getattr(cfg, "critic_state_dim", None):
        return int(cfg.critic_state_dim)
    raw_ss = getattr(env, "state_space", getattr(unwrapped, "state_space", None))
    raw_ss = next(iter(raw_ss.values())) if isinstance(raw_ss, dict) and raw_ss else raw_ss
    if isinstance(raw_ss, int) and raw_ss > 0:
        return raw_ss
    shape = getattr(raw_ss, "shape", None)
    if shape and len(shape) == 2 and int(shape[-1]) > 0:
        return int(shape[-1])
    if shape and len(shape) == 1 and int(shape[0]) > 0:
        d = int(shape[0])
        if num_agents > 1 and d > CRITIC_MARL_DIM and d % num_agents == 0 and (d // num_agents) in (12, 18, 24):
            return d // num_agents
        return d
    return CRITIC_MARL_DIM


class SKRLMARLFlattenWrapper(Wrapper):
    """Batch-stacked equivariant CTDE wrapper flattening DirectMARLEnv (E, N, ...) -> (E*N, ...)."""

    def __init__(
        self, env: Any, vision_mode: str = "rgb", training: bool = True, equivariant: bool = True,
        augment: bool | None = None, enable_depth: bool | None = None, critic_state_dim: int | None = None,
    ):
        super().__init__(env)
        self._step_counter, self.vision_mode = 0, vision_mode.lower()
        self.training = training if augment is None else (bool(training) and bool(augment))
        self.augment, self.equivariant = self.training, equivariant
        cfg = getattr(self._unwrapped, "cfg", getattr(self._env, "cfg", None))
        agents = getattr(self._unwrapped, "possible_agents", getattr(self._env, "possible_agents", None))
        self.possible_agents: list[str] = list(agents) if agents else [f"agent_{i}" for i in range(int(getattr(self._unwrapped, "num_agents", getattr(cfg, "num_agents", 1))))]
        self._num_agents = len(self.possible_agents)
        self.base_num_envs = int(getattr(self._unwrapped, "num_envs", getattr(self._env, "num_envs", 1)))
        self._device = torch.device(getattr(self._env, "device", getattr(self._unwrapped, "device", "cuda:0" if torch.cuda.is_available() else "cpu")))
        sensors = getattr(getattr(self._unwrapped, "scene", None), "sensors", None)
        has_cam = isinstance(sensors, dict) and any(k in sensors for k in ("tiled_camera_0", "tiled_camera"))
        self.enable_cameras = bool(getattr(cfg, "enable_cameras", has_cam))
        self.enable_depth = bool(getattr(cfg, "enable_depth", False)) if enable_depth is None else bool(enable_depth)
        self._critic_state_dim = _infer_critic_dim(self._env, self._unwrapped, cfg, self._num_agents, critic_state_dim)
        self.depth_slicer: DepthCorridorSlicer | None = DepthCorridorSlicer().to(self._device) if (self.enable_cameras and self.enable_depth) else None
        self._last_critic_states: torch.Tensor | None = None
        self._last_tel_stacked: torch.Tensor | None = None
        if self.enable_cameras:
            self.resnet_conv = load_resnet18_backbone(device=self._device, pretrained=True)

    @property
    def num_agents(self) -> int:
        # Batch-stacked (E * N) interface appears single-agent to skrl SequentialTrainer.
        return 1

    @property
    def fleet_num_agents(self) -> int:
        return self._num_agents

    @property
    def num_envs(self) -> int:
        return self.base_num_envs * self._num_agents

    @property
    def observation_space(self) -> gym.spaces.Box:
        dim = VISUAL_FEATURE_DIM + TELEMETRY_DIM + (DEPTH_BINS_DIM if self.enable_depth else 0) if self.enable_cameras else TELEMETRY_DIM
        return gym.spaces.Box(low=-np.inf, high=np.inf, shape=(dim,), dtype=np.float32)

    @property
    def state_space(self) -> gym.spaces.Box:
        return gym.spaces.Box(low=-np.inf, high=np.inf, shape=(self._critic_state_dim,), dtype=np.float32)

    @property
    def action_space(self) -> gym.spaces.Box:
        act_spaces = getattr(self._unwrapped, "action_spaces", getattr(self._env, "action_spaces", None))
        candidates = [getattr(self._unwrapped, a, getattr(self._env, a, None)) for a in ("single_action_space", "action_space")]
        if isinstance(act_spaces, dict) and self.possible_agents:
            candidates.append(act_spaces.get(self.possible_agents[0]))
        for sp in candidates:
            if isinstance(sp, gym.spaces.Box) and len(sp.shape) == 1:
                return sp
        return gym.spaces.Box(low=-1.0, high=1.0, shape=(2,), dtype=np.float32)

    def _preprocess_and_encode(self, cam_tensor: torch.Tensor) -> torch.Tensor:
        img = preprocess_camera_tensor(cam_tensor.to(device=self._device), vision_mode="raw")
        if self.training and self.vision_mode == "rgb":
            img = SKRLFlattenWrapper._apply_visual_domain_randomization(self, img)
        norm_img = preprocess_camera_tensor(img, vision_mode=self.vision_mode)
        if self.equivariant:
            feat_pos, feat_neg = self.resnet_conv(torch.cat([norm_img, torch.flip(norm_img, dims=[-1])], dim=0)).chunk(2, dim=0)
            feat_map = 0.5 * (feat_pos + torch.flip(feat_neg, dims=[-1]))
        else:
            feat_map = self.resnet_conv(norm_img)
        return feat_map.flatten(start_dim=1)

    def _write_ring_buffer(self, buf_attr: str, idx_attr: str, parts: list[torch.Tensor], device: torch.device) -> torch.Tensor:
        batch_size, total_dim = parts[0].shape[0], sum(int(p.shape[1]) for p in parts)
        bufs = getattr(self, buf_attr, None)
        if bufs is None or bufs[0].shape != (batch_size, total_dim) or bufs[0].device != device:
            bufs = [torch.zeros((batch_size, total_dim), device=device, dtype=torch.float32) for _ in range(2)]
            setattr(self, buf_attr, bufs)
            setattr(self, idx_attr, 0)
        idx = (getattr(self, idx_attr) + 1) % 2
        setattr(self, idx_attr, idx)
        buf, off = bufs[idx], 0
        for p in parts:
            w = int(p.shape[1])
            buf[:, off : off + w].copy_(p.to(device=device, dtype=torch.float32))
            off += w
        return buf

    def _stack_agent_vectors(self, data: Any, keys: tuple[str, ...], expected_dim: int | None = None) -> torch.Tensor:
        E, N = self.base_num_envs, self._num_agents

        def _unwrap(item: Any) -> torch.Tensor:
            if isinstance(item, torch.Tensor):
                return item
            if isinstance(item, dict):
                for k in keys:
                    if k in item:
                        return item[k] if isinstance(item[k], torch.Tensor) else _unwrap(item[k])
                skip = {"rgb", "depth", "distance_to_image_plane", "tiled_camera", "critic"}
                for k, v in item.items():
                    if k not in skip and isinstance(v, torch.Tensor) and v.ndim <= 2:
                        return v
            raise KeyError(f"Unable to extract tensor from item using keys {keys}.")

        if isinstance(data, dict):
            if self.possible_agents[0] in data:
                return torch.stack([_unwrap(data[a]).reshape(E, -1) for a in self.possible_agents], dim=1).reshape(E * N, -1).detach()
            for k in keys:
                if k in data:
                    return self._stack_agent_vectors(data[k], keys, expected_dim=expected_dim)
            return self._stack_agent_vectors(next(iter(data.values())), keys, expected_dim=expected_dim)
        t = data.detach()
        if t.ndim == 3 and t.shape[:2] == (E, N):
            return t.reshape(E * N, t.shape[2])
        if t.ndim == 2 and t.shape[0] == E * N:
            return t
        if t.ndim == 2 and t.shape[0] == E and N > 1:
            if expected_dim is not None and t.shape[1] == N * expected_dim:
                return t.reshape(E * N, expected_dim)
            return t.unsqueeze(1).expand(E, N, t.shape[1]).reshape(E * N, t.shape[1])
        return t.reshape(E * N, -1)

    def _stack_scalar_field(self, data: Any, dtype: torch.dtype) -> torch.Tensor:
        E, N = self.base_num_envs, self._num_agents
        if isinstance(data, dict):
            return torch.stack([torch.as_tensor(data[a], device=self._device, dtype=dtype).reshape(E) for a in self.possible_agents], dim=1).reshape(E * N, 1)
        t = torch.as_tensor(data, device=self._device, dtype=dtype)
        return t.reshape(E, 1).expand(E, N).reshape(E * N, 1) if t.shape in ((E,), (E, 1)) else t.reshape(E * N, 1)

    def _collect_cameras(self, obs: Any) -> tuple[torch.Tensor | None, torch.Tensor | None]:
        E, N = self.base_num_envs, self._num_agents
        scene = getattr(self._unwrapped, "scene", None)
        sensors = getattr(scene, "sensors", None) if scene is not None else None
        rgb_list, depth_list = [], []
        for i, aid in enumerate(self.possible_agents):
            cam = sensors.get(f"tiled_camera_{i}", sensors.get("tiled_camera") if N == 1 else None) if isinstance(sensors, dict) else None
            if cam is None and scene is not None and hasattr(scene, "__getitem__"):
                try:
                    cam = scene[f"tiled_camera_{i}"]
                except Exception:
                    cam = None
            out = getattr(getattr(cam, "data", None), "output", None) if cam is not None else {}
            rgb_i = out.get("rgb") if isinstance(out, dict) else None
            dep_i = (out.get("distance_to_image_plane") if out.get("distance_to_image_plane") is not None else out.get("depth")) if isinstance(out, dict) else None
            if (rgb_i is None or dep_i is None) and isinstance(obs, dict):
                a_obs = obs.get(aid) if isinstance(obs.get(aid), dict) else (obs["policy"].get(aid) if isinstance(obs.get("policy"), dict) else None)
                src, sfx = (a_obs, "") if isinstance(a_obs, dict) else (obs, f"_{i}")
                if rgb_i is None:
                    rgb_i = src.get("rgb" if not sfx else f"tiled_camera{sfx}", src.get("tiled_camera") if (not sfx or N == 1) else None)
                if dep_i is None:
                    dep_i = src.get(f"distance_to_image_plane{sfx}", src.get(f"depth{sfx}"))
            if rgb_i is not None:
                rgb_list.append(rgb_i)
            if dep_i is not None:
                depth_list.append(dep_i)
        if len(rgb_list) == N:
            return torch.stack(rgb_list, dim=1).reshape(E * N, *rgb_list[0].shape[1:]), (
                torch.stack(depth_list, dim=1).reshape(E * N, *depth_list[0].shape[1:]) if len(depth_list) == N else None
            )
        if isinstance(obs, dict) and "rgb" in obs:
            r, d = obs["rgb"], obs.get("distance_to_image_plane", obs.get("depth"))
            rgb_cat = r.reshape(E * N, *r.shape[2:]) if r.ndim == 5 else r
            dep_cat = (d.reshape(E * N, *d.shape[2:]) if d.ndim == 5 or (d.ndim == 4 and d.shape[0] == E and d.shape[1] == N and d.shape[-1] > 3) else d) if d is not None else None
            return rgb_cat, dep_cat
        return None, None

    def _flatten_obs(self, obs: Any) -> torch.Tensor:
        policy_src = obs["policy"] if isinstance(obs, dict) and "policy" in obs and self.possible_agents[0] not in obs else obs
        vec = self._stack_agent_vectors(policy_src, ("telemetry", "policy", "obs"), expected_dim=TELEMETRY_DIM)
        self._last_tel_stacked = vec
        parts: list[torch.Tensor] = [vec]
        if self.enable_cameras:
            with torch.no_grad():
                rgb_cat, dep_cat = self._collect_cameras(obs)
                if rgb_cat is not None:
                    parts = [self._preprocess_and_encode(rgb_cat), vec]
                    if self.enable_depth:
                        if self.depth_slicer is None:
                            self.depth_slicer = DepthCorridorSlicer().to(self._device)
                        dep_vec = self.depth_slicer(dep_cat.to(device=self._device), training=self.training) if dep_cat is not None else torch.zeros((vec.shape[0], DEPTH_BINS_DIM), device=vec.device, dtype=torch.float32)
                        parts.append(dep_vec)
        self._flat_obs_buffer = self._write_ring_buffer("_flat_obs_buffers", "_buf_idx", parts, vec.device)
        return self._flat_obs_buffer

    def _extract_and_buffer_critic_states(self, obs: Any, info: dict[str, Any], *, is_step: bool) -> torch.Tensor:
        raw: Any = None
        try:
            raw = self._env.state()
        except Exception:
            raw = None
        if raw is None and isinstance(obs, dict):
            raw = obs.get("critic") or ({a: obs[a]["critic"] for a in self.possible_agents} if self.possible_agents[0] in obs and isinstance(obs[self.possible_agents[0]], dict) and "critic" in obs[self.possible_agents[0]] else None)
        if raw is None and isinstance(getattr(self._unwrapped, "obs_buf", None), dict):
            raw = self._unwrapped.obs_buf.get("critic")
        if raw is None:
            extras = getattr(self._unwrapped, "extras", None) or {}
            raw = extras.get("critic_states", extras.get("marl_critic_states"))
        if raw is None:
            raw = info.get("next_critic_states" if is_step else "critic_states", info.get("critic"))

        c_vec = self._stack_agent_vectors(raw, ("critic", "telemetry"), expected_dim=self._critic_state_dim) if raw is not None else self._last_tel_stacked
        assert c_vec is not None
        if c_vec.shape[1] < self._critic_state_dim:
            pad = torch.zeros((c_vec.shape[0], self._critic_state_dim - c_vec.shape[1]), device=c_vec.device, dtype=torch.float32)
            for slot in (13, 18):
                if c_vec.shape[1] <= slot < self._critic_state_dim:
                    pad[:, slot - c_vec.shape[1]] = 1.0
            c_vec = torch.cat([c_vec.to(dtype=torch.float32), pad], dim=-1)
        elif c_vec.shape[1] > self._critic_state_dim:
            c_vec = c_vec[:, : self._critic_state_dim]
        return self._write_ring_buffer("_critic_state_buffers", "_critic_buf_idx", [c_vec], c_vec.device)

    def _map_dones(self, terminated: Any, truncated: Any, info: dict[str, Any]) -> tuple[torch.Tensor, torch.Tensor]:
        term_base, trunc_base = self._stack_scalar_field(terminated, torch.bool), self._stack_scalar_field(truncated, torch.bool)
        extras = getattr(self._unwrapped, "extras", None) or {}
        fault_raw = info.get("fault_terminated", extras.get("fault_terminated", getattr(self._unwrapped, "fault_terminated", None)))
        innocent_raw = info.get("innocent_truncated", extras.get("innocent_truncated", getattr(self._unwrapped, "innocent_truncated", None)))
        timeout_raw = info.get("time_out", info.get("time_outs", extras.get("time_out", extras.get("time_outs", getattr(self._unwrapped, "time_out_buf", None)))))
        fault_mask = self._stack_scalar_field(fault_raw, torch.bool) if fault_raw is not None else None
        term_out = fault_mask if fault_mask is not None else term_base
        timeout_mask = self._stack_scalar_field(timeout_raw, torch.bool) if timeout_raw is not None else torch.zeros_like(term_out)
        trunc_extra = self._stack_scalar_field(innocent_raw, torch.bool) if innocent_raw is not None else (term_base & (~fault_mask) if fault_mask is not None else torch.zeros_like(term_out))
        return term_out, (trunc_base | timeout_mask | trunc_extra) & (~term_out)

    def reset(self, **kwargs: Any) -> tuple[torch.Tensor, dict[str, Any]]:
        if self.training and is_indoor_physics_dr_enabled():
            if getattr(self, "_actuator_dr", None) is None:
                self._actuator_dr = IndoorActuatorDR(self.num_envs, self._device)
            self._actuator_dr.reset()
        obs, info = self._env.reset(**kwargs) if kwargs else self._env.reset()
        info = dict(info) if isinstance(info, dict) else {}
        flat_obs = self._flatten_obs(obs)
        init_critic = self._extract_and_buffer_critic_states(obs, info, is_step=False)
        self._last_critic_states = init_critic
        info["critic_states"] = init_critic
        return flat_obs, info

    def step(self, actions: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor, dict[str, Any]]:
        prev_critic = self._last_critic_states
        act_in = actions
        if self.training and is_indoor_physics_dr_enabled():
            if getattr(self, "_actuator_dr", None) is None:
                self._actuator_dr = IndoorActuatorDR(self.num_envs, self._device)
            act_in = self._actuator_dr.apply(act_in, enabled=True)
        act_en = act_in.reshape(self.base_num_envs, self._num_agents, -1)
        obs, rewards, terminated, truncated, info = self._env.step({a: act_en[:, i, :].contiguous() for i, a in enumerate(self.possible_agents)})
        info = dict(info) if isinstance(info, dict) else {}
        flat_obs = self._flatten_obs(obs)
        next_critic = self._extract_and_buffer_critic_states(obs, info, is_step=True)
        self._last_critic_states = next_critic
        info["next_critic_states"] = next_critic
        info["critic_states"] = prev_critic if prev_critic is not None else next_critic
        rew_flat = self._stack_scalar_field(rewards, torch.float32)
        term_flat, trunc_flat = self._map_dones(terminated, truncated, info)
        if getattr(self, "_actuator_dr", None) is not None and self.training and is_indoor_physics_dr_enabled():
            self._actuator_dr.reset(term_flat | trunc_flat)
        extras = getattr(self._unwrapped, "extras", None) or {}
        for dst_key, src_key in (
            ("speed_mps", "speed"), ("dist_white", "dist_white"), ("dist_yellow", "dist_yellow"),
            ("track_wp_delta", "track_wp_delta"), ("reward_wp_delta_step", "reward_wp_delta_step"),
        ):
            val = extras.get(src_key, info.get(dst_key))
            if isinstance(val, torch.Tensor):
                info[dst_key] = val.detach().reshape(-1)
        self._step_counter += 1
        if self._step_counter % 50 == 0:
            gc.collect()
            if torch.cuda.is_available():
                torch.cuda.empty_cache()
        return flat_obs, rew_flat, term_flat, trunc_flat, info

    def state(self) -> torch.Tensor | None:
        return self._last_critic_states

    def get_critic_states(self) -> torch.Tensor | None:
        return self._last_critic_states

    def render(self, *args: Any, **kwargs: Any) -> Any:
        return self._env.render(*args, **kwargs)

    def close(self) -> None:
        self._env.close()
