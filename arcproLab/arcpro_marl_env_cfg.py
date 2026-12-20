# Copyright (c) 2022-2024, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Configuration classes for Milestone M008 Multi-Agent DirectMARLEnv."""

from __future__ import annotations

import os
import sys
from dataclasses import dataclass, field
from typing import Any

sys.path.append(os.path.dirname(os.path.abspath(__file__)))

ARCPRO_LAB_DIR = os.path.dirname(os.path.abspath(__file__))
USD_DIR = os.path.join(ARCPRO_LAB_DIR, "..", "openStreetUSD")

AGENT_CHASSIS_COLORS: tuple[tuple[float, float, float], ...] = (
    (0.92, 0.34, 0.06),
    (0.12, 0.55, 0.90),
    (0.20, 0.78, 0.32),
    (0.85, 0.72, 0.12),
)

try:
    from mdp.marl_fleet_core import MARL_CRITIC_DIM
    from mdp.track_topology import TELEMETRY_DIM
except ImportError:
    from arcproLab.mdp.marl_fleet_core import MARL_CRITIC_DIM
    from arcproLab.mdp.track_topology import TELEMETRY_DIM

try:
    import isaaclab.sim as sim_utils
    try:
        from arcpro_robot_cfg import ARCPRO_ROBOT_CFG
    except ImportError:
        from arcproLab.arcpro_robot_cfg import ARCPRO_ROBOT_CFG
    from isaaclab.assets import ArticulationCfg
    from isaaclab.envs import DirectMARLEnvCfg, ViewerCfg
    from isaaclab.scene import InteractiveSceneCfg
    from isaaclab.sim import SimulationCfg
    from isaaclab.utils import configclass
except (ModuleNotFoundError, ImportError):

    def configclass(cls):  # type: ignore[misc]
        return dataclass(cls)

    @dataclass
    class _StubCfg:
        def __init__(self, *args: Any, **kwargs: Any):
            for k, v in kwargs.items():
                setattr(self, k, v)

        def replace(self, **kwargs: Any) -> "_StubCfg":
            new = _StubCfg()
            new.__dict__.update(self.__dict__)
            new.__dict__.update(kwargs)
            return new

    class _SimUtilsStub:
        PhysxCfg = _StubCfg
        UsdFileCfg = _StubCfg
        PinholeCameraCfg = _StubCfg
        DistantLightCfg = _StubCfg
        DomeLightCfg = _StubCfg
        GroundPlaneCfg = _StubCfg
        CuboidCfg = _StubCfg
        PreviewSurfaceCfg = _StubCfg
        CollisionPropertiesCfg = _StubCfg
        RigidBodyPropertiesCfg = _StubCfg

    sim_utils = _SimUtilsStub()  # type: ignore[assignment]
    ArticulationCfg = _StubCfg  # type: ignore[misc,assignment]
    ViewerCfg = _StubCfg  # type: ignore[misc,assignment]
    SimulationCfg = _StubCfg  # type: ignore[misc,assignment]
    ARCPRO_ROBOT_CFG = _StubCfg(spawn=_StubCfg(), init_state=_StubCfg())  # type: ignore[assignment]

    @dataclass
    class InteractiveSceneCfg:  # type: ignore[no-redef]
        num_envs: int = 24
        env_spacing: float = 60.0
        lazy_sensor_update: bool = True
        replicate_physics: bool = True
        filter_collisions: bool = True
        clone_in_fabric: bool = False

    @dataclass
    class DirectMARLEnvCfg:  # type: ignore[no-redef]
        viewer: Any = field(default_factory=ViewerCfg)
        sim: Any = field(default_factory=SimulationCfg)
        decimation: int = 10
        is_finite_horizon: bool = False
        episode_length_s: float = 180.0
        scene: Any = field(default_factory=InteractiveSceneCfg)
        events: Any = None
        observation_spaces: dict[str, Any] = field(default_factory=dict)
        state_space: Any = MARL_CRITIC_DIM
        action_spaces: dict[str, Any] = field(default_factory=dict)
        possible_agents: list[str] = field(default_factory=list)
        observation_noise_model: Any = None
        action_noise_model: Any = None


def _env_int(name: str, default: int) -> int:
    raw = os.environ.get(name, "").strip()
    if not raw:
        return default
    try:
        return int(raw)
    except ValueError:
        return default


def _env_float(name: str, default: float) -> float:
    raw = os.environ.get(name, "").strip()
    if not raw:
        return default
    try:
        return float(raw)
    except ValueError:
        return default


def _env_bool(name: str, default: bool) -> bool:
    raw = os.environ.get(name, "").strip().lower()
    if not raw:
        return default
    if raw in ("1", "true", "yes", "on"):
        return True
    if raw in ("0", "false", "no", "off"):
        return False
    return default


def _env_str(name: str, default: str) -> str:
    raw = os.environ.get(name, "").strip()
    return raw if raw else default


def resolve_track_usd_path(
    track_backend: str = "usd",
    track_visual_usd: str = "",
    track_collision_usd: str | None = None,
) -> str:
    """Resolve collision-only (including flat indoor Z=0) vs combined track USD wrapper path."""
    col = (
        os.environ.get("ARCPRO_TRACK_COLLISION_USD", "")
        if track_collision_usd is None
        else track_collision_usd
    ).strip()
    if col:
        if col.lower() in ("flat_indoor", "indoor_flat", "flat"):
            return os.path.join(USD_DIR, "track_collision_flat_indoor.usda")
        return col
    backend = (track_backend or "usd").strip().lower()
    visual_usd = (track_visual_usd or "").strip()
    if backend == "nurec" or bool(visual_usd):
        return os.path.join(USD_DIR, "track_collision_only_1x.usda")
    return os.path.join(USD_DIR, "track_1x_wrapper.usda")


def _default_sim_cfg() -> SimulationCfg:
    try:
        from mdp.training_presets import get_physx_solver_iterations
    except ImportError:
        from arcproLab.mdp.training_presets import get_physx_solver_iterations
    pos_iters, vel_iters = get_physx_solver_iterations()
    return SimulationCfg(
        dt=1.0 / 500.0,
        render_interval=10,
        device="cuda:0",
        gravity=(0.0, 0.0, -9.81),
        physx=sim_utils.PhysxCfg(
            solver_type=1,
            max_position_iteration_count=pos_iters,
            max_velocity_iteration_count=vel_iters,
            bounce_threshold_velocity=0.5,
            enable_ccd=True,
            enable_stabilization=True,
            gpu_max_rigid_contact_count=2**16,
            gpu_max_rigid_patch_count=2**13,
            gpu_heap_capacity=2**26,
            gpu_found_lost_pairs_capacity=2**13,
        ),
    )


def _default_robot_cfg() -> ArticulationCfg:
    return ARCPRO_ROBOT_CFG.replace(
        prim_path="/World/envs/env_.*/Robot_0",
        spawn=ARCPRO_ROBOT_CFG.spawn.replace(
            usd_path=os.path.join(ARCPRO_LAB_DIR, "assets", "robot", "F1Tenth_Metric.usd"),
            scale=(1.0, 1.0, 1.0),
        ),
    )


@configclass
class ARCProMARLSceneCfg(InteractiveSceneCfg):
    """Entity-free scene config so `_setup_scene()` registers multi-agent entities before cloning."""

    num_envs: int = 24
    env_spacing: float = 60.0
    replicate_physics: bool = True
    filter_collisions: bool = True


@configclass
class ARCProMARLEnvCfg(DirectMARLEnvCfg):
    """DirectMARLEnv configuration for decentralized multi-ego F1Tenth MARL (M008)."""

    viewer: ViewerCfg = field(
        default_factory=lambda: ViewerCfg(eye=(-15.0, 6.25, 1.25), lookat=(-16.25, 4.92, 0.0))
    )
    decimation: int = 10
    sim: SimulationCfg = field(default_factory=_default_sim_cfg)
    episode_length_s: float = field(default_factory=lambda: _env_float("ARCPRO_EPISODE_LENGTH_S", 180.0))
    scene: ARCProMARLSceneCfg = field(default_factory=ARCProMARLSceneCfg)
    robot_cfg: ArticulationCfg = field(default_factory=_default_robot_cfg)

    num_agents: int = field(default_factory=lambda: _env_int("ARCPRO_MARL_NUM_AGENTS", 2))
    marl_stage: int = field(default_factory=lambda: _env_int("ARCPRO_MARL_STAGE", 1))
    enable_cameras: bool = True
    enable_depth: bool = field(default_factory=lambda: _env_bool("ARCPRO_ENABLE_DEPTH", True))
    track_backend: str = field(default_factory=lambda: _env_str("ARCPRO_TRACK_BACKEND", "usd"))
    track_visual_usd: str = field(default_factory=lambda: _env_str("ARCPRO_TRACK_VISUAL_USD", ""))
    track_nurec_align_json: str = field(default_factory=lambda: _env_str("ARCPRO_NUREC_ALIGN_JSON", ""))
    enable_light_dr: bool = field(default_factory=lambda: _env_bool("ARCPRO_ENABLE_LIGHT_DR", False))
    indoor_mimic_env: bool = field(default_factory=lambda: _env_bool("ARCPRO_INDOOR_MIMIC_ENV", False))
    extra_camera_data_types: tuple[str, ...] = ()
    use_server: bool = True
    unarbitrated_prob: float = field(default_factory=lambda: _env_float("ARCPRO_UNARBITRATED_PROB", 0.0))
    enable_go_signal_gate: bool = True
    allowed_tokens: tuple[float, ...] = (-1.0, 0.0, 1.0)

    possible_agents: list[str] = field(default_factory=list)
    observation_spaces: dict[str, int] = field(default_factory=dict)
    action_spaces: dict[str, int] = field(default_factory=dict)
    state_space: int = MARL_CRITIC_DIM

    def __post_init__(self) -> None:
        self.num_agents = max(1, int(self.num_agents))
        self.marl_stage = max(1, int(self.marl_stage))
        self.enable_cameras = bool(self.enable_cameras)
        self.enable_depth = bool(self.enable_depth)
        self.track_backend = (self.track_backend or "usd").strip().lower()
        self.track_visual_usd = (self.track_visual_usd or "").strip()
        self.track_nurec_align_json = (self.track_nurec_align_json or "").strip()
        self.enable_light_dr = bool(self.enable_light_dr)
        self.indoor_mimic_env = bool(self.indoor_mimic_env)
        self.extra_camera_data_types = tuple(
            str(d).strip() for d in (self.extra_camera_data_types or ()) if str(d).strip()
        )
        self.use_server = bool(self.use_server)
        self.unarbitrated_prob = max(0.0, min(1.0, float(self.unarbitrated_prob)))
        self.enable_go_signal_gate = bool(self.enable_go_signal_gate)

        self.possible_agents = [f"agent_{i}" for i in range(self.num_agents)]
        self.observation_spaces = {agent: TELEMETRY_DIM for agent in self.possible_agents}
        self.action_spaces = {agent: 2 for agent in self.possible_agents}
        self.state_space = MARL_CRITIC_DIM
        self.sim.render_interval = self.decimation


def build_marl_track_spawns(
    cfg: ARCProMARLEnvCfg, env_regex_ns: str = "/World/envs/env_.*"
) -> list[tuple[str, Any, dict[str, Any]]]:
    """Return `(prim_path, UsdFileCfg, spawn_kwargs)` tuples for Track (+ optional VisualTrack)."""
    track_usd = resolve_track_usd_path(cfg.track_backend, cfg.track_visual_usd)
    spawns: list[tuple[str, Any, dict[str, Any]]] = [
        (
            f"{env_regex_ns}/Track",
            sim_utils.UsdFileCfg(usd_path=track_usd, scale=(1.0, 1.0, 1.0)),
            {"translation": (0.0, 0.0, 0.0)},
        )
    ]
    visual_usd = (cfg.track_visual_usd or "").strip()
    if visual_usd:
        usd_kwargs: dict[str, Any] = {"usd_path": visual_usd}
        col_cfg_cls = getattr(sim_utils, "CollisionPropertiesCfg", None)
        if col_cfg_cls is not None:
            usd_kwargs["collision_props"] = col_cfg_cls(collision_enabled=False)
        rig_cfg_cls = getattr(sim_utils, "RigidBodyPropertiesCfg", None)
        if rig_cfg_cls is not None:
            usd_kwargs["rigid_props"] = rig_cfg_cls(rigid_body_enabled=False)
        spawn_kw: dict[str, Any] = {"translation": (0.0, 0.0, 0.0)}
        align_json = (getattr(cfg, "track_nurec_align_json", "") or "").strip()
        if align_json:
            try:
                from mdp.nurec_utils import resolve_alignment_from_path
            except ImportError:
                from arcproLab.mdp.nurec_utils import resolve_alignment_from_path

            align = resolve_alignment_from_path(align_json)
            if align is not None:
                usd_kwargs["scale"] = align.scale
                spawn_kw = {"translation": align.pos, "orientation": align.rot_wxyz}
        spawns.append(
            (
                f"{env_regex_ns}/VisualTrack",
                sim_utils.UsdFileCfg(**usd_kwargs),
                spawn_kw,
            )
        )
    return spawns


def build_marl_camera_data_types(cfg: ARCProMARLEnvCfg) -> list[str]:
    """Return deduplicated camera `data_types` list for MARL `tiled_camera_{i}`."""
    d_types = ["rgb", "distance_to_image_plane"] if cfg.enable_depth else ["rgb"]
    for dtype in getattr(cfg, "extra_camera_data_types", ()) or ():
        if dtype and dtype not in d_types:
            d_types.append(dtype)
    return d_types


sys.modules.setdefault("arcpro_marl_env_cfg", sys.modules[__name__])
sys.modules.setdefault("arcproLab.arcpro_marl_env_cfg", sys.modules[__name__])

