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
        PreviewSurfaceCfg = _StubCfg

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


def _default_sim_cfg() -> SimulationCfg:
    return SimulationCfg(
        dt=1.0 / 500.0,
        render_interval=10,
        device="cuda:0",
        gravity=(0.0, 0.0, -9.81),
        physx=sim_utils.PhysxCfg(
            solver_type=1,
            max_position_iteration_count=16,
            max_velocity_iteration_count=4,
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
        self.use_server = bool(self.use_server)
        self.unarbitrated_prob = max(0.0, min(1.0, float(self.unarbitrated_prob)))
        self.enable_go_signal_gate = bool(self.enable_go_signal_gate)

        self.possible_agents = [f"agent_{i}" for i in range(self.num_agents)]
        self.observation_spaces = {agent: TELEMETRY_DIM for agent in self.possible_agents}
        self.action_spaces = {agent: 2 for agent in self.possible_agents}
        self.state_space = MARL_CRITIC_DIM
        self.sim.render_interval = self.decimation


sys.modules.setdefault("arcpro_marl_env_cfg", sys.modules[__name__])
sys.modules.setdefault("arcproLab.arcpro_marl_env_cfg", sys.modules[__name__])

