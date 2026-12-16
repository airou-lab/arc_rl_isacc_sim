# Copyright (c) 2022-2024, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

import os
import sys

import torch

sys.path.append(os.path.dirname(os.path.abspath(__file__)))

# Define base directories
ARCPRO_LAB_DIR = os.path.dirname(os.path.abspath(__file__))
USD_DIR = os.path.join(ARCPRO_LAB_DIR, "..", "openStreetUSD")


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


try:
    import isaaclab.sim as sim_utils
    from arcpro_robot_cfg import ARCPRO_ROBOT_CFG
    from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
    from isaaclab.envs import ManagerBasedRLEnvCfg, ViewerCfg
    from isaaclab.managers import (
        EventTermCfg,
        ObservationGroupCfg,
        SceneEntityCfg,
    )
    from isaaclab.managers import (
        ObservationTermCfg as ObsTerm,
    )
    from isaaclab.managers import (
        RewardTermCfg as RewTerm,
    )
    from isaaclab.managers import (
        TerminationTermCfg as DoneTerm,
    )
    from isaaclab.scene import InteractiveSceneCfg
    from isaaclab.sensors import ContactSensorCfg, TiledCameraCfg
    from isaaclab.sim import SimulationCfg
    from isaaclab.utils import configclass
except ModuleNotFoundError:
    import copy

    class _StubCfg:
        def __init__(self, *args, **kwargs):
            self.args = args
            for cls in reversed(type(self).__mro__):
                if cls in (object, _StubCfg):
                    continue
                for attr_name, attr_val in cls.__dict__.items():
                    if (
                        attr_name.startswith("_")
                        or callable(attr_val)
                        or isinstance(attr_val, (staticmethod, classmethod, property))
                    ):
                        continue
                    if isinstance(attr_val, (_StubCfg, list, dict)) or getattr(
                        type(attr_val), "_is_stub_configclass", False
                    ):
                        setattr(self, attr_name, copy.deepcopy(attr_val))
            for k, v in kwargs.items():
                setattr(self, k, v)
            if hasattr(self, "__post_init__"):
                self.__post_init__()

        def replace(self, **kwargs):
            new = _StubCfg(*getattr(self, "args", ()))
            new.__dict__.update(self.__dict__)
            new.__dict__.update(kwargs)
            return new

    _StubCfg.InitialStateCfg = _StubCfg
    _StubCfg.OffsetCfg = _StubCfg

    class _SimUtilsStub:
        DistantLightCfg = _StubCfg
        DomeLightCfg = _StubCfg
        GroundPlaneCfg = _StubCfg
        UsdFileCfg = _StubCfg
        PinholeCameraCfg = _StubCfg
        PhysxCfg = _StubCfg
        RigidBodyPropertiesCfg = _StubCfg
        CollisionPropertiesCfg = _StubCfg

    sim_utils = _SimUtilsStub()
    AssetBaseCfg = _StubCfg
    RigidObjectCfg = _StubCfg
    ManagerBasedRLEnvCfg = _StubCfg
    ViewerCfg = _StubCfg
    EventTermCfg = _StubCfg
    ObservationGroupCfg = _StubCfg
    SceneEntityCfg = _StubCfg
    ObsTerm = _StubCfg
    RewTerm = _StubCfg
    DoneTerm = _StubCfg
    InteractiveSceneCfg = _StubCfg
    ContactSensorCfg = _StubCfg
    TiledCameraCfg = _StubCfg
    SimulationCfg = _StubCfg
    ARCPRO_ROBOT_CFG = _StubCfg(spawn=_StubCfg(), init_state=_StubCfg())

    def configclass(cls):
        cls._is_stub_configclass = True
        return cls


import mdp.events as mdp_events
import mdp.observations as mdp_obs
import mdp.rewards as mdp_rew
import mdp.terminations as mdp_done


@configclass
class EventCfg:
    """Configuration for events."""

    reset_robot_spawn = EventTermCfg(
        func=mdp_events.reset_robot_curriculum_spawn,
        mode="reset",
        params={"asset_cfg": SceneEntityCfg("robot")},
    )


@configclass
class ARCProSceneCfg(InteractiveSceneCfg):
    """GSD Phase 7: True Physics Mode (1.0x Scale)."""

    # Lighting (Distant + Dome for full ambient visibility)
    light = AssetBaseCfg(
        prim_path="/World/light",
        spawn=sim_utils.DistantLightCfg(intensity=1500.0, color=(1.0, 1.0, 1.0)),
    )
    dome_light = AssetBaseCfg(
        prim_path="/World/domeLight",
        spawn=sim_utils.DomeLightCfg(intensity=600.0, color=(0.98, 0.96, 0.94)),
    )

    # Ground Plane (Visual + Safety Backup)
    ground_plane = AssetBaseCfg(
        prim_path="/World/defaultGroundPlane",
        spawn=sim_utils.GroundPlaneCfg(size=(800.0, 800.0)),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, -0.50)),
    )

    # Track from no_graph_sim.usd (Clean 1x version: No grass/foliage/fences)
    track = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/Track",
        spawn=sim_utils.UsdFileCfg(
            usd_path=os.path.join(USD_DIR, "track_1x_wrapper.usda"),
            scale=(1.0, 1.0, 1.0),
        ),
        # Use origin position to match USD world coordinates
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, 0.0)),
    )

    # Robot (1.0x scale on 1.0x track = Large world proportions)
    robot = ARCPRO_ROBOT_CFG.replace(
        prim_path="{ENV_REGEX_NS}/Robot",
        spawn=ARCPRO_ROBOT_CFG.spawn.replace(
            usd_path=os.path.join(
                ARCPRO_LAB_DIR, "assets", "robot", "F1Tenth_Metric.usd"
            ),
            scale=(1.0, 1.0, 1.0),  # Revert to 1.0x
        ),
        init_state=ARCPRO_ROBOT_CFG.init_state.replace(
            # Spawn point: right lane heading toward junction_18 intersection.
            # Exactly on the path center (X=-16.197) at safe drop height
            pos=(-16.197, 5.50, 0.5),
            rot=(0.7071, 0.0, 0.0, -0.7071),  # Upright & Face South (WXYZ)
            # No kickstart — proper tire friction + drive torque is sufficient.
            # Kickstart was masking physics issues (bouncing, height terminations).
        ),
    )

    # Camera (Mimic Intel RealSense D455 Ultra-Wide - 115° HFOV, Global Shutter)
    tiled_camera = TiledCameraCfg(
        prim_path="{ENV_REGEX_NS}/Robot/Chassis/CameraSensor",
        update_period=0.0,
        spawn=sim_utils.PinholeCameraCfg(
            horizontal_aperture=6.06,  # 115-degree HFOV (2 * atan(6.06 / (2 * 1.93))) — unlocks inner apex visibility in sharp R=1.16m turns
            focal_length=1.93,
        ),
        # Realistically mounted on F1Tenth front bumper at pos=(0.22, 0.0, 0.18)
        # 15 degrees downward pitch around Y (w=0.9914, y=0.1305) to see road 0.25m to 4.0m ahead
        offset=TiledCameraCfg.OffsetCfg(
            pos=(0.22, 0.0, 0.18), rot=(0.9914, 0.0, 0.1305, 0.0), convention="world"
        ),
        data_types=["rgb"],
        width=224,
        height=224,
    )

    # Contact Sensor: Detect chassis collisions (crashes)
    contact_forces = ContactSensorCfg(
        prim_path="{ENV_REGEX_NS}/Robot/Chassis",
        update_period=0.0,
        history_length=3,
        debug_vis=False,
    )

    # Ground Contact Sensor: Detects physical collision between chassis and ground plane (excluding rolling wheels)
    ground_contact = ContactSensorCfg(
        prim_path="{ENV_REGEX_NS}/Robot/Chassis",
        filter_prim_paths_expr=["/World/defaultGroundPlane"],
        update_period=0.0,
        history_length=3,
        debug_vis=False,
    )


@configclass
class ObservationCfg:
    @configclass
    class PolicyCfg(ObservationGroupCfg):
        concatenate_terms = False
        telemetry = ObsTerm(func=mdp_obs.get_telemetry_vector)
        # Note: tiled_camera is accessed directly by SKRLFlattenWrapper via scene.sensors["tiled_camera"].data.output["rgb"]
        # Removing it from ObservationManager eliminates the 3 MB/step clone leak in ObservationManager._obs_buffer.

    policy: PolicyCfg = PolicyCfg()

    @configclass
    class CriticCfg(ObservationGroupCfg):
        telemetry = ObsTerm(func=mdp_obs.get_critic_state_vector)

    critic: CriticCfg = CriticCfg()


import mdp.actions as arcpro_actions


@configclass
class ActionCfg:
    a_steering = arcpro_actions.AckermannSteeringActionCfg(
        asset_name="robot",
        joint_names=["Joint_Steer_L", "Joint_Steer_R"],
        wheelbase=0.33,
        track_width=0.28,
        max_steering_angle=0.68,  # 38.96 deg (enables R_min = 0.408m < Corner 1 R=0.464m)
        offset=0.0,
    )
    b_drive = arcpro_actions.AckermannDifferentialVelocityActionCfg(
        asset_name="robot",
        joint_names=["Joint_Drive_.*"],
        wheelbase=0.33,
        track_width=0.28,
        scale=20.0,
        offset=20.0,
    )


@configclass
class RewardCfg:
    # Survival Bonus: Disabled completely (weight 0.0). We rely entirely on bounded progress reward.
    # A positive survival bonus caused the agent to spin in circles to farm "living time" without making progress.
    survival_bonus = RewTerm(
        func=lambda env: torch.ones(env.num_envs, device=env.device), weight=0.0
    )

    # Anti-Suicide: High penalty (-400) to ensure line crossing completely negates sprint progress
    termination_penalty = RewTerm(func=mdp_rew.termination_penalty, weight=400.0)

    # Bounded Progress Reward (scaled to 50.0 so safety/boundary avoidance dominates)
    progress_reward = RewTerm(
        func=lambda env: torch.tanh(mdp_rew.waypoint_progress_reward(env)), weight=50.0
    )

    # Intersection Teacher Guidance: Rewards matching ideal geometric turn arc & corner speed inside intersection
    intersection_expert_guidance = RewTerm(
        func=mdp_rew.intersection_expert_reward, weight=100.0
    )

    # Pure Vision Lane Centering: Rewards staying equidistant between white and double-yellow lines
    lane_centering = RewTerm(func=mdp_rew.lane_centering_reward, weight=120.0)

    # Precision: Waypoint lateral error reward (weight=225.0 pairs with unscaled exp(-10*abs(lat_err)) in rewards.py)
    lateral_error = RewTerm(func=mdp_rew.lateral_error_reward, weight=225.0)

    # Force movement: Stagnation penalty
    stationary = RewTerm(func=mdp_rew.stationary_penalty, weight=80.0)

    # Directional Alignment: Forward heading reward
    heading = RewTerm(func=mdp_rew.heading_alignment_reward, weight=80.0)
    smoothness = RewTerm(func=mdp_rew.action_rate_smoothness_reward, weight=0.5)

    # Jitter Suppression (relaxed to allow responsive corner turn-in)
    jerk = RewTerm(func=mdp_rew.jerk_penalty, weight=0.01)

    # Boundary Proximity Penalty: Strong continuous repulsion when tires near yellow/white lines
    boundary = RewTerm(func=mdp_rew.boundary_penalty, weight=60.0)

    # Curvature-Adaptive Target Speed Tracking
    speed_tracking = RewTerm(func=mdp_rew.curvature_speed_reward, weight=180.0)

    # Straightaway Zero-Steering Regularization: Penalizes non-zero steering on straightaways when centered
    # to eliminate CCW circuit steering bias drift without impeding cornering lock.
    straight_zero_steer = RewTerm(
        func=mdp_rew.straightaway_zero_steer_penalty, weight=40.0
    )

    # 3-Loop Multi-Branch Intersection Completion Bonus (strictly 0.0 in default M005 single-loop mode)
    intersection_exit_bonus = RewTerm(func=mdp_rew.intersection_exit_bonus, weight=25.0)

    # Milestone M007 Phase 03 Headway / TTC / PBRS Safety Terms (strictly 0.0 when ARCPRO_TRAFFIC_STAGE=0)
    headway_rss_penalty = RewTerm(func=mdp_rew.headway_rss_penalty, weight=150.0)
    ttc_safety_penalty = RewTerm(func=mdp_rew.ttc_safety_penalty, weight=200.0)
    headway_pbrs_shaping = RewTerm(func=mdp_rew.headway_pbrs_shaping, weight=1.0)


@configclass
class TerminationCfg:
    roadmark_contact = DoneTerm(func=mdp_done.white_line_contact)
    # Physical USD Contact: Terminate if any part of the robot touches the physical ground plane.
    # NOTE FOR USER: Threshold MUST be > 50.0! The track mesh is thin and rests 5cm above the ground plane.
    ground_contact_term = DoneTerm(
        func=mdp_done.ground_contact_termination,
        params={"sensor_cfg": SceneEntityCfg("ground_contact"), "threshold": 100.0},
    )
    # Hard Height Bounds: Instant reset if car falls through track (Z < -0.05m) or flips/flies (Z > 3.50m)
    height_bounds = DoneTerm(
        func=mdp_done.height_termination,
        params={"threshold": -0.05, "max_height": 3.50},
    )
    # Stagnation: Reset if stuck against a wall
    stagnation = DoneTerm(func=mdp_done.stagnation_termination)
    # M007 Phase 03: Exact 2D OBB SAT inter-vehicle collision (all-False when ARCPRO_TRAFFIC_STAGE=0)
    inter_car_collision = DoneTerm(func=mdp_done.inter_car_collision)
    # Episode Horizon Truncation: Re-sample curriculum spawns at episode_length_s without crash penalty
    time_out = DoneTerm(func=mdp_done.episode_timeout, time_out=True)


@configclass
class ARCProEnvCfg(ManagerBasedRLEnvCfg):
    # Adjust viewer to see the robot at its new world position
    # 8x eye: (-120.0, 55.0, 10.0) -> 1x eye: (-15.0, 6.875, 1.25)
    viewer: ViewerCfg = ViewerCfg(eye=(-15.0, 6.25, 1.25), lookat=(-16.25, 4.92, 0.0))

    enable_cameras: bool = True
    enable_depth: bool = False
    traffic_stage: int = 0
    track_backend: str = "usd"
    track_visual_usd: str = ""
    track_nurec_align_json: str = ""
    enable_light_dr: bool = False
    extra_camera_data_types: tuple[str, ...] = ()
    scene: ARCProSceneCfg = ARCProSceneCfg(num_envs=32, env_spacing=60.0)
    observations: ObservationCfg = ObservationCfg()
    actions: ActionCfg = ActionCfg()
    rewards: RewardCfg = RewardCfg()
    terminations: TerminationCfg = TerminationCfg()
    events: EventCfg = EventCfg()
    sim: SimulationCfg = SimulationCfg(
        dt=0.002,  # 500Hz for high-fidelity small scale physics
        render_interval=10,  # Maintain visual sync with decimation (500 / 10 = 50Hz)
        device="cuda:0",
        gravity=(0.0, 0.0, -9.81),  # Explicit Earth Gravity
        physx=sim_utils.PhysxCfg(
            solver_type=1,  # TGS
            max_position_iteration_count=16,
            max_velocity_iteration_count=4,
            bounce_threshold_velocity=0.5,
            enable_ccd=True,
            enable_stabilization=True,
            gpu_max_rigid_contact_count=2**16,  # 64k contacts
            gpu_max_rigid_patch_count=2
            ** 13,  # 8k patches (increased from 2**11 due to patch buffer overflow)
            gpu_heap_capacity=2**26,  # 64MB heap
            gpu_found_lost_pairs_capacity=2**13,
        ),
    )

    def __post_init__(self):
        self.decimation = (
            10  # 500Hz / 10 = 50Hz control (Nyquist stability for 6cm clearance)
        )
        self.episode_length_s = float(
            os.environ.get("ARCPRO_EPISODE_LENGTH_S", "3000.0")
        )
        self.enable_depth = bool(self.enable_depth) or (
            os.environ.get("ARCPRO_ENABLE_DEPTH", "0").strip().lower()
            in ("1", "true", "yes")
        )
        try:
            env_stage = int(os.environ.get("ARCPRO_TRAFFIC_STAGE", "0").strip() or "0")
        except ValueError:
            env_stage = 0
        self.traffic_stage = max(int(self.traffic_stage or 0), env_stage)

        env_backend = os.environ.get("ARCPRO_TRACK_BACKEND", "").strip().lower()
        cur_backend = (self.track_backend or "usd").strip().lower()
        self.track_backend = (
            env_backend if (cur_backend == "usd" and env_backend) else cur_backend
        )
        env_visual_usd = os.environ.get("ARCPRO_TRACK_VISUAL_USD", "").strip()
        cur_visual_usd = (self.track_visual_usd or "").strip()
        self.track_visual_usd = cur_visual_usd or env_visual_usd
        self.track_nurec_align_json = (
            (self.track_nurec_align_json or "").strip()
            or os.environ.get("ARCPRO_NUREC_ALIGN_JSON", "").strip()
        )
        self.enable_light_dr = bool(self.enable_light_dr) or (
            os.environ.get("ARCPRO_ENABLE_LIGHT_DR", "0").strip().lower()
            in ("1", "true", "yes", "on")
        )
        self.extra_camera_data_types = tuple(
            str(d).strip() for d in (self.extra_camera_data_types or ()) if str(d).strip()
        )

        # Opt-in M005.5 Phase 01 track collision/visual split (zero diff in default usd mode)
        if self.track_backend == "nurec" or bool(self.track_visual_usd):
            self.scene.track.spawn.usd_path = resolve_track_usd_path(
                self.track_backend, self.track_visual_usd
            )
            if self.track_visual_usd:
                usd_kwargs = {"usd_path": self.track_visual_usd}
                col_cfg_cls = getattr(sim_utils, "CollisionPropertiesCfg", None)
                if col_cfg_cls is not None:
                    usd_kwargs["collision_props"] = col_cfg_cls(collision_enabled=False)
                rig_cfg_cls = getattr(sim_utils, "RigidBodyPropertiesCfg", None)
                if rig_cfg_cls is not None:
                    usd_kwargs["rigid_props"] = rig_cfg_cls(rigid_body_enabled=False)
                init_state = AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, 0.0))
                if self.track_nurec_align_json:
                    try:
                        from mdp.nurec_utils import resolve_alignment_from_path
                    except ImportError:
                        from arcproLab.mdp.nurec_utils import (
                            resolve_alignment_from_path,
                        )

                    align = resolve_alignment_from_path(self.track_nurec_align_json)
                    if align is not None:
                        usd_kwargs["scale"] = align.scale
                        init_state = AssetBaseCfg.InitialStateCfg(
                            pos=align.pos, rot=align.rot_wxyz
                        )
                self.scene.visual_track = AssetBaseCfg(
                    prim_path="{ENV_REGEX_NS}/VisualTrack",
                    spawn=sim_utils.UsdFileCfg(**usd_kwargs),
                    init_state=init_state,
                )

        self.viewer.camera_follow_prim_path = None
        # Enable cameras conditionally
        if not self.enable_cameras:
            self.scene.tiled_camera = None
            if hasattr(self.observations.policy, "tiled_camera"):
                self.observations.policy.tiled_camera = None
        elif self.scene.tiled_camera is not None:
            if self.enable_depth:
                # Share the existing 7x7 tiled render product (~28-60 MB VRAM delta, zero extra pass)
                self.scene.tiled_camera.data_types = ["rgb", "distance_to_image_plane"]
                self.scene.tiled_camera.depth_clipping_behavior = "max"
                if getattr(self.scene.tiled_camera, "spawn", None) is not None:
                    self.scene.tiled_camera.spawn.clipping_range = (0.05, 10.0)
            if self.extra_camera_data_types:
                cur_types = list(getattr(self.scene.tiled_camera, "data_types", ["rgb"]))
                for dtype in self.extra_camera_data_types:
                    if dtype not in cur_types:
                        cur_types.append(dtype)
                self.scene.tiled_camera.data_types = cur_types
                if "distance_to_image_plane" in cur_types:
                    self.scene.tiled_camera.depth_clipping_behavior = "max"
                    if getattr(self.scene.tiled_camera, "spawn", None) is not None:
                        self.scene.tiled_camera.spawn.clipping_range = (0.05, 10.0)

        # Opt-in M005.5 Phase 02 lighting DR (lazy import only when enabled)
        if self.enable_light_dr:
            try:
                from mdp.visual_dr import randomize_lighting_event
            except ImportError:
                from arcproLab.mdp.visual_dr import randomize_lighting_event

            self.events.randomize_lighting = EventTermCfg(
                func=randomize_lighting_event,
                mode="reset",
            )

        # Opt-in M007 Phase 02 kinematic opponent slots (zero scene overhead when traffic_stage=0)
        if self.traffic_stage > 0:
            opp_usd = os.path.join(
                ARCPRO_LAB_DIR, "assets", "robot", "F1Tenth_Opponent.usda"
            )
            num_slots = 1 if self.traffic_stage in (1, 2) else 3
            for k in range(num_slots):
                setattr(
                    self.scene,
                    f"traffic_{k}",
                    RigidObjectCfg(
                        prim_path=f"{{ENV_REGEX_NS}}/Traffic_{k}",
                        spawn=sim_utils.UsdFileCfg(
                            usd_path=opp_usd,
                            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                                kinematic_enabled=True,
                                disable_gravity=True,
                            ),
                        ),
                        init_state=RigidObjectCfg.InitialStateCfg(
                            pos=(0.0, 0.0, -5.0),
                            rot=(1.0, 0.0, 0.0, 0.0),
                        ),
                    ),
                )
