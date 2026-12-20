# Copyright (c) 2022-2024, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Canonical Single-Source-of-Truth Track Topology, Spatial Predicates, Constants & Step Cache.

CRITICAL: This module MUST maintain ZERO `isaaclab` or `omni` imports at the top level.
It relies solely on pure Python, NumPy, and PyTorch so CPU unit tests, checkpoint probes,
and PPO agents can import it without launching Isaac Sim.
"""

from __future__ import annotations

import importlib.util
import os
import sys
import types
from typing import Any, Dict, Tuple

import torch

# Ensure seamless dual-import aliasing (`mdp.track_topology` <-> `arcproLab.mdp.track_topology`)
_MDP_DIR = os.path.dirname(os.path.abspath(__file__))
_ARCPRO_DIR = os.path.dirname(_MDP_DIR)
if (
    "omni" not in sys.modules or importlib.util.find_spec("isaaclab") is None
) and "arcproLab" not in sys.modules:
    _pkg = types.ModuleType("arcproLab")
    _pkg.__path__ = [_ARCPRO_DIR]
    sys.modules["arcproLab"] = _pkg
if "mdp" not in sys.modules:
    _mdp_pkg = types.ModuleType("mdp")
    _mdp_pkg.__path__ = [_MDP_DIR]
    sys.modules["mdp"] = _mdp_pkg
if "arcproLab.mdp" not in sys.modules:
    _arc_mdp_pkg = sys.modules["mdp"]
    sys.modules["arcproLab.mdp"] = _arc_mdp_pkg
    if "arcproLab" in sys.modules:
        setattr(sys.modules["arcproLab"], "mdp", _arc_mdp_pkg)
sys.modules["mdp.track_topology"] = sys.modules[__name__]
sys.modules["arcproLab.mdp.track_topology"] = sys.modules[__name__]
setattr(sys.modules["mdp"], "track_topology", sys.modules[__name__])

# =============================================================================
# 1. CANONICAL 5-SECTOR CURRICULUM SPAWN DEFINITIONS
# =============================================================================

SECTOR_DEFS: Dict[int, Tuple[float, float, float]] = {
    1: (-16.201, 5.500, -1.5708),  # West Runway South Start
    2: (-16.204, -3.500, -1.5708),  # Corner 1 Runway Approach (~4m clean runway)
    3: (
        -12.500,
        -7.100,
        0.0000,
    ),  # Leg 2 Clean Straightaway East (NEVER -15.200 inside C1!)
    4: (-7.000, -7.100, 0.0000),  # Leg 2 Intersection Approach
    5: (-10.500, 7.100, 3.14159265),  # Top North Straightaway West & C4 Approach
}

DEFAULT_SECTOR_WEIGHTS: Tuple[float, float, float, float, float] = (
    0.25,
    0.25,
    0.20,
    0.15,
    0.15,
)

DEFAULT_LOOKAHEAD_DISTANCE: float = 1.2

SECTOR_DESCRIPTIONS: Dict[str, str] = {
    "1": "West Runway South Start (-16.201, 5.500)",
    "2": "Corner 1 Runway Approach (-16.204, -3.500)",
    "3": "Leg 2 Clean Straightaway East (-12.500, -7.100)",
    "4": "Leg 2 Intersection Approach (-7.000, -7.100)",
    "5": "Top North Straightaway West & C4 Approach (-10.500, 7.100)",
}

# =============================================================================
# 2. CANONICAL BOUNDARY & TELEMETRY CONSTANTS
# =============================================================================

# Symmetric boundary warning margin (m) from chassis center to yellow/white lines.
# Verified 0 yellow and 0 white violations across all 5,000 centerline waypoints.
BOUNDARY_WARN_MARGIN: float = 0.170
BOUNDARY_WARN_MARGIN_YELLOW: float = BOUNDARY_WARN_MARGIN
BOUNDARY_WARN_MARGIN_WHITE: float = BOUNDARY_WARN_MARGIN

# Curvature-adaptive physical contact termination thresholds (m)
BOUNDARY_CONTACT_WHITE_CORNER: float = 0.012
BOUNDARY_CONTACT_WHITE_STRAIGHT: float = 0.015
BOUNDARY_CONTACT_YELLOW_CORNER: float = 0.005
BOUNDARY_CONTACT_YELLOW_STRAIGHT: float = 0.008
BOUNDARY_CORNER_KAPPA_THRESH: float = 0.15

# Lateral drift & shoulder envelope constants (m)
MAX_LAT_ERR_INTERSECTION: float = 0.70
MAX_LAT_ERR_DEFAULT: float = 0.40
OFF_ROAD_SHOULDER_LAT_ERR: float = -0.25
OFF_ROAD_SHOULDER_DIST_Y: float = 0.38
FLARED_LANE_WIDTH_THRESH: float = 0.45

# Telemetry & Action Mirroring Contract (12-slot layout)
TELEMETRY_DIM: int = 12
TELEMETRY_NAMES: Tuple[str, ...] = (
    "turn_token",
    "go_signal",
    "goal_dist",
    "speed",
    "yaw_rate",
    "prev_steer",
    "prev_drive",
    "lat_vel_b",
    "lat_err",
    "head_err",
    "lookahead_kappa",
    "distance",
)
TELEMETRY_MIRROR_SIGNS: Tuple[float, ...] = (
    -1.0,  # 0: turn_token
    1.0,  # 1: go_signal
    -1.0,  # 2: goal_dist / Stage 3 odd-parity pass_cmd (+1=pass left, -1=return right)
    1.0,  # 3: speed
    -1.0,  # 4: yaw_rate
    -1.0,  # 5: prev_steer
    1.0,  # 6: prev_drive
    -1.0,  # 7: lat_vel_b
    -1.0,  # 8: lat_err
    -1.0,  # 9: head_err
    -1.0,  # 10: lookahead_kappa
    1.0,  # 11: distance
)
ACTION_MIRROR_SIGNS: Tuple[float, float] = (-1.0, 1.0)
ACTOR_MASKED_TELEMETRY_INDICES: Tuple[int, ...] = (5, 6, 8, 9, 11)

# Milestone M007 Phase 01: 32-Bin Geometry-Aware Depth Corridor Contract (Pure-CPU SSoT)
DEPTH_BINS_DIM: int = 32
DEPTH_ROI_ROWS: Tuple[int, int] = (72, 128)
DEPTH_ROI_COLS: Tuple[int, int] = (45, 179)
DEPTH_HFOV_HALF_DEG: float = 42.0
DEPTH_CAM_HEIGHT_GROUND_M: float = 0.257  # 0.077m chassis origin + 0.18m bumper mount
DEPTH_MIN_M: float = 0.20
DEPTH_MAX_M: float = 5.00
DEPTH_EXP_TAU_M: float = 1.00
DEPTH_SLOPE_TAN_THRESH: float = 1.00  # tan(45 deg): rejects flat (0 deg) & OUTER hills (26.7 deg)

# Milestone M007 Phase 03: Critic-Only Privileged Traffic Extension (6 slots appended to 12D -> 18D)
CRITIC_TRAFFIC_DIM: int = 6
CRITIC_TRAFFIC_NAMES: Tuple[str, ...] = (
    "opp_in_lane",
    "d_gap_lead_norm",
    "v_rel_lead",
    "ttc_inv",
    "rss_violation_ratio",
    "nearest_opp_lat_signed",
)
CRITIC_TRAFFIC_MIRROR_SIGNS: Tuple[float, ...] = (
    1.0,  # 12: opp_in_lane
    1.0,  # 13: d_gap_lead_norm
    1.0,  # 14: v_rel_lead
    1.0,  # 15: ttc_inv
    1.0,  # 16: rss_violation_ratio
    -1.0,  # 17: nearest_opp_lat_signed (flips sign under L/R mirror)
)


# =============================================================================
# 3. CANONICAL SPATIAL PREDICATES
# =============================================================================


def _prepare_xy(x: Any, y: Any) -> Tuple[torch.Tensor, torch.Tensor]:
    """Coerce (x, y) inputs (tensors, numpy arrays, or scalars) to matching float32 tensors."""
    if isinstance(x, torch.Tensor):
        tx = x
    else:
        device = y.device if isinstance(y, torch.Tensor) else "cpu"
        tx = torch.as_tensor(x, dtype=torch.float32, device=device)

    if isinstance(y, torch.Tensor):
        ty = y.to(device=tx.device)
    else:
        ty = torch.as_tensor(y, dtype=torch.float32, device=tx.device)

    if ty.ndim != tx.ndim and ty.numel() == tx.numel():
        ty = ty.view_as(tx)
    return tx, ty


def _prepare_xyg(
    x: Any, y: Any, dist_g: Any
) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
    """Coerce (x, y, dist_g) inputs to matching float32 tensors."""
    tx, ty = _prepare_xy(x, y)
    if isinstance(dist_g, torch.Tensor):
        tg = dist_g.to(device=tx.device)
    else:
        tg = torch.as_tensor(dist_g, dtype=torch.float32, device=tx.device)

    if tg.ndim != tx.ndim and tg.numel() == tx.numel():
        tg = tg.view_as(tx)
    return tx, ty, tg


def in_c1_turn(x: Any, y: Any) -> torch.Tensor:
    """Corner 1 turn envelope (West Runway South -> Leg 2 East)."""
    tx, ty = _prepare_xy(x, y)
    return (tx <= -15.00) & (ty <= -6.15)


def in_c2_turn(x: Any, y: Any) -> torch.Tensor:
    """Corner 2 / Intersection turn envelope (Leg 2 East -> Northbound Straight)."""
    tx, ty = _prepare_xy(x, y)
    return (tx >= -6.35) & (tx <= -1.80) & (ty >= -7.50) & (ty <= -2.50)


# Alias for intersection box checks
in_intersection_box = in_c2_turn


def in_bend_turn(x: Any, y: Any) -> torch.Tensor:
    """Sweeping North-East Bend turn envelope (Northbound -> Top Straight West)."""
    tx, ty = _prepare_xy(x, y)
    return (tx >= -7.00) & (tx <= -2.00) & (ty >= 2.40) & (ty <= 7.20)


def in_c4_turn(x: Any, y: Any) -> torch.Tensor:
    """Corner 4 turn envelope (Top Straight West -> West Runway South)."""
    tx, ty = _prepare_xy(x, y)
    return (tx <= -14.80) & (ty >= 5.85)


def in_any_corner(x: Any, y: Any) -> torch.Tensor:
    """Union of all four circuit corner envelopes (C1, C2, Bend, C4)."""
    tx, ty = _prepare_xy(x, y)
    return (
        in_c1_turn(tx, ty)
        | in_c2_turn(tx, ty)
        | in_bend_turn(tx, ty)
        | in_c4_turn(tx, ty)
    )


def in_stop_bar(x: Any, y: Any, dist_g: Any) -> torch.Tensor:
    """Transverse painted white stop bar zone at Leg 2 (C2) and 4-way junctions (J55, J18)."""
    tx, ty, tg = _prepare_xyg(x, y, dist_g)
    c2_bar = (tg < 0.60) & (tx >= -6.50) & (tx <= -4.50) & (ty >= -7.50) & (ty <= -6.50)
    jct_bar = (tg < 0.80) & (in_junction_55_box(tx, ty) | in_junction_18_box(tx, ty))
    return c2_bar | jct_bar


def in_stop_bar_approach(x: Any, y: Any, dist_g: Any = None) -> torch.Tensor:
    """Canonical RHD stop-bar approach pre-gate across J55 (4 arms), J18 (4 arms), and C2 stop bar."""
    if dist_g is None:
        tx, ty = _prepare_xy(x, y)
        tg = torch.zeros_like(tx)
    else:
        tx, ty, tg = _prepare_xyg(x, y, dist_g)
    j55_n = (tx >= -16.50) & (tx <= -15.97) & (ty >= -6.30) & (ty <= -4.80)
    j55_e = (tx >= -15.40) & (tx <= -13.90) & (ty >= -6.88) & (ty <= -6.35)
    j55_w = (tx >= -18.05) & (tx <= -16.55) & (ty >= -7.40) & (ty <= -6.88)
    j55_s = (tx >= -15.97) & (tx <= -15.45) & (ty >= -8.95) & (ty <= -7.45)
    j18_s = (tx >= -15.97) & (tx <= -15.45) & (ty >= 4.80) & (ty <= 6.30)
    j18_e = (tx >= -15.40) & (tx <= -13.90) & (ty >= 6.88) & (ty <= 7.40)
    j18_w = (tx >= -18.05) & (tx <= -16.55) & (ty >= 6.35) & (ty <= 6.88)
    j18_n = (tx >= -16.50) & (tx <= -15.97) & (ty >= 7.45) & (ty <= 8.95)
    rhd_arms = (j55_n | j55_e | j55_w | j55_s | j18_s | j18_e | j18_w | j18_n) & (
        tg <= 1.25
    )
    return in_stop_bar(tx, ty, tg) | rhd_arms


def in_junction_55_box(x: Any, y: Any) -> torch.Tensor:
    """South-West 4-way intersection envelope (junction_55 at (-15.9710, -6.8750), Corner 1)."""
    tx, ty = _prepare_xy(x, y)
    return (tx >= -17.50) & (tx <= -14.45) & (ty >= -8.50) & (ty <= -5.50)


def in_junction_18_box(x: Any, y: Any) -> torch.Tensor:
    """North-West 4-way intersection envelope (junction_18 at (-15.9694, +6.8750), Corner 4)."""
    tx, ty = _prepare_xy(x, y)
    return (tx >= -17.50) & (tx <= -14.45) & (ty >= 5.50) & (ty <= 8.50)


def in_four_way_junction(x: Any, y: Any) -> torch.Tensor:
    """Union of the two physical 4-way intersections (junction_55 and junction_18)."""
    tx, ty = _prepare_xy(x, y)
    return in_junction_55_box(tx, ty) | in_junction_18_box(tx, ty)


def in_multi_branch_intersection(x: Any, y: Any) -> torch.Tensor:
    """Union of all multi-branch intersection envelopes (junction_55, junction_18, C2 including R=0.50m right-turn arc)."""
    tx, ty = _prepare_xy(x, y)
    c2_multi_box = (tx >= -6.50) & (tx <= -1.80) & (ty >= -7.80) & (ty <= -2.50)
    return (
        in_junction_55_box(tx, ty)
        | in_junction_18_box(tx, ty)
        | in_c2_turn(tx, ty)
        | in_intersection_expert_zone(tx, ty)
        | c2_multi_box
    )


def _prepare_token_mask(
    tx: torch.Tensor,
    turn_token: Any = None,
    multi_branch_active: Any = None,
) -> Tuple[torch.Tensor, torch.Tensor]:
    """Return (is_non_left_branch, is_straight_branch) boolean masks matching tx shape."""
    if turn_token is None:
        false_mask = torch.zeros_like(tx, dtype=torch.bool)
        return false_mask, false_mask
    if isinstance(turn_token, torch.Tensor):
        tt = turn_token.to(device=tx.device, dtype=torch.float32)
        if tt.ndim != tx.ndim and tt.numel() == tx.numel():
            tt = tt.view_as(tx)
        elif tt.numel() == 1 and tx.numel() > 1:
            tt = tt.view(1).expand_as(tx)
    else:
        tt = torch.full_like(tx, float(turn_token))

    if multi_branch_active is None:
        mb = torch.ones_like(tx, dtype=torch.bool)
    elif isinstance(multi_branch_active, torch.Tensor):
        mb = multi_branch_active.to(device=tx.device, dtype=torch.bool)
        if mb.ndim != tx.ndim and mb.numel() == tx.numel():
            mb = mb.view_as(tx)
        elif mb.numel() == 1 and tx.numel() > 1:
            mb = mb.view(1).expand_as(tx)
    else:
        mb = torch.full_like(tx, bool(multi_branch_active), dtype=torch.bool)

    is_non_left = mb & (tt > -0.5)
    is_straight = mb & (torch.abs(tt) <= 0.5)
    return is_non_left, is_straight


def in_branch_permeable_gate(
    x: Any,
    y: Any,
    dist_g: Any,
    turn_token: Any = None,
    multi_branch_active: Any = None,
) -> torch.Tensor:
    """White-line permeability mask across stop bars and active multi-branch intersection exits.

    Yellow median lines remain strictly non-permeable everywhere.
    In default single-loop mode (multi_branch_active=False or turn_token=-1.0), reduces
    identically to the C2 stop bar (`(tg < 0.60) & (tx >= -6.50) & (tx <= -4.50) & (ty >= -7.50) & (ty <= -6.50)`).
    """
    tx, ty, tg = _prepare_xyg(x, y, dist_g)
    base_stop_bar = (
        (tg < 0.60) & (tx >= -6.50) & (tx <= -4.50) & (ty >= -7.50) & (ty <= -6.50)
    )
    if turn_token is None and not multi_branch_active:
        return base_stop_bar
    is_non_left, _ = _prepare_token_mask(
        tx, turn_token=turn_token, multi_branch_active=multi_branch_active
    )
    branch_crossing = is_non_left & in_multi_branch_intersection(tx, ty)
    return base_stop_bar | branch_crossing


def in_wrong_lane_north(x: Any, y: Any) -> torch.Tensor:
    """Oncoming Southbound (West) lane along the North road (median at X = -2.56)."""
    tx, ty = _prepare_xy(x, y)
    return (ty >= -3.50) & (ty <= 2.20) & (tx >= -3.50) & (tx < -2.56)


def in_wrong_lane_apex(x: Any, y: Any) -> torch.Tensor:
    """Oncoming lane across the curving median apex exiting Corner 2 into North road."""
    tx, ty = _prepare_xy(x, y)
    return (
        (ty >= -5.20)
        & (ty < -3.50)
        & (tx >= -3.50)
        & (tx < (-2.56 + 0.35 * (ty + 3.50)))
    )


def in_wrong_lane_intersection(
    x: Any,
    y: Any,
    turn_token: Any = None,
    multi_branch_active: Any = None,
) -> torch.Tensor:
    """Union of oncoming wrong-lane zones across intersection exit and North road."""
    tx, ty = _prepare_xy(x, y)
    base_wrong = in_wrong_lane_north(tx, ty) | in_wrong_lane_apex(tx, ty)
    if turn_token is None and not multi_branch_active:
        return base_wrong
    is_non_left, _ = _prepare_token_mask(
        tx, turn_token=turn_token, multi_branch_active=multi_branch_active
    )
    # Exempt active Straight/Right corridors at Y <= -6.50 from the left-turn North apex check
    exempt_corridor = is_non_left & (ty <= -6.50)
    return base_wrong & (~exempt_corridor)


def in_off_cliff_east(
    x: Any,
    y: Any,
    turn_token: Any = None,
    multi_branch_active: Any = None,
) -> torch.Tensor:
    """East void cliff beyond the intersection outer boundary.

    When multi-branch mode commands Straight (turn_token = 0.0) along the South-East
    corridor (Y in [-7.50, -6.50]), the straight exit lane is exempted from the left-turn cliff box.
    """
    tx, ty = _prepare_xy(x, y)
    base_cliff = (tx > -2.08) & (ty >= -7.50) & (ty <= -3.60)
    if turn_token is None and not multi_branch_active:
        return base_cliff
    _, is_straight = _prepare_token_mask(
        tx, turn_token=turn_token, multi_branch_active=multi_branch_active
    )
    straight_east_corridor = is_straight & (ty >= -7.50) & (ty <= -6.50)
    return base_cliff & (~straight_east_corridor)


def in_intersection_expert_zone(x: Any, y: Any) -> torch.Tensor:
    """Intersection teacher guidance envelope (stop-bar approach + C2 intersection)."""
    tx, ty = _prepare_xy(x, y)
    return (tx >= -6.50) & (tx <= -1.80) & (ty >= -7.50) & (ty <= -2.50)


# =============================================================================
# 4. SHARED PER-STEP ROAD STATE CACHE
# =============================================================================


def invalidate_step_cache(env: Any, env_ids: torch.Tensor | None = None) -> None:
    """Invalidate per-step road state cache and mark env_ids for track_dir re-evaluation."""
    if not hasattr(env, "extras") or env.extras is None:
        return
    env.extras["_road_state_cache_valid"] = False
    num_envs = getattr(env, "num_envs", None)
    device = getattr(env, "device", "cpu")
    if num_envs is not None:
        mask = env.extras.get("_track_dir_reset_mask", None)
        if (
            mask is None
            or not isinstance(mask, torch.Tensor)
            or mask.shape[0] != num_envs
        ):
            mask = torch.zeros(num_envs, dtype=torch.bool, device=device)
        if env_ids is None:
            mask[:] = True
        else:
            mask[env_ids] = True
        env.extras["_track_dir_reset_mask"] = mask


def compute_step_road_state(
    env: Any, asset_name: str = "robot"
) -> Dict[str, torch.Tensor]:
    """Compute and cache per-step road geometry, boundary distances, turn tokens, and go_signal.

    Eliminates 3x redundant 396.5k-point `torch.cdist` calls per RL step across
    TerminationManager, RewardManager, and ObservationManager (policy + critic),
    and updates `RoadManager` (`turn_token` / branch routing) and `go_signal`
    deterministically BEFORE terminations and rewards run.
    """
    if not hasattr(env, "extras") or env.extras is None:
        env.extras = {}

    device = getattr(env, "device", "cpu")
    num_envs = getattr(env, "num_envs", 1)

    # Extract robot pose from scene if available
    local_pos = None
    yaw = None
    try:
        scene = getattr(env, "scene", None)
        if scene is not None:
            asset = scene[asset_name]
            env_origins = scene.env_origins
            local_pos = asset.data.root_pos_w - env_origins
            q = asset.data.root_quat_w
            yaw = torch.atan2(
                2.0 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]),
                1.0 - 2.0 * (q[:, 2] ** 2 + q[:, 3] ** 2),
            )
            # F1Tenth root +X points toward the rear wing; add pi to align with visual nose
            yaw = yaw + 3.14159265
            yaw = torch.atan2(torch.sin(yaw), torch.cos(yaw))
    except Exception:
        local_pos = None
        yaw = None

    # Fallback for minimal mock environments without scene/robot pose
    if local_pos is None or yaw is None:
        local_pos = env.extras.get(
            "local_pos", torch.zeros((num_envs, 3), device=device, dtype=torch.float32)
        )
        yaw = env.extras.get(
            "yaw", torch.zeros(num_envs, device=device, dtype=torch.float32)
        )
        fallback_state = {
            "local_pos": local_pos,
            "x": local_pos[:, 0],
            "y": local_pos[:, 1],
            "z": local_pos[:, 2]
            if local_pos.shape[1] >= 3
            else torch.zeros_like(local_pos[:, 0]),
            "yaw": yaw,
            "raw_head_err": env.extras.get(
                "raw_head_err",
                torch.zeros(num_envs, device=device, dtype=torch.float32),
            ),
            "lat_err": env.extras.get(
                "lat_err", torch.zeros(num_envs, device=device, dtype=torch.float32)
            ),
            "head_err": env.extras.get(
                "head_err", torch.zeros(num_envs, device=device, dtype=torch.float32)
            ),
            "kappa": env.extras.get(
                "kappa", torch.zeros(num_envs, device=device, dtype=torch.float32)
            ),
            "dist_y": env.extras.get(
                "dist_y",
                torch.full((num_envs,), 0.21, device=device, dtype=torch.float32),
            ),
            "dist_w": env.extras.get(
                "dist_w",
                torch.full((num_envs,), 0.21, device=device, dtype=torch.float32),
            ),
            "dist_g": env.extras.get(
                "dist_g",
                torch.full((num_envs,), 10.0, device=device, dtype=torch.float32),
            ),
            "lookahead_kappa": env.extras.get(
                "lookahead_kappa",
                torch.zeros(num_envs, device=device, dtype=torch.float32),
            ),
            "turn_token": env.extras.get(
                "turn_token", torch.zeros(num_envs, device=device, dtype=torch.float32)
            ),
            "branch_token": env.extras.get(
                "branch_token",
                env.extras.get(
                    "turn_token",
                    torch.zeros(num_envs, device=device, dtype=torch.float32),
                ),
            ),
            "go_signal": env.extras.get(
                "go_signal", torch.ones(num_envs, device=device, dtype=torch.float32)
            ),
            "goal_dist": env.extras.get(
                "goal_dist", torch.zeros(num_envs, device=device, dtype=torch.float32)
            ),
            "track_dir": env.extras.get(
                "track_dir", torch.ones(num_envs, device=device, dtype=torch.float32)
            ),
        }
        return fallback_state

    step_counter = getattr(env, "common_step_counter", None)
    cache_valid = bool(env.extras.get("_road_state_cache_valid", False))
    if cache_valid:
        cached_step = env.extras.get("_road_state_step", None)
        cached_pos = env.extras.get("_road_state_pos", None)
        cached_yaw = env.extras.get("_road_state_yaw", None)
        cached_dict = env.extras.get("_road_state_dict", None)
        if (
            cached_dict is not None
            and cached_step == step_counter
            and isinstance(cached_pos, torch.Tensor)
            and cached_pos.shape == local_pos.shape
            and torch.equal(cached_pos, local_pos)
            and isinstance(cached_yaw, torch.Tensor)
            and cached_yaw.shape == yaw.shape
            and torch.equal(cached_yaw, yaw)
        ):
            return cached_dict

    try:
        from mdp.curriculum_config import get_lookahead_distance
        from mdp.track_manager import get_track_manager
    except ImportError:
        from arcproLab.mdp.curriculum_config import get_lookahead_distance
        from arcproLab.mdp.track_manager import get_track_manager

    tm = get_track_manager(device=device)
    dist_y, dist_w, dist_g = tm.compute_marker_distances(local_pos)

    # 1. GoSignalManager update (runs deterministically BEFORE RoadManager, terminations & rewards,
    # and at most once per physics step counter so post-reset cache refreshes do not double-step dwell)
    try:
        try:
            from mdp.go_signal_manager import get_go_signal_manager
        except ImportError:
            from arcproLab.mdp.go_signal_manager import get_go_signal_manager

        mgr = get_go_signal_manager(num_envs=num_envs, device=device)
        is_mgr_enabled = mgr.is_enabled() if hasattr(mgr, "is_enabled") else True
        is_server_mode = (
            mgr.is_server_mode() if hasattr(mgr, "is_server_mode") else False
        )
        should_step_go = (
            step_counter is None
            or env.extras.get("_go_signal_updated_step", None) != step_counter
        )
        if should_step_go and is_mgr_enabled:
            camera = (
                env.scene.get("tiled_camera") if hasattr(env.scene, "get") else None
            )
            if camera is None:
                try:
                    camera = env.scene["tiled_camera"]
                except Exception:
                    camera = None
            images = None
            if (
                camera is not None
                and hasattr(camera, "data")
                and isinstance(getattr(camera.data, "output", None), dict)
                and "rgb" in camera.data.output
            ):
                images = camera.data.output["rgb"]
            active_mask = in_stop_bar_approach(local_pos[:, 0], local_pos[:, 1], dist_g)
            if is_server_mode:
                try:
                    try:
                        from mdp.road_manager import get_road_manager as _get_rm
                    except ImportError:
                        from arcproLab.mdp.road_manager import (
                            get_road_manager as _get_rm,
                        )

                    _rm = _get_rm(num_envs=num_envs, num_agents=1, device=device)
                    _edge_ids = (
                        _rm.get_current_edge_ids()
                        if hasattr(_rm, "get_current_edge_ids")
                        else None
                    )
                    _mission_tokens = (
                        _rm.mission_tokens[:, 0]
                        if hasattr(_rm, "mission_tokens")
                        and getattr(_rm, "is_multi_branch_active", lambda: False)()
                        else torch.full(
                            (num_envs,), -1.0, device=device, dtype=torch.float32
                        )
                    )
                    _just_exited = getattr(_rm, "just_exited", None)
                except Exception:
                    _edge_ids = None
                    _mission_tokens = None
                    _just_exited = None
                try:
                    _speed = env.scene[asset_name].data.root_lin_vel_b[:, 0].abs()
                except Exception:
                    _speed = torch.zeros(num_envs, device=device, dtype=torch.float32)
                server_context = {
                    "local_pos": local_pos,
                    "yaw": yaw,
                    "speed": _speed,
                    "edge_ids": _edge_ids,
                    "mission_tokens": _mission_tokens,
                    "stop_bar_mask": in_stop_bar(
                        local_pos[:, 0], local_pos[:, 1], dist_g
                    ),
                    "just_exited": _just_exited,
                }
                go_signal = mgr.update(
                    images, active_mask=active_mask, server_context=server_context
                ).clone()
            else:
                try:
                    go_signal = mgr.update(images, active_mask=active_mask).clone()
                except TypeError:
                    go_signal = mgr.update(images).clone()
            if step_counter is not None:
                env.extras["_go_signal_updated_step"] = step_counter
        else:
            if (
                not is_mgr_enabled
                and hasattr(mgr, "go_signal")
                and isinstance(mgr.go_signal, torch.Tensor)
            ):
                mgr.go_signal.fill_(1.0)
            go_signal = mgr.go_signal.clone()
    except Exception:
        go_signal = env.extras.get(
            "go_signal", torch.ones(num_envs, device=device, dtype=torch.float32)
        )
    env.extras["go_signal"] = go_signal

    # 2. RoadManager turn_token & multi-branch/3-loop graph routing update (runs BEFORE TrackManager geometry)
    active_branch_ids = None
    active_route_ids = None
    current_edge_ids = None
    multi_branch_active = False
    graph_mode_active = False
    exit_correct = torch.zeros(num_envs, device=device, dtype=torch.float32)
    just_exited = torch.zeros(num_envs, device=device, dtype=torch.bool)
    junction_completions = torch.zeros(num_envs, device=device, dtype=torch.long)
    try:
        try:
            from mdp.road_manager import get_road_manager
        except ImportError:
            from arcproLab.mdp.road_manager import get_road_manager

        rm = get_road_manager(num_envs=num_envs, num_agents=1, device=device)
        rm.update(env)
        turn_tokens, _ = rm.get_nav_commands()
        turn_token = turn_tokens.squeeze(1)
        if hasattr(rm, "is_graph_mode_active") and rm.is_graph_mode_active():
            graph_mode_active = True
            multi_branch_active = True
            active_route_ids = rm.get_active_route_ids()
            current_edge_ids = rm.get_current_edge_ids()
            active_branch_ids = rm.get_active_branch_ids()
        elif hasattr(rm, "is_multi_branch_active") and rm.is_multi_branch_active():
            multi_branch_active = True
            active_branch_ids = rm.get_active_branch_ids()
        if hasattr(rm, "exit_correct") and isinstance(rm.exit_correct, torch.Tensor):
            exit_correct = rm.exit_correct.clone()
        if hasattr(rm, "just_exited") and isinstance(rm.just_exited, torch.Tensor):
            just_exited = rm.just_exited.clone()
        if hasattr(rm, "junction_completions") and isinstance(
            rm.junction_completions, torch.Tensor
        ):
            junction_completions = rm.junction_completions.clone()
    except Exception:
        turn_token = torch.where(
            in_any_corner(local_pos[:, 0], local_pos[:, 1]),
            torch.full((num_envs,), -1.0, device=device, dtype=torch.float32),
            torch.zeros(num_envs, device=device, dtype=torch.float32),
        )

    # 3. TrackManager geometry (bound to active_route_ids or active_branch_ids)
    if graph_mode_active and active_route_ids is not None:
        lat_err, raw_head_err, kappa = tm.compute_errors(
            local_pos, yaw, route_ids=active_route_ids
        )
    elif multi_branch_active and active_branch_ids is not None:
        lat_err, raw_head_err, kappa = tm.compute_errors(
            local_pos, yaw, branch_ids=active_branch_ids
        )
    else:
        lat_err, raw_head_err, kappa = tm.compute_errors(local_pos, yaw)

    branch_switched_mask = (
        tm.branch_switched_mask.clone()
        if isinstance(getattr(tm, "branch_switched_mask", None), torch.Tensor)
        and tm.branch_switched_mask.shape[0] == num_envs
        else torch.zeros(num_envs, device=device, dtype=torch.bool)
    )

    if graph_mode_active:
        # Every directed edge in the 3-loop graph is already oriented in the forward travel direction
        env.extras["track_dir"] = torch.ones(
            num_envs, device=device, dtype=torch.float32
        )
        env.extras["_track_dir_reset_mask"] = None
    else:
        computed_dir = torch.where(torch.abs(raw_head_err) > 1.5708, -1.0, 1.0).to(
            device=device, dtype=torch.float32
        )

        if (
            "track_dir" not in env.extras
            or not isinstance(env.extras["track_dir"], torch.Tensor)
            or env.extras["track_dir"].shape != computed_dir.shape
        ):
            env.extras["track_dir"] = computed_dir
        else:
            reset_mask = env.extras.get("_track_dir_reset_mask", None)
            if (
                isinstance(reset_mask, torch.Tensor)
                and reset_mask.shape == computed_dir.shape
            ):
                reset_or_switch = reset_mask | branch_switched_mask
                env.extras["track_dir"] = torch.where(
                    reset_or_switch, computed_dir, env.extras["track_dir"]
                )
                env.extras["_track_dir_reset_mask"] = None
            elif branch_switched_mask.any():
                env.extras["track_dir"] = torch.where(
                    branch_switched_mask, computed_dir, env.extras["track_dir"]
                )

    is_reverse = env.extras["track_dir"] < 0
    head_err = torch.where(
        is_reverse,
        raw_head_err - 3.14159265 * torch.sign(raw_head_err),
        raw_head_err,
    )
    lat_err = torch.where(is_reverse, -lat_err, lat_err)

    if graph_mode_active and active_route_ids is not None:
        lookahead_kappa = tm.get_lookahead_curvature(
            lookahead_distance=get_lookahead_distance(),
            route_ids=active_route_ids,
        ).to(device=device, dtype=torch.float32)
    elif multi_branch_active and active_branch_ids is not None:
        lookahead_kappa = tm.get_lookahead_curvature(
            lookahead_distance=get_lookahead_distance(),
            track_dir=env.extras["track_dir"],
            branch_ids=active_branch_ids,
        ).to(device=device, dtype=torch.float32)
    else:
        lookahead_kappa = tm.get_lookahead_curvature(
            lookahead_distance=get_lookahead_distance(),
            track_dir=env.extras["track_dir"],
        ).to(device=device, dtype=torch.float32)

    goal_dist = torch.zeros(num_envs, device=device, dtype=torch.float32)

    resolved_branch_ids = (
        active_branch_ids
        if active_branch_ids is not None
        else torch.zeros(num_envs, device=device, dtype=torch.long)
    )
    resolved_route_ids = (
        active_route_ids
        if active_route_ids is not None
        else torch.zeros(num_envs, device=device, dtype=torch.long)
    )
    resolved_edge_ids = (
        current_edge_ids
        if current_edge_ids is not None
        else torch.zeros(num_envs, device=device, dtype=torch.long)
    )
    branch_token = (
        (resolved_branch_ids.to(dtype=torch.float32) - 1.0)
        if multi_branch_active
        else turn_token
    )

    # 3. Opt-in M007 TrafficManager step (runs once per physics step BEFORE terminations & rewards)
    traffic_stage = 0
    try:
        cfg_obj = getattr(env, "cfg", None)
        traffic_stage = int(getattr(cfg_obj, "traffic_stage", 0) or 0)
        if traffic_stage <= 0:
            import os as _os

            traffic_stage = max(
                0, int(_os.environ.get("ARCPRO_TRAFFIC_STAGE", "0").strip() or "0")
            )
    except Exception:
        traffic_stage = 0

    is_go_bool = go_signal > 0.5
    zeros_bool = torch.zeros(num_envs, device=device, dtype=torch.bool)
    zeros_flt = torch.zeros(num_envs, device=device, dtype=torch.float32)
    traffic_metrics: Dict[str, torch.Tensor] = {
        "opp_in_lane": zeros_bool,
        "d_gap_lead": torch.full((num_envs,), 3.0, device=device, dtype=torch.float32),
        "v_lead": torch.norm(asset.data.root_lin_vel_b[:, :2], dim=1).to(
            device=device, dtype=torch.float32
        )
        if hasattr(asset.data, "root_lin_vel_b")
        else zeros_flt,
        "v_rel_lead": zeros_flt,
        "ttc_lead": torch.full((num_envs,), 10.0, device=device, dtype=torch.float32),
        "rss_dist": torch.full((num_envs,), 0.25, device=device, dtype=torch.float32),
        "rss_violation_ratio": zeros_flt,
        "nearest_opp_lat_signed": zeros_flt,
        "is_blocked_by_lead": zeros_bool,
        "inter_car_collision": zeros_bool,
        "min_inter_car_dist": torch.full(
            (num_envs,), 100.0, device=device, dtype=torch.float32
        ),
    }

    if traffic_stage > 0:
        try:
            try:
                from mdp.traffic_manager import get_traffic_manager
            except ImportError:
                from arcproLab.mdp.traffic_manager import get_traffic_manager

            should_step_traffic = (
                step_counter is None
                or env.extras.get("_traffic_updated_step", None) != step_counter
            )
            tr_mgr = get_traffic_manager(
                num_envs=num_envs, stage=traffic_stage, device=device
            )
            if should_step_traffic:
                ego_spd = (
                    torch.norm(asset.data.root_lin_vel_b[:, :2], dim=1).to(
                        device=device, dtype=torch.float32
                    )
                    if hasattr(asset.data, "root_lin_vel_b")
                    else zeros_flt
                )
                ego_travel_yaw = torch.atan2(
                    torch.sin(yaw - 3.14159265), torch.cos(yaw - 3.14159265)
                )
                wp_idx_now = (
                    tm.last_indices
                    if tm.last_indices is not None
                    else torch.zeros(num_envs, device=device, dtype=torch.long)
                )
                step_dt = float(getattr(env, "step_dt", 0.02))
                already_advanced = bool(
                    env.extras.pop("_traffic_kinematics_pending_metrics", False)
                )
                if already_advanced:
                    traffic_metrics = tr_mgr.compute_metrics(
                        ego_pos_local=local_pos,
                        ego_yaw=ego_travel_yaw,
                        ego_speed=ego_spd,
                        ego_route_ids=resolved_route_ids,
                        ego_wp_idx=wp_idx_now,
                    )
                else:
                    traffic_metrics = tr_mgr.step(
                        dt=step_dt,
                        ego_pos_local=local_pos,
                        ego_yaw=ego_travel_yaw,
                        ego_speed=ego_spd,
                        ego_route_ids=resolved_route_ids,
                        ego_wp_idx=wp_idx_now,
                    )
                    # Write updated kinematic opponent poses to USD scene if slots exist
                    env_origins_3d = getattr(env.scene, "env_origins", None)
                    if env_origins_3d is not None:
                        env_ids_all = torch.arange(
                            num_envs, device=device, dtype=torch.long
                        )
                        for k in range(tr_mgr.max_opponents):
                            slot_name = f"traffic_{k}"
                            try:
                                opp_asset = env.scene[slot_name]
                            except Exception:
                                opp_asset = None
                            if opp_asset is not None and hasattr(
                                opp_asset, "write_root_pose_to_sim"
                            ):
                                pos_w = env_origins_3d + tr_mgr.pos_local[:, k, :]
                                pose_7d = torch.cat(
                                    [pos_w, tr_mgr.quat_wxyz[:, k, :]], dim=-1
                                )
                                opp_asset.write_root_pose_to_sim(
                                    pose_7d, env_ids=env_ids_all
                                )
                if step_counter is not None:
                    env.extras["_traffic_updated_step"] = step_counter

                # Issue 126 Fix: Wire live IntersectionAdapter.step_multi_agent() into _opp_go_signals
                # so physical Stage 3 cross-traffic obeys J55/J18 stop bars instead of running red lights.
                if traffic_stage >= 3:
                    opp_go_mat = torch.ones(
                        (num_envs, tr_mgr.max_opponents),
                        device=device,
                        dtype=torch.float32,
                    )
                    try:
                        try:
                            from mdp.go_signal_manager import get_go_signal_manager as _get_gsm
                        except ImportError:
                            from arcproLab.mdp.go_signal_manager import (
                                get_go_signal_manager as _get_gsm,
                            )

                        _gsm = _get_gsm(num_envs=num_envs, device=device)
                        if (
                            _gsm.is_enabled()
                            and _gsm.is_server_mode()
                            and getattr(_gsm, "adapter", None) is not None
                        ):
                            _adp = _gsm.adapter
                            for _ei in range(num_envs):
                                if not bool(tr_mgr.active[_ei].any().item()):
                                    continue
                                opp_sts, slot_meta = tr_mgr.build_opponent_intersection_states(_ei)
                                go_map = _adp.step_multi_agent(_ei, opp_sts)
                                for _k, _aid, _can_hold in slot_meta:
                                    if _can_hold and float(go_map.get(_aid, 1.0)) <= 0.5:
                                        opp_go_mat[_ei, _k] = 0.0
                    except Exception:
                        pass
                    env.extras["_opp_go_signals"] = opp_go_mat
            else:
                for k_m in list(traffic_metrics.keys()):
                    if k_m in env.extras:
                        traffic_metrics[k_m] = env.extras[k_m]
        except Exception:
            pass

    holding_legally = (~is_go_bool) | traffic_metrics["is_blocked_by_lead"]

    # Publish all canonical keys to env.extras
    env.extras["local_pos"] = local_pos
    env.extras["yaw"] = yaw
    env.extras["raw_head_err"] = raw_head_err
    env.extras["lat_err"] = lat_err
    env.extras["head_err"] = head_err
    env.extras["kappa"] = kappa
    env.extras["dist_y"] = dist_y
    env.extras["dist_w"] = dist_w
    env.extras["dist_g"] = dist_g
    env.extras["lookahead_kappa"] = lookahead_kappa
    env.extras["turn_token"] = turn_token
    env.extras["branch_token"] = branch_token
    env.extras["go_signal"] = go_signal
    env.extras["goal_dist"] = goal_dist
    env.extras["multi_branch_active"] = multi_branch_active
    env.extras["graph_mode_active"] = graph_mode_active
    env.extras["active_branch_ids"] = resolved_branch_ids
    env.extras["active_route_ids"] = resolved_route_ids
    env.extras["current_edge_ids"] = resolved_edge_ids
    env.extras["branch_switched_mask"] = branch_switched_mask
    env.extras["exit_correct"] = exit_correct
    env.extras["just_exited"] = just_exited
    env.extras["junction_completions"] = junction_completions
    env.extras["traffic_stage"] = traffic_stage
    env.extras["holding_legally"] = holding_legally
    for k_m, v_m in traffic_metrics.items():
        env.extras[k_m] = v_m

    state_dict: Dict[str, torch.Tensor] = {
        "local_pos": local_pos,
        "x": local_pos[:, 0],
        "y": local_pos[:, 1],
        "z": local_pos[:, 2]
        if local_pos.shape[1] >= 3
        else torch.zeros_like(local_pos[:, 0]),
        "yaw": yaw,
        "raw_head_err": raw_head_err,
        "lat_err": lat_err,
        "head_err": head_err,
        "kappa": kappa,
        "dist_y": dist_y,
        "holding_legally": holding_legally,
        **traffic_metrics,
        "dist_w": dist_w,
        "dist_g": dist_g,
        "lookahead_kappa": lookahead_kappa,
        "turn_token": turn_token,
        "branch_token": branch_token,
        "go_signal": go_signal,
        "goal_dist": goal_dist,
        "track_dir": env.extras["track_dir"],
        "active_branch_ids": resolved_branch_ids,
        "active_route_ids": resolved_route_ids,
        "current_edge_ids": resolved_edge_ids,
        "branch_switched_mask": branch_switched_mask,
        "exit_correct": exit_correct,
        "just_exited": just_exited,
        "junction_completions": junction_completions,
    }

    env.extras["_road_state_pos"] = local_pos.clone()
    env.extras["_road_state_yaw"] = yaw.clone()
    env.extras["_road_state_step"] = step_counter
    env.extras["_road_state_cache_valid"] = True
    env.extras["_road_state_dict"] = state_dict

    return state_dict


__all__ = [
    "SECTOR_DEFS",
    "DEFAULT_SECTOR_WEIGHTS",
    "DEFAULT_LOOKAHEAD_DISTANCE",
    "SECTOR_DESCRIPTIONS",
    "BOUNDARY_WARN_MARGIN",
    "BOUNDARY_WARN_MARGIN_YELLOW",
    "BOUNDARY_WARN_MARGIN_WHITE",
    "BOUNDARY_CONTACT_WHITE_CORNER",
    "BOUNDARY_CONTACT_WHITE_STRAIGHT",
    "BOUNDARY_CONTACT_YELLOW_CORNER",
    "BOUNDARY_CONTACT_YELLOW_STRAIGHT",
    "BOUNDARY_CORNER_KAPPA_THRESH",
    "MAX_LAT_ERR_INTERSECTION",
    "MAX_LAT_ERR_DEFAULT",
    "OFF_ROAD_SHOULDER_LAT_ERR",
    "OFF_ROAD_SHOULDER_DIST_Y",
    "FLARED_LANE_WIDTH_THRESH",
    "TELEMETRY_DIM",
    "TELEMETRY_NAMES",
    "TELEMETRY_MIRROR_SIGNS",
    "ACTION_MIRROR_SIGNS",
    "ACTOR_MASKED_TELEMETRY_INDICES",
    "in_c1_turn",
    "in_c2_turn",
    "in_intersection_box",
    "in_bend_turn",
    "in_c4_turn",
    "in_any_corner",
    "in_stop_bar",
    "in_stop_bar_approach",
    "in_junction_55_box",
    "in_junction_18_box",
    "in_four_way_junction",
    "in_multi_branch_intersection",
    "in_branch_permeable_gate",
    "in_wrong_lane_north",
    "in_wrong_lane_apex",
    "in_wrong_lane_intersection",
    "in_off_cliff_east",
    "in_intersection_expert_zone",
    "compute_step_road_state",
    "invalidate_step_cache",
]
