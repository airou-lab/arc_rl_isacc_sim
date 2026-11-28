#!/usr/bin/env python3
"""Pure-CPU Verification Suite for Option B Full 3-Loop Continuous Directed Road Graph
(Milestone M006 Phase 01b: `tests/test_three_loop_graph.py`).

Verifies:
  1. 3-loop graph geometry across all 24 directed C1 routes (0 yellow/white violations,
     bounded curvature, signed kappa polarity, strongly connected J55/J18 topology).
  2. All 12 3D curriculum spawns (boundary clearance, S08 flat runway, S11 3D hill, yaw parity).
  3. Multi-junction closed-graph handoff lifecycle across J55 & J18 (O(1) handoff, turn_token
     window gating, junction_completions, intersection_exit_bonus, non-wrapping OUTER progress
     past WP 5000, and universal RHD terminations without East-CCW false kills).
  4. Stage 1 `ARCPRO_ALLOWED_TOKENS="-1.0,0.0"` sampling, `ARCPRO_FORCE_EDGE` spawn override,
     and strict zero-regression M005 default behavior (`intersection_exit_bonus == 0.0`).
  5. Warm-start `log_std_parameter` unfreeze (`-11.26 -> -0.5`) and `AutonomousSentinel`
     multi-branch restart flags + Sentinel 2/3 gating.
"""

from __future__ import annotations

import logging
import math
import os
import sys

import gymnasium as gym
import numpy as np
import pytest
import torch
from scipy.spatial import cKDTree

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARCPRO_LAB_DIR = os.path.join(ROOT_DIR, "arcproLab")
SCRIPTS_DIR = os.path.join(ARCPRO_LAB_DIR, "scripts")
for _p in (ROOT_DIR, ARCPRO_LAB_DIR, SCRIPTS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import autonomous_sentinel as auto_sent  # noqa: E402
import mdp.events as mdp_evt  # noqa: E402
import mdp.rewards as mdp_rew  # noqa: E402
import mdp.road_manager as rm_mod  # noqa: E402
import mdp.terminations as mdp_term  # noqa: E402
import mdp.track_manager as tm_mod  # noqa: E402
import sentinel_utils as su  # noqa: E402
from agents.skrl_models import ARCProActor  # noqa: E402
from mdp.road_manager import get_road_manager  # noqa: E402
from mdp.track_graph import (  # noqa: E402
    EDGE_DEST_JUNCTION,
    EDGE_NAMES,
    EDGE_TRANSITIONS,
    GRAPH_DS,
    NUM_EDGES,
    NUM_ROUTES,
    load_three_loop_graph,
)
from mdp.track_manager import get_track_manager  # noqa: E402
from mdp.track_topology import (  # noqa: E402
    in_four_way_junction,
    invalidate_step_cache,
)

pytestmark = pytest.mark.cpu


@pytest.fixture(autouse=True)
def _isolate_singletons_and_env(monkeypatch):
    """Reset global RoadManager/TrackManager singletons and M006 env vars around every test."""
    for key in (
        "ARCPRO_RANDOMIZE_TURN_TOKENS",
        "ARCPRO_MULTI_BRANCH",
        "ARCPRO_THREE_LOOP_GRAPH",
        "ARCPRO_ALLOWED_TOKENS",
        "ARCPRO_FORCE_TURN_TOKEN",
        "ARCPRO_FORCE_EDGE",
        "ARCPRO_FORCE_SECTOR",
    ):
        monkeypatch.delenv(key, raising=False)
    rm_mod._ROAD_MANAGER = None
    tm_mod._TRACK_MANAGER = None
    yield
    rm_mod._ROAD_MANAGER = None
    tm_mod._TRACK_MANAGER = None


class _DummyRobotData:
    def __init__(self, num_envs: int, device: str = "cpu"):
        self.root_pos_w = torch.zeros((num_envs, 3), dtype=torch.float32, device=device)
        self.root_quat_w = torch.tensor(
            [[1.0, 0.0, 0.0, 0.0]] * num_envs, dtype=torch.float32, device=device
        )
        self.root_lin_vel_b = torch.zeros(
            (num_envs, 3), dtype=torch.float32, device=device
        )
        self.root_lin_vel_b[:, 0] = 0.45
        self.root_ang_vel_b = torch.zeros(
            (num_envs, 3), dtype=torch.float32, device=device
        )
        self.joint_pos = torch.zeros((num_envs, 6), dtype=torch.float32, device=device)
        self.joint_vel = torch.zeros((num_envs, 6), dtype=torch.float32, device=device)
        self.default_joint_pos = torch.zeros(
            (num_envs, 6), dtype=torch.float32, device=device
        )


class _DummyRobot:
    def __init__(self, num_envs: int, device: str = "cpu"):
        self.data = _DummyRobotData(num_envs, device)

    def write_root_pose_to_sim(
        self, pose: torch.Tensor, env_ids: torch.Tensor | None = None
    ) -> None:
        if env_ids is None:
            self.data.root_pos_w = pose[:, :3].clone()
            self.data.root_quat_w = pose[:, 3:7].clone()
        else:
            self.data.root_pos_w[env_ids] = pose[:, :3].clone()
            self.data.root_quat_w[env_ids] = pose[:, 3:7].clone()

    def write_root_velocity_to_sim(
        self, vel: torch.Tensor, env_ids: torch.Tensor | None = None
    ) -> None:
        if env_ids is None:
            self.data.root_lin_vel_b = vel[:, :3].clone()
        else:
            self.data.root_lin_vel_b[env_ids] = vel[:, :3].clone()

    def write_joint_state_to_sim(
        self,
        pos: torch.Tensor,
        vel: torch.Tensor,
        env_ids: torch.Tensor | None = None,
    ) -> None:
        if env_ids is None:
            self.data.joint_pos = pos.clone()
            self.data.joint_vel = vel.clone()
        else:
            self.data.joint_pos[env_ids] = pos.clone()
            self.data.joint_vel[env_ids] = vel.clone()


class _DummyActionManager:
    def __init__(self, num_envs: int, device: str = "cpu"):
        self.action = torch.zeros((num_envs, 2), dtype=torch.float32, device=device)


class _DummyTerminationManager:
    def __init__(self, num_envs: int, device: str = "cpu"):
        self.terminated = torch.zeros(num_envs, dtype=torch.bool, device=device)


class _DummyScene(dict):
    def __init__(self, num_envs: int, device: str = "cpu"):
        super().__init__(robot=_DummyRobot(num_envs, device), sensors={})
        self.num_envs = num_envs
        self.env_origins = torch.zeros(
            (num_envs, 3), dtype=torch.float32, device=device
        )


class _DummyEnv:
    def __init__(self, num_envs: int = 1, device: str = "cpu"):
        self.num_envs = num_envs
        self.device = device
        self.step_dt = 0.02
        self.common_step_counter = 1
        self.extras = {}
        self.scene = _DummyScene(num_envs, device)
        self.action_manager = _DummyActionManager(num_envs, device)
        self.termination_manager = _DummyTerminationManager(num_envs, device)
        self.reset_terminated = torch.zeros(num_envs, dtype=torch.bool, device=device)
        self.episode_length_buf = torch.full(
            (num_envs,), 50, dtype=torch.long, device=device
        )


def _set_robot_pose(
    env: _DummyEnv, x: float, y: float, wp_yaw: float, z: float = 0.12
) -> None:
    """Place env 0 robot at (x, y, z) facing travel direction (tangent_yaw = wp_yaw - pi)."""
    # In observations/track_topology: obs_yaw = phys_yaw + pi; aligned when obs_yaw == wp_yaw => phys_yaw = wp_yaw - pi
    phys_yaw = wp_yaw - math.pi
    env.scene["robot"].data.root_pos_w[0] = torch.tensor(
        [x, y, z], dtype=torch.float32, device=env.device
    )
    env.scene["robot"].data.root_quat_w[0] = torch.tensor(
        [math.cos(0.5 * phys_yaw), 0.0, 0.0, math.sin(0.5 * phys_yaw)],
        dtype=torch.float32,
        device=env.device,
    )


def test_graph_geometry_24_routes_zero_boundary_violations_and_smooth_curvature():
    """Verify all 24 directed 3-loop routes have 0 yellow/white violations, bounded kappa, and closed topology."""
    graph = load_three_loop_graph(device="cpu")

    assert math.isclose(graph.ds, GRAPH_DS, rel_tol=1e-4)
    assert graph.route_waypoints.shape[0] == NUM_ROUTES
    assert graph.route_waypoints.shape[2] == 3
    assert graph.route_curvatures.shape == graph.route_waypoints.shape[:2]
    assert graph.spawns.shape == (12, 6)
    assert not torch.isnan(graph.route_waypoints).any()
    assert not torch.isnan(graph.route_curvatures).any()

    # Strongly connected topology check: every edge has 3 outgoing & 3 incoming transitions
    in_counts = [0] * NUM_EDGES
    for e in range(NUM_EDGES):
        outs = EDGE_TRANSITIONS[e]
        assert len(set(outs)) == 3, (
            f"Edge {EDGE_NAMES[e]} must branch to 3 distinct edges"
        )
        for b, nxt in enumerate(outs):
            r = e * 3 + b
            assert int(graph.route_next_edge[r].item()) == nxt
            # Destination of e must differ from destination of nxt? Not always (e.g. SPINE <-> EAST),
            # but nxt must be a valid edge 0..7.
            assert 0 <= nxt < NUM_EDGES
            in_counts[nxt] += 1
    assert all(c == 3 for c in in_counts), (
        f"Expected uniform in-degree 3 across all 8 edges, got {in_counts}"
    )

    # Verify boundary clearance against exact USD boundary point cloud
    bounds_path = os.path.join(ARCPRO_LAB_DIR, "mdp", "track_boundaries_1x.npz")
    bounds = np.load(bounds_path)
    y_tree = cKDTree(bounds["yellow"][:, :2])
    w_tree = cKDTree(bounds["white"][:, :2])

    worst_conn_k = 0.0
    for r in range(NUM_ROUTES):
        n_valid = int(graph.route_lengths[r].item())
        e_end = int(graph.route_edge_end_idx[r].item())
        c_end = int(graph.route_connector_end_idx[r].item())
        h_idx = int(graph.route_handoff_idx[r].item())
        assert 100 < e_end < c_end < h_idx < n_valid

        wps = graph.route_waypoints[r, :n_valid].numpy()
        kappas = graph.route_curvatures[r, :n_valid].numpy()

        # Yellow median is NEVER permeable anywhere along any of the 24 routes
        dy, _ = y_tree.query(wps[:, :2])
        assert float(dy.min()) >= 0.170, (
            f"Route {r} ({EDGE_NAMES[r // 3]} b={r % 3}) yellow violation: min_dy={dy.min():.4f}m"
        )

        # White boundary outside 4-way junction boxes must never be violated
        dw, _ = w_tree.query(wps[:, :2])
        in_jct = in_four_way_junction(wps[:, 0], wps[:, 1]).numpy()
        non_jct_dw = dw[~in_jct]
        assert float(non_jct_dw.min()) >= 0.170, (
            f"Route {r} ({EDGE_NAMES[r // 3]} b={r % 3}) white violation outside junction: "
            f"min_dw={non_jct_dw.min():.4f}m"
        )

        # Connector curvature smoothness & polarity: Left > 0, Straight ~ 0, Right < 0
        conn_k = kappas[e_end:c_end]
        peak_abs_k = float(np.max(np.abs(conn_k)))
        worst_conn_k = max(worst_conn_k, peak_abs_k)
        assert peak_abs_k <= 1.70, (
            f"Route {r} connector too sharp: max|k|={peak_abs_k:.3f}"
        )
        branch = r % 3
        if branch == 0:  # Left
            assert float(np.max(conn_k)) > 0.50, (
                f"Route {r} Left missing positive kappa"
            )
        elif branch == 1:  # Straight
            assert peak_abs_k < 0.25, (
                f"Route {r} Straight has excess curvature {peak_abs_k:.3f}"
            )
        else:  # Right
            assert float(np.min(conn_k)) < -0.50, (
                f"Route {r} Right missing negative kappa"
            )

    assert worst_conn_k <= 1.70
    assert len(EDGE_DEST_JUNCTION) == NUM_EDGES


def test_graph_12_spawns_centered_3d_elevation_and_yaw_convention():
    """Verify all 12 3D spawns sit centered in RHD lanes with aligned yaw and hill elevation."""
    tm = get_track_manager(device="cpu")
    tm.ensure_synced()
    graph = tm.ensure_graph_loaded()

    bounds_path = os.path.join(ARCPRO_LAB_DIR, "mdp", "track_boundaries_1x.npz")
    bounds = np.load(bounds_path)
    y_tree = cKDTree(bounds["yellow"][:, :2])
    w_tree = cKDTree(bounds["white"][:, :2])

    spawns = graph.spawns.numpy()
    assert spawns.shape == (12, 6)
    assert math.isclose(float(graph.spawn_cdf[-1].item()), 1.0, abs_tol=1e-5)

    for idx in range(12):
        sx, sy, sz, syaw, sedge, sw = spawns[idx]
        e_id = int(round(sedge))
        assert 0 <= e_id < NUM_EDGES
        assert sw > 0.0
        dy = float(y_tree.query([sx, sy])[0])
        dw = float(w_tree.query([sx, sy])[0])
        assert dy >= 0.180, f"Spawn S{idx:02d} too close to yellow: dy={dy:.4f}m"
        assert dw >= 0.180, f"Spawn S{idx:02d} too close to white: dw={dw:.4f}m"

        # Verify TrackManager yaw convention: obs_yaw = spawn_yaw + pi aligns with wp_yaw
        pos_t = torch.tensor([[sx, sy]], dtype=torch.float32)
        obs_yaw_t = torch.tensor([syaw + math.pi], dtype=torch.float32)
        r_id_t = torch.tensor([e_id * 3], dtype=torch.long)
        tm.reset_indices(new_pos=pos_t, route_ids=r_id_t)
        lat_err, head_err, _ = tm.compute_errors(pos_t, obs_yaw_t, route_ids=r_id_t)
        assert abs(float(lat_err.item())) < 0.03, (
            f"Spawn S{idx:02d} lat_err={lat_err.item():.4f}"
        )
        assert abs(float(head_err.item())) < 0.08, (
            f"Spawn S{idx:02d} head_err={head_err.item():.4f}"
        )

    # S08 (EAST_CCW mid-loop) must be on the flat Leg 2 Eastbound runway (yaw ~ 0 rad, Z ~ 0m)
    assert abs(float(spawns[8, 3])) < 0.10, (
        f"S08 yaw should be ~0 rad (East), got {spawns[8, 3]:.3f}"
    )
    assert abs(float(spawns[8, 2])) < 0.10, (
        f"S08 should be flat Z~0, got {spawns[8, 2]:.3f}"
    )
    # S11 (OUTER_CW mid-loop) must be elevated on the 3D hill (1.0m < Z < 3.0m)
    assert 1.0 < float(spawns[11, 2]) < 3.0, (
        f"S11 expected 3D hill Z in (1, 3), got {spawns[11, 2]:.3f}"
    )


def test_multi_junction_closed_graph_handoff_and_rewards():
    """Simulate continuous 4-edge traversal across J55 & J18 verifying handoff, bonuses, and OUTER progress > 5000."""
    env = _DummyEnv(num_envs=1, device="cpu")
    rm = get_road_manager(num_envs=1, num_agents=1, device="cpu")
    rm.set_graph_mode(enabled=True, allowed_tokens=[-1.0, 0.0, 1.0])
    tm = get_track_manager(device="cpu")
    tm.ensure_synced()
    graph = tm.ensure_graph_loaded()

    # Deterministic 4-leg closed journey:
    #   Leg 1: SPINE_S (0) --Right(+1.0)--> WEST_CW (4)
    #   Leg 2: WEST_CW (4) --Straight(0.0)--> EAST_CW (3)
    #   Leg 3: EAST_CW (3) --Left(-1.0)--> OUTER_CCW (7)
    #   Leg 4: OUTER_CCW (7) --Straight(0.0)--> SPINE_S (0)
    plan = [
        (0, +1.0, 4),
        (4, 0.0, 3),
        (3, -1.0, 7),
        (7, 0.0, 0),
    ]

    for leg_idx, (edge_id, cmd_token, expected_next_edge) in enumerate(plan):
        rm.set_route_state(edge_ids=edge_id, mission_tokens=cmd_token)
        route_id = int(rm.get_active_route_ids()[0].item())
        e_end = int(graph.route_edge_end_idx[route_id].item())
        h_idx = int(graph.route_handoff_idx[route_id].item())

        # Start 1.03m upstream of junction inside straight double-yellow chute -> MUST be 0.0 (Issue 119 guard)
        start_wp = max(200, e_end - 100)
        wp0 = graph.route_waypoints[route_id, start_wp]
        _set_robot_pose(env, float(wp0[0]), float(wp0[1]), float(wp0[2]))
        tm.reset_indices(
            new_pos=env.scene["robot"].data.root_pos_w[:, :2],
            route_ids=rm.get_active_route_ids(),
        )
        invalidate_step_cache(env)
        term_pre = mdp_term.white_line_contact(env)
        assert not bool(term_pre[0].item()), (
            f"Leg {leg_idx} false termination on approach"
        )
        assert float(env.extras["turn_token"][0].item()) == 0.0, (
            f"Leg {leg_idx}: turn_token must stay 0.0 at 1.03m straight chute (outside 0.46m window)"
        )
        _ = mdp_rew.waypoint_progress_reward(env)

        # Enter tight 0.46m pre-turn window (e_end - 30 = 0.31m before edge_end) -> turn_token must match cmd_token
        wp_app = graph.route_waypoints[route_id, e_end - 30]
        _set_robot_pose(env, float(wp_app[0]), float(wp_app[1]), float(wp_app[2]))
        tm.last_indices = torch.tensor([e_end - 30], dtype=torch.long)
        invalidate_step_cache(env)
        term_app = mdp_term.white_line_contact(env)
        assert not bool(term_app[0].item()), (
            f"Leg {leg_idx} false termination in junction approach"
        )
        assert float(env.extras["turn_token"][0].item()) == cmd_token, (
            f"Leg {leg_idx}: expected turn_token={cmd_token} in tight pre-turn window, got {env.extras['turn_token'][0].item()}"
        )
        _ = mdp_rew.waypoint_progress_reward(env)

        # Advance to handoff index (0.50m past connector exit) -> triggers O(1) handoff on NEXT step
        wp_ho = graph.route_waypoints[route_id, h_idx + 2]
        _set_robot_pose(env, float(wp_ho[0]), float(wp_ho[1]), float(wp_ho[2]))
        tm.last_indices = torch.tensor([h_idx + 2], dtype=torch.long)
        invalidate_step_cache(env)
        term_ho = mdp_term.white_line_contact(env)
        assert not bool(term_ho[0].item()), (
            f"Leg {leg_idx} false termination at handoff"
        )

        # Handoff verification
        assert int(rm.get_current_edge_ids()[0].item()) == expected_next_edge
        assert int(rm.junction_completions[0].item()) == leg_idx + 1
        assert bool(env.extras["just_exited"][0].item()) is True
        assert float(env.extras["exit_correct"][0].item()) == 1.0

        # intersection_exit_bonus must deliver exact +25.0 when multiplied by weight=25.0 and step_dt=0.02
        exit_rew = mdp_rew.intersection_exit_bonus(env)
        assert math.isclose(
            float(exit_rew[0].item()) * 25.0 * env.step_dt, 25.0, abs_tol=1e-4
        )

        # waypoint_progress_reward must produce 0.0 (no wrap/jump spike!) on the route handoff step
        prog_ho = mdp_rew.waypoint_progress_reward(env)
        assert float(prog_ho[0].item()) == 0.0, (
            f"Leg {leg_idx}: expected 0.0 progress on handoff step, got {prog_ho[0].item()}"
        )
        # Verify O(1) handoff landed near start of new edge (~50 WPs = 0.50m)
        assert 20 <= int(tm.last_indices[0].item()) <= 90

    # Verify non-wrapping progress past WP 5000 on OUTER_CCW (route 7*3 + 1 = 22)
    rm.set_route_state(edge_ids=7, mission_tokens=0.0)
    r_outer = int(rm.get_active_route_ids()[0].item())
    assert int(graph.route_lengths[r_outer].item()) > 10000
    wp_a = graph.route_waypoints[r_outer, 6000]
    _set_robot_pose(env, float(wp_a[0]), float(wp_a[1]), float(wp_a[2]))
    tm.reset_indices(
        new_pos=env.scene["robot"].data.root_pos_w[:, :2],
        route_ids=rm.get_active_route_ids(),
    )
    invalidate_step_cache(env)
    mdp_term.white_line_contact(env)
    _ = mdp_rew.waypoint_progress_reward(env)

    wp_b = graph.route_waypoints[r_outer, 6010]
    _set_robot_pose(env, float(wp_b[0]), float(wp_b[1]), float(wp_b[2]))
    invalidate_step_cache(env)
    assert not bool(mdp_term.white_line_contact(env)[0].item())
    prog_outer = mdp_rew.waypoint_progress_reward(env)
    assert float(prog_outer[0].item()) > 0.0, (
        "OUTER route must earn positive progress past idx 5000"
    )
    fwd_wps = tm.get_forward_waypoints(
        env.scene["robot"].data.root_pos_w[:, :2],
        torch.tensor([float(wp_b[2])], dtype=torch.float32),
        route_ids=rm.get_active_route_ids(),
    )
    assert fwd_wps.shape == (1, 10) and not torch.isnan(fwd_wps).any()
    la_k = tm.get_lookahead_curvature(
        lookahead_distance=1.5, route_ids=rm.get_active_route_ids()
    )
    assert la_k.shape == (1,) and torch.isfinite(la_k).all()

    # Verify EAST_CW legally driving South through M005's old wrong_lane_north box (X in [-3.50, -2.56])
    rm.set_route_state(edge_ids=3, mission_tokens=0.0)
    r_east_cw = int(rm.get_active_route_ids()[0].item())
    ecw_wps = graph.route_waypoints[
        r_east_cw, : int(graph.route_edge_end_idx[r_east_cw].item())
    ]
    in_old_wrong_box = (
        (ecw_wps[:, 0] >= -3.50)
        & (ecw_wps[:, 0] < -2.56)
        & (ecw_wps[:, 1] >= -3.50)
        & (ecw_wps[:, 1] <= 2.20)
    )
    assert bool(in_old_wrong_box.any().item()), (
        "Expected EAST_CW to pass through old M005 wrong_lane_north box"
    )
    sample_idx = int(torch.nonzero(in_old_wrong_box, as_tuple=False)[0].item())
    wp_ecw = ecw_wps[sample_idx]
    _set_robot_pose(env, float(wp_ecw[0]), float(wp_ecw[1]), float(wp_ecw[2]))
    tm.reset_indices(
        new_pos=env.scene["robot"].data.root_pos_w[:, :2],
        route_ids=rm.get_active_route_ids(),
    )
    invalidate_step_cache(env)
    assert not bool(mdp_term.white_line_contact(env)[0].item()), (
        "EAST_CW legal southbound lane must NOT trigger M005 wrong_lane_north termination"
    )

    # Verify OUTER_CCW legally driving East of X > -2.08 does NOT trigger M005 off_cliff_east
    rm.set_route_state(edge_ids=7, mission_tokens=0.0)
    r_occw = int(rm.get_active_route_ids()[0].item())
    occw_wps = graph.route_waypoints[
        r_occw, : int(graph.route_edge_end_idx[r_occw].item())
    ]
    in_old_cliff = (
        (occw_wps[:, 0] > -2.08) & (occw_wps[:, 1] >= -7.50) & (occw_wps[:, 1] <= -3.60)
    )
    if bool(in_old_cliff.any().item()):
        idx_c = int(torch.nonzero(in_old_cliff, as_tuple=False)[0].item())
        wp_c = occw_wps[idx_c]
        _set_robot_pose(env, float(wp_c[0]), float(wp_c[1]), float(wp_c[2]))
        tm.reset_indices(
            new_pos=env.scene["robot"].data.root_pos_w[:, :2],
            route_ids=rm.get_active_route_ids(),
        )
        invalidate_step_cache(env)
        assert not bool(mdp_term.white_line_contact(env)[0].item()), (
            "OUTER_CCW east of X=-2.08 must NOT trigger M005 off_cliff_east termination"
        )

    # Verify actual yellow-line hit STILL terminates in graph mode
    _set_robot_pose(env, float(wp_ecw[0]) + 0.21, float(wp_ecw[1]), float(wp_ecw[2]))
    invalidate_step_cache(env)
    assert bool(mdp_term.white_line_contact(env)[0].item()), (
        "Crossing the yellow median in graph mode must still terminate"
    )


def test_graph_mode_stage1_allowed_tokens_force_edge_and_m005_zero_bonus(monkeypatch):
    """Verify Stage 1 allowed_tokens={-1,0}, ARCPRO_FORCE_EDGE 3D spawn, and M005 exit_bonus == 0."""
    # 1. Default M005 mode: intersection_exit_bonus must be strictly 0.0
    env_m005 = _DummyEnv(num_envs=4, device="cpu")
    env_m005.extras["graph_mode_active"] = False
    env_m005.extras["just_exited"] = torch.ones(4, dtype=torch.bool)
    env_m005.extras["exit_correct"] = torch.ones(4, dtype=torch.float32)
    assert torch.equal(mdp_rew.intersection_exit_bonus(env_m005), torch.zeros(4))

    # 2. Stage 1 env vars: ARCPRO_ALLOWED_TOKENS="-1.0,0.0" + ARCPRO_FORCE_EDGE="6"
    monkeypatch.setenv("ARCPRO_RANDOMIZE_TURN_TOKENS", "1")
    monkeypatch.setenv("ARCPRO_THREE_LOOP_GRAPH", "1")
    monkeypatch.setenv("ARCPRO_ALLOWED_TOKENS", "-1.0,0.0")
    monkeypatch.setenv("ARCPRO_FORCE_EDGE", "6")

    rm = get_road_manager(num_envs=48, num_agents=1, device="cpu")
    assert rm.is_graph_mode_active() is True
    assert rm.allowed_tokens.tolist() == [-1.0, 0.0]
    sampled_vals = set(rm.mission_tokens.view(-1).tolist())
    assert sampled_vals.issubset({-1.0, 0.0}), (
        f"Unexpected token outside Stage 1 pool: {sampled_vals}"
    )

    env_48 = _DummyEnv(num_envs=48, device="cpu")
    env_ids = torch.arange(48, dtype=torch.long)
    mdp_evt.reset_robot_curriculum_spawn(env_48, env_ids)

    tm = get_track_manager(device="cpu")
    graph = tm.ensure_graph_loaded()
    spawn_e6 = graph.spawns[6]
    pos_after = env_48.scene["robot"].data.root_pos_w
    assert torch.allclose(pos_after[:, 0], spawn_e6[0].expand(48), atol=0.05)
    assert torch.allclose(pos_after[:, 1], spawn_e6[1].expand(48), atol=0.05)
    assert torch.allclose(pos_after[:, 2], (spawn_e6[2] + 0.12).expand(48), atol=1e-4)
    assert bool((rm.get_current_edge_ids() == 6).all().item())
    assert torch.equal(tm.last_route_ids, 6 * 3 + rm.get_active_branch_ids())
    assert set(rm.mission_tokens.view(-1).tolist()).issubset({-1.0, 0.0})


def test_warm_start_log_std_unfreeze_and_sentinel_multi_branch_guards(
    monkeypatch, tmp_path
):
    """Verify warm-start log_std unfreeze math and AutonomousSentinel multi-branch flag/guard invariants."""
    # 1. Warm-start log_std unfreeze: -11.26 (pinned sigma=0.1353) -> -0.5 (active sigma~0.2938, grad > 0.5)
    obs_space = gym.spaces.Box(low=-float("inf"), high=float("inf"), shape=(25100,))
    act_space = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,))
    actor = ARCProActor(obs_space, act_space, device="cpu", equivariant=True)

    with torch.no_grad():
        actor.log_std_parameter.data.fill_(-11.26)
    pinned_sigma = float(torch.exp(actor.get_log_std())[0].item())
    assert math.isclose(pinned_sigma, math.exp(-2.0), rel_tol=1e-3)

    # Apply train_skrl.py --warm_start_policy default reset (-0.5)
    with torch.no_grad():
        actor.log_std_parameter.data.fill_(-0.5)
    actor.log_std_parameter.grad = None
    unfrozen_log_std = actor.get_log_std()
    unfrozen_sigma = float(torch.exp(unfrozen_log_std)[0].item())
    assert 0.28 < unfrozen_sigma < 0.31
    unfrozen_log_std.sum().backward()
    assert float(actor.log_std_parameter.grad[0].item()) > 0.5

    # 2. AutonomousSentinel command preservation & Sentinel 2/3 gating
    monkeypatch.setattr(su, "STATE_FILE", str(tmp_path / "sentinel_state.json"))
    logger = logging.getLogger("test_three_loop_sentinel")
    sent = auto_sent.AutonomousSentinel(logger=logger, dry_run=True)

    # Default M005 mode: no multi-branch flags
    assert sent._is_multi_branch_mode() is False
    assert sent._build_start_cmd() == ["bash", su.START_SCRIPT]
    assert sent._build_start_cmd("/tmp/ckpt.pt") == [
        "bash",
        su.START_SCRIPT,
        "--resume",
        "/tmp/ckpt.pt",
    ]

    # Multi-branch Stage 1 mode: preserves --multi_branch and --allowed_tokens
    monkeypatch.setenv("ARCPRO_THREE_LOOP_GRAPH", "1")
    monkeypatch.setenv("ARCPRO_ALLOWED_TOKENS", "-1.0,0.0")
    assert sent._is_multi_branch_mode() is True
    assert sent._build_start_cmd("/tmp/ckpt.pt") == [
        "bash",
        su.START_SCRIPT,
        "--multi_branch",
        "--allowed_tokens",
        "-1.0,0.0",
        "--resume",
        "/tmp/ckpt.pt",
    ]

    # Before first checkpoint lands in empty log_dir, preserves --warm_start from ARCPRO_WARM_START_CKPT
    ws_file = tmp_path / "agent_750000.pt"
    ws_file.write_bytes(b"placeholder")
    empty_log_dir = tmp_path / "m006_empty"
    empty_log_dir.mkdir()
    sent.log_dir = str(empty_log_dir)
    monkeypatch.setenv("ARCPRO_WARM_START_CKPT", str(ws_file))
    assert sent._build_start_cmd() == [
        "bash",
        su.START_SCRIPT,
        "--multi_branch",
        "--allowed_tokens",
        "-1.0,0.0",
        "--warm_start",
        str(ws_file),
    ]
    monkeypatch.delenv("ARCPRO_WARM_START_CKPT", raising=False)

    # Verify checkpoint_auditor.py imports cleanly without deleted CTA_DB_PATH
    import checkpoint_auditor as ckpt_aud  # noqa: F401

    assert hasattr(ckpt_aud, "main")

    # Mock healthy process + telemetry that WOULD trip Sentinel 2 & 3 in M005 mode
    fake_proc = su.ProcessStatus(
        tmux_active=True,
        python_active=True,
        log_exists=True,
        log_fresh=True,
        log_age_seconds=1.0,
        gpu=su.GPUStats(vram_used_mb=4000.0, vram_total_mb=12288.0, gpu_util_pct=85.0),
    )
    fake_batches = [
        su.MetricBatch(
            step=350000 + i * 100,
            rew=100.0,
            rew_max=150.0,
            ep_len=90,
            len_max=120,
            speed=0.60,
            wps_cum=500,
            wp_step=5.0,
            raw_timestamp=1000.0 + i,
        )
        for i in range(20)
    ]
    monkeypatch.setattr(su, "check_process_status", lambda log_file=None: fake_proc)
    monkeypatch.setattr(
        su, "parse_recent_metrics", lambda max_lines=300, log_file=None: fake_batches
    )

    sent.state["apex_cliff_eval_start_step"] = 290000
    sent.state["step_window_max_len"] = 120
    sent.state["wall_hugging_consecutive_count"] = 20
    ok, failures, diag = sent.run_health_check()
    assert ok is True, (
        f"Multi-branch mode should skip Sentinels 2 & 3, got failures={failures}"
    )
    assert diag["sentinels"]["sentinel_2_apex_cliff"]["skipped"] == "multi_branch_mode"
    assert (
        diag["sentinels"]["sentinel_3_wall_hugging"]["skipped"] == "multi_branch_mode"
    )

    # Sentinel 4 (NaN collapse) must STILL trigger in multi-branch mode!
    nan_batches = list(fake_batches)
    nan_batches[-1] = su.MetricBatch(
        step=360000,
        rew=float("nan"),
        rew_max=150.0,
        ep_len=90,
        len_max=120,
        speed=0.60,
        wps_cum=500,
        wp_step=5.0,
        raw_timestamp=1200.0,
    )
    monkeypatch.setattr(
        su, "parse_recent_metrics", lambda max_lines=300, log_file=None: nan_batches
    )
    ok_nan, failures_nan, _ = sent.run_health_check()
    assert ok_nan is False
    assert any("POLICY_COLLAPSE" in f for f in failures_nan)
