#!/usr/bin/env python3
"""Adversarial Pure-CPU Contract Suite for M007 Phases 02 & 03:
Multi-Vehicle Kinematic Traffic, 3D Elevation Graph, OBB SAT / Frenet Safety,
RSS/TTC/PBRS Rewards, Stagnation Freeze, RoadManager(N) MARL Bridge & 18D Critic.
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

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARCPRO_LAB_DIR = os.path.join(ROOT_DIR, "arcproLab")
SCRIPTS_DIR = os.path.join(ARCPRO_LAB_DIR, "scripts")
for _p in (ROOT_DIR, ARCPRO_LAB_DIR, SCRIPTS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from checkpoint_probe import evaluate_checkpoint  # noqa: E402

from arcproLab.agents.skrl_models import (  # noqa: E402
    CRITIC_TRAFFIC_DIM,
    DEPTH_BINS_DIM,
    TELEMETRY_DIM,
    ARCProActor,
    ARCProCritic,
)
from arcproLab.mdp.intersection_adapter import IntersectionAdapter  # noqa: E402
from arcproLab.mdp.observations import (  # noqa: E402
    get_critic_state_vector,
    get_telemetry_vector,
)
from arcproLab.mdp.rewards import (  # noqa: E402
    curvature_speed_reward,
    headway_pbrs_shaping,
    headway_rss_penalty,
    intersection_expert_reward,
    stationary_penalty,
    ttc_safety_penalty,
)
from arcproLab.mdp.road_manager import RoadManager  # noqa: E402
from arcproLab.mdp.terminations import (  # noqa: E402
    inter_car_collision,
    stagnation_termination,
)
from arcproLab.mdp.track_graph import (  # noqa: E402
    GRAPH_CACHE_VERSION,
    load_three_loop_graph,
    sample_route_pose_3d,
)
from arcproLab.mdp.traffic_manager import (  # noqa: E402
    TrafficManager,
    advance_traffic_for_step,
    apply_traffic_substep_poses,
    compute_frenet_lead_metrics,
    compute_obb_collision_2d,
    compute_rss_safe_distance,
    get_traffic_manager,
)

pytestmark = pytest.mark.cpu


def _make_mock_env(
    num_envs: int = 2,
    speed_mps: float = 0.5,
    raw_steer: float = 0.0,
    raw_drive: float = 0.0,
    traffic_stage: int = 0,
    ep_len: int = 50,
    extras: dict | None = None,
):
    lin_vel = torch.zeros((num_envs, 3), dtype=torch.float32)
    lin_vel[:, 0] = -float(speed_mps)  # F1Tenth +X is rear; forward speed is -v_x
    ang_vel = torch.zeros((num_envs, 3), dtype=torch.float32)
    root_pos_w = torch.zeros((num_envs, 3), dtype=torch.float32)
    root_quat_w = torch.zeros((num_envs, 4), dtype=torch.float32)
    root_quat_w[:, 0] = 1.0
    robot_data = SimpleNamespace(
        root_lin_vel_b=lin_vel,
        root_ang_vel_b=ang_vel,
        root_pos_w=root_pos_w,
        root_quat_w=root_quat_w,
    )
    robot = SimpleNamespace(data=robot_data)

    class _Scene(dict):
        env_origins = torch.zeros((num_envs, 3), dtype=torch.float32)

    scene = _Scene(robot=robot)
    action = torch.zeros((num_envs, 2), dtype=torch.float32)
    action[:, 0] = float(raw_steer)
    action[:, 1] = float(raw_drive)
    action_manager = SimpleNamespace(action=action)
    cfg = SimpleNamespace(traffic_stage=traffic_stage, decimation=10)
    return SimpleNamespace(
        num_envs=num_envs,
        device="cpu",
        step_dt=0.02,
        cfg=cfg,
        scene=scene,
        action_manager=action_manager,
        episode_length_buf=torch.full((num_envs,), int(ep_len), dtype=torch.long),
        common_step_counter=10,
        extras=dict(extras or {}),
    )


def test_traffic_manager_pure_cpu_and_opponent_usd_contract():
    """Verify traffic_manager.py has zero sim imports and F1Tenth_Opponent.usda is a single kinematic rigid body."""
    tm_path = os.path.join(ARCPRO_LAB_DIR, "mdp", "traffic_manager.py")
    with open(tm_path, "r") as f:
        tree = ast.parse(f.read(), filename=tm_path)
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                assert not alias.name.startswith(("isaaclab", "omni", "pxr"))
        elif isinstance(node, ast.ImportFrom) and node.module:
            assert not node.module.startswith(("isaaclab", "omni", "pxr"))

    usd_path = os.path.join(ARCPRO_LAB_DIR, "assets", "robot", "F1Tenth_Opponent.usda")
    assert os.path.isfile(usd_path), f"Missing USD proxy: {usd_path}"
    with open(usd_path, "r") as f:
        usd_text = f.read()
    assert "PhysicsRigidBodyAPI" in usd_text
    assert "PhysicsCollisionAPI" in usd_text
    assert "kinematicEnabled = 1" in usd_text
    assert "PhysicsArticulationRootAPI" not in usd_text


def test_track_graph_v2_3d_elevation_pitch_and_pose_sampling():
    """Verify track_graph.py v2 caches 3D Z & wheelbase pitch (OUTER ~2.5m / ±26.7deg) and unit quaternions."""
    assert GRAPH_CACHE_VERSION >= 2
    graph = load_three_loop_graph(device="cpu")
    assert graph.route_z.shape == graph.route_curvatures.shape
    assert graph.route_pitch.shape == graph.route_curvatures.shape

    # OUTER routes (edges 6, 7 -> routes 18..23) climb the 2.5m hill with ~26.7deg ramps
    outer_z_max = float(graph.route_z[18:24].max().item())
    outer_pitch_deg = float(graph.route_pitch[18:24].abs().max().item()) * (
        180.0 / math.pi
    )
    east_z_max = float(graph.route_z[6:12].max().item())
    assert outer_z_max > 2.2, f"Expected OUTER Z > 2.2m, got {outer_z_max:.3f}"
    assert outer_pitch_deg > 18.0, (
        f"Expected OUTER ramp pitch > 18 deg, got {outer_pitch_deg:.2f}"
    )
    assert east_z_max > 0.5, f"Expected EAST Z > 0.5m, got {east_z_max:.3f}"

    # Sample poses across flat SPINE and hilly OUTER and check unit quaternions + normal lift
    rids = torch.tensor([0, 18, 19, 21], dtype=torch.long)
    s_m = torch.tensor([2.0, 5.0, 10.0, 15.0], dtype=torch.float32)
    pos, quat, yaw = sample_route_pose_3d(graph, rids, s_m, h_origin=0.077)
    assert pos.shape == (4, 3)
    assert quat.shape == (4, 4)
    assert yaw.shape == (4,)
    assert torch.isfinite(pos).all() and torch.isfinite(quat).all()
    q_norms = torch.norm(quat, dim=-1)
    assert torch.allclose(q_norms, torch.ones_like(q_norms), atol=1e-5)
    # On flat SPINE (rid=0), z should equal road_z + 0.077m
    wp_i = min(int(round(2.0 / graph.ds)), int(graph.route_lengths[0].item()) - 1)
    assert (
        abs(float(pos[0, 2].item()) - (float(graph.route_z[0, wp_i].item()) + 0.077))
        < 0.02
    )


def test_obb_collision_2d_allows_adjacent_lane_and_catches_overlap():
    """Verify exact 2D OBB SAT rejects adjacent-lane pass at 0.41m while catching bumper & T-bone contact."""
    ego_xy = torch.tensor([[0.0, 0.0], [0.0, 0.0], [0.0, 0.0]], dtype=torch.float32)
    ego_yaw = torch.zeros(3, dtype=torch.float32)  # +X nose-forward
    opp_xy = torch.tensor(
        [
            [[0.0, 0.41]],  # Env 0: legal adjacent oncoming lane at 0.41m lateral sep
            [[0.45, 0.0]],  # Env 1: nose-to-tail overlap (2 * 0.240 = 0.48 > 0.45)
            [[0.30, 0.20]],  # Env 2: perpendicular T-bone overlap
        ],
        dtype=torch.float32,
    )
    opp_yaw = torch.tensor([[math.pi], [0.0], [math.pi / 2.0]], dtype=torch.float32)
    opp_active = torch.ones((3, 1), dtype=torch.bool)

    collided, min_dist = compute_obb_collision_2d(
        ego_xy, ego_yaw, opp_xy, opp_yaw, opp_active
    )
    assert collided.tolist() == [False, True, True]
    assert abs(float(min_dist[0].item()) - 0.41) < 1e-4


def test_frenet_lead_metrics_rejects_adjacent_oncoming_and_catches_lead_and_cross():
    """Verify Frenet forward-corridor gating rejects adjacent-lane oncoming cars and detects same-lane & junction cross cars."""
    graph = load_three_loop_graph(device="cpu")
    rid = 0  # SPINE_S
    ego_wp = 100
    s_ego = ego_wp * graph.ds
    p_ego, _, yaw_ego = sample_route_pose_3d(
        graph, torch.tensor([rid]), torch.tensor([s_ego])
    )
    # Place 3 test envs:
    # Env 0: oncoming car 1.5m ahead in adjacent lane (+0.41m left, yaw = yaw_ego + pi) -> MUST BE IGNORED
    # Env 1: slow same-lane lead car 1.2m ahead (d_gap = 1.2 - 0.45 = 0.75m, v_lead = 0.10 m/s) -> DETECTED
    # Env 2: perpendicular cross car 1.0m ahead inside 4-way junction (yaw = yaw_ego + pi/2) -> DETECTED
    p_ahead_0, _, yaw_0 = sample_route_pose_3d(
        graph, torch.tensor([rid]), torch.tensor([s_ego + 1.50])
    )
    left_vec = torch.tensor(
        [-math.sin(float(yaw_0.item())), math.cos(float(yaw_0.item()))]
    )
    adj_xy = p_ahead_0[0, :2] + 0.41 * left_vec

    p_ahead_1, _, yaw_1 = sample_route_pose_3d(
        graph, torch.tensor([rid]), torch.tensor([s_ego + 1.20])
    )
    p_ahead_2, _, yaw_2 = sample_route_pose_3d(
        graph, torch.tensor([rid]), torch.tensor([s_ego + 1.00])
    )

    ego_xy = p_ego[:, :2].repeat(3, 1)
    ego_rids = torch.full((3,), rid, dtype=torch.long)
    ego_wps = torch.full((3,), ego_wp, dtype=torch.long)
    ego_spd = torch.tensor([0.60, 0.60, 0.50], dtype=torch.float32)

    opp_xy = torch.stack([adj_xy, p_ahead_1[0, :2], p_ahead_2[0, :2]], dim=0).unsqueeze(
        1
    )
    opp_yaw = torch.tensor(
        [
            [float(yaw_0.item()) + math.pi],
            [float(yaw_1.item())],
            [float(yaw_2.item()) + math.pi / 2.0],
        ],
        dtype=torch.float32,
    )
    opp_spd = torch.tensor([[0.45], [0.10], [0.40]], dtype=torch.float32)
    opp_act = torch.ones((3, 1), dtype=torch.bool)
    in_j = torch.tensor([False, False, True], dtype=torch.bool)

    m = compute_frenet_lead_metrics(
        graph,
        ego_xy,
        ego_rids,
        ego_wps,
        ego_spd,
        opp_xy,
        opp_yaw,
        opp_spd,
        opp_act,
        in_j,
    )
    assert m["opp_in_lane"].tolist() == [False, True, True]
    assert abs(float(m["d_gap_lead"][1].item()) - 0.75) < 0.08
    assert bool(m["is_blocked_by_lead"][1].item()) is True
    assert float(m["ttc_lead"][1].item()) < 2.0
    # Nearest opponent lateral offset slot should report +0.41m left for Env 0
    assert abs(float(m["nearest_opp_lat_signed"][0].item()) - 0.41) < 0.06


def test_traffic_manager_stages_substep_interpolation_intersection_and_watchdog():
    """Verify TrafficManager Stages 0..3 separation, IDM braking, 500Hz substep poses, IntersectionAdapter & stall watchdog."""
    torch.manual_seed(7)
    graph = load_three_loop_graph(device="cpu")
    E = 6

    # Stage 0: strictly inactive
    tm0 = TrafficManager(
        num_envs=E, max_opponents=3, stage=0, device="cpu", graph=graph
    )
    ego_edges = torch.tensor([0, 1, 2, 3, 4, 5], dtype=torch.long)
    ego_s = torch.full((E,), 1.0, dtype=torch.float32)
    ego_pos, _, ego_yaw = sample_route_pose_3d(graph, ego_edges * 3 + 1, ego_s)
    tm0.reset(None, ego_edges, ego_s, ego_pos, stage=0)
    assert not bool(tm0.active.any().item())

    # Stage 3: conflict-free spawning with guaranteed separation >= 0.80m Euclidean and >= 1.8m ahead on same edge
    tm3 = TrafficManager(
        num_envs=E, max_opponents=3, stage=3, device="cpu", graph=graph
    )
    tm3.reset(None, ego_edges, ego_s, ego_pos, stage=3)
    assert bool(tm3.active.any().item())
    for e in range(E):
        pts = [ego_pos[e, :2]]
        for k in range(3):
            if bool(tm3.active[e, k].item()):
                p_k = tm3.pos_local[e, k, :2]
                for p_prev in pts:
                    assert float(torch.norm(p_k - p_prev).item()) >= 0.79
                pts.append(p_k)
                if int(tm3.edge_ids[e, k].item()) == int(ego_edges[e].item()):
                    assert float(tm3.s_m[e, k].item()) - float(ego_s[e].item()) >= 1.79

    # Substep interpolation alpha in (0, 1] stays bounded between prev_pos_local and pos_local
    tm3.advance_kinematics(dt=0.02)
    p_mid, q_mid = tm3.get_substep_poses(0.5)
    p_end, q_end = tm3.get_substep_poses(1.0)
    assert torch.allclose(p_mid, 0.5 * (tm3.prev_pos_local + tm3.pos_local), atol=1e-5)
    assert torch.allclose(p_end, tm3.pos_local, atol=1e-5)
    assert torch.allclose(
        torch.norm(q_mid, dim=-1), torch.ones((E, 3), dtype=torch.float32), atol=1e-5
    )

    # Red opp_go_signals forces braking
    spd_before = tm3.speed.clone()
    tm3.advance_kinematics(dt=0.05, opp_go_signals=torch.zeros((E, 3)))
    active_moving = tm3.active & (spd_before > 0.05)
    if bool(active_moving.any().item()):
        assert bool((tm3.speed[active_moving] < spd_before[active_moving]).all().item())

    # Round-trip into IntersectionAdapter.step_multi_agent()
    adapter = IntersectionAdapter(
        num_envs=E, device="cpu", num_agents=4, virtual_traffic_enabled=False
    )
    try:
        ego_st = {
            "agent_id": "ego_0",
            "active": True,
            "edge_id": int(ego_edges[0].item()),
            "position": (float(ego_pos[0, 0].item()), float(ego_pos[0, 1].item())),
            "mission_token": 0.0,
            "speed": 0.45,
        }
        states = tm3.build_intersection_agent_states(0, ego_st)
        go_map = adapter.step_multi_agent(0, states)
        assert "ego_0" in go_map
        for v in go_map.values():
            assert v in (0.0, 1.0)
    finally:
        adapter.close()

    # 200-step stall watchdog releases unblocked stalled car
    tm_watch = TrafficManager(
        num_envs=1, max_opponents=1, stage=2, device="cpu", graph=graph
    )
    tm_watch.active[0, 0] = True
    tm_watch.edge_ids[0, 0] = 0
    tm_watch.route_ids[0, 0] = 1
    tm_watch.s_m[0, 0] = 2.0
    tm_watch.speed[0, 0] = 0.0
    tm_watch.target_speed[0, 0] = 0.05
    tm_watch.stall_steps[0, 0] = 200
    tm_watch.advance_kinematics(dt=0.005)
    assert float(tm_watch.speed[0, 0].item()) >= 0.29

    # Verify 500Hz substep helpers write interpolated poses without velocity impulses
    written_poses = []

    class _MockOpp:
        def write_root_pose_to_sim(self, pose_7d, env_ids=None):
            written_poses.append(pose_7d.clone())

    env = _make_mock_env(num_envs=1, traffic_stage=2)
    env.scene["traffic_0"] = _MockOpp()
    mgr = get_traffic_manager(num_envs=1, stage=2, device="cpu")
    mgr.reset(
        None,
        torch.tensor([0]),
        torch.tensor([1.0]),
        ego_pos[0:1],
        stage=2,
    )
    advance_traffic_for_step(env)
    assert env.extras["_traffic_kinematics_pending_metrics"] is True
    for _ in range(10):
        apply_traffic_substep_poses(env)
    assert len(written_poses) == 10
    assert env.extras["_traffic_substep_idx"] == 10


def test_road_manager_multi_agent_independent_handoffs():
    """Verify RoadManager(num_agents=3) tracks independent per-agent routes, handoffs, and turn tokens."""
    graph = load_three_loop_graph(device="cpu")
    rm = RoadManager(num_envs=2, num_agents=3, device="cpu")
    spawn_edges = torch.tensor([[0, 2, 4], [1, 3, 5]], dtype=torch.long)
    tokens = torch.tensor([[-1.0, 0.0, 1.0], [1.0, -1.0, 0.0]], dtype=torch.float32)
    rm.reset_multi_agent(None, spawn_edges, mission_tokens_en=tokens)
    assert rm.agent_route_ids.shape == (2, 3)

    # Advance ONLY agent (env=0, agent=1) past its handoff index; others stay mid-edge
    rids = rm.agent_route_ids.clone()
    wp_idx = torch.full((2, 3), 20, dtype=torch.long)
    wp_idx[0, 1] = graph.route_handoff_idx[rids[0, 1]] + 1
    pos_en2 = graph.route_waypoints[rids, wp_idx, :2]

    turn_tok, next_rids, exited = rm.update_multi_agent(pos_en2, wp_idx)
    assert turn_tok.shape == (2, 3)
    assert bool(exited[0, 1].item()) is True
    assert bool(exited[0, 0].item()) is False
    assert bool(exited[1, 2].item()) is False
    assert int(rm.agent_junction_completions[0, 1].item()) == 1
    assert int(rm.agent_edge_ids[0, 1].item()) == int(
        graph.route_next_edge[rids[0, 1]].item()
    )
    assert next_rids[0, 1] != rids[0, 1]


def test_phase03_rewards_terminations_and_bellman_anti_suicide():
    """Verify RSS/TTC/PBRS zero safe corridor, Bellman bounds, holding_legally freeze & inter_car_collision."""
    # 1. RSS safe distance calibration checks (1:10 F1Tenth)
    d_stop_approach = float(
        compute_rss_safe_distance(torch.tensor([0.65]), torch.tensor([0.0])).item()
    )
    d_queue = float(
        compute_rss_safe_distance(torch.tensor([0.0]), torch.tensor([0.0])).item()
    )
    assert 0.50 <= d_stop_approach <= 0.62
    assert 0.25 <= d_queue <= 0.28

    # 2. Zero-regression when opp_in_lane=False
    env_clear = _make_mock_env(num_envs=2, speed_mps=0.55)
    assert float(headway_rss_penalty(env_clear).abs().max().item()) == 0.0
    assert float(ttc_safety_penalty(env_clear).abs().max().item()) == 0.0
    assert float(headway_pbrs_shaping(env_clear).abs().max().item()) == 0.0
    assert not bool(inter_car_collision(env_clear).any().item())

    # 3. Worst-case RSS + TTC bounded <= 7.0 pts/step (Bellman anti-suicide margin vs -400 collision)
    env_close = _make_mock_env(
        num_envs=2,
        speed_mps=0.65,
        raw_drive=-0.98,
        extras={
            "opp_in_lane": torch.tensor([True, True]),
            "d_gap_lead": torch.tensor([0.05, 0.80]),
            "v_lead": torch.tensor([0.0, 0.55]),
            "v_rel_lead": torch.tensor([0.65, 0.02]),
            "ttc_lead": torch.tensor([0.0, 10.0]),
            "rss_violation_ratio": torch.tensor([1.0, 0.0]),
        },
    )
    r_rss = headway_rss_penalty(env_close)
    r_ttc = ttc_safety_penalty(env_close)
    # Env 0 (worst-case TTC=0): weighted per-step penalty = (150 * -1 + 200 * -1) * 0.02 = -7.0 pts/step
    step_pen_0 = (
        150.0 * float(r_rss[0].item()) + 200.0 * float(r_ttc[0].item())
    ) * 0.02
    assert abs(step_pen_0 - (-7.0)) < 1e-4
    # Env 1 (safe corridor): strictly 0.0
    assert float(r_rss[1].item()) == 0.0
    assert float(r_ttc[1].item()) == 0.0

    # 4. PBRS shaping: zero on first/reset step, positive reward when braking reduces rss_violation_ratio
    env_pbrs = _make_mock_env(
        num_envs=1,
        ep_len=1,
        extras={
            "opp_in_lane": torch.tensor([True]),
            "rss_violation_ratio": torch.tensor([0.8]),
        },
    )
    assert float(headway_pbrs_shaping(env_pbrs).item()) == 0.0
    env_pbrs.episode_length_buf[0] = 20
    env_pbrs.extras["rss_violation_ratio"] = torch.tensor([0.2])  # braked safely
    pbrs_step = float(headway_pbrs_shaping(env_pbrs).item()) * env_pbrs.step_dt
    assert pbrs_step > 10.0, f"Expected positive PBRS braking pull, got {pbrs_step}"

    # 5. holding_legally freezes BOTH stationary_penalty AND stagnation_termination
    #    while camping > 0.85m back (holding_legally=False) stays penalized & terminates
    env_hold = _make_mock_env(
        num_envs=2,
        speed_mps=0.0,
        raw_drive=-0.98,
        ep_len=300,
        extras={
            "go_signal": torch.tensor([1.0, 1.0]),
            "opp_in_lane": torch.tensor([True, True]),
            "d_gap_lead": torch.tensor([0.31, 1.50]),
            "v_lead": torch.tensor([0.0, 0.0]),
            "is_blocked_by_lead": torch.tensor([True, False]),
            "holding_legally": torch.tensor([True, False]),
            "cumulative_wp_index": torch.tensor([10.0, 10.0]),
            "last_wp_check": torch.tensor([10.0, 10.0]),
            "stationary_pen_timer": torch.tensor([9, 9], dtype=torch.long),
            "stagnation_term_snapshot": torch.tensor([10.0, 10.0]),
            "stagnation_term_timer": torch.tensor([149, 149], dtype=torch.long),
            "kappa": torch.zeros(2, dtype=torch.float32),
            "lookahead_kappa": torch.zeros(2, dtype=torch.float32),
            "lat_err": torch.zeros(2, dtype=torch.float32),
            "head_err": torch.zeros(2, dtype=torch.float32),
        },
    )
    stat_pen = stationary_penalty(env_hold)
    assert float(stat_pen[0].item()) == 0.0  # legally queued behind stopped car
    assert float(stat_pen[1].item()) == -5.0  # illegally camping 1.50m back

    stag = stagnation_termination(env_hold)
    assert bool(stag[0].item()) is False  # timer frozen while holding_legally
    assert bool(stag[1].item()) is True  # camping triggers stagnation termination

    # Lead-adaptive yielding activates full brake-hold shaping (+1.0 match) when stopped behind lead
    r_spd = curvature_speed_reward(env_hold)
    r_exp = intersection_expert_reward(env_hold)
    assert float(r_spd[0].item()) > 0.90
    assert float(r_exp[0].item()) > 0.90

    # 6. inter_car_collision triggers after spawn grace (ep_len >= 10) and is masked during spawn (< 10)
    env_col = _make_mock_env(
        num_envs=2,
        ep_len=25,
        extras={"inter_car_collision": torch.tensor([True, False])},
    )
    env_col.episode_length_buf = torch.tensor([25, 5], dtype=torch.long)
    env_col.extras["inter_car_collision"] = torch.tensor([True, True])
    assert inter_car_collision(env_col).tolist() == [True, False]


def test_critic_18d_telemetry_warm_start_and_checkpoint_probe(tmp_path, monkeypatch):
    """Verify get_critic_state_vector=18D (vs 12D Actor), 12D->18D zero-shock warm-start, and checkpoint_probe."""
    monkeypatch.setenv("ARCPRO_TRAFFIC_STAGE", "2")
    env = _make_mock_env(
        num_envs=2,
        traffic_stage=2,
        extras={
            "opp_in_lane": torch.tensor([True, False]),
            "d_gap_lead": torch.tensor([0.60, 3.0]),
            "v_rel_lead": torch.tensor([0.30, 0.0]),
            "ttc_lead": torch.tensor([1.0, 10.0]),
            "rss_violation_ratio": torch.tensor([0.4, 0.0]),
            "nearest_opp_lat_signed": torch.tensor([-0.15, 0.41]),
        },
    )
    # Remove robot pose lookup side effects by passing minimal scene where compute_step_road_state falls back
    del env.scene["robot"].data.root_pos_w
    act_tel = get_telemetry_vector(env)
    cri_tel = get_critic_state_vector(env)
    assert act_tel.shape == (2, TELEMETRY_DIM)
    assert cri_tel.shape == (2, TELEMETRY_DIM + CRITIC_TRAFFIC_DIM)
    assert torch.allclose(cri_tel[:, :TELEMETRY_DIM], act_tel)
    assert abs(float(cri_tel[0, 12].item()) - 1.0) < 1e-5
    assert abs(float(cri_tel[0, 13].item()) - 0.2) < 1e-5  # 0.60 / 3.0
    assert abs(float(cri_tel[0, 17].item()) - (-0.15)) < 1e-5

    # 12D -> 18D Critic zero-shock warm-start & L/R mirror invariance
    act_space = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,))
    c12 = ARCProCritic(
        gym.spaces.Box(low=-float("inf"), high=float("inf"), shape=(12,)),
        act_space,
        device="cpu",
    )
    c18 = ARCProCritic(
        gym.spaces.Box(low=-float("inf"), high=float("inf"), shape=(18,)),
        act_space,
        device="cpu",
        telemetry_dim=18,
    )
    c18.load_state_dict(c12.state_dict(), strict=False)
    v12 = c12.compute({"states": act_tel})[0]
    v18 = c18.compute({"states": cri_tel})[0]
    assert torch.allclose(v12, v18, atol=1e-5)
    assert float(c18.critic_head[0].weight[:, 12:].abs().max().item()) == 0.0

    # Verify checkpoint_probe.py handles combined 108D Actor + 18D Critic checkpoint cleanly
    a108 = ARCProActor(
        gym.spaces.Box(
            low=-float("inf"),
            high=float("inf"),
            shape=(25088 + TELEMETRY_DIM + DEPTH_BINS_DIM,),
        ),
        act_space,
        device="cpu",
        equivariant=True,
        depth_bins=DEPTH_BINS_DIM,
    )
    ckpt_path = str(tmp_path / "agent_m007_108_18.pt")
    torch.save({"policy": a108.state_dict(), "value": c18.state_dict()}, ckpt_path)
    res = evaluate_checkpoint(ckpt_path, equivariant=True)
    assert res["depth_bins"] == 32
    assert res["critic_telemetry_dim"] == 18
    assert res["mirror_equiv_err"] < 1e-5
    assert res["critic_lr_diff"] < 1e-5


def test_telemetry_ppo_25132d_obs_and_18d_critic_states_end_to_end_update():
    """Verify TelemetryPPO trains end-to-end on 25132D Actor obs + 18D privileged Critic states without depth-bin leakage."""
    from skrl.memories.torch import RandomMemory
    from skrl.resources.preprocessors.torch import RunningStandardScaler

    from arcproLab.agents.telemetry_ppo import TelemetryPPO

    num_envs = 2
    rollouts = 4
    obs_dim = 25088 + TELEMETRY_DIM + DEPTH_BINS_DIM
    critic_dim = TELEMETRY_DIM + CRITIC_TRAFFIC_DIM
    obs_space = gym.spaces.Box(low=-float("inf"), high=float("inf"), shape=(obs_dim,))
    state_space = gym.spaces.Box(
        low=-float("inf"), high=float("inf"), shape=(critic_dim,)
    )
    act_space = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,))

    actor = ARCProActor(obs_space, act_space, device="cpu", depth_bins=DEPTH_BINS_DIM)
    critic = ARCProCritic(
        state_space, act_space, device="cpu", telemetry_dim=critic_dim
    )
    memory = RandomMemory(memory_size=rollouts, num_envs=num_envs, device="cpu")
    cfg = {
        "rollouts": rollouts,
        "learning_epochs": 1,
        "mini_batches": 2,
        "learning_rate": 3e-4,
        "value_preprocessor": RunningStandardScaler,
        "value_preprocessor_kwargs": {"size": 1, "device": "cpu"},
        "mirror_symmetry_weight": 0.5,
    }
    agent = TelemetryPPO(
        models={"policy": actor, "value": critic},
        memory=memory,
        cfg=cfg,
        observation_space=obs_space,
        action_space=act_space,
        device="cpu",
        num_envs=num_envs,
    )
    agent.init()
    assert agent._use_critic_states is True
    assert "critic_states" in memory.get_tensor_names()

    # Inject distinctive sentinel value +0.77 into Critic traffic slot 12 (opp_in_lane)
    # and +0.0 into depth bins so running mean slot 12 proves Critic ingested critic_states (NOT depth bins!)
    for step in range(rollouts):
        s_t = torch.zeros((num_envs, obs_dim), dtype=torch.float32)
        s_t[:, 25100:] = 0.0  # depth bins strictly 0.0
        s_next = s_t.clone()
        c_t = torch.zeros((num_envs, critic_dim), dtype=torch.float32)
        c_t[:, 12] = 0.77
        c_next = c_t.clone()
        with torch.no_grad():
            act_res = agent.act(s_t, step, rollouts)
            actions = act_res[0]
        agent.record_transition(
            states=s_t,
            actions=actions,
            rewards=torch.ones((num_envs, 1), dtype=torch.float32),
            next_states=s_next,
            terminated=torch.zeros((num_envs, 1), dtype=torch.bool),
            truncated=torch.zeros((num_envs, 1), dtype=torch.bool),
            infos={"critic_states": c_t, "next_critic_states": c_next},
            timestep=step,
            timesteps=rollouts,
        )

    agent._update(timestep=rollouts - 1, timesteps=rollouts)
    # Running mean slot 12 must have moved cleanly toward 0.77 (proving real 18D critic_states ingestion!)
    assert float(critic.obs_running_mean[12].item()) > 0.50


def test_issue126_slot0_spawns_on_3m_approaches_and_stage3_static_mix():
    """Regression test (Issue 126): slot 0 must NOT starve on 3.0m approach runways and Stage 3 mixes static+IDM."""
    torch.manual_seed(42)
    graph = load_three_loop_graph(device="cpu")
    ds = float(graph.ds)
    E = 32
    tm = TrafficManager(num_envs=E, max_opponents=3, stage=3, device="cpu", graph=graph)
    ego_edges = torch.tensor([e % 8 for e in range(E)], dtype=torch.long)
    # Place ALL 32 envs at canonical 3.00m approach distance before edge_end_m
    ego_s = torch.tensor(
        [
            float(graph.route_edge_end_idx[int(e) * 3].item()) * ds - 3.00
            for e in ego_edges.tolist()
        ],
        dtype=torch.float32,
    )
    ego_pos, _, _ = sample_route_pose_3d(graph, ego_edges * 3 + 1, ego_s)
    tm.reset(None, ego_edges, ego_s, ego_pos, stage=3)

    slot0_active = int(tm.active[:, 0].sum().item())
    assert slot0_active >= 24, (
        f"Issue 126 regression: slot 0 starved on 3.0m approaches ({slot0_active}/{E} active)"
    )
    # Verify both static hazards (ROLE_STATIC=1) and slow IDM leads (ROLE_LEAD_IDM=2) occur in Stage 3
    roles_s0 = tm.role[:, 0][tm.active[:, 0]].tolist()
    assert 1 in roles_s0 and 2 in roles_s0, f"Expected static + IDM mix, got roles={set(roles_s0)}"


def test_issue126_opponent_step_multi_agent_halts_cross_traffic_and_clears_cleanly():
    """Regression test (Issue 126): IntersectionAdapter with num_agents=1 arbitrates & clears traffic_1 cleanly."""
    graph = load_three_loop_graph(device="cpu")
    ds = float(graph.ds)
    adapter = IntersectionAdapter(
        num_envs=1, device="cpu", num_agents=1, virtual_traffic_enabled=False
    )
    try:
        # Register Ego on SPINE_S (edge 0, heading South -> J55) going STRAIGHT
        adapter.register_external_blocker(
            env_id=0, agent_id="ego_0", edge_id=0, turn_token=0.0, speed=0.50
        )
        tm = TrafficManager(num_envs=1, max_opponents=3, stage=3, device="cpu", graph=graph)
        tm.active[0, 1] = True
        tm.edge_ids[0, 1] = 3  # EAST_CW approaching J55 (perpendicular to SPINE_S!)
        tm.route_ids[0, 1] = 3 * 3 + 1  # STRAIGHT
        end_m = float(graph.route_edge_end_idx[10].item()) * ds
        tm.s_m[0, 1] = end_m - 0.80  # inside stop-bar hold window [0.15, 1.60]
        tm.speed[0, 1] = 0.40
        tm._sync_poses(update_prev=False)

        opp_sts, meta = tm.build_opponent_intersection_states(0)
        go_map = adapter.step_multi_agent(0, opp_sts)
        assert meta[1][2] is True  # can_hold_at_stop_bar
        assert go_map["traffic_1"] <= 0.5, (
            f"Perpendicular traffic_1 must receive RED when ego_0 occupies J55, got {go_map}"
        )
        assert adapter._agent_active_junction[0].get("traffic_1") == "junction_55"

        # Move traffic_1 past exit -> must clear from _agent_active_junction (zero zombie leak!)
        tm.s_m[0, 1] = end_m + 3.0
        tm._sync_poses(update_prev=False)
        opp_sts_exit, _ = tm.build_opponent_intersection_states(0)
        go_exit = adapter.step_multi_agent(0, opp_sts_exit)
        assert go_exit["traffic_1"] == 1.0
        assert "traffic_1" not in adapter._agent_active_junction[0]
    finally:
        adapter.close()


def test_issue126_checkpoint_probe_reports_depth_obstacle_and_zero_reinit_neutral(tmp_path):
    """Verify checkpoint_probe reports mu_depth_obs_throt & zeroing depth columns yields 0.0 delta_depth_throt."""
    obs_space = gym.spaces.Box(
        low=-1.0, high=1.0, shape=(25088 + TELEMETRY_DIM + DEPTH_BINS_DIM,)
    )
    act_space = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,))
    actor = ARCProActor(obs_space, act_space, device="cpu", depth_bins=DEPTH_BINS_DIM)
    with torch.no_grad():
        actor.policy_head[0].weight[:, 76 : 76 + DEPTH_BINS_DIM].zero_()
    ckpt_p = tmp_path / "agent_zero_depth.pt"
    torch.save({"policy": actor.state_dict()}, ckpt_p)

    res = evaluate_checkpoint(str(ckpt_p), equivariant=True)
    assert res["depth_bins"] == DEPTH_BINS_DIM
    assert res["depth_weight_l2"] == 0.0
    assert abs(float(res["delta_depth_throt"])) < 1e-4

