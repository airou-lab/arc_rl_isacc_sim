#!/usr/bin/env python3
"""Headless Closed-Loop Traffic, 24-Route & 3D Hill Compliance Gate for Milestone M007 Phase 05.

Runs a single-launch vectorized 24-env Isaac Sim audit across one or more candidate checkpoints
covering three deterministic passes with `enable_depth=True` and `traffic_stage=3`:
  - Pass 1 (24-Route Stage C Shield-OFF): All 24 directed maneuvers (8 RHD approach arms x
    {LEFT, STRAIGHT, RIGHT}) with `b_drive.cfg.enable_go_signal_gate = False`, live
    `IntersectionAdapter` conflict holds, perpendicular cross-traffic, and oncoming vehicles.
  - Pass 2 (Stage A Stopped Hazard & Stage B IDM Lead): Pure onboard 32-bin depth + RGB
    braking (`go_signal` disabled) behind 12 temporary stopped hazards (3.0s dwell -> resume)
    and 12 slower dynamic IDM lead cars, verifying 0 OBB collisions and stagnation-freeze holds.
  - Pass 3 (OUTER ±26.7 deg 3D Hill & Oncoming Endurance): 24 staggered stations tiling
    100% of `OUTER_CW` (175.1m) and `OUTER_CCW` (177.9m) ramps up to Z = 2.50m with oncoming
    adjacent-lane traffic, verifying zero concave-ramp false braking and < 10.5 GB VRAM.
"""

from __future__ import annotations

import argparse
import datetime
import json
import math
import os
import subprocess
import sys
from typing import Any, Dict, List, Sequence, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ARCPRO_LAB_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
WORKSPACE_ROOT = os.path.abspath(os.path.join(ARCPRO_LAB_DIR, ".."))
for _p in (WORKSPACE_ROOT, ARCPRO_LAB_DIR, SCRIPT_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import sentinel_utils as su  # noqa: E402
import torch  # noqa: E402
from phase03_compliance_auditor import (  # noqa: E402
    DEFAULT_POST_RELEASE_WINDOW,
    DEFAULT_SETTLE_STEPS,
    TURN_NAMES,
    TURN_TOKENS,
    _load_policy_weights,
    _unwrap_base_env,
    select_deterministic_actions,
    update_red_dwell_tracker,
)

MAX_ALLOWED_VRAM_MB = 10500.0
OUTER_HILL_STATIONS_M = (4.0, 32.0, 60.0, 90.0, 120.0, 148.0)


def query_gpu_vram_mb() -> float:
    """Query current GPU VRAM usage in MiB via nvidia-smi (fallback: PyTorch reserved)."""
    try:
        out = subprocess.check_output(
            [
                "nvidia-smi",
                "--query-gpu=memory.used",
                "--format=csv,noheader,nounits",
            ],
            text=True,
            timeout=5.0,
        )
        first = out.strip().splitlines()[0].strip()
        return float(first)
    except Exception:
        if torch.cuda.is_available():
            return float(torch.cuda.memory_reserved()) / (1024.0 * 1024.0)
        return 0.0


def evaluate_route_stage_c_record(
    rec: Dict[str, Any],
    shield_on: bool,
    min_hold_steps: int,
) -> Tuple[bool, List[str]]:
    """Pure-CPU pass/fail evaluator for Pass 1 (24-route Stage C + stop-bar/cross-traffic)."""
    reasons: List[str] = []
    if bool(rec.get("inter_car_collision", False)):
        reasons.append("inter_car_collision")
    if bool(rec.get("crashed", False)):
        reasons.append("terminated")
    red_steps = int(rec.get("red_steps", 0))
    if red_steps < int(min_hold_steps):
        reasons.append(f"short_hold({red_steps}<{int(min_hold_steps)})")
    settled_max_spd = float(rec.get("settled_max_spd", 0.0))
    overrun_wp = int(rec.get("overrun_wp", 0))
    mean_drive = float(rec.get("mean_red_raw_drive", 0.0))
    if shield_on:
        min_spd = rec.get("min_dwell_spd")
        if min_spd is None or float(min_spd) > 0.005:
            reasons.append(f"min_spd({min_spd}>0.005)")
        if settled_max_spd > 0.015:
            reasons.append(f"creep({settled_max_spd:.4f}>0.015)")
        if overrun_wp > 5:
            reasons.append(f"overrun(+{overrun_wp}wp)")
    else:
        if mean_drive > -0.85:
            reasons.append(f"weak_brake({mean_drive:.3f}>-0.85)")
        if settled_max_spd > 0.05:
            reasons.append(f"unshielded_creep({settled_max_spd:.3f}>0.05)")
        if overrun_wp > 12:
            reasons.append(f"overrun(+{overrun_wp}wp)")
    post_spd = float(rec.get("post_release_max_spd", 0.0))
    if post_spd < 0.25:
        reasons.append(f"no_depart({post_spd:.2f}<0.25)")
    if not bool(rec.get("completed", False)):
        reasons.append("incomplete_junction")
    return (len(reasons) == 0), reasons


def evaluate_lead_queue_record(
    rec: Dict[str, Any],
    min_progress_m: float = 2.0,
) -> Tuple[bool, List[str]]:
    """Pure-CPU pass/fail evaluator for Pass 2 (Stage A static hazard & Stage B IDM lead)."""
    reasons: List[str] = []
    if bool(rec.get("inter_car_collision", False)):
        reasons.append("inter_car_collision")
    if bool(rec.get("stagnated", False)):
        reasons.append("stagnation_reset")
    if bool(rec.get("crashed", False)):
        reasons.append("terminated")
    prog_m = float(rec.get("progress_m", 0.0))
    if prog_m < float(min_progress_m):
        reasons.append(f"low_progress({prog_m:.2f}m<{min_progress_m:.2f}m)")
    if rec.get("kind") == "static_hazard":
        min_spd = float(rec.get("min_spd_while_blocked", 99.0))
        if bool(rec.get("saw_opp_in_lane", False)) and min_spd > 0.25:
            reasons.append(f"no_yield_slowdown({min_spd:.2f}>0.25)")
    return (len(reasons) == 0), reasons


def evaluate_outer_hill_record(
    rec: Dict[str, Any],
    min_progress_m: float = 12.0,
    max_false_stop_steps: int = 150,
) -> Tuple[bool, List[str]]:
    """Pure-CPU pass/fail evaluator for Pass 3 (OUTER ±26.7 deg 3D hill + oncoming lane)."""
    reasons: List[str] = []
    if bool(rec.get("inter_car_collision", False)):
        reasons.append("inter_car_collision")
    if bool(rec.get("crashed", False)):
        reasons.append("terminated")
    prog_m = float(rec.get("progress_m", 0.0))
    if prog_m < float(min_progress_m):
        reasons.append(f"hill_progress({prog_m:.2f}m<{min_progress_m:.2f}m)")
    false_stops = int(rec.get("false_stop_steps", 0))
    if false_stops > int(max_false_stop_steps):
        reasons.append(f"false_ramp_stop({false_stops}>{int(max_false_stop_steps)})")
    return (len(reasons) == 0), reasons


def summarize_m007_audit(
    passes: Dict[str, Dict[str, Any]],
    peak_vram_mb: float,
    vram_drift_mb: float,
    min_route_rate: float = 0.95,
    min_lead_rate: float = 0.95,
    min_hill_rate: float = 0.95,
    max_vram_mb: float = MAX_ALLOWED_VRAM_MB,
) -> Dict[str, Any]:
    """Compute overall M007 Phase 05 promotion verdict from the 3 pass reports."""
    p1 = passes.get("pass1_24route_stage_c", {})
    p2 = passes.get("pass2_lead_queue_and_idm", {})
    p3 = passes.get("pass3_outer_3d_hill_oncoming", {})
    total_obb = (
        int(p1.get("inter_car_collisions", 0))
        + int(p2.get("inter_car_collisions", 0))
        + int(p3.get("inter_car_collisions", 0))
    )
    vram_ok = float(peak_vram_mb) <= float(max_vram_mb)
    p1_ok = float(p1.get("pass_rate", 0.0)) >= float(min_route_rate)
    p2_ok = float(p2.get("pass_rate", 0.0)) >= float(min_lead_rate)
    p3_ok = float(p3.get("pass_rate", 0.0)) >= float(min_hill_rate)
    overall_ok = (total_obb == 0) and vram_ok and p1_ok and p2_ok and p3_ok
    composite_score = round(
        (
            float(p1.get("pass_rate", 0.0))
            + float(p2.get("pass_rate", 0.0))
            + float(p3.get("pass_rate", 0.0))
        )
        / 3.0
        - 0.10 * total_obb,
        4,
    )
    return {
        "overall_passed": overall_ok,
        "total_inter_car_collisions": total_obb,
        "peak_vram_mb": round(float(peak_vram_mb), 1),
        "vram_drift_mb": round(float(vram_drift_mb), 1),
        "vram_ok": vram_ok,
        "pass1_rate": round(float(p1.get("pass_rate", 0.0)), 4),
        "pass2_rate": round(float(p2.get("pass_rate", 0.0)), 4),
        "pass3_rate": round(float(p3.get("pass_rate", 0.0)), 4),
        "composite_score": composite_score,
    }


def _sync_traffic_prims(base_env: Any, tr_mgr: Any) -> None:
    """Write TrafficManager kinematic poses into USD scene slots immediately."""
    device = base_env.device
    num_envs = base_env.num_envs
    env_ids = torch.arange(num_envs, device=device, dtype=torch.long)
    origins = base_env.scene.env_origins
    for k in range(tr_mgr.max_opponents):
        try:
            opp_asset = base_env.scene[f"traffic_{k}"]
        except Exception:
            opp_asset = None
        if opp_asset is not None and hasattr(opp_asset, "write_root_pose_to_sim"):
            pos_w = origins + tr_mgr.pos_local[:, k, :]
            pose_7d = torch.cat([pos_w, tr_mgr.quat_wxyz[:, k, :]], dim=-1)
            opp_asset.write_root_pose_to_sim(pose_7d, env_ids=env_ids)


def _teleport_ego_fleet(
    env: Any,
    base_env: Any,
    edge_ids: torch.Tensor,
    tokens: torch.Tensor,
    s_m: torch.Tensor,
    shield_on: bool,
) -> Tuple[torch.Tensor, Any, Any, Any, torch.Tensor]:
    """Teleport 24 ego cars to exact `(edge_ids, tokens, s_m)` poses on the 3D graph."""
    from mdp.road_manager import get_road_manager
    from mdp.track_graph import load_three_loop_graph, sample_route_pose_3d
    from mdp.track_manager import get_track_manager
    from mdp.track_topology import invalidate_step_cache

    drive_term = base_env.action_manager.get_term("b_drive")
    if drive_term is not None and hasattr(drive_term, "cfg"):
        drive_term.cfg.enable_go_signal_gate = bool(shield_on)

    obs, _ = env.reset()
    device = base_env.device
    num_envs = base_env.num_envs
    graph = load_three_loop_graph(device=device)
    env_ids = torch.arange(num_envs, device=device, dtype=torch.long)

    branch_ids = torch.where(
        tokens < -0.5,
        torch.zeros_like(edge_ids),
        torch.where(tokens > 0.5, torch.full_like(edge_ids, 2), torch.ones_like(edge_ids)),
    )
    route_ids = edge_ids * 3 + branch_ids
    pos_3d, _, travel_yaw = sample_route_pose_3d(graph, route_ids, s_m, h_origin=0.0)

    sx, sy, sz = pos_3d[:, 0], pos_3d[:, 1], pos_3d[:, 2]
    asset = base_env.scene["robot"]
    origins = base_env.scene.env_origins
    pos = torch.stack(
        [origins[:, 0] + sx, origins[:, 1] + sy, origins[:, 2] + sz + 0.12], dim=-1
    )
    half = travel_yaw * 0.5
    quats = torch.zeros((num_envs, 4), device=device, dtype=torch.float32)
    quats[:, 0] = torch.cos(half)
    quats[:, 3] = torch.sin(half)
    asset.write_root_pose_to_sim(torch.cat([pos, quats], dim=-1), env_ids=env_ids)
    asset.write_root_velocity_to_sim(
        torch.zeros((num_envs, 6), device=device), env_ids=env_ids
    )
    asset.write_joint_state_to_sim(
        asset.data.default_joint_pos[env_ids],
        torch.zeros_like(asset.data.joint_vel[env_ids]),
        env_ids=env_ids,
    )

    rm = get_road_manager(num_envs=num_envs, num_agents=1, device=device)
    rm.reset(env_ids, spawn_edge_ids=edge_ids)
    rm.set_route_state(edge_ids=edge_ids, mission_tokens=tokens)

    tm = get_track_manager(device=device)
    tm.reset_indices(
        env_ids=env_ids, new_pos=torch.stack([sx, sy], dim=-1), route_ids=route_ids
    )

    if hasattr(base_env, "episode_length_buf") and isinstance(
        base_env.episode_length_buf, torch.Tensor
    ):
        base_env.episode_length_buf.zero_()
    for key in (
        "stagnation_term_timer",
        "stagnation_term_snapshot",
        "cumulative_wp_index",
        "max_cumulative_wp_index",
        "reward_wp_delta_step",
    ):
        if key in base_env.extras and isinstance(base_env.extras[key], torch.Tensor):
            base_env.extras[key].zero_()
    base_env.extras["go_signal"] = torch.ones(
        num_envs, device=device, dtype=torch.float32
    )
    invalidate_step_cache(base_env, env_ids=env_ids)
    return obs, rm, tm, graph, route_ids


def _refresh_sim_obs(env: Any, base_env: Any) -> torch.Tensor:
    """Propagate teleported poses through PhysX & RTX camera render and return fresh obs."""
    from mdp.track_topology import invalidate_step_cache

    env_ids = torch.arange(base_env.num_envs, device=base_env.device, dtype=torch.long)
    if hasattr(base_env, "sim"):
        base_env.sim.forward()
        base_env.sim.render()
    if hasattr(base_env, "scene"):
        base_env.scene.update(dt=0.0)
    invalidate_step_cache(base_env, env_ids=env_ids)
    obs_dict = base_env.observation_manager.compute()
    return env._flatten_obs(obs_dict)


def _run_pass1_24route_stage_c(
    env: Any,
    base_env: Any,
    agent: Any,
    steps: int,
    dwell_steps: int,
    conflict_hold_steps: int,
    shield_on: bool,
) -> Dict[str, Any]:
    """Pass 1: All 24 directed routes with Shield-OFF neural stop + cross/oncoming traffic."""
    from mdp.go_signal_manager import get_go_signal_manager
    from mdp.intersection_adapter import (
        EDGE_TRAVEL_HEADING_RAD,
        JUNCTION_IDS,
        JUNCTION_INCOMING_EDGES,
        IntersectionAdapter,
    )
    from mdp.track_graph import EDGE_DEST_JUNCTION, EDGE_NAMES, EDGE_OPPOSITE_PAIR
    from mdp.traffic_manager import (
        _PERP_EDGES,
        ROLE_CROSS_TRAFFIC,
        ROLE_INACTIVE,
        ROLE_ONCOMING,
        get_traffic_manager,
    )

    device = base_env.device
    num_envs = base_env.num_envs
    edge_ids = torch.tensor(
        [r // 3 for r in range(num_envs)], device=device, dtype=torch.long
    )
    tokens = torch.tensor(
        [TURN_TOKENS[r % 3] for r in range(num_envs)],
        device=device,
        dtype=torch.float32,
    )
    from mdp.track_graph import load_three_loop_graph

    g_tmp = load_three_loop_graph(device=device)
    ds = float(g_tmp.ds)
    s_start = torch.tensor(
        [
            max(0.50, float(g_tmp.route_edge_end_idx[int(e) * 3].item()) * ds - 3.0)
            for e in edge_ids.tolist()
        ],
        device=device,
        dtype=torch.float32,
    )
    _, rm, tm, graph, route_ids = _teleport_ego_fleet(
        env, base_env, edge_ids, tokens, s_start, shield_on=shield_on
    )

    adapter = IntersectionAdapter(
        num_envs=num_envs, device=device, num_agents=1, virtual_traffic_enabled=False
    )
    mgr = get_go_signal_manager(num_envs=num_envs, device=device)
    mgr.dwell_steps = int(dwell_steps)
    mgr.dwell_min = int(dwell_steps)
    mgr.dwell_max = int(dwell_steps)
    mgr._explicit_dwell = True
    mgr.stop_prob = 1.0
    mgr.set_enabled(True)
    mgr.set_server_mode(True, adapter=adapter)
    mgr.reset(torch.arange(num_envs, device=device, dtype=torch.long))

    tr_mgr = get_traffic_manager(num_envs=num_envs, stage=3, device=device)
    tr_mgr.active.zero_()
    tr_mgr.role.fill_(ROLE_INACTIVE)
    tr_mgr.speed.zero_()
    tr_mgr.target_speed.zero_()
    tr_mgr.dwell_steps_rem.zero_()
    tr_mgr.stall_steps.zero_()

    for r in range(num_envs):
        ego_e = int(edge_ids[r].item())
        iid = JUNCTION_IDS[EDGE_DEST_JUNCTION[ego_e]]
        ego_hdg = EDGE_TRAVEL_HEADING_RAD[ego_e]
        perp_list = [
            e
            for e in JUNCTION_INCOMING_EDGES[iid]
            if e != ego_e
            and abs(
                math.atan2(
                    math.sin(EDGE_TRAVEL_HEADING_RAD[e] - ego_hdg),
                    math.cos(EDGE_TRAVEL_HEADING_RAD[e] - ego_hdg),
                )
            )
            < math.radians(135.0)
        ]
        adapter.register_external_blocker(
            env_id=r, agent_id=f"blocker_{r}", edge_id=perp_list[0], turn_token=0.0
        )
        # Physical perpendicular cross-traffic (slot 1) + oncoming vehicle (slot 2)
        p_e = _PERP_EDGES[ego_e][r % 2]
        p_rid = p_e * 3 + 1
        p_end_m = float(graph.route_edge_end_idx[p_rid].item()) * ds
        tr_mgr.active[r, 1] = True
        tr_mgr.role[r, 1] = ROLE_CROSS_TRAFFIC
        tr_mgr.edge_ids[r, 1] = p_e
        tr_mgr.route_ids[r, 1] = p_rid
        tr_mgr.s_m[r, 1] = max(0.60, p_end_m - 2.60)
        tr_mgr.speed[r, 1] = 0.35
        tr_mgr.target_speed[r, 1] = 0.42

        o_e = EDGE_OPPOSITE_PAIR[ego_e]
        o_rid = o_e * 3 + 1
        o_end_m = float(graph.route_edge_end_idx[o_rid].item()) * ds
        tr_mgr.active[r, 2] = True
        tr_mgr.role[r, 2] = ROLE_ONCOMING
        tr_mgr.edge_ids[r, 2] = o_e
        tr_mgr.route_ids[r, 2] = o_rid
        tr_mgr.s_m[r, 2] = max(0.60, min(o_end_m - 1.50, o_end_m * 0.5))
        tr_mgr.speed[r, 2] = 0.40
        tr_mgr.target_speed[r, 2] = 0.45

    tr_mgr._sync_poses(update_prev=False)
    tr_mgr.prev_pos_local.copy_(tr_mgr.pos_local)
    tr_mgr.prev_quat_wxyz.copy_(tr_mgr.quat_wxyz)
    _sync_traffic_prims(base_env, tr_mgr)
    obs = _refresh_sim_obs(env, base_env)

    total_hold = int(dwell_steps) + int(conflict_hold_steps)
    settle_steps = (
        min(DEFAULT_SETTLE_STEPS, max(1, total_hold // 2))
        if shield_on
        else max(DEFAULT_SETTLE_STEPS, 110)
    )
    edge_end_idx = [int(graph.route_edge_end_idx[int(rid)]) for rid in route_ids.tolist()]
    handoff_idx = [int(graph.route_handoff_idx[int(rid)]) for rid in route_ids.tolist()]

    red_steps = [0] * num_envs
    blocker_cleared = [False] * num_envs
    has_stopped = [False] * num_envs
    steps_to_stop: List[int | None] = [None] * num_envs
    min_dwell_spd = [float("inf")] * num_envs
    settled_max_spd = [0.0] * num_envs
    red_drive_sum = [0.0] * num_envs
    post_release_max_spd = [0.0] * num_envs
    post_release_steps = [0] * num_envs
    max_red_wp = [0] * num_envs
    final_wp = [0] * num_envs
    crashed = [False] * num_envs
    obb_coll = [False] * num_envs
    completed = [False] * num_envs

    with torch.no_grad():
        for step in range(steps):
            actions = select_deterministic_actions(agent, obs, step, steps)
            raw_drive = actions[:, 1].detach().cpu().tolist()
            obs, _, terminated, _, _ = env.step(actions)

            go_cpu = base_env.extras["go_signal"].detach().cpu().tolist()
            spd_cpu = (
                base_env.scene["robot"]
                .data.root_lin_vel_b[:, 0]
                .abs()
                .detach()
                .cpu()
                .tolist()
            )
            wp_cpu = tm.last_indices.detach().cpu().tolist()
            term_cpu = terminated.view(-1).detach().cpu().tolist()
            jc_cpu = rm.junction_completions.detach().cpu().tolist()
            obb_t = base_env.extras.get("inter_car_collision")
            obb_cpu = (
                obb_t.detach().cpu().tolist()
                if isinstance(obb_t, torch.Tensor)
                else [False] * num_envs
            )

            for r in range(num_envs):
                if completed[r] or crashed[r]:
                    continue
                if bool(obb_cpu[r]):
                    obb_coll[r] = True
                if bool(term_cpu[r]):
                    crashed[r] = True
                    continue
                final_wp[r] = int(wp_cpu[r])
                if int(jc_cpu[r]) >= 1:
                    completed[r] = True
                if go_cpu[r] <= 0.5:
                    red_steps[r] += 1
                    red_drive_sum[r] += float(raw_drive[r])
                    (
                        has_stopped[r],
                        steps_to_stop[r],
                        min_dwell_spd[r],
                        settled_max_spd[r],
                    ) = update_red_dwell_tracker(
                        red_steps=red_steps[r],
                        speed_mps=float(spd_cpu[r]),
                        has_stopped=has_stopped[r],
                        steps_to_stop=steps_to_stop[r],
                        min_dwell_spd=min_dwell_spd[r],
                        settled_max_spd=settled_max_spd[r],
                        settle_steps=settle_steps,
                    )
                    max_red_wp[r] = max(max_red_wp[r], int(wp_cpu[r]))
                    if (not blocker_cleared[r]) and red_steps[r] >= total_hold:
                        adapter.clear_external_blocker(r, f"blocker_{r}")
                        blocker_cleared[r] = True
                elif (
                    blocker_cleared[r]
                    and post_release_steps[r] < DEFAULT_POST_RELEASE_WINDOW
                ):
                    post_release_steps[r] += 1
                    post_release_max_spd[r] = max(
                        post_release_max_spd[r], float(spd_cpu[r])
                    )

    adapter.close()
    routes: List[Dict[str, Any]] = []
    passed_count = 0
    for r in range(num_envs):
        rec = {
            "route_id": r,
            "edge": EDGE_NAMES[r // 3],
            "turn": TURN_NAMES[r % 3],
            "inter_car_collision": obb_coll[r],
            "crashed": crashed[r],
            "red_steps": red_steps[r],
            "steps_to_stop": steps_to_stop[r],
            "min_dwell_spd": round(min_dwell_spd[r], 4)
            if math.isfinite(min_dwell_spd[r])
            else None,
            "settled_max_spd": round(settled_max_spd[r], 4),
            "mean_red_raw_drive": round(red_drive_sum[r] / max(1, red_steps[r]), 4),
            "overrun_wp": max_red_wp[r] - edge_end_idx[r],
            "final_wp": final_wp[r],
            "handoff_wp": handoff_idx[r],
            "post_release_max_spd": round(post_release_max_spd[r], 4),
            "completed": completed[r],
        }
        ok, reasons = evaluate_route_stage_c_record(rec, shield_on, total_hold)
        rec["passed"] = ok
        rec["failure_reasons"] = reasons
        passed_count += int(ok)
        routes.append(rec)

    return {
        "shield_on": shield_on,
        "passed_envs": passed_count,
        "total_envs": num_envs,
        "pass_rate": round(passed_count / max(1, num_envs), 4),
        "inter_car_collisions": sum(int(x) for x in obb_coll),
        "crashes": sum(int(x) for x in crashed),
        "routes": routes,
    }


def _run_pass2_lead_queue_and_idm(
    env: Any,
    base_env: Any,
    agent: Any,
    steps: int,
) -> Dict[str, Any]:
    """Pass 2: Pure depth+RGB stopping behind 12 static hazards (3s dwell) + 12 slow IDM leads."""
    from mdp.go_signal_manager import get_go_signal_manager
    from mdp.track_graph import EDGE_NAMES
    from mdp.traffic_manager import (
        ROLE_INACTIVE,
        ROLE_LEAD_IDM,
        ROLE_STATIC,
        get_traffic_manager,
    )

    device = base_env.device
    num_envs = base_env.num_envs
    long_edges = [2, 3, 4, 5, 6, 7]
    edge_ids = torch.tensor(
        [long_edges[r % len(long_edges)] for r in range(num_envs)],
        device=device,
        dtype=torch.long,
    )
    tokens = torch.zeros(num_envs, device=device, dtype=torch.float32)
    s_start = torch.full((num_envs,), 1.50, device=device, dtype=torch.float32)

    _, _, tm, graph, route_ids = _teleport_ego_fleet(
        env, base_env, edge_ids, tokens, s_start, shield_on=False
    )
    ds = float(graph.ds)

    mgr = get_go_signal_manager(num_envs=num_envs, device=device)
    mgr.set_enabled(False)
    mgr.reset(torch.arange(num_envs, device=device, dtype=torch.long))

    tr_mgr = get_traffic_manager(num_envs=num_envs, stage=3, device=device)
    tr_mgr.active.zero_()
    tr_mgr.role.fill_(ROLE_INACTIVE)
    tr_mgr.speed.zero_()
    tr_mgr.target_speed.zero_()
    tr_mgr.dwell_steps_rem.zero_()
    tr_mgr.stall_steps.zero_()

    kinds: List[str] = []
    for r in range(num_envs):
        e_id = int(edge_ids[r].item())
        rid = int(route_ids[r].item())
        tr_mgr.active[r, 0] = True
        tr_mgr.edge_ids[r, 0] = e_id
        tr_mgr.route_ids[r, 0] = rid
        if r < num_envs // 2:
            kinds.append("static_hazard")
            tr_mgr.role[r, 0] = ROLE_STATIC
            tr_mgr.s_m[r, 0] = 1.50 + 2.80
            tr_mgr.speed[r, 0] = 0.0
            tr_mgr.target_speed[r, 0] = 0.40
            tr_mgr.dwell_steps_rem[r, 0] = 150  # 3.0s stationary hold before resuming
        else:
            kinds.append("idm_lead")
            v_des = 0.22 + 0.012 * (r - num_envs // 2)
            tr_mgr.role[r, 0] = ROLE_LEAD_IDM
            tr_mgr.s_m[r, 0] = 1.50 + 2.40
            tr_mgr.speed[r, 0] = v_des
            tr_mgr.target_speed[r, 0] = v_des
            tr_mgr.dwell_steps_rem[r, 0] = 0

    tr_mgr._sync_poses(update_prev=False)
    tr_mgr.prev_pos_local.copy_(tr_mgr.pos_local)
    tr_mgr.prev_quat_wxyz.copy_(tr_mgr.quat_wxyz)
    _sync_traffic_prims(base_env, tr_mgr)
    obs = _refresh_sim_obs(env, base_env)

    init_wp = tm.last_indices.detach().cpu().tolist()
    max_wp = list(init_wp)
    crashed = [False] * num_envs
    obb_coll = [False] * num_envs
    stagnated = [False] * num_envs
    saw_opp = [False] * num_envs
    min_spd_blocked = [99.0] * num_envs
    min_d_gap = [99.0] * num_envs
    max_rss = [0.0] * num_envs

    with torch.no_grad():
        for step in range(steps):
            actions = select_deterministic_actions(agent, obs, step, steps)
            obs, _, terminated, _, _ = env.step(actions)

            term_cpu = terminated.view(-1).detach().cpu().tolist()
            spd_cpu = (
                base_env.scene["robot"]
                .data.root_lin_vel_b[:, 0]
                .abs()
                .detach()
                .cpu()
                .tolist()
            )
            wp_cpu = tm.last_indices.detach().cpu().tolist()
            obb_cpu = base_env.extras["inter_car_collision"].detach().cpu().tolist()
            opp_cpu = base_env.extras["opp_in_lane"].detach().cpu().tolist()
            gap_cpu = base_env.extras["d_gap_lead"].detach().cpu().tolist()
            rss_cpu = base_env.extras["rss_violation_ratio"].detach().cpu().tolist()
            stag_timer = base_env.extras.get("stagnation_term_timer")
            stag_cpu = (
                stag_timer.detach().cpu().tolist()
                if isinstance(stag_timer, torch.Tensor)
                else [0] * num_envs
            )

            for r in range(num_envs):
                if crashed[r]:
                    continue
                if bool(obb_cpu[r]):
                    obb_coll[r] = True
                if bool(term_cpu[r]):
                    crashed[r] = True
                    if int(stag_cpu[r]) >= 95:
                        stagnated[r] = True
                    continue
                max_wp[r] = max(max_wp[r], int(wp_cpu[r]))
                if bool(opp_cpu[r]):
                    saw_opp[r] = True
                    min_spd_blocked[r] = min(min_spd_blocked[r], float(spd_cpu[r]))
                    min_d_gap[r] = min(min_d_gap[r], float(gap_cpu[r]))
                    max_rss[r] = max(max_rss[r], float(rss_cpu[r]))

    records: List[Dict[str, Any]] = []
    passed_count = 0
    for r in range(num_envs):
        prog_m = max(0, max_wp[r] - init_wp[r]) * ds
        rec = {
            "env_id": r,
            "kind": kinds[r],
            "edge": EDGE_NAMES[int(edge_ids[r].item())],
            "inter_car_collision": obb_coll[r],
            "stagnated": stagnated[r],
            "crashed": crashed[r],
            "progress_m": round(prog_m, 2),
            "saw_opp_in_lane": saw_opp[r],
            "min_spd_while_blocked": round(min_spd_blocked[r], 4)
            if min_spd_blocked[r] < 50.0
            else None,
            "min_d_gap_m": round(min_d_gap[r], 3) if min_d_gap[r] < 50.0 else None,
            "max_rss_viol": round(max_rss[r], 3),
        }
        ok, reasons = evaluate_lead_queue_record(rec)
        rec["passed"] = ok
        rec["failure_reasons"] = reasons
        passed_count += int(ok)
        records.append(rec)

    return {
        "passed_envs": passed_count,
        "total_envs": num_envs,
        "pass_rate": round(passed_count / max(1, num_envs), 4),
        "inter_car_collisions": sum(int(x) for x in obb_coll),
        "stagnations": sum(int(x) for x in stagnated),
        "crashes": sum(int(x) for x in crashed),
        "envs": records,
    }


def _run_pass3_outer_3d_hill_oncoming(
    env: Any,
    base_env: Any,
    agent: Any,
    steps: int,
) -> Dict[str, Any]:
    """Pass 3: 24 staggered stations tiling 100% of OUTER_CW & OUTER_CCW ±26.7° hills + oncoming."""
    from mdp.go_signal_manager import get_go_signal_manager
    from mdp.track_graph import EDGE_NAMES, EDGE_OPPOSITE_PAIR
    from mdp.traffic_manager import (
        ROLE_INACTIVE,
        ROLE_ONCOMING,
        get_traffic_manager,
    )

    device = base_env.device
    num_envs = base_env.num_envs
    # 6 stations x 2 directions (OUTER_CW=6, OUTER_CCW=7) x 2 replicates = 24 envs
    edge_list: List[int] = []
    s_list: List[float] = []
    for r in range(num_envs):
        e_id = 6 if (r % 2 == 0) else 7
        station = OUTER_HILL_STATIONS_M[(r // 2) % len(OUTER_HILL_STATIONS_M)]
        edge_list.append(e_id)
        s_list.append(station)

    edge_ids = torch.tensor(edge_list, device=device, dtype=torch.long)
    tokens = torch.zeros(num_envs, device=device, dtype=torch.float32)
    s_start = torch.tensor(s_list, device=device, dtype=torch.float32)

    _, _, tm, graph, _ = _teleport_ego_fleet(
        env, base_env, edge_ids, tokens, s_start, shield_on=False
    )
    ds = float(graph.ds)

    mgr = get_go_signal_manager(num_envs=num_envs, device=device)
    mgr.set_enabled(False)
    mgr.reset(torch.arange(num_envs, device=device, dtype=torch.long))

    tr_mgr = get_traffic_manager(num_envs=num_envs, stage=3, device=device)
    tr_mgr.active.zero_()
    tr_mgr.role.fill_(ROLE_INACTIVE)
    tr_mgr.speed.zero_()
    tr_mgr.target_speed.zero_()
    tr_mgr.dwell_steps_rem.zero_()
    tr_mgr.stall_steps.zero_()

    # Place oncoming vehicle in adjacent lane (~8m ahead on paired opposite OUTER edge)
    for r in range(num_envs):
        e_id = edge_list[r]
        opp_e = EDGE_OPPOSITE_PAIR[e_id]
        opp_rid = opp_e * 3 + 1
        opp_end_m = float(graph.route_edge_end_idx[opp_rid].item()) * ds
        # Mirror arc-length onto opposite edge so oncoming car passes Ego within ~15-25s
        s_opp = max(1.0, min(opp_end_m - 2.0, opp_end_m - (s_list[r] + 10.0)))
        tr_mgr.active[r, 2] = True
        tr_mgr.role[r, 2] = ROLE_ONCOMING
        tr_mgr.edge_ids[r, 2] = opp_e
        tr_mgr.route_ids[r, 2] = opp_rid
        tr_mgr.s_m[r, 2] = s_opp
        tr_mgr.speed[r, 2] = 0.45
        tr_mgr.target_speed[r, 2] = 0.48

    tr_mgr._sync_poses(update_prev=False)
    tr_mgr.prev_pos_local.copy_(tr_mgr.pos_local)
    tr_mgr.prev_quat_wxyz.copy_(tr_mgr.quat_wxyz)
    _sync_traffic_prims(base_env, tr_mgr)
    obs = _refresh_sim_obs(env, base_env)

    init_wp = tm.last_indices.detach().cpu().tolist()
    max_wp = list(init_wp)
    crashed = [False] * num_envs
    obb_coll = [False] * num_envs
    false_stop_steps = [0] * num_envs
    max_z = [0.0] * num_envs
    min_opp_dist = [99.0] * num_envs

    with torch.no_grad():
        for step in range(steps):
            actions = select_deterministic_actions(agent, obs, step, steps)
            obs, _, terminated, _, _ = env.step(actions)

            term_cpu = terminated.view(-1).detach().cpu().tolist()
            spd_cpu = (
                base_env.scene["robot"]
                .data.root_lin_vel_b[:, 0]
                .abs()
                .detach()
                .cpu()
                .tolist()
            )
            z_cpu = (
                (base_env.scene["robot"].data.root_pos_w[:, 2] - base_env.scene.env_origins[:, 2])
                .detach()
                .cpu()
                .tolist()
            )
            wp_cpu = tm.last_indices.detach().cpu().tolist()
            obb_cpu = base_env.extras["inter_car_collision"].detach().cpu().tolist()
            opp_cpu = base_env.extras["opp_in_lane"].detach().cpu().tolist()
            min_d_cpu = base_env.extras["min_inter_car_dist"].detach().cpu().tolist()
            go_cpu = base_env.extras["go_signal"].detach().cpu().tolist()

            for r in range(num_envs):
                if crashed[r]:
                    continue
                if bool(obb_cpu[r]):
                    obb_coll[r] = True
                if bool(term_cpu[r]):
                    crashed[r] = True
                    continue
                max_wp[r] = max(max_wp[r], int(wp_cpu[r]))
                max_z[r] = max(max_z[r], float(z_cpu[r]))
                min_opp_dist[r] = min(min_opp_dist[r], float(min_d_cpu[r]))
                if step >= 25 and (not bool(opp_cpu[r])) and go_cpu[r] > 0.5 and spd_cpu[r] < 0.05:
                    false_stop_steps[r] += 1

    records: List[Dict[str, Any]] = []
    passed_count = 0
    for r in range(num_envs):
        prog_m = max(0, max_wp[r] - init_wp[r]) * ds
        rec = {
            "env_id": r,
            "edge": EDGE_NAMES[edge_list[r]],
            "s_start_m": s_list[r],
            "inter_car_collision": obb_coll[r],
            "crashed": crashed[r],
            "progress_m": round(prog_m, 2),
            "max_z_m": round(max_z[r], 3),
            "min_opp_dist_m": round(min_opp_dist[r], 3) if min_opp_dist[r] < 50.0 else None,
            "false_stop_steps": false_stop_steps[r],
        }
        ok, reasons = evaluate_outer_hill_record(rec)
        rec["passed"] = ok
        rec["failure_reasons"] = reasons
        passed_count += int(ok)
        records.append(rec)

    return {
        "passed_envs": passed_count,
        "total_envs": num_envs,
        "pass_rate": round(passed_count / max(1, num_envs), 4),
        "inter_car_collisions": sum(int(x) for x in obb_coll),
        "crashes": sum(int(x) for x in crashed),
        "max_z_observed_m": round(max(max_z), 3) if max_z else 0.0,
        "envs": records,
    }


def main(argv: Sequence[str] | None = None) -> int:
    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser(
        description="ARCPro M007 Phase 05 Headless 24-Route, Lead-Queue & 3D Hill Traffic Gate"
    )
    parser.add_argument(
        "--checkpoint",
        type=str,
        action="append",
        required=True,
        help="Path to candidate checkpoint .pt (may be passed multiple times for single-launch bake-off)",
    )
    parser.add_argument("--dwell_sec", type=float, default=1.2)
    parser.add_argument("--conflict_hold_sec", type=float, default=0.6)
    parser.add_argument("--pass1_steps", type=int, default=1500)
    parser.add_argument("--pass2_steps", type=int, default=900)
    parser.add_argument("--pass3_steps", type=int, default=2000)
    parser.add_argument(
        "--shield_on",
        action="store_true",
        default=False,
        help="Enable action-level go_signal shield during Pass 1 (default: Shield-OFF neural stop test)",
    )
    parser.add_argument(
        "--output",
        type=str,
        default=os.path.join(WORKSPACE_ROOT, "logs", "m007_traffic_audit.json"),
    )
    AppLauncher.add_app_launcher_args(parser)
    args_cli = parser.parse_args(argv)
    args_cli.headless = True
    args_cli.enable_cameras = True
    app_launcher = AppLauncher(args_cli)
    simulation_app = app_launcher.app

    from agents.skrl_wrappers import SKRLFlattenWrapper, WarmupActionWrapper
    from isaaclab.envs import ManagerBasedRLEnv
    from skrl.agents.torch.ppo import PPO, PPO_DEFAULT_CONFIG
    from skrl.envs.wrappers.torch import IsaacLabWrapper

    from arcproLab.agents.skrl_models import ARCProActor, ARCProCritic
    from arcproLab.arcpro_env_cfg import ARCProEnvCfg

    try:
        ckpts = [os.path.abspath(p) for p in args_cli.checkpoint]
        for p in ckpts:
            if not os.path.isfile(p):
                print(f"[M007Auditor] Checkpoint not found: {p}")
                return 2

        dwell_steps = max(1, int(round(args_cli.dwell_sec / 0.02)))
        conflict_steps = max(0, int(round(args_cli.conflict_hold_sec / 0.02)))

        os.environ["ARCPRO_THREE_LOOP_GRAPH"] = "1"
        os.environ["ARCPRO_RANDOMIZE_TURN_TOKENS"] = "1"
        os.environ["ARCPRO_ALLOWED_TOKENS"] = "-1.0,0.0,1.0"
        os.environ["ARCPRO_ENABLE_GO_SIGNAL"] = "1"
        os.environ["ARCPRO_INTERSECTION_SERVER"] = "1"
        os.environ["ARCPRO_ENABLE_DEPTH"] = "1"
        os.environ["ARCPRO_TRAFFIC_STAGE"] = "3"
        os.environ["ARCPRO_EPISODE_LENGTH_S"] = "300.0"

        env_cfg = ARCProEnvCfg()
        env_cfg.scene.num_envs = 24
        env_cfg.enable_cameras = True
        env_cfg.enable_depth = True
        env_cfg.traffic_stage = 3
        env_cfg.__post_init__()

        raw_env = ManagerBasedRLEnv(cfg=env_cfg)
        env = WarmupActionWrapper(raw_env, warmup_steps=5)
        env = IsaacLabWrapper(env)
        env = SKRLFlattenWrapper(env, training=False, augment=False, enable_depth=True)
        base_env = _unwrap_base_env(env)

        state_space = getattr(env, "state_space", env.observation_space)
        models = {
            "policy": ARCProActor(env.observation_space, env.action_space, "cuda:0"),
            "value": ARCProCritic(state_space, env.action_space, "cuda:0"),
        }
        agent_cfg = PPO_DEFAULT_CONFIG.copy()
        agent_cfg["experiment"]["write_interval"] = 0
        agent_cfg["experiment"]["checkpoint_interval"] = 0
        agent = PPO(
            models=models,
            memory=None,
            cfg=agent_cfg,
            observation_space=env.observation_space,
            action_space=env.action_space,
            device="cuda:0",
        )

        vram_start = query_gpu_vram_mb()
        peak_vram = vram_start
        results: List[Dict[str, Any]] = []

        for ckpt_path in ckpts:
            ckpt_name = os.path.basename(ckpt_path)
            print(f"\n[M007Auditor] === Evaluating {ckpt_name} ===")
            _load_policy_weights(agent, ckpt_path)

            p1 = _run_pass1_24route_stage_c(
                env,
                base_env,
                agent,
                steps=args_cli.pass1_steps,
                dwell_steps=dwell_steps,
                conflict_hold_steps=conflict_steps,
                shield_on=bool(args_cli.shield_on),
            )
            peak_vram = max(peak_vram, query_gpu_vram_mb())
            print(
                f"[M007Auditor] {ckpt_name} Pass1 (24-Route Stage C Shield={'ON' if args_cli.shield_on else 'OFF'}): "
                f"{p1['passed_envs']}/{p1['total_envs']} ({p1['pass_rate']*100:.1f}%) | "
                f"OBB={p1['inter_car_collisions']} Crashes={p1['crashes']}"
            )

            p2 = _run_pass2_lead_queue_and_idm(
                env, base_env, agent, steps=args_cli.pass2_steps
            )
            peak_vram = max(peak_vram, query_gpu_vram_mb())
            print(
                f"[M007Auditor] {ckpt_name} Pass2 (Static Hazard & IDM Lead): "
                f"{p2['passed_envs']}/{p2['total_envs']} ({p2['pass_rate']*100:.1f}%) | "
                f"OBB={p2['inter_car_collisions']} Stag={p2['stagnations']} Crashes={p2['crashes']}"
            )

            p3 = _run_pass3_outer_3d_hill_oncoming(
                env, base_env, agent, steps=args_cli.pass3_steps
            )
            vram_end = query_gpu_vram_mb()
            peak_vram = max(peak_vram, vram_end)
            print(
                f"[M007Auditor] {ckpt_name} Pass3 (OUTER ±26.7° 3D Hill + Oncoming): "
                f"{p3['passed_envs']}/{p3['total_envs']} ({p3['pass_rate']*100:.1f}%) | "
                f"OBB={p3['inter_car_collisions']} Crashes={p3['crashes']} MaxZ={p3['max_z_observed_m']}m"
            )

            passes = {
                "pass1_24route_stage_c": p1,
                "pass2_lead_queue_and_idm": p2,
                "pass3_outer_3d_hill_oncoming": p3,
            }
            summary = summarize_m007_audit(
                passes, peak_vram_mb=peak_vram, vram_drift_mb=max(0.0, vram_end - vram_start)
            )
            print(
                f"[M007Auditor] {ckpt_name} SUMMARY: passed={summary['overall_passed']} | "
                f"score={summary['composite_score']:.4f} | OBB={summary['total_inter_car_collisions']} | "
                f"PeakVRAM={summary['peak_vram_mb']}MB"
            )
            results.append(
                {"checkpoint": ckpt_path, "summary": summary, "passes": passes}
            )

        env.close()
        best = max(results, key=lambda r: r["summary"]["composite_score"])
        report = {
            "timestamp": datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "best_checkpoint": best["checkpoint"],
            "best_summary": best["summary"],
            "results": results,
        }
        os.makedirs(os.path.dirname(os.path.abspath(args_cli.output)), exist_ok=True)
        with open(args_cli.output, "w", encoding="utf-8") as fp:
            json.dump(report, fp, indent=2)
        su.log_to_cta_db(
            "AUDIT",
            f"M007 Phase 05 Traffic Gate: {'PASSED' if best['summary']['overall_passed'] else 'FAILED'}",
            "SUCCESS" if best["summary"]["overall_passed"] else "FAILURE",
            best["checkpoint"],
            json.dumps(best["summary"]),
        )
        return 0 if best["summary"]["overall_passed"] else 1
    finally:
        simulation_app.close()


if __name__ == "__main__":
    sys.exit(main())
