"""Pure-CPU Multi-Agent Fleet Spawner, All-Pairs Safety/Critic Core & Fault Credit Assignment (M008 Phase 01).

Zero `isaaclab` or `omni` imports — 100% pure-CPU / PyTorch testable under `pytest -m cpu`.
"""

from __future__ import annotations

import math
import sys
from typing import Dict, List, Optional, Tuple

import torch

try:
    from mdp.track_graph import EDGE_OPPOSITE_PAIR, JUNCTION_18_CENTER, JUNCTION_55_CENTER, NUM_EDGES, ThreeLoopGraph, sample_route_pose_3d
    from mdp.track_topology import CRITIC_TRAFFIC_DIM, TELEMETRY_DIM, in_four_way_junction
    from mdp.traffic_manager import VEHICLE_LENGTH_M, compute_frenet_lead_metrics, compute_obb_collision_2d
except ImportError:
    from arcproLab.mdp.track_graph import EDGE_OPPOSITE_PAIR, JUNCTION_18_CENTER, JUNCTION_55_CENTER, NUM_EDGES, ThreeLoopGraph, sample_route_pose_3d
    from arcproLab.mdp.track_topology import CRITIC_TRAFFIC_DIM, TELEMETRY_DIM, in_four_way_junction
    from arcproLab.mdp.traffic_manager import VEHICLE_LENGTH_M, compute_frenet_lead_metrics, compute_obb_collision_2d

MARL_CRITIC_EXTRA_DIM: int = 6
MARL_CRITIC_DIM: int = TELEMETRY_DIM + CRITIC_TRAFFIC_DIM + MARL_CRITIC_EXTRA_DIM
MARL_CRITIC_EXTRA_NAMES: Tuple[str, ...] = (
    "peer2_d_gap_norm", "peer2_v_rel", "peer2_lat_signed",
    "jct_priority_rank_norm", "jct_conflict_ttc_inv", "pass_corridor_clear",
)
MARL_CRITIC_EXTRA_MIRROR_SIGNS: Tuple[float, ...] = (1.0, 1.0, -1.0, 1.0, 1.0, 1.0)

MIN_SPAWN_EUCLID_M: float = 0.85
MIN_SAME_LANE_DELTA_S_M: float = 1.80
PASS_ONCOMING_CLEAR_M: float = 4.50
REAR_END_LAT_DIFF_M: float = 0.22
WRONG_LANE_LAT_ERR_M: float = 0.20
REVERSING_SPEED_THRESH_MPS: float = -0.02
JCT_ENTRY_LAG_STEPS: int = 5

_JCT_ARMS_NS: Tuple[Tuple[int, int], ...] = ((0, 6), (1, 7))
_JCT_ARMS_EW: Tuple[Tuple[int, int], ...] = ((3, 5), (2, 4))
_OPPOSING_CORRIDORS: Tuple[Tuple[int, int], ...] = ((0, 1), (2, 3), (4, 5), (6, 7))
_STRAIGHT_SEGMENTS: Tuple[Tuple[int, float, float], ...] = (
    (0, 3.6, 8.2), (1, 3.6, 8.2), (2, 2.0, 8.0), (3, 2.0, 7.0),
    (6, 38.0, 60.0), (6, 106.0, 128.0), (7, 47.0, 70.0), (7, 118.0, 140.0),
)


def _rand_u(gen: Optional[torch.Generator]) -> float:
    return float(torch.rand(1, generator=gen).item())


def _rand_int(lo: int, hi: int, gen: Optional[torch.Generator]) -> int:
    return int(torch.randint(lo, hi, (1,), generator=gen).item())


def _edge_end_m(graph: ThreeLoopGraph, edge_id: int) -> float:
    return float(graph.route_edge_end_idx[edge_id * 3 + 1].item()) * float(graph.ds)


def _match_opposite_s(graph: ThreeLoopGraph, edge_id: int, s_val: float, opp_edge: int) -> float:
    pos, _, _ = sample_route_pose_3d(
        graph,
        torch.tensor([edge_id * 3 + 1], device=graph.device, dtype=torch.long),
        torch.tensor([s_val], device=graph.device, dtype=torch.float32),
    )
    rid = opp_edge * 3 + 1
    wps_xy = graph.route_waypoints_xy[rid, : int(graph.route_edge_end_idx[rid].item()) + 1]
    return float(torch.argmin(torch.norm(wps_xy - pos[0, :2].view(1, 2).to(wps_xy.device), dim=1)).item()) * float(graph.ds)


def _build_scenario_sample(
    graph: ThreeLoopGraph, scenario: int, N: int, stage: int, gen: Optional[torch.Generator],
) -> Tuple[List[int], List[int], List[float], List[bool]]:
    """Sample candidate `(edges, branches, s_vals, stalled_flags)` for one env."""
    edges: List[int] = []
    branches: List[int] = []
    s_vals: List[float] = []
    stalled: List[bool] = [False] * N

    def _add(e_v: int, b_v: int, s_v: float) -> None:
        edges.append(e_v)
        branches.append(b_v)
        s_vals.append(s_v)

    if scenario == 0:  # platoon_same_edge (Delta s in [1.85, 3.80] m)
        e = _rand_int(0, NUM_EDGES, gen) if N <= 3 else _rand_int(2, NUM_EDGES, gen)
        d_back = (2.00 + 0.80 * _rand_u(gen)) if e in (0, 1) else (2.20 + 1.20 * _rand_u(gen))
        s_curr = _edge_end_m(graph, e) - d_back
        for i in range(N):
            _add(e, _rand_int(0, 3, gen), s_curr)
            if i + 1 < N:
                max_gap = max(1.85, (s_curr - 1.0) / max(1, N - 1 - i))
                s_curr -= max(1.85, min(max_gap, 1.85 + 1.95 * _rand_u(gen)))
    elif scenario == 1:  # four_way_conflict (~3.0m upstream of J55 or J18)
        jct = _rand_int(0, 2, gen)
        ns, ew = list(_JCT_ARMS_NS[jct]), list(_JCT_ARMS_EW[jct])
        if _rand_u(gen) < 0.5:
            ns.reverse()
        if _rand_u(gen) < 0.5:
            ew.reverse()
        arms = (ns[0], ew[0], ns[1], ew[1])
        for i in range(N):
            arm_e = arms[i % 4]
            _add(arm_e, _rand_int(0, 3, gen), max(1.0, _edge_end_m(graph, arm_e) - (2.60 + 0.80 * _rand_u(gen) + (i // 4) * 2.20)))
    elif scenario == 2:  # oncoming_pair + OUTER 3D hill ramps
        if _rand_u(gen) < 0.65:
            e0 = 6 if _rand_u(gen) < 0.5 else 7
            s0 = (54.0 if e0 == 6 else 56.0) + 48.0 * _rand_u(gen)
        else:
            pair = _OPPOSING_CORRIDORS[_rand_int(0, len(_OPPOSING_CORRIDORS), gen)]
            e0 = pair[0] if _rand_u(gen) < 0.5 else pair[1]
            s0 = 2.5 + max(0.5, _edge_end_m(graph, e0) - 5.5) * _rand_u(gen)
        e1 = EDGE_OPPOSITE_PAIR[e0]
        s_match = _match_opposite_s(graph, e0, s0, e1)
        sep = 2.20 + 3.00 * _rand_u(gen)
        s1 = s_match - sep if s_match - sep >= 1.5 else min(_edge_end_m(graph, e1) - 1.5, s_match + sep)
        _add(e0, _rand_int(0, 3, gen), s0)
        _add(e1, _rand_int(0, 3, gen), s1)
        for i in range(2, N):
            ref = i % 2
            e_i, s_ref = edges[ref], s_vals[ref]
            gap = (2.10 + 1.40 * _rand_u(gen)) * (1 + (i - 2) // 2)
            _add(e_i, _rand_int(0, 3, gen), s_ref - gap if s_ref - gap >= 1.4 else min(_edge_end_m(graph, e_i) - 1.4, s_ref + gap))
    else:  # stalled_lead_straight (Stage >= 3)
        seg_e, seg_lo, seg_hi = _STRAIGHT_SEGMENTS[_rand_int(0, len(_STRAIGHT_SEGMENTS), gen)]
        s_lead = (seg_lo + 2.5) + max(0.2, seg_hi - (seg_lo + 2.5)) * _rand_u(gen)
        s_trail = s_lead - (1.90 + 1.20 * _rand_u(gen))
        _add(seg_e, 1, s_lead)
        _add(seg_e, 1, s_trail)
        stalled[0] = stage >= 3
        for i in range(2, N):
            if i == 2 and _rand_u(gen) < 0.6:
                e_opp = EDGE_OPPOSITE_PAIR[seg_e]
                s_m_opp = _match_opposite_s(graph, seg_e, s_trail, e_opp)
                delta = (7.5 + 2.5 * _rand_u(gen)) if _rand_u(gen) < 0.5 else (1.8 + 2.0 * _rand_u(gen))
                _add(e_opp, 1, max(1.4, min(_edge_end_m(graph, e_opp) - 1.4, s_m_opp - delta)))
            else:
                _add(seg_e, 1, max(1.2, s_trail - (2.0 + _rand_u(gen)) * (i - 1)))

    perm = torch.randperm(N, generator=gen).tolist()
    return [edges[p] for p in perm], [branches[p] for p in perm], [s_vals[p] for p in perm], [stalled[p] for p in perm]


def _is_valid_env_spawn(
    graph: ThreeLoopGraph, edges: List[int], branches: List[int], s_vals: List[float],
) -> Tuple[bool, torch.Tensor, torch.Tensor, torch.Tensor]:
    rids = torch.tensor([e * 3 + b for e, b in zip(edges, branches)], device=graph.device, dtype=torch.long)
    s_t = torch.tensor(s_vals, device=graph.device, dtype=torch.float32)
    pos, quat, yaw = sample_route_pose_3d(graph, rids, s_t)
    if bool(in_four_way_junction(pos[:, 0], pos[:, 1]).any().item()):
        return False, pos, quat, yaw
    for i in range(len(edges)):
        if s_vals[i] <= 0.45 or s_vals[i] >= _edge_end_m(graph, edges[i]) - 0.50:
            return False, pos, quat, yaw
        for j in range(i + 1, len(edges)):
            if float(torch.norm(pos[i, :2] - pos[j, :2]).item()) < MIN_SPAWN_EUCLID_M:
                return False, pos, quat, yaw
            if edges[i] == edges[j] and abs(s_vals[i] - s_vals[j]) < MIN_SAME_LANE_DELTA_S_M:
                return False, pos, quat, yaw
    return True, pos, quat, yaw


def sample_conflict_free_marl_spawns(
    graph: ThreeLoopGraph, num_envs: int, num_agents: int, stage: int = 1,
    generator: Optional[torch.Generator] = None, device: str | torch.device = "cpu",
) -> Dict[str, torch.Tensor]:
    """Sample conflict-free 3D multi-agent spawns across the 3-loop road graph."""
    E, N = int(num_envs), int(num_agents)
    if N < 1:
        raise ValueError(f"num_agents must be >= 1, got {num_agents}")
    dev = torch.device(device)
    cdf = (0.25, 0.60, 0.75, 1.00) if int(stage) >= 3 else (0.35 / 0.90, 0.75 / 0.90, 1.00, 1.00)

    pos_out = torch.zeros((E, N, 3), dtype=torch.float32, device=dev)
    quat_out = torch.zeros((E, N, 4), dtype=torch.float32, device=dev)
    yaw_out, s_out = torch.zeros((E, N), dtype=torch.float32, device=dev), torch.zeros((E, N), dtype=torch.float32, device=dev)
    tok_out = torch.zeros((E, N), dtype=torch.float32, device=dev)
    edge_out, route_out = torch.zeros((E, N), dtype=torch.long, device=dev), torch.zeros((E, N), dtype=torch.long, device=dev)
    scen_out, stalled_out = torch.zeros((E,), dtype=torch.long, device=dev), torch.zeros((E, N), dtype=torch.bool, device=dev)

    for e in range(E):
        u = _rand_u(generator)
        scen = 0 if u < cdf[0] else (1 if u < cdf[1] else (2 if u < cdf[2] else 3))
        for attempt in range(16):
            cur_scen = scen if attempt < 12 else 1
            edges_e, br_e, s_e, st_e = _build_scenario_sample(graph, cur_scen, N, int(stage), generator)
            ok, pos_e, quat_e, yaw_e = _is_valid_env_spawn(graph, edges_e, br_e, s_e)
            if ok or attempt == 15:
                break
        pos_out[e], quat_out[e], yaw_out[e] = pos_e.to(dev), quat_e.to(dev), yaw_e.to(dev)
        edge_out[e] = torch.tensor(edges_e, dtype=torch.long, device=dev)
        route_out[e] = torch.tensor([ed * 3 + br for ed, br in zip(edges_e, br_e)], dtype=torch.long, device=dev)
        tok_out[e] = torch.tensor([float(br - 1) for br in br_e], dtype=torch.float32, device=dev)
        s_out[e] = torch.tensor(s_e, dtype=torch.float32, device=dev)
        scen_out[e] = int(cur_scen)
        stalled_out[e] = torch.tensor(st_e, dtype=torch.bool, device=dev)

    return {
        "pos_local": pos_out, "quat_wxyz": quat_out, "travel_yaw": yaw_out,
        "edge_ids": edge_out, "route_ids": route_out, "mission_tokens": tok_out,
        "s_m": s_out, "scenario_ids": scen_out, "is_stalled_lead": stalled_out,
    }


def _infer_wp_idx(graph: ThreeLoopGraph, pos_xy: torch.Tensor, route_ids: torch.Tensor) -> torch.Tensor:
    rids = route_ids.clamp(0, graph.route_waypoints_xy.shape[0] - 1)
    wps_xy = graph.route_waypoints_xy[rids]
    dists = torch.norm(pos_xy[:, None, :] - wps_xy, dim=-1)
    col = torch.arange(wps_xy.shape[1], device=pos_xy.device).unsqueeze(0)
    return torch.argmin(torch.where(col < graph.route_lengths[rids].unsqueeze(1), dists, torch.full_like(dists, 1e6)), dim=1)


def _compute_oncoming_clear_4p5m(
    graph: ThreeLoopGraph, ego_rids_b: torch.Tensor, ego_wps_b: torch.Tensor,
    peer_xy_bk: torch.Tensor, peer_act_bk: torch.Tensor,
) -> torch.Tensor:
    dev, (B, K) = ego_rids_b.device, peer_act_bk.shape
    ds, stride = float(graph.ds), 4
    n_s = int(math.ceil(4.8 / (ds * stride))) + 1
    sample_idx = torch.minimum(
        ego_wps_b.unsqueeze(1) + torch.arange(n_s, device=dev, dtype=torch.long).unsqueeze(0) * stride,
        (graph.route_lengths[ego_rids_b] - 1).unsqueeze(1),
    )
    wps = graph.route_waypoints[ego_rids_b.unsqueeze(1), sample_idx]
    wp_xy, hdg = wps[:, :, :2], wps[:, :, 2] - math.pi
    best_s = torch.argmin(((peer_xy_bk.unsqueeze(2) - wp_xy.unsqueeze(1)) ** 2).sum(dim=-1), dim=-1)
    b_idx = torch.arange(B, device=dev).unsqueeze(1).expand(B, K)
    delta_s = (sample_idx[b_idx, best_s] - ego_wps_b.unsqueeze(1)).float() * ds
    rel, m_hdg = peer_xy_bk - wp_xy[b_idx, best_s], hdg[b_idx, best_s]
    delta_s = delta_s + torch.cos(m_hdg) * rel[..., 0] + torch.sin(m_hdg) * rel[..., 1]
    n_opp = -torch.sin(m_hdg) * rel[..., 0] + torch.cos(m_hdg) * rel[..., 1]
    return ~(peer_act_bk & (delta_s >= -0.50) & (delta_s <= PASS_ONCOMING_CLEAR_M) & (n_opp >= 0.15) & (n_opp <= 0.75)).any(dim=1)


def _compute_peer2_and_junction_extras(
    pos_xy: torch.Tensor, ego_xy_b: torch.Tensor, ego_yaw_b: torch.Tensor, ego_spd_b: torch.Tensor,
    peer_xy_bk: torch.Tensor, peer_yaw_bk: torch.Tensor, peer_spd_bk: torch.Tensor, peer_act_bk: torch.Tensor,
    peer_idx: torch.Tensor, act_t: torch.Tensor, in_j_t: torch.Tensor,
    jct_priority_rank_norm: Optional[torch.Tensor], jct_entry_order: Optional[torch.Tensor],
) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
    dev, (E, N) = pos_xy.device, pos_xy.shape[:2]
    B, K = E * N, N - 1
    dp_bk = peer_xy_bk - ego_xy_b.unsqueeze(1)
    d_euclid = torch.norm(dp_bk, dim=-1)
    v_ego_vec = ego_spd_b.unsqueeze(-1) * torch.stack([torch.cos(ego_yaw_b), torch.sin(ego_yaw_b)], dim=-1)
    v_peer_vec = peer_spd_bk.unsqueeze(-1) * torch.stack([torch.cos(peer_yaw_bk), torch.sin(peer_yaw_bk)], dim=-1)

    if K >= 2:
        sorted_d, sorted_idx = torch.sort(torch.where(peer_act_bk, d_euclid, torch.full_like(d_euclid, 1e6)), dim=1)
        idx2, b_ar, has_p2 = sorted_idx[:, 1], torch.arange(B, device=dev), sorted_d[:, 1] < 1e5
        d2, dp2 = d_euclid[b_ar, idx2], dp_bk[b_ar, idx2]
        closing_2 = ((v_ego_vec - v_peer_vec[b_ar, idx2]) * (dp2 / torch.clamp(d2.unsqueeze(-1), min=1e-4))).sum(dim=-1)
        lat_2 = -torch.sin(ego_yaw_b) * dp2[:, 0] + torch.cos(ego_yaw_b) * dp2[:, 1]
        p2_gap = torch.where(has_p2, torch.clamp((d2 - VEHICLE_LENGTH_M) / 5.0, 0.0, 1.0), torch.ones(B, device=dev)).view(E, N)
        p2_vrel = torch.where(has_p2, torch.clamp(closing_2, -2.0, 2.0), torch.zeros(B, device=dev)).view(E, N)
        p2_lat = torch.where(has_p2, torch.clamp(lat_2, -5.0, 5.0), torch.zeros(B, device=dev)).view(E, N)
    else:
        p2_gap = torch.ones((E, N), dtype=torch.float32, device=dev)
        p2_vrel, p2_lat = torch.zeros((E, N), dtype=torch.float32, device=dev), torch.zeros((E, N), dtype=torch.float32, device=dev)

    d_j55 = torch.norm(pos_xy - torch.tensor(JUNCTION_55_CENTER, device=dev, dtype=torch.float32), dim=-1)
    d_j18 = torch.norm(pos_xy - torch.tensor(JUNCTION_18_CENTER, device=dev, dtype=torch.float32), dim=-1)
    jct_id, d_jct = (d_j18 < d_j55).long(), torch.minimum(d_j55, d_j18)
    near_jct = act_t & ((d_jct <= 3.80) | in_j_t)

    if jct_priority_rank_norm is not None:
        prio_out = torch.clamp(jct_priority_rank_norm.to(device=dev, dtype=torch.float32).view(E, N), 0.0, 1.0)
    else:
        prio_out = torch.zeros((E, N), dtype=torch.float32, device=dev)
        ent = jct_entry_order.to(device=dev, dtype=torch.float32).view(E, N) if jct_entry_order is not None else None
        for e in range(E):
            for jid in (0, 1):
                comp = [i for i in range(N) if bool(near_jct[e, i].item()) and int(jct_id[e, i].item()) == jid]
                if len(comp) > 1:
                    comp.sort(key=lambda idx: (float(ent[e, idx].item()) if (ent is not None and ent[e, idx].item() >= 0) else 1e9, float(d_jct[e, idx].item()), idx))
                    for rank, idx in enumerate(comp):
                        prio_out[e, idx] = float(rank) / float(len(comp) - 1)

    same_jct = near_jct.view(B, 1) & near_jct[:, peer_idx].reshape(B, K) & (jct_id.view(B, 1) == jct_id[:, peer_idx].reshape(B, K))
    crossing = (torch.cos(ego_yaw_b.unsqueeze(1) - peer_yaw_bk) < 0.707) | (in_j_t.view(B, 1) & in_j_t[:, peer_idx].reshape(B, K))
    dv = v_peer_vec - v_ego_vec.unsqueeze(1)
    dv_sq = (dv ** 2).sum(dim=-1)
    t_cpa = torch.where(dv_sq > 1e-4, torch.clamp(-(dp_bk * dv).sum(dim=-1) / torch.clamp(dv_sq, min=1e-6), 0.0, 10.0), torch.full_like(dv_sq, 10.0))
    d_cpa = torch.norm(dp_bk + t_cpa.unsqueeze(-1) * dv, dim=-1)
    overlap_now = d_euclid < 0.55
    valid_cpa = same_jct & crossing & (overlap_now | ((d_cpa < 0.70) & (t_cpa > 0.0) & (t_cpa < 5.0) & (dv_sq > 1e-4)))
    inv_ttc = torch.where(valid_cpa, 1.0 / torch.clamp(torch.where(overlap_now, torch.zeros_like(t_cpa), t_cpa), min=0.20), torch.zeros_like(t_cpa))
    return p2_gap, p2_vrel, p2_lat, prio_out, inv_ttc.max(dim=1).values.view(E, N)


def compute_marl_fleet_metrics(
    graph: ThreeLoopGraph, pos_local: torch.Tensor, travel_yaw: torch.Tensor,
    speed: torch.Tensor, route_ids: torch.Tensor, wp_idx: Optional[torch.Tensor] = None,
    active: Optional[torch.Tensor] = None, in_junction: Optional[torch.Tensor] = None,
    jct_priority_rank_norm: Optional[torch.Tensor] = None, jct_entry_order: Optional[torch.Tensor] = None,
    stage: int = 1, kappa: Optional[torch.Tensor] = None, lookahead_m: float = 3.0,
) -> Dict[str, torch.Tensor]:
    """Evaluate all-pairs `(E, N, N-1)` OBB collisions, Frenet lead, 2nd peer, junction & passing metrics."""
    dev, (E, N) = pos_local.device, pos_local.shape[:2]
    pos_xy = pos_local[..., :2].to(device=dev, dtype=torch.float32)
    yaw_t = travel_yaw.to(device=dev, dtype=torch.float32).view(E, N)
    spd_t = speed.to(device=dev, dtype=torch.float32).view(E, N)
    rids_t = route_ids.to(device=dev, dtype=torch.long).view(E, N).clamp(0, graph.route_waypoints.shape[0] - 1)
    if N <= 1:
        zb, zf = torch.zeros((E, N), dtype=torch.bool, device=dev), torch.zeros((E, N), dtype=torch.float32, device=dev)
        return {
            "opp_in_lane": zb, "d_gap_lead": torch.full((E, N), lookahead_m, device=dev), "v_lead": spd_t.clone(),
            "v_rel_lead": zf, "ttc_lead": torch.full((E, N), 10.0, device=dev), "rss_violation_ratio": zf,
            "nearest_opp_lat_signed": zf, "is_blocked_by_lead": zb, "inter_car_collision": zb,
            "collision_pairs": torch.zeros((E, N, N), dtype=torch.bool, device=dev),
            "min_inter_car_dist": torch.full((E, N), 100.0, device=dev), "peer2_d_gap_norm": torch.ones((E, N), device=dev),
            "peer2_v_rel": zf, "peer2_lat_signed": zf, "jct_priority_rank_norm": zf, "jct_conflict_ttc_inv": zf,
            "oncoming_clear_4p5m": torch.ones((E, N), dtype=torch.bool, device=dev), "pass_allowed": zb, "pass_corridor_clear": zf,
        }

    act_t = torch.ones((E, N), dtype=torch.bool, device=dev) if active is None else active.to(device=dev, dtype=torch.bool).view(E, N)
    in_j_t = in_four_way_junction(pos_xy[..., 0], pos_xy[..., 1]) if in_junction is None else in_junction.to(device=dev, dtype=torch.bool).view(E, N)
    wp_t = _infer_wp_idx(graph, pos_xy.view(E * N, 2), rids_t.view(E * N)).view(E, N) if wp_idx is None else wp_idx.to(device=dev, dtype=torch.long).view(E, N)
    safe_wp = torch.minimum(torch.clamp(wp_t, min=0), graph.route_lengths[rids_t] - 1)
    kappa_t = graph.route_curvatures[rids_t, safe_wp] if kappa is None else kappa.to(device=dev, dtype=torch.float32).view(E, N)

    K, B = N - 1, E * N
    peer_idx = torch.nonzero(~torch.eye(N, dtype=torch.bool, device=dev), as_tuple=False)[:, 1].view(N, K)
    ego_xy_b, ego_yaw_b, ego_spd_b = pos_xy.view(B, 2), yaw_t.view(B), spd_t.view(B)
    ego_rids_b, ego_wps_b, in_j_b = rids_t.view(B), safe_wp.view(B), in_j_t.view(B)
    peer_xy_bk, peer_yaw_bk = pos_xy[:, peer_idx].reshape(B, K, 2), yaw_t[:, peer_idx].reshape(B, K)
    peer_spd_bk, peer_act_bk = spd_t[:, peer_idx].reshape(B, K), (act_t.unsqueeze(-1) & act_t[:, peer_idx]).reshape(B, K)

    pair_col_bk, pair_dist_bk = compute_obb_collision_2d(
        ego_xy_b.unsqueeze(1).expand(B, K, 2).reshape(B * K, 2), ego_yaw_b.unsqueeze(1).expand(B, K).reshape(B * K),
        peer_xy_bk.reshape(B * K, 1, 2), peer_yaw_bk.reshape(B * K, 1), peer_act_bk.reshape(B * K, 1),
    )
    collision_pairs = torch.zeros((E, N, N), dtype=torch.bool, device=dev)
    collision_pairs[:, torch.arange(N, device=dev).unsqueeze(1), peer_idx] = pair_col_bk.view(E, N, K)
    collision_pairs = collision_pairs | collision_pairs.transpose(1, 2)

    frenet = compute_frenet_lead_metrics(
        graph=graph, ego_pos_xy=ego_xy_b, ego_route_ids=ego_rids_b, ego_wp_idx=ego_wps_b, ego_speed=ego_spd_b,
        opp_pos_xy=peer_xy_bk, opp_yaw=peer_yaw_bk, opp_speed=peer_spd_bk, opp_active=peer_act_bk, in_junction=in_j_b, lookahead_m=lookahead_m,
    )
    p2_gap, p2_vrel, p2_lat, prio_out, jct_ttc_inv = _compute_peer2_and_junction_extras(
        pos_xy, ego_xy_b, ego_yaw_b, ego_spd_b, peer_xy_bk, peer_yaw_bk, peer_spd_bk,
        peer_act_bk, peer_idx, act_t, in_j_t, jct_priority_rank_norm, jct_entry_order,
    )
    oncoming_clear = _compute_oncoming_clear_4p5m(graph, ego_rids_b, ego_wps_b, peer_xy_bk, peer_act_bk).view(E, N)
    opp_lane_en, d_gap_en, v_lead_en = frenet["opp_in_lane"].view(E, N), frenet["d_gap_lead"].view(E, N), frenet["v_lead"].view(E, N)
    pass_allowed = (int(stage) >= 3) & act_t & opp_lane_en & (d_gap_en <= 1.40) & (v_lead_en < 0.12) & (kappa_t.abs() < 0.15) & (~in_j_t) & oncoming_clear
    return {
        "opp_in_lane": opp_lane_en, "d_gap_lead": d_gap_en, "v_lead": v_lead_en,
        "v_rel_lead": frenet["v_rel_lead"].view(E, N), "ttc_lead": frenet["ttc_lead"].view(E, N),
        "rss_violation_ratio": frenet["rss_violation_ratio"].view(E, N), "nearest_opp_lat_signed": frenet["nearest_opp_lat_signed"].view(E, N),
        "is_blocked_by_lead": frenet["is_blocked_by_lead"].view(E, N), "inter_car_collision": collision_pairs.any(dim=-1),
        "collision_pairs": collision_pairs, "min_inter_car_dist": pair_dist_bk.view(E, N, K).min(dim=-1).values,
        "peer2_d_gap_norm": p2_gap, "peer2_v_rel": p2_vrel, "peer2_lat_signed": p2_lat,
        "jct_priority_rank_norm": prio_out, "jct_conflict_ttc_inv": jct_ttc_inv,
        "oncoming_clear_4p5m": oncoming_clear, "pass_allowed": pass_allowed,
        "pass_corridor_clear": torch.where(pass_allowed & oncoming_clear, torch.ones((E, N), device=dev), torch.zeros((E, N), device=dev)),
    }


def build_marl_critic_state(
    base_tel_12d: torch.Tensor, fleet_metrics: Optional[Dict[str, torch.Tensor]] = None,
) -> torch.Tensor:
    """Assemble `(E, N, 24)` ego-centric Centralized Critic state with clear-road defaults."""
    base = base_tel_12d.to(dtype=torch.float32)
    if base.ndim != 3 or base.shape[-1] != TELEMETRY_DIM:
        raise ValueError(f"Expected base_tel_12d shape (E, N, {TELEMETRY_DIM}), got {tuple(base.shape)}")
    E, N, _ = base.shape
    dev = base.device
    if fleet_metrics is None:
        mid_6 = torch.zeros((E, N, CRITIC_TRAFFIC_DIM), dtype=torch.float32, device=dev)
        mid_6[..., 1] = 1.0
        ext_6 = torch.zeros((E, N, MARL_CRITIC_EXTRA_DIM), dtype=torch.float32, device=dev)
        ext_6[..., 0] = 1.0
        return torch.nan_to_num(torch.cat([base, mid_6, ext_6], dim=-1), nan=0.0, posinf=0.0, neginf=0.0)

    def _f(k: str, lo: float, hi: float) -> torch.Tensor:
        return torch.clamp(fleet_metrics[k].to(device=dev, dtype=torch.float32), lo, hi)

    opp_in, ttc = fleet_metrics["opp_in_lane"].to(dev, torch.float32), fleet_metrics["ttc_lead"].to(dev, torch.float32)
    ttc_inv = torch.where(opp_in > 0.5, torch.clamp(1.0 / torch.clamp(ttc, min=0.25), 0.0, 4.0) / 4.0, torch.zeros_like(ttc))
    mid_6 = torch.stack([opp_in, _f("d_gap_lead", 0.0, 3.0) / 3.0, _f("v_rel_lead", -2.0, 2.0), ttc_inv, _f("rss_violation_ratio", 0.0, 1.0), _f("nearest_opp_lat_signed", -1.0, 1.0)], dim=-1)
    ext_6 = torch.stack([_f("peer2_d_gap_norm", 0.0, 1.0), _f("peer2_v_rel", -2.0, 2.0), _f("peer2_lat_signed", -5.0, 5.0), _f("jct_priority_rank_norm", 0.0, 1.0), _f("jct_conflict_ttc_inv", 0.0, 5.0), _f("pass_corridor_clear", 0.0, 1.0)], dim=-1)
    return torch.nan_to_num(torch.cat([base, mid_6, ext_6], dim=-1), nan=0.0, posinf=0.0, neginf=0.0)


def attribute_collision_fault(
    collision_pairs: torch.Tensor, edge_ids: torch.Tensor, s_m: torch.Tensor,
    lat_err: torch.Tensor, speed: torch.Tensor, go_signal: torch.Tensor,
    in_junction: torch.Tensor, jct_entry_step: Optional[torch.Tensor] = None,
    pass_window_active: Optional[torch.Tensor] = None,
    non_collision_terminated: Optional[torch.Tensor] = None,
    episode_timeout: Optional[torch.Tensor] = None,
) -> Dict[str, torch.Tensor]:
    """Deterministic kinematic fault credit assignment for DirectMARLEnv atomic resets."""
    dev, (E, N, _) = collision_pairs.device, collision_pairs.shape
    at_fault = (
        non_collision_terminated.to(device=dev, dtype=torch.bool).view(E, N).clone()
        if non_collision_terminated is not None
        else torch.zeros((E, N), dtype=torch.bool, device=dev)
    )
    if bool(collision_pairs.any().item()) and N >= 2:
        cp = (collision_pairs.to(dev, torch.bool) | collision_pairs.to(dev, torch.bool).transpose(1, 2)) & (~torch.eye(N, dtype=torch.bool, device=dev).unsqueeze(0))
        inj, e_t = in_junction.to(dev, torch.bool).view(E, N), edge_ids.to(dev, torch.long).view(E, N)
        s_t, lat_t = s_m.to(dev, torch.float32).view(E, N), lat_err.to(dev, torch.float32).view(E, N)
        spd_t, go_t = speed.to(dev, torch.float32).view(E, N), go_signal.to(dev, torch.float32).view(E, N)

        in_j_pair = inj.unsqueeze(2) | inj.unsqueeze(1)
        red_i, red_j = (go_t <= 0.5).unsqueeze(2), (go_t <= 0.5).unsqueeze(1)
        if jct_entry_step is not None:
            ent = jct_entry_step.to(dev, torch.long).view(E, N)
            ei, ej = ent.unsqueeze(2), ent.unsqueeze(1)
            jct_ord_fi = torch.where((ei >= 0) & (ej >= 0), ei >= (ej - JCT_ENTRY_LAG_STEPS), torch.ones_like(in_j_pair))
        else:
            jct_ord_fi = torch.ones_like(in_j_pair)
        jct_fi = torch.where(red_i | red_j, red_i, jct_ord_fi)

        rear_pair = (~in_j_pair) & (e_t.unsqueeze(2) == e_t.unsqueeze(1)) & ((lat_t.unsqueeze(2) - lat_t.unsqueeze(1)).abs() < REAR_END_LAT_DIFF_M)
        rear_fi = (s_t.unsqueeze(2) <= s_t.unsqueeze(1)) | (spd_t.unsqueeze(2) < REVERSING_SPEED_THRESH_MPS)

        wrong_i, wrong_j = (lat_t > WRONG_LANE_LAT_ERR_M).unsqueeze(2), (lat_t > WRONG_LANE_LAT_ERR_M).unsqueeze(1)
        if pass_window_active is not None:
            pw = pass_window_active.to(dev, torch.bool).view(E, N)
            fallback_fi = torch.where(pw.unsqueeze(2) != pw.unsqueeze(1), pw.unsqueeze(2), torch.ones_like(in_j_pair))
        else:
            fallback_fi = torch.ones_like(in_j_pair)
        other_fi = torch.where(wrong_i | wrong_j, wrong_i, fallback_fi)
        at_fault = at_fault | (cp & torch.where(in_j_pair, jct_fi, torch.where(rear_pair, rear_fi, other_fi))).any(dim=2)

    any_term = at_fault.any(dim=1)
    ep_t = (episode_timeout.to(dev, torch.bool).any(dim=1) if episode_timeout.ndim == 2 else episode_timeout.to(dev, torch.bool).view(E)) if episode_timeout is not None else torch.zeros(E, dtype=torch.bool, device=dev)
    return {"at_fault": at_fault, "innocent_truncated": any_term.unsqueeze(1) & (~at_fault), "env_reset_mask": any_term | ep_t}


sys.modules.setdefault("mdp.marl_fleet_core", sys.modules[__name__])
sys.modules.setdefault("arcproLab.mdp.marl_fleet_core", sys.modules[__name__])
