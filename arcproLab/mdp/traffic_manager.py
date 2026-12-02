"""Pure-CPU/PyTorch Multi-Vehicle Kinematic Traffic Manager & Safety Geometry (M007 Phases 02–03).

Provides:
  1. Stateless vectorized safety geometry helpers (reusable directly in M008 MARL):
     - `compute_obb_collision_2d`: Exact 2D OBB Separating Axis Theorem (`0.48m x 0.31m`) replacing
       naive scalar `d < 0.35m` (which falsely kills legal adjacent-lane passes at `0.41m` separation).
     - `compute_rss_safe_distance`: 1:10 F1Tenth-calibrated Shalev-Shwartz et al. Lemma 2 RSS gap.
     - `compute_frenet_lead_metrics`: Forward-corridor Frenet projection along ego's active route
       rejecting adjacent-lane oncoming traffic while catching in-lane lead cars & junction cross-traffic.
  2. `TrafficManager`: Vectorized staged dynamic traffic (`Stage 0..3`) driving `K <= 3` kinematic
     opponents along 3D `ThreeLoopGraph` polylines (`route_z`, `route_pitch`) with substep pose
     interpolation (`decimation=10`), guaranteed conflict-free spawning, `IntersectionAdapter`
     multi-agent handshakes, and anti-gridlock watchdog.

Zero `isaaclab` or `omni` imports — 100% testable under `pytest -m cpu`.
"""

from __future__ import annotations

import math
import os
import sys
from typing import Any, Dict, List, Optional, Tuple

import torch

try:
    from mdp.track_graph import (
        EDGE_DEST_JUNCTION,
        EDGE_OPPOSITE_PAIR,
        NUM_EDGES,
        ThreeLoopGraph,
        load_three_loop_graph,
        sample_route_pose_3d,
    )
    from mdp.track_topology import in_four_way_junction
except ImportError:
    from arcproLab.mdp.track_graph import (
        EDGE_DEST_JUNCTION,
        EDGE_OPPOSITE_PAIR,
        NUM_EDGES,
        ThreeLoopGraph,
        load_three_loop_graph,
        sample_route_pose_3d,
    )
    from arcproLab.mdp.track_topology import in_four_way_junction

VEHICLE_LENGTH_M: float = 0.45
VEHICLE_HALF_LEN_M: float = 0.240  # 0.45m/2 + 0.015m safety margin
VEHICLE_HALF_WID_M: float = (
    0.155  # 0.285m/2 + 0.0125m safety margin (0.10m clear on 0.41m adj pass)
)
PARKED_Z_M: float = -5.0

ROLE_INACTIVE: int = 0
ROLE_STATIC: int = 1
ROLE_LEAD_IDM: int = 2
ROLE_CROSS_TRAFFIC: int = 3
ROLE_ONCOMING: int = 4

# Perpendicular incoming arms per edge for Stage 3 junction cross-traffic
_PERP_EDGES: Tuple[Tuple[int, int], ...] = (
    (3, 5),  # 0 SPINE_S @ J55 -> EAST_CW, WEST_CCW
    (2, 4),  # 1 SPINE_N @ J18 -> EAST_CCW, WEST_CW
    (1, 7),  # 2 EAST_CCW @ J18 -> SPINE_N, OUTER_CCW
    (0, 6),  # 3 EAST_CW @ J55 -> SPINE_S, OUTER_CW
    (1, 7),  # 4 WEST_CW @ J18 -> SPINE_N, OUTER_CCW
    (0, 6),  # 5 WEST_CCW @ J55 -> SPINE_S, OUTER_CW
    (3, 5),  # 6 OUTER_CW @ J55 -> EAST_CW, WEST_CCW
    (2, 4),  # 7 OUTER_CCW @ J18 -> EAST_CCW, WEST_CW
)


def compute_rss_safe_distance(
    v_ego: torch.Tensor,
    v_lead: torch.Tensor,
    d0: float = 0.25,
    rho: float = 0.08,
    a_max_acc: float = 1.5,
    a_min_brk: float = 1.2,
    a_max_brk: float = 2.0,
) -> torch.Tensor:
    """Compute 1:10 F1Tenth-calibrated RSS minimum safe bumper-to-bumper gap (Shalev-Shwartz Lemma 2)."""
    ve = torch.clamp(v_ego, min=0.0)
    vl = torch.clamp(v_lead, min=0.0)
    v_react = ve + rho * a_max_acc
    term = (
        ve * rho
        + 0.5 * a_max_acc * (rho**2)
        + (v_react**2) / (2.0 * a_min_brk)
        - (vl**2) / (2.0 * a_max_brk)
    )
    return d0 + torch.clamp(term, min=0.0)


def compute_obb_collision_2d(
    ego_xy: torch.Tensor,
    ego_yaw: torch.Tensor,
    opp_xy: torch.Tensor,
    opp_yaw: torch.Tensor,
    opp_active: torch.Tensor,
    half_len: float = VEHICLE_HALF_LEN_M,
    half_wid: float = VEHICLE_HALF_WID_M,
) -> Tuple[torch.Tensor, torch.Tensor]:
    """Exact 2D OBB Separating Axis Theorem overlap check between Ego `(E, 2)` and `K` opponents `(E, K, 2)`.

    Returns `(collided_any: (E,) bool, min_center_dist: (E,) float32)`.
    Adjacent-lane passing at `0.41m` lateral separation has `0.41 - 2*0.155 = +0.10m` clearance (False).
    """
    diff = opp_xy - ego_xy.unsqueeze(1)  # (E, K, 2)
    center_dist = torch.norm(diff, dim=-1)  # (E, K)
    masked_dist = torch.where(
        opp_active, center_dist, torch.full_like(center_dist, 100.0)
    )
    min_dist = masked_dist.min(dim=1).values

    ce = torch.cos(ego_yaw).unsqueeze(1)  # (E, 1)
    se = torch.sin(ego_yaw).unsqueeze(1)
    co = torch.cos(opp_yaw)  # (E, K)
    so = torch.sin(opp_yaw)

    # 4 candidate separating unit axes: ego fwd, ego left, opp fwd, opp left
    axes_x = torch.stack([ce.expand_as(co), -se.expand_as(co), co, -so], dim=-1)
    axes_y = torch.stack([se.expand_as(co), ce.expand_as(co), so, co], dim=-1)

    dx = diff[..., 0:1]
    dy = diff[..., 1:2]
    proj_c = (dx * axes_x + dy * axes_y).abs()  # (E, K, 4)

    # Ego extents projected onto each axis
    e_dot_f = (ce.unsqueeze(-1) * axes_x + se.unsqueeze(-1) * axes_y).abs()
    e_dot_l = (-se.unsqueeze(-1) * axes_x + ce.unsqueeze(-1) * axes_y).abs()
    r_ego = half_len * e_dot_f + half_wid * e_dot_l

    # Opponent extents projected onto each axis
    o_dot_f = (co.unsqueeze(-1) * axes_x + so.unsqueeze(-1) * axes_y).abs()
    o_dot_l = (-so.unsqueeze(-1) * axes_x + co.unsqueeze(-1) * axes_y).abs()
    r_opp = half_len * o_dot_f + half_wid * o_dot_l

    separated = (proj_c > (r_ego + r_opp)).any(dim=-1)  # (E, K)
    collided = (~separated) & opp_active
    return collided.any(dim=1), min_dist


def compute_frenet_lead_metrics(
    graph: ThreeLoopGraph,
    ego_pos_xy: torch.Tensor,
    ego_route_ids: torch.Tensor,
    ego_wp_idx: torch.Tensor,
    ego_speed: torch.Tensor,
    opp_pos_xy: torch.Tensor,
    opp_yaw: torch.Tensor,
    opp_speed: torch.Tensor,
    opp_active: torch.Tensor,
    in_junction: torch.Tensor,
    lookahead_m: float = 3.0,
) -> Dict[str, torch.Tensor]:
    """Project `K` opponents onto ego's forward route corridor and compute Frenet/RSS/TTC metrics.

    Doubly rejects opposing-lane traffic outside junctions (`|n_opp| < 0.22m` AND
    `cos(psi_opp - psi_route) > 0.30 | v_opp < 0.05`), while catching perpendicular cross-traffic
    inside 4-way junctions (`|n_opp| < 0.32m`, `ds <= 2.5m`).
    """
    dev = ego_pos_xy.device
    E, K = opp_active.shape
    ds = float(graph.ds)
    stride = 4  # ~4.1 cm Frenet projection resolution across 3.0m forward tube
    n_samples = int(math.ceil(lookahead_m / (ds * stride))) + 1  # ~75 points

    rids = ego_route_ids.long().clamp(0, graph.route_waypoints.shape[0] - 1)
    max_wp = graph.route_lengths[rids] - 1
    offsets = (
        torch.arange(n_samples, device=dev, dtype=torch.long).unsqueeze(0) * stride
    )  # (1, S)
    sample_idx = torch.minimum(
        ego_wp_idx.long().unsqueeze(1) + offsets, max_wp.unsqueeze(1)
    )  # (E, S)

    wps = graph.route_waypoints[rids.unsqueeze(1), sample_idx]  # (E, S, 3)
    wp_xy = wps[:, :, :2]  # (E, S, 2)
    route_hdg = wps[:, :, 2] - math.pi  # +X nose-forward route heading

    # Pairwise distance (E, K, S) from each opponent to ego's forward corridor samples
    diff = opp_pos_xy.unsqueeze(2) - wp_xy.unsqueeze(1)  # (E, K, S, 2)
    dist_sq = (diff**2).sum(dim=-1)  # (E, K, S)
    best_s_idx = torch.argmin(dist_sq, dim=-1)  # (E, K)

    e_idx = torch.arange(E, device=dev).unsqueeze(1).expand(E, K)
    matched_wp = wp_xy[e_idx, best_s_idx]  # (E, K, 2)
    matched_hdg = route_hdg[e_idx, best_s_idx]  # (E, K)
    matched_sample_wp = sample_idx[e_idx, best_s_idx]  # (E, K)

    delta_s = (matched_sample_wp - ego_wp_idx.long().unsqueeze(1)).to(
        dtype=torch.float32
    ) * ds
    rel_xy = opp_pos_xy - matched_wp
    # Signed lateral offset n_opp (+ = left of forward route tangent)
    n_opp = (
        -torch.sin(matched_hdg) * rel_xy[..., 0]
        + torch.cos(matched_hdg) * rel_xy[..., 1]
    )
    heading_cos = torch.cos(opp_yaw - matched_hdg)

    in_j = in_junction.view(E, 1).bool()
    same_dir_or_stopped = (heading_cos > 0.30) | (opp_speed < 0.05)
    in_lane_straight = (
        opp_active
        & (delta_s > 0.05)
        & (delta_s <= lookahead_m)
        & (n_opp.abs() < 0.22)
        & same_dir_or_stopped
    )
    in_lane_junction = (
        opp_active & (delta_s > 0.05) & (delta_s <= 2.50) & (n_opp.abs() < 0.32)
    )
    in_lane_k = torch.where(in_j, in_lane_junction, in_lane_straight)

    # Pick closest longitudinal in-lane opponent per env
    inf_s = torch.full_like(delta_s, 100.0)
    cand_s = torch.where(in_lane_k, delta_s, inf_s)
    min_s, min_k = cand_s.min(dim=1)  # (E,)
    opp_in_lane = min_s < 50.0
    e_flat = torch.arange(E, device=dev)

    d_gap_lead = torch.where(
        opp_in_lane,
        torch.clamp(min_s - VEHICLE_LENGTH_M, min=0.0),
        torch.full((E,), lookahead_m, device=dev, dtype=torch.float32),
    )
    v_lead = torch.where(
        opp_in_lane,
        opp_speed[e_flat, min_k],
        ego_speed.clone(),
    )
    v_rel_lead = torch.where(
        opp_in_lane,
        torch.clamp(ego_speed - v_lead, min=-2.0, max=2.0),
        torch.zeros((E,), device=dev, dtype=torch.float32),
    )
    v_close = torch.clamp(ego_speed - v_lead, min=0.0)
    ttc_lead = torch.where(
        opp_in_lane & (v_close > 0.05),
        d_gap_lead / torch.clamp(v_close, min=1e-4),
        torch.full((E,), 10.0, device=dev, dtype=torch.float32),
    )
    rss_dist = compute_rss_safe_distance(ego_speed, v_lead)
    rss_violation_ratio = torch.where(
        opp_in_lane,
        torch.clamp((rss_dist - d_gap_lead) / torch.clamp(rss_dist, min=0.1), 0.0, 1.0),
        torch.zeros((E,), device=dev, dtype=torch.float32),
    )

    # Nearest opponent lateral offset within 1.5m longitudinal window (Critic slot 17)
    near_mask = opp_active & (delta_s.abs() <= 1.50) & (n_opp.abs() <= 1.0)
    near_euclid = torch.where(
        near_mask,
        torch.norm(opp_pos_xy - ego_pos_xy.unsqueeze(1), dim=-1),
        torch.full_like(delta_s, 100.0),
    )
    near_d, near_k = near_euclid.min(dim=1)
    nearest_opp_lat_signed = torch.where(
        near_d < 50.0,
        torch.clamp(n_opp[e_flat, near_k], min=-1.0, max=1.0),
        torch.zeros((E,), device=dev, dtype=torch.float32),
    )

    is_blocked_by_lead = opp_in_lane & (d_gap_lead <= 0.85) & (v_lead < 0.22)
    return {
        "opp_in_lane": opp_in_lane,
        "d_gap_lead": d_gap_lead,
        "v_lead": v_lead,
        "v_rel_lead": v_rel_lead,
        "ttc_lead": ttc_lead,
        "rss_dist": rss_dist,
        "rss_violation_ratio": rss_violation_ratio,
        "nearest_opp_lat_signed": nearest_opp_lat_signed,
        "is_blocked_by_lead": is_blocked_by_lead,
    }


class TrafficManager:
    """Vectorized pure-CPU/PyTorch dynamic traffic controller across `num_envs x K` kinematic cars."""

    def __init__(
        self,
        num_envs: int,
        max_opponents: int = 3,
        stage: int = 0,
        device: str | torch.device = "cpu",
        graph: Optional[ThreeLoopGraph] = None,
    ):
        self.num_envs = int(num_envs)
        self.max_opponents = int(max_opponents)
        self.stage = int(stage)
        self.device = torch.device(device)
        self.graph = (
            graph if graph is not None else load_three_loop_graph(device=self.device)
        )

        E, K = self.num_envs, self.max_opponents
        self.active = torch.zeros((E, K), dtype=torch.bool, device=self.device)
        self.role = torch.zeros((E, K), dtype=torch.long, device=self.device)
        self.edge_ids = torch.zeros((E, K), dtype=torch.long, device=self.device)
        self.route_ids = torch.zeros((E, K), dtype=torch.long, device=self.device)
        self.s_m = torch.zeros((E, K), dtype=torch.float32, device=self.device)
        self.speed = torch.zeros((E, K), dtype=torch.float32, device=self.device)
        self.target_speed = torch.zeros((E, K), dtype=torch.float32, device=self.device)
        self.dwell_steps_rem = torch.zeros((E, K), dtype=torch.long, device=self.device)
        self.stall_steps = torch.zeros((E, K), dtype=torch.long, device=self.device)

        self.prev_pos_local = torch.zeros(
            (E, K, 3), dtype=torch.float32, device=self.device
        )
        self.prev_pos_local[..., 2] = PARKED_Z_M
        self.prev_quat_wxyz = torch.zeros(
            (E, K, 4), dtype=torch.float32, device=self.device
        )
        self.prev_quat_wxyz[..., 0] = 1.0

        self.pos_local = self.prev_pos_local.clone()
        self.quat_wxyz = self.prev_quat_wxyz.clone()
        self.travel_yaw = torch.zeros((E, K), dtype=torch.float32, device=self.device)

    def _sync_poses(self, update_prev: bool = True) -> None:
        if update_prev:
            self.prev_pos_local.copy_(self.pos_local)
            self.prev_quat_wxyz.copy_(self.quat_wxyz)
        pos, quat, yaw = sample_route_pose_3d(self.graph, self.route_ids, self.s_m)
        parked_pos = torch.zeros_like(pos)
        parked_pos[..., 2] = PARKED_Z_M
        parked_quat = torch.zeros_like(quat)
        parked_quat[..., 0] = 1.0
        act_3 = self.active.unsqueeze(-1)
        self.pos_local = torch.where(act_3, pos, parked_pos)
        self.quat_wxyz = torch.where(act_3, quat, parked_quat)
        self.travel_yaw = torch.where(self.active, yaw, torch.zeros_like(yaw))

    def get_substep_poses(self, alpha: float) -> Tuple[torch.Tensor, torch.Tensor]:
        """Interpolate kinematic poses smoothly across `decimation=10` physics substeps (`alpha in (0, 1]`)."""
        a = max(0.0, min(1.0, float(alpha)))
        pos = self.prev_pos_local + a * (self.pos_local - self.prev_pos_local)
        q0 = self.prev_quat_wxyz
        q1 = self.quat_wxyz
        dot = (q0 * q1).sum(dim=-1, keepdim=True)
        q1_aligned = torch.where(dot < 0.0, -q1, q1)
        q_interp = q0 + a * (q1_aligned - q0)
        q_norm = torch.clamp(torch.norm(q_interp, dim=-1, keepdim=True), min=1e-8)
        return pos, q_interp / q_norm

    def reset(
        self,
        env_ids: Optional[torch.Tensor],
        ego_edge_ids: torch.Tensor,
        ego_s_m: torch.Tensor,
        ego_pos_local: torch.Tensor,
        stage: Optional[int] = None,
    ) -> None:
        """Vectorized conflict-free spawning for reset environments with >=1.8m ahead & >=0.8m Euclidean separation."""
        if stage is not None:
            self.stage = int(stage)
        if env_ids is None:
            ids = torch.arange(self.num_envs, device=self.device, dtype=torch.long)
        else:
            ids = env_ids.to(device=self.device, dtype=torch.long).view(-1)
        if ids.numel() == 0:
            return

        self.active[ids] = False
        self.role[ids] = ROLE_INACTIVE
        self.speed[ids] = 0.0
        self.target_speed[ids] = 0.0
        self.dwell_steps_rem[ids] = 0
        self.stall_steps[ids] = 0

        if self.stage <= 0 or self.max_opponents <= 0:
            self._sync_poses(update_prev=False)
            self.prev_pos_local[ids] = self.pos_local[ids]
            self.prev_quat_wxyz[ids] = self.quat_wxyz[ids]
            return

        ds = float(self.graph.ds)
        for env_i in ids.tolist():
            e_ego = int(ego_edge_ids[env_i].item()) % NUM_EDGES
            s_ego = float(ego_s_m[env_i].item())
            ego_xy = ego_pos_local[env_i, :2]
            placed_xy: List[torch.Tensor] = [ego_xy]

            def _try_place(
                slot: int,
                role: int,
                edge_id: int,
                s_cand: float,
                v_init: float,
                v_des: float,
                dwell_steps: int,
            ) -> bool:
                if slot >= self.max_opponents:
                    return False
                turn_b = int(torch.randint(0, 3, (1,)).item())
                rid = edge_id * 3 + turn_b
                edge_end_m = float(self.graph.route_edge_end_idx[rid].item()) * ds
                s_clamped = max(0.50, min(edge_end_m - 1.00, s_cand))
                if edge_id == e_ego and (s_clamped - s_ego) < 1.80:
                    return False
                if s_clamped <= 0.40 or s_clamped >= edge_end_m - 0.95:
                    return False
                pos_c, _, _ = sample_route_pose_3d(
                    self.graph,
                    torch.tensor([rid], device=self.device),
                    torch.tensor([s_clamped], device=self.device),
                )
                xy_c = pos_c[0, :2]
                if bool(in_four_way_junction(xy_c[0:1], xy_c[1:2]).item()):
                    return False
                for p in placed_xy:
                    if float(torch.norm(xy_c - p).item()) < 0.80:
                        return False
                self.active[env_i, slot] = True
                self.role[env_i, slot] = role
                self.edge_ids[env_i, slot] = edge_id
                self.route_ids[env_i, slot] = rid
                self.s_m[env_i, slot] = s_clamped
                self.speed[env_i, slot] = v_init
                self.target_speed[env_i, slot] = v_des
                self.dwell_steps_rem[env_i, slot] = dwell_steps
                placed_xy.append(xy_c)
                return True

            if self.stage == 1:
                # Stage A: 80% temporary stopped hazard (<=5s dwell), 20% clear road
                if float(torch.rand(1).item()) >= 0.20:
                    gap = 2.20 + float(torch.rand(1).item()) * 3.00
                    dwell = int(125 + torch.randint(0, 126, (1,)).item())  # 2.5-5.0s
                    _try_place(0, ROLE_STATIC, e_ego, s_ego + gap, 0.0, 0.35, dwell)
            elif self.stage == 2:
                # Stage B: IDM slow lead car (0.18-0.48 m/s) ahead on Ego's edge
                gap = 1.85 + float(torch.rand(1).item()) * 2.70
                v_des = 0.18 + float(torch.rand(1).item()) * 0.30
                _try_place(0, ROLE_LEAD_IDM, e_ego, s_ego + gap, v_des * 0.8, v_des, 0)
            else:
                # Stage C: Mix 35% temporary stopped hazards + 65% slow IDM lead cars + cross + oncoming
                gap = 1.85 + float(torch.rand(1).item()) * 2.50
                if float(torch.rand(1).item()) < 0.35:
                    dwell = int(125 + torch.randint(0, 101, (1,)).item())  # 2.5-4.5s
                    _try_place(0, ROLE_STATIC, e_ego, s_ego + gap, 0.0, 0.38, dwell)
                else:
                    v_des = 0.15 + float(torch.rand(1).item()) * 0.27
                    _try_place(
                        0, ROLE_LEAD_IDM, e_ego, s_ego + gap, v_des * 0.8, v_des, 0
                    )
                perp_edge = _PERP_EDGES[e_ego][int(torch.randint(0, 2, (1,)).item())]
                perp_rid = perp_edge * 3 + 1
                perp_end_m = float(self.graph.route_edge_end_idx[perp_rid].item()) * ds
                _try_place(
                    1,
                    ROLE_CROSS_TRAFFIC,
                    perp_edge,
                    max(0.60, perp_end_m - 2.60),
                    0.35,
                    0.42,
                    0,
                )
                opp_edge = EDGE_OPPOSITE_PAIR[e_ego]
                opp_rid = opp_edge * 3 + 1
                opp_end_m = float(self.graph.route_edge_end_idx[opp_rid].item()) * ds
                _try_place(
                    2,
                    ROLE_ONCOMING,
                    opp_edge,
                    max(0.60, min(opp_end_m - 1.50, opp_end_m * 0.5)),
                    0.40,
                    0.45,
                    0,
                )

        self._sync_poses(update_prev=False)
        self.prev_pos_local[ids] = self.pos_local[ids]
        self.prev_quat_wxyz[ids] = self.quat_wxyz[ids]

    def advance_kinematics(
        self,
        dt: float,
        opp_go_signals: Optional[torch.Tensor] = None,
    ) -> None:
        """Advance active kinematic opponent trajectories by `dt` (updates `prev_pos_local -> pos_local`)."""
        E, K = self.num_envs, self.max_opponents
        if self.stage <= 0 or not bool(self.active.any().item()):
            return

        ds = float(self.graph.ds)
        rids = self.route_ids.clamp(0, self.graph.route_waypoints.shape[0] - 1)
        wp_idx = torch.clamp(
            (self.s_m / ds).long(),
            torch.zeros_like(rids),
            self.graph.route_lengths[rids] - 1,
        )
        kappa = self.graph.route_curvatures[rids, wp_idx].abs()
        v_curve = torch.clamp(0.60 - 0.20 * kappa, min=0.25, max=0.55)
        v_des = torch.minimum(self.target_speed, v_curve)

        # Decrement temporary static hazard dwell timers; resume driving once timer reaches 0
        still_dwelling = self.dwell_steps_rem > 0
        self.dwell_steps_rem = torch.clamp(self.dwell_steps_rem - 1, min=0)
        if opp_go_signals is not None:
            go_mask = opp_go_signals.to(device=self.device) > 0.5
        else:
            go_mask = torch.ones((E, K), dtype=torch.bool, device=self.device)

        hold_mask = still_dwelling | (~go_mask)
        # Vectorized IDM free-road / brake acceleration
        a_max = 1.2
        v_safe = torch.clamp(v_des, min=0.05)
        idm_accel = a_max * (1.0 - (self.speed / v_safe).pow(4))
        brake_accel = -1.5 * torch.clamp(self.speed / 0.20, 0.0, 1.0)
        accel = torch.where(hold_mask, brake_accel, idm_accel)

        self.speed = torch.where(
            self.active,
            torch.clamp(self.speed + accel * float(dt), min=0.0, max=0.60),
            torch.zeros_like(self.speed),
        )
        self.s_m = torch.where(self.active, self.s_m + self.speed * float(dt), self.s_m)

        # O(1) continuous 3-loop handoffs at route_handoff_idx
        handoff_m = self.graph.route_handoff_idx[rids].to(dtype=torch.float32) * ds
        conn_end_m = (
            self.graph.route_connector_end_idx[rids].to(dtype=torch.float32) * ds
        )
        crossed = self.active & (self.s_m >= handoff_m)
        if bool(crossed.any().item()):
            next_e = self.graph.route_next_edge[rids]
            next_turn = torch.randint(0, 3, (E, K), device=self.device)
            next_rid = next_e * 3 + next_turn
            new_s = torch.clamp(self.s_m - conn_end_m, min=0.0)
            self.edge_ids = torch.where(crossed, next_e, self.edge_ids)
            self.route_ids = torch.where(crossed, next_rid, self.route_ids)
            self.s_m = torch.where(crossed, new_s, self.s_m)

        # Gridlock watchdog: if active & unblocked but stuck < 0.02 m/s for > 200 steps (4.0s), release
        unblocked_stall = self.active & (~hold_mask) & (self.speed < 0.02)
        self.stall_steps = torch.where(
            unblocked_stall, self.stall_steps + 1, torch.zeros_like(self.stall_steps)
        )
        self.speed = torch.where(
            self.stall_steps > 200,
            torch.full_like(self.speed, 0.30),
            self.speed,
        )

        self._sync_poses(update_prev=True)

    def compute_metrics(
        self,
        ego_pos_local: torch.Tensor,
        ego_yaw: torch.Tensor,
        ego_speed: torch.Tensor,
        ego_route_ids: torch.Tensor,
        ego_wp_idx: torch.Tensor,
    ) -> Dict[str, torch.Tensor]:
        """Compute OBB collision and Frenet/RSS/TTC safety metrics against current opponent poses."""
        E = self.num_envs
        in_j = in_four_way_junction(ego_pos_local[:, 0], ego_pos_local[:, 1])
        if self.stage <= 0 or not bool(self.active.any().item()):
            zeros_b = torch.zeros(E, dtype=torch.bool, device=self.device)
            zeros_f = torch.zeros(E, dtype=torch.float32, device=self.device)
            return {
                "opp_in_lane": zeros_b,
                "d_gap_lead": torch.full(
                    (E,), 3.0, dtype=torch.float32, device=self.device
                ),
                "v_lead": ego_speed.clone(),
                "v_rel_lead": zeros_f,
                "ttc_lead": torch.full(
                    (E,), 10.0, dtype=torch.float32, device=self.device
                ),
                "rss_dist": compute_rss_safe_distance(ego_speed, ego_speed),
                "rss_violation_ratio": zeros_f,
                "nearest_opp_lat_signed": zeros_f,
                "is_blocked_by_lead": zeros_b,
                "inter_car_collision": zeros_b,
                "min_inter_car_dist": torch.full(
                    (E,), 100.0, dtype=torch.float32, device=self.device
                ),
            }

        collided, min_dist = compute_obb_collision_2d(
            ego_pos_local[:, :2],
            ego_yaw,
            self.pos_local[..., :2],
            self.travel_yaw,
            self.active,
        )
        metrics = compute_frenet_lead_metrics(
            self.graph,
            ego_pos_local[:, :2],
            ego_route_ids,
            ego_wp_idx,
            ego_speed,
            self.pos_local[..., :2],
            self.travel_yaw,
            self.speed,
            self.active,
            in_j,
        )
        metrics["inter_car_collision"] = collided
        metrics["min_inter_car_dist"] = min_dist
        return metrics

    def step(
        self,
        dt: float,
        ego_pos_local: torch.Tensor,
        ego_yaw: torch.Tensor,
        ego_speed: torch.Tensor,
        ego_route_ids: torch.Tensor,
        ego_wp_idx: torch.Tensor,
        opp_go_signals: Optional[torch.Tensor] = None,
    ) -> Dict[str, torch.Tensor]:
        """Advance active kinematic opponents by `dt` and compute Ego-traffic safety metrics."""
        self.advance_kinematics(dt=dt, opp_go_signals=opp_go_signals)
        return self.compute_metrics(
            ego_pos_local=ego_pos_local,
            ego_yaw=ego_yaw,
            ego_speed=ego_speed,
            ego_route_ids=ego_route_ids,
            ego_wp_idx=ego_wp_idx,
        )

    def build_intersection_agent_states(
        self, env_id: int, ego_state: Dict[str, Any]
    ) -> List[Dict[str, Any]]:
        """Format Ego + active opponents in `env_id` for `IntersectionAdapter.step_multi_agent()`."""
        states: List[Dict[str, Any]] = [ego_state]
        ds = float(self.graph.ds)
        for k in range(self.max_opponents):
            if not bool(self.active[env_id, k].item()):
                continue
            rid = int(self.route_ids[env_id, k].item())
            e_id = int(self.edge_ids[env_id, k].item())
            turn_b = rid % 3
            token = (-1.0, 0.0, 1.0)[turn_b]
            edge_end_m = float(self.graph.route_edge_end_idx[rid].item()) * ds
            dist_to_end = edge_end_m - float(self.s_m[env_id, k].item())
            approaching = -2.2 <= dist_to_end <= 1.8
            states.append(
                {
                    "agent_id": f"traffic_{k}",
                    "active": approaching,
                    "edge_id": e_id,
                    "position": (
                        float(self.pos_local[env_id, k, 0].item()),
                        float(self.pos_local[env_id, k, 1].item()),
                    ),
                    "mission_token": token,
                    "speed": float(self.speed[env_id, k].item()),
                    "dest_junction": EDGE_DEST_JUNCTION[e_id],
                }
            )
        return states

    def build_opponent_intersection_states(
        self, env_id: int
    ) -> Tuple[List[Dict[str, Any]], List[Tuple[int, str, bool]]]:
        """Return `(opp_states, slot_meta)` for live `IntersectionAdapter.step_multi_agent()` arbitration.

        Each `slot_meta` entry is `(slot_idx, agent_id, can_hold_at_stop_bar)`.
        Opponents approaching a stop bar (`0.15 <= dist_to_end <= 1.60 m`) obey red lights,
        while opponents already inside the junction (`-2.20 <= dist_to_end < 0.15 m`) stay
        registered as occupying the box without freezing mid-intersection.
        """
        states: List[Dict[str, Any]] = []
        slot_meta: List[Tuple[int, str, bool]] = []
        ds = float(self.graph.ds)
        for k in range(self.max_opponents):
            aid = f"traffic_{k}"
            if not bool(self.active[env_id, k].item()):
                states.append({"agent_id": aid, "active": False})
                slot_meta.append((k, aid, False))
                continue
            rid = int(self.route_ids[env_id, k].item())
            e_id = int(self.edge_ids[env_id, k].item())
            turn_b = rid % 3
            token = (-1.0, 0.0, 1.0)[turn_b]
            edge_end_m = float(self.graph.route_edge_end_idx[rid].item()) * ds
            dist_to_end = edge_end_m - float(self.s_m[env_id, k].item())
            in_junction_window = -2.20 <= dist_to_end <= 1.60
            can_hold = 0.15 <= dist_to_end <= 1.60
            states.append(
                {
                    "agent_id": aid,
                    "active": in_junction_window,
                    "edge_id": e_id,
                    "position": (
                        float(self.pos_local[env_id, k, 0].item()),
                        float(self.pos_local[env_id, k, 1].item()),
                    ),
                    "mission_token": token,
                    "speed": float(self.speed[env_id, k].item()),
                    "dest_junction": EDGE_DEST_JUNCTION[e_id],
                }
            )
            slot_meta.append((k, aid, can_hold))
        return states, slot_meta


_TRAFFIC_MANAGER: Optional[TrafficManager] = None


def get_traffic_stage_env() -> int:
    try:
        return max(0, int(os.environ.get("ARCPRO_TRAFFIC_STAGE", "0").strip()))
    except ValueError:
        return 0


def get_traffic_manager(
    num_envs: int = 1,
    max_opponents: int = 3,
    stage: Optional[int] = None,
    device: str | torch.device = "cpu",
) -> TrafficManager:
    global _TRAFFIC_MANAGER
    resolved_stage = get_traffic_stage_env() if stage is None else int(stage)
    dev = torch.device(device)
    if (
        _TRAFFIC_MANAGER is None
        or _TRAFFIC_MANAGER.num_envs != int(num_envs)
        or _TRAFFIC_MANAGER.max_opponents != int(max_opponents)
        or _TRAFFIC_MANAGER.device != dev
    ):
        _TRAFFIC_MANAGER = TrafficManager(
            num_envs=num_envs,
            max_opponents=max_opponents,
            stage=resolved_stage,
            device=dev,
        )
    elif stage is not None:
        _TRAFFIC_MANAGER.stage = resolved_stage
    return _TRAFFIC_MANAGER


def advance_traffic_for_step(env: Any) -> None:
    """Advance kinematic opponent targets once at step start (called from ActionManager.process_actions)."""
    cfg_obj = getattr(env, "cfg", None)
    stage = int(getattr(cfg_obj, "traffic_stage", 0) or get_traffic_stage_env())
    if stage <= 0:
        return
    num_envs = int(getattr(env, "num_envs", 1))
    device = getattr(env, "device", "cpu")
    step_dt = float(getattr(env, "step_dt", 0.02))
    tr_mgr = get_traffic_manager(num_envs=num_envs, stage=stage, device=device)
    opp_go = None
    extras = getattr(env, "extras", None)
    if isinstance(extras, dict):
        opp_go = extras.get("_opp_go_signals", None)
    tr_mgr.advance_kinematics(dt=step_dt, opp_go_signals=opp_go)
    if not hasattr(env, "extras") or env.extras is None:
        env.extras = {}
    env.extras["_traffic_kinematics_pending_metrics"] = True
    env.extras["_traffic_substep_idx"] = 0


def apply_traffic_substep_poses(env: Any) -> None:
    """Write linearly interpolated kinematic opponent poses on each physics substep (500 Hz, zero velocity impulses)."""
    cfg_obj = getattr(env, "cfg", None)
    stage = int(getattr(cfg_obj, "traffic_stage", 0) or get_traffic_stage_env())
    if stage <= 0:
        return
    scene = getattr(env, "scene", None)
    env_origins = getattr(scene, "env_origins", None)
    if scene is None or env_origins is None:
        return
    num_envs = int(getattr(env, "num_envs", 1))
    device = getattr(env, "device", "cpu")
    decimation = max(1, int(getattr(cfg_obj, "decimation", 10)))
    extras = getattr(env, "extras", None)
    if not isinstance(extras, dict):
        extras = {}
        env.extras = extras
    substep_idx = int(extras.get("_traffic_substep_idx", 0)) + 1
    extras["_traffic_substep_idx"] = substep_idx
    alpha = min(1.0, float(substep_idx) / float(decimation))

    tr_mgr = get_traffic_manager(num_envs=num_envs, stage=stage, device=device)
    pos_local, quat_wxyz = tr_mgr.get_substep_poses(alpha)
    env_ids_all = torch.arange(num_envs, device=device, dtype=torch.long)
    for k in range(tr_mgr.max_opponents):
        try:
            opp_asset = scene[f"traffic_{k}"]
        except Exception:
            opp_asset = None
        if opp_asset is not None and hasattr(opp_asset, "write_root_pose_to_sim"):
            pos_w = env_origins + pos_local[:, k, :]
            pose_7d = torch.cat([pos_w, quat_wxyz[:, k, :]], dim=-1)
            opp_asset.write_root_pose_to_sim(pose_7d, env_ids=env_ids_all)


sys.modules.setdefault("mdp.traffic_manager", sys.modules[__name__])
sys.modules.setdefault("arcproLab.mdp.traffic_manager", sys.modules[__name__])
