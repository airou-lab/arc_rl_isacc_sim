# Copyright (c) 2022-2024, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Full 3-Loop Continuous Directed Road Graph for M006 Multi-Branch Navigation.

Extracts all 4 physical two-way corridors from `track_boundaries_1x.npz` into
8 directed right-hand-drive lane edges and 24 C1-smooth intersection connector
routes across the two true 4-way intersections (`junction_55` and `junction_18`).

CRITICAL: Zero `isaaclab` or `omni` imports at top level so pure-CPU tests and
offline tooling can load and verify the complete 3-loop graph without Isaac Sim.
"""

from __future__ import annotations

import math
import os
import sys
from typing import Dict, List, Tuple

import numpy as np
import torch
from scipy.spatial import cKDTree

# Canonical graph constants
GRAPH_CACHE_VERSION: int = 2
GRAPH_DS: float = 0.0102826  # Matches M005 1.028 cm waypoint spacing for reward parity
LOOKAHEAD_TAIL_M: float = (
    3.00  # Next-edge tail appended to each route for zero-seam lookahead
)
HANDOFF_PAST_CONNECTOR_M: float = (
    0.50  # Clear distance onto next edge before route handoff
)

NUM_EDGES: int = 8
NUM_TURNS: int = 3  # 0=Left (-1.0), 1=Straight (0.0), 2=Right (+1.0)
NUM_ROUTES: int = NUM_EDGES * NUM_TURNS  # 24 directed maneuvers

JUNCTION_55_CENTER: Tuple[float, float] = (-15.9710, -6.8750)
JUNCTION_18_CENTER: Tuple[float, float] = (-15.9694, +6.8750)

EDGE_NAMES: Tuple[str, ...] = (
    "SPINE_S",  # 0: J18 (South) -> J55 (North), Southbound
    "SPINE_N",  # 1: J55 (North) -> J18 (South), Northbound
    "EAST_CCW",  # 2: J55 (East)  -> J18 (East),  East -> North -> West (M005 loop)
    "EAST_CW",  # 3: J18 (East)  -> J55 (East),  East -> South -> West
    "WEST_CW",  # 4: J55 (West)  -> J18 (West),  West -> North -> East
    "WEST_CCW",  # 5: J18 (West)  -> J55 (West),  West -> South -> East
    "OUTER_CW",  # 6: J18 (North) -> J55 (South), Outer Grand Loop clockwise (incl. 2.5m hill)
    "OUTER_CCW",  # 7: J55 (South) -> J18 (North), Outer Grand Loop counter-clockwise (incl. 2.5m hill)
)

# Destination junction ID per edge: 0 = J55, 1 = J18
EDGE_DEST_JUNCTION: Tuple[int, ...] = (0, 1, 1, 0, 1, 0, 0, 1)
# Paired opposite-direction RHD edge across the double-yellow median
EDGE_OPPOSITE_PAIR: Tuple[int, ...] = (1, 0, 3, 2, 5, 4, 7, 6)

# Outgoing edge lookup: EDGE_TRANSITIONS[in_edge][turn_branch] -> out_edge
# turn_branch: 0 = LEFT (-1.0), 1 = STRAIGHT (0.0), 2 = RIGHT (+1.0)
EDGE_TRANSITIONS: Tuple[Tuple[int, int, int], ...] = (
    (2, 7, 4),  # 0 SPINE_S   @ J55 -> L:EAST_CCW,  S:OUTER_CCW, R:WEST_CW
    (5, 6, 3),  # 1 SPINE_N   @ J18 -> L:WEST_CCW,  S:OUTER_CW,  R:EAST_CW
    (0, 5, 6),  # 2 EAST_CCW  @ J18 -> L:SPINE_S,   S:WEST_CCW,  R:OUTER_CW
    (7, 4, 1),  # 3 EAST_CW   @ J55 -> L:OUTER_CCW, S:WEST_CW,   R:SPINE_N
    (6, 3, 0),  # 4 WEST_CW   @ J18 -> L:OUTER_CW,  S:EAST_CW,   R:SPINE_S
    (1, 2, 7),  # 5 WEST_CCW  @ J55 -> L:SPINE_N,   S:EAST_CCW,  R:OUTER_CCW
    (4, 1, 2),  # 6 OUTER_CW  @ J55 -> L:WEST_CW,   S:SPINE_N,   R:EAST_CCW
    (3, 0, 5),  # 7 OUTER_CCW @ J18 -> L:EAST_CW,   S:SPINE_S,   R:WEST_CCW
)

# Curriculum spawn sampling specification: (edge_id, dist_before_edge_end_m, weight)
# 96% approach runways (2.8m-3.2m upstream of J55 & J18 across all 8 incoming arms, 12% each)
# 4% mid-loop exploration spawns (East hairpin, East CW, West apex, Outer hill approach, 1% each)
MULTI_BRANCH_SPAWN_SPECS: Tuple[Tuple[int, float, float], ...] = (
    (0, 3.00, 0.12),  # SPINE_S approaching J55
    (1, 3.00, 0.12),  # SPINE_N approaching J18
    (2, 3.00, 0.12),  # EAST_CCW approaching J18
    (3, 3.00, 0.12),  # EAST_CW approaching J55
    (4, 3.00, 0.12),  # WEST_CW approaching J18
    (5, 3.00, 0.12),  # WEST_CCW approaching J55
    (6, 3.00, 0.12),  # OUTER_CW approaching J55
    (7, 3.00, 0.12),  # OUTER_CCW approaching J18
    (2, 28.50, 0.01),  # EAST_CCW mid-loop (Leg 2 flat straightaway before C2 hairpin)
    (3, 18.00, 0.01),  # EAST_CW mid-loop (East southbound hairpin)
    (4, 16.50, 0.01),  # WEST_CW mid-loop (West semicircle apex)
    (6, 95.00, 0.01),  # OUTER_CW mid-loop (Outer Grand Loop 3D hill section)
)


def _cluster_yellow_voxels(
    y_pts: np.ndarray, voxel_size: float = 0.12, link_r: float = 0.35
) -> List[np.ndarray]:
    """Voxel-downsample 3D yellow median points and partition into connected components."""
    keys = np.round(y_pts[:, :2] / voxel_size).astype(int)
    _, inv = np.unique(keys, axis=0, return_inverse=True)
    n_vox = int(inv.max()) + 1
    vox = np.zeros((n_vox, 3), dtype=np.float64)
    counts = np.bincount(inv)
    for dim in range(3):
        vox[:, dim] = np.bincount(inv, weights=y_pts[:, dim]) / counts

    tree = cKDTree(vox[:, :2])
    visited = np.zeros(n_vox, dtype=bool)
    comps: List[np.ndarray] = []
    for i in range(n_vox):
        if visited[i]:
            continue
        stack = [i]
        visited[i] = True
        comp = []
        while stack:
            u = stack.pop()
            comp.append(u)
            for v in tree.query_ball_point(vox[u, :2], r=link_r):
                if not visited[v]:
                    visited[v] = True
                    stack.append(v)
        comps.append(vox[comp])
    comps.sort(key=len, reverse=True)
    return comps


def _trace_open_corridor(
    pts_3d: np.ndarray,
    start_hint_xy: np.ndarray,
    end_hint_xy: np.ndarray,
    step_m: float = 0.20,
) -> np.ndarray:
    """Trace an ordered open polyline along a 2D corridor from start_hint to end_hint."""
    pts_xy = pts_3d[:, :2]
    tree = cKDTree(pts_xy)
    j55 = np.asarray(JUNCTION_55_CENTER, dtype=np.float64)
    j18 = np.asarray(JUNCTION_18_CENTER, dtype=np.float64)

    start_idx = int(np.argmin(np.linalg.norm(pts_xy - start_hint_xy, axis=1)))
    end_idx = int(np.argmin(np.linalg.norm(pts_xy - end_hint_xy, axis=1)))

    p_curr = pts_3d[start_idx].copy()
    nbrs = tree.query_ball_point(p_curr[:2], r=0.50)
    nbr_pts = pts_xy[nbrs]
    j_near = (
        j55
        if np.linalg.norm(p_curr[:2] - j55) < np.linalg.norm(p_curr[:2] - j18)
        else j18
    )
    away = p_curr[:2] - j_near
    away /= max(float(np.linalg.norm(away)), 1e-6)
    diffs = nbr_pts - p_curr[:2]
    proj = diffs @ away
    fwd_mask = proj > 0.05
    if np.any(fwd_mask):
        d = diffs[fwd_mask].mean(axis=0)
        d /= max(float(np.linalg.norm(d)), 1e-6)
    else:
        d = away

    path = [p_curr.copy()]
    end_xy = pts_xy[end_idx]

    for _ in range(3000):
        if len(path) > 10 and float(np.linalg.norm(p_curr[:2] - end_xy)) < 0.25:
            path.append(pts_3d[end_idx].copy())
            break

        pred = p_curr[:2] + step_m * d
        nbrs = tree.query_ball_point(pred, r=0.35)
        if not nbrs:
            nbrs = tree.query_ball_point(pred, r=0.60)
        if not nbrs:
            break

        cand = pts_3d[nbrs]
        vecs = cand[:, :2] - p_curr[:2]
        dots = vecs @ d
        dists = np.linalg.norm(vecs, axis=1)
        good = (dots > 0.05) & (dists >= step_m * 0.35) & (dists <= step_m * 1.8)
        if not np.any(good):
            good = dots > 0.01
        if not np.any(good):
            break

        w = np.exp(-(((dists[good] - step_m) / (0.5 * step_m)) ** 2))
        p_next = np.average(cand[good], axis=0, weights=w)

        new_d = p_next[:2] - p_curr[:2]
        norm = float(np.linalg.norm(new_d))
        if norm < 1e-4:
            break
        d = new_d / norm
        p_curr = p_next
        path.append(p_curr.copy())

    return np.asarray(path, dtype=np.float64)


def _resample_and_smooth(
    path_3d: np.ndarray, ds: float = GRAPH_DS, smooth_win: int = 11
) -> np.ndarray:
    """Uniformly resample 3D polyline by 2D arc length with endpoint-preserving smoothing."""
    seg = np.linalg.norm(np.diff(path_3d[:, :2], axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    total_len = float(s[-1])
    n_pts = max(10, int(round(total_len / ds)) + 1)
    s_new = np.linspace(0.0, total_len, n_pts)
    out = np.zeros((n_pts, 3), dtype=np.float64)
    for dim in range(3):
        out[:, dim] = np.interp(s_new, s, path_3d[:, dim])

    if smooth_win > 1 and n_pts > smooth_win * 2:
        half = smooth_win // 2
        kernel = np.ones(smooth_win, dtype=np.float64) / float(smooth_win)
        sm = out.copy()
        for dim in range(3):
            padded = np.pad(out[:, dim], (half, half), mode="edge")
            sm[:, dim] = np.convolve(padded, kernel, mode="valid")
        n_blend = min(25, n_pts // 4)
        blend = np.linspace(0.0, 1.0, n_blend)
        sm[:n_blend] = (1.0 - blend[:, None]) * out[:n_blend] + blend[:, None] * sm[
            :n_blend
        ]
        sm[-n_blend:] = (
            blend[::-1, None] * out[-n_blend:]
            + (1.0 - blend[::-1, None]) * sm[-n_blend:]
        )
        out = sm

    return out


def _trim_endpoints_clear_of_junctions(
    lane_3d: np.ndarray, min_arm_dist: float = 0.92
) -> np.ndarray:
    """Trim start and end of a lane polyline so both ends sit cleanly on straight arms outside junction boxes."""
    j55 = np.asarray(JUNCTION_55_CENTER, dtype=np.float64)
    j18 = np.asarray(JUNCTION_18_CENTER, dtype=np.float64)
    xy = lane_3d[:, :2]
    d55 = np.linalg.norm(xy - j55, axis=1)
    d18 = np.linalg.norm(xy - j18, axis=1)
    clear = (d55 >= min_arm_dist) & (d18 >= min_arm_dist)
    valid_idxs = np.where(clear)[0]
    if len(valid_idxs) < 20:
        return lane_3d
    i0, i1 = int(valid_idxs[0]), int(valid_idxs[-1])
    return lane_3d[i0 : i1 + 1].copy()


def _build_rhd_lane(
    median_3d: np.ndarray,
    y_tree: cKDTree,
    w_tree: cKDTree,
    y_pts_xy: np.ndarray,
    w_pts_xy: np.ndarray,
    ds: float = GRAPH_DS,
) -> np.ndarray:
    """Offset a directed median polyline to the exact Right-Hand-Drive lane centerline."""
    n = len(median_3d)
    tangents = np.zeros((n, 2), dtype=np.float64)
    tangents[1:-1] = median_3d[2:, :2] - median_3d[:-2, :2]
    tangents[0] = median_3d[1, :2] - median_3d[0, :2]
    tangents[-1] = median_3d[-1, :2] - median_3d[-2, :2]
    tangents /= np.maximum(np.linalg.norm(tangents, axis=1, keepdims=True), 1e-8)

    # Right perpendicular (90 deg CW from forward tangent): (ty, -tx)
    right_n = np.stack([tangents[:, 1], -tangents[:, 0]], axis=1)
    lane_xy = median_3d[:, :2] + 0.210 * right_n

    # Refine to exact midpoint between local yellow median and right white boundary
    dy, yi = y_tree.query(lane_xy)
    dw, wi = w_tree.query(lane_xy)
    good_lane = (dy + dw >= 0.35) & (dy + dw <= 0.50) & (dy > 0.08) & (dw > 0.08)
    mid_xy = 0.5 * (y_pts_xy[yi] + w_pts_xy[wi])
    lane_xy = np.where(good_lane[:, None], mid_xy, lane_xy)

    lane_3d = np.column_stack([lane_xy, median_3d[:, 2]])
    lane_3d = _trim_endpoints_clear_of_junctions(lane_3d, min_arm_dist=0.92)
    return _resample_and_smooth(lane_3d, ds=ds, smooth_win=15)


def _endpoint_tangent(pts_xy: np.ndarray, at_end: bool, span: int = 12) -> np.ndarray:
    """Compute a clean unit tangent at the start or end of a polyline over ~12cm."""
    k = min(span, len(pts_xy) - 1)
    vec = (pts_xy[-1] - pts_xy[-1 - k]) if at_end else (pts_xy[k] - pts_xy[0])
    return vec / max(float(np.linalg.norm(vec)), 1e-8)


def _build_c1_connector(
    p0_3d: np.ndarray,
    t0: np.ndarray,
    p1_3d: np.ndarray,
    t1: np.ndarray,
    turn_branch: int,
    ds: float = GRAPH_DS,
) -> np.ndarray:
    """Build a C1-smooth 3D intersection connector (0=Left, 1=Straight, 2=Right).

    Caps circular fillet radii (Left <= 0.82m, Right <= 0.65m) so the car stays
    straight in its lane until clearing the yellow median tip, guaranteeing zero
    yellow/white boundary violations and drivable curvature on all 24 maneuvers.
    """
    p0_xy = p0_3d[:2]
    p1_xy = p1_3d[:2]
    t0 = t0 / max(float(np.linalg.norm(t0)), 1e-8)
    t1 = t1 / max(float(np.linalg.norm(t1)), 1e-8)

    def _hermite() -> np.ndarray:
        dist = float(np.linalg.norm(p1_xy - p0_xy))
        n = max(8, int(round(dist / ds)) + 1)
        u = np.linspace(0.0, 1.0, n)
        h00 = 2.0 * u**3 - 3.0 * u**2 + 1.0
        h10 = u**3 - 2.0 * u**2 + u
        h01 = -2.0 * u**3 + 3.0 * u**2
        h11 = u**3 - u**2
        return (
            h00[:, None] * p0_xy
            + h10[:, None] * (dist * t0)
            + h01[:, None] * p1_xy
            + h11[:, None] * (dist * t1)
        )

    if turn_branch == 1:
        xy = _hermite()
    else:
        # Solve p0 + a*t0 = p1 - b_back*t1 => [t0, t1] @ [a, b_back] = p1 - p0
        mat = np.column_stack([t0, t1])
        det = float(np.linalg.det(mat))
        if abs(det) < 1e-4:
            xy = _hermite()
        else:
            a, b_back = np.linalg.solve(mat, p1_xy - p0_xy)
            a, b_back = float(a), float(b_back)
            max_fillet = 0.82 if turn_branch == 0 else 0.65
            l_fillet = min(a, b_back, max_fillet)
            if l_fillet < 0.35 or a <= 0.0 or b_back <= 0.0:
                xy = _hermite()
            else:
                q_pt = p0_xy + a * t0
                arc_start = q_pt - l_fillet * t0
                arc_end = q_pt + l_fillet * t1

                cross = float(t0[0] * t1[1] - t0[1] * t1[0])
                dot = float(np.clip(np.dot(t0, t1), -1.0, 1.0))
                dtheta = math.atan2(cross, dot)
                radius = l_fillet / max(math.tan(abs(dtheta) / 2.0), 1e-4)
                n_in = (
                    np.array([-t0[1], t0[0]])
                    if dtheta > 0
                    else np.array([t0[1], -t0[0]])
                )
                center = arc_start + radius * n_in

                th0 = math.atan2(arc_start[1] - center[1], arc_start[0] - center[0])
                th1 = th0 + dtheta

                parts: List[np.ndarray] = []
                stub_in = float(np.linalg.norm(arc_start - p0_xy))
                if stub_in > 1e-3:
                    n_in_pts = max(2, int(round(stub_in / ds)))
                    u = np.linspace(0.0, 1.0, n_in_pts, endpoint=False)
                    parts.append(p0_xy + u[:, None] * (arc_start - p0_xy))

                arc_len = radius * abs(dtheta)
                n_arc = max(12, int(round(arc_len / ds)))
                stub_out = float(np.linalg.norm(p1_xy - arc_end))
                ths = np.linspace(th0, th1, n_arc, endpoint=(stub_out <= 1e-3))
                parts.append(
                    np.column_stack(
                        [
                            center[0] + radius * np.cos(ths),
                            center[1] + radius * np.sin(ths),
                        ]
                    )
                )

                if stub_out > 1e-3:
                    n_out_pts = max(2, int(round(stub_out / ds)) + 1)
                    u = np.linspace(0.0, 1.0, n_out_pts)
                    parts.append(arc_end + u[:, None] * (p1_xy - arc_end))
                xy = np.vstack(parts)

    # Interpolate Z linearly across intersection interior (~0.0m)
    z_interp = np.linspace(float(p0_3d[2]), float(p1_3d[2]), len(xy))
    conn_3d = np.column_stack([xy, z_interp])
    # Re-sample strictly to uniform GRAPH_DS without rounding corners
    seg = np.linalg.norm(np.diff(conn_3d[:, :2], axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(s[-1])
    n_u = max(8, int(round(total / ds)) + 1)
    s_u = np.linspace(0.0, total, n_u)
    res = np.zeros((n_u, 3), dtype=np.float64)
    for dim in range(3):
        res[:, dim] = np.interp(s_u, s, conn_3d[:, dim])
    return res


def _compute_wp_yaw_and_kappa(pts_xy: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Compute canonical IsaacLab `wp_yaw = wrap(tangent_yaw + pi)` and signed curvature `kappa`."""
    n = len(pts_xy)
    dxy = np.zeros((n, 2), dtype=np.float64)
    dxy[1:-1] = pts_xy[2:] - pts_xy[:-2]
    dxy[0] = pts_xy[1] - pts_xy[0]
    dxy[-1] = pts_xy[-1] - pts_xy[-2]
    tan_yaw = np.arctan2(dxy[:, 1], dxy[:, 0])
    wp_yaw = np.arctan2(np.sin(tan_yaw + np.pi), np.cos(tan_yaw + np.pi))

    # Smooth curvature over a 9-point (~9cm) chord to avoid finite-difference jitter
    win = min(4, max(1, (n - 1) // 4))
    kappa = np.zeros(n, dtype=np.float64)
    seg = np.linalg.norm(np.diff(pts_xy, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    for i in range(n):
        i0 = max(0, i - win)
        i1 = min(n - 1, i + win)
        ds_span = float(s[i1] - s[i0])
        if ds_span > 1e-4:
            dyaw = float(tan_yaw[i1] - tan_yaw[i0])
            dyaw = math.atan2(math.sin(dyaw), math.cos(dyaw))
            kappa[i] = dyaw / ds_span
    return wp_yaw.astype(np.float32), np.clip(kappa, -3.0, 3.0).astype(np.float32)


def build_three_loop_graph_arrays(
    bounds_path: str, ds: float = GRAPH_DS
) -> Dict[str, np.ndarray]:
    """Extract all 8 directed lanes, 24 smooth routes, and 12 verified 3D spawns from `track_boundaries_1x.npz`."""
    data = np.load(bounds_path)
    y_pts = data["yellow"]
    w_pts = data["white"]
    y_tree = cKDTree(y_pts[:, :2])
    w_tree = cKDTree(w_pts[:, :2])

    comps = _cluster_yellow_voxels(y_pts)
    if len(comps) < 4:
        raise RuntimeError(
            f"Expected 4 yellow corridor components in {bounds_path}, found {len(comps)}."
        )

    # Identify the 4 components robustly by bounding-box geometry (invariant to voxel counts)
    def _classify(comp_list: List[np.ndarray]) -> Dict[str, np.ndarray]:
        found: Dict[str, np.ndarray] = {}
        for c in comp_list[:4]:
            xmin, xmax = float(c[:, 0].min()), float(c[:, 0].max())
            if xmax > 5.0:
                found["OUTER"] = c
            elif xmin < -25.0:
                found["WEST"] = c
            elif xmax > -10.0:
                found["EAST"] = c
            else:
                found["SPINE"] = c
        if len(found) != 4:
            raise RuntimeError(
                f"Failed to classify 4 corridors; found keys={sorted(found.keys())}"
            )
        return found

    cmap = _classify(comps)
    corridor_hints = {
        "SPINE": (np.array([-15.97, +6.0]), np.array([-15.97, -6.0])),
        "EAST": (np.array([-15.20, -6.88]), np.array([-15.20, +6.88])),
        "WEST": (np.array([-16.80, -6.88]), np.array([-16.80, +6.88])),
        "OUTER": (np.array([-15.97, +7.60]), np.array([-15.97, -7.60])),
    }

    raw_lanes: Dict[Tuple[str, int], np.ndarray] = {}
    for cname, (ps, pe) in corridor_hints.items():
        med = _trace_open_corridor(cmap[cname], ps, pe, step_m=0.20)
        med_rs = _resample_and_smooth(med, ds=0.02, smooth_win=9)
        raw_lanes[(cname, 0)] = _build_rhd_lane(
            med_rs, y_tree, w_tree, y_pts[:, :2], w_pts[:, :2], ds=ds
        )
        raw_lanes[(cname, 1)] = _build_rhd_lane(
            med_rs[::-1].copy(), y_tree, w_tree, y_pts[:, :2], w_pts[:, :2], ds=ds
        )

    edge_pts_3d: List[np.ndarray] = [
        raw_lanes[("SPINE", 0)],  # 0: SPINE_S
        raw_lanes[("SPINE", 1)],  # 1: SPINE_N
        raw_lanes[("EAST", 0)],  # 2: EAST_CCW
        raw_lanes[("EAST", 1)],  # 3: EAST_CW
        raw_lanes[("WEST", 0)],  # 4: WEST_CW
        raw_lanes[("WEST", 1)],  # 5: WEST_CCW
        raw_lanes[("OUTER", 0)],  # 6: OUTER_CW
        raw_lanes[("OUTER", 1)],  # 7: OUTER_CCW
    ]

    tail_pts = max(50, int(round(LOOKAHEAD_TAIL_M / ds)))
    handoff_pts = max(15, int(round(HANDOFF_PAST_CONNECTOR_M / ds)))

    route_polylines: List[np.ndarray] = []
    route_kappas: List[np.ndarray] = []
    route_lengths = np.zeros(NUM_ROUTES, dtype=np.int64)
    route_edge_end_idx = np.zeros(NUM_ROUTES, dtype=np.int64)
    route_connector_end_idx = np.zeros(NUM_ROUTES, dtype=np.int64)
    route_handoff_idx = np.zeros(NUM_ROUTES, dtype=np.int64)
    route_next_edge = np.zeros(NUM_ROUTES, dtype=np.int64)
    route_zs: List[np.ndarray] = []
    route_pitches: List[np.ndarray] = []

    for e_in in range(NUM_EDGES):
        pts_in = edge_pts_3d[e_in]
        t_in = _endpoint_tangent(pts_in[:, :2], at_end=True)
        for turn_b in range(NUM_TURNS):
            rid = e_in * NUM_TURNS + turn_b
            e_out = EDGE_TRANSITIONS[e_in][turn_b]
            pts_out = edge_pts_3d[e_out]
            t_out = _endpoint_tangent(pts_out[:, :2], at_end=False)

            conn_3d = _build_c1_connector(
                pts_in[-1], t_in, pts_out[0], t_out, turn_branch=turn_b, ds=ds
            )
            # Concatenate: edge_in + connector[1:-1] + next_edge[:tail_pts]
            tail_slice = pts_out[: min(tail_pts, len(pts_out))]
            full_3d = np.vstack([pts_in, conn_3d[1:-1], tail_slice])
            wp_yaw, kappa = _compute_wp_yaw_and_kappa(full_3d[:, :2])

            # Smooth wheelbase-scale climb angle alpha (k=16 WPs ~ 0.33m total span)
            n_pts = len(full_3d)
            idx_arr = np.arange(n_pts)
            k_chord = 16
            i_prev = np.clip(idx_arr - k_chord, 0, n_pts - 1)
            i_next = np.clip(idx_arr + k_chord, 0, n_pts - 1)
            dz = full_3d[i_next, 2] - full_3d[i_prev, 2]
            dxy_norm = np.linalg.norm(
                full_3d[i_next, :2] - full_3d[i_prev, :2], axis=1
            )
            pitch_arr = np.arctan2(dz, np.maximum(dxy_norm, 1e-4)).astype(np.float32)

            edge_end = len(pts_in) - 1
            conn_end = len(pts_in) + len(conn_3d) - 2
            handoff = min(conn_end + handoff_pts, len(full_3d) - 1)

            wps_3 = np.column_stack([full_3d[:, 0], full_3d[:, 1], wp_yaw]).astype(
                np.float32
            )
            route_polylines.append(wps_3)
            route_kappas.append(kappa)
            route_zs.append(full_3d[:, 2].astype(np.float32))
            route_pitches.append(pitch_arr)
            route_lengths[rid] = len(full_3d)
            route_edge_end_idx[rid] = edge_end
            route_connector_end_idx[rid] = conn_end
            route_handoff_idx[rid] = handoff
            route_next_edge[rid] = e_out

    max_len = int(route_lengths.max())
    padded_wps = np.zeros((NUM_ROUTES, max_len, 3), dtype=np.float32)
    padded_kappa = np.zeros((NUM_ROUTES, max_len), dtype=np.float32)
    padded_z = np.zeros((NUM_ROUTES, max_len), dtype=np.float32)
    padded_pitch = np.zeros((NUM_ROUTES, max_len), dtype=np.float32)
    for rid in range(NUM_ROUTES):
        L = int(route_lengths[rid])
        padded_wps[rid, :L] = route_polylines[rid]
        padded_wps[rid, L:] = route_polylines[rid][-1]
        padded_kappa[rid, :L] = route_kappas[rid]
        padded_kappa[rid, L:] = 0.0
        padded_z[rid, :L] = route_zs[rid]
        padded_z[rid, L:] = route_zs[rid][-1]
        padded_pitch[rid, :L] = route_pitches[rid]
        padded_pitch[rid, L:] = 0.0

    # Extract verified 3D curriculum spawns (x, y, z, phys_yaw, edge_id, weight)
    spawn_rows: List[List[float]] = []
    for e_id, dist_before_end, weight in MULTI_BRANCH_SPAWN_SPECS:
        pts_e = edge_pts_3d[e_id]
        idx_back = int(round(dist_before_end / ds))
        idx = max(20, min(len(pts_e) - 20, len(pts_e) - 1 - idx_back))
        p = pts_e[idx]
        dxy = pts_e[min(len(pts_e) - 1, idx + 5), :2] - pts_e[max(0, idx - 5), :2]
        # Match SECTOR_DEFS convention: spawn_yaw == tangent_yaw (obs_yaw = spawn_yaw + pi == wp_yaw)
        tan_y = math.atan2(float(dxy[1]), float(dxy[0]))
        spawn_rows.append(
            [
                float(p[0]),
                float(p[1]),
                float(p[2]),
                float(tan_y),
                float(e_id),
                float(weight),
            ]
        )
    spawns_arr = np.asarray(spawn_rows, dtype=np.float32)

    return {
        "version": np.array([GRAPH_CACHE_VERSION], dtype=np.int64),
        "ds": np.array([ds], dtype=np.float32),
        "route_waypoints": padded_wps,
        "route_curvatures": padded_kappa,
        "route_z": padded_z,
        "route_pitch": padded_pitch,
        "route_lengths": route_lengths,
        "route_edge_end_idx": route_edge_end_idx,
        "route_connector_end_idx": route_connector_end_idx,
        "route_handoff_idx": route_handoff_idx,
        "route_next_edge": route_next_edge,
        "spawns": spawns_arr,
    }


class ThreeLoopGraph:
    """Device-resident 3-Loop Directed Road Graph tensors for vectorized 48-env RL."""

    def __init__(
        self, arrays: Dict[str, np.ndarray], device: str | torch.device = "cpu"
    ):
        self.device = torch.device(device)
        self.ds: float = float(arrays["ds"][0])
        self.route_waypoints = torch.tensor(
            arrays["route_waypoints"], device=self.device, dtype=torch.float32
        ).contiguous()
        self.route_waypoints_xy = self.route_waypoints[:, :, :2].contiguous()
        self.route_curvatures = torch.tensor(
            arrays["route_curvatures"], device=self.device, dtype=torch.float32
        ).contiguous()
        if "route_z" in arrays:
            self.route_z = torch.tensor(
                arrays["route_z"], device=self.device, dtype=torch.float32
            ).contiguous()
        else:
            self.route_z = torch.zeros_like(self.route_curvatures)
        if "route_pitch" in arrays:
            self.route_pitch = torch.tensor(
                arrays["route_pitch"], device=self.device, dtype=torch.float32
            ).contiguous()
        else:
            self.route_pitch = torch.zeros_like(self.route_curvatures)
        self.route_lengths = torch.tensor(
            arrays["route_lengths"], device=self.device, dtype=torch.long
        ).contiguous()
        self.route_edge_end_idx = torch.tensor(
            arrays["route_edge_end_idx"], device=self.device, dtype=torch.long
        ).contiguous()
        self.route_connector_end_idx = torch.tensor(
            arrays["route_connector_end_idx"], device=self.device, dtype=torch.long
        ).contiguous()
        self.route_handoff_idx = torch.tensor(
            arrays["route_handoff_idx"], device=self.device, dtype=torch.long
        ).contiguous()
        self.route_next_edge = torch.tensor(
            arrays["route_next_edge"], device=self.device, dtype=torch.long
        ).contiguous()
        self.spawns = torch.tensor(
            arrays["spawns"], device=self.device, dtype=torch.float32
        ).contiguous()
        # Cumulative probability thresholds for spawn sampling
        w = self.spawns[:, 5]
        self.spawn_cdf = torch.cumsum(w / torch.clamp(w.sum(), min=1e-8), dim=0)


def sample_route_pose_3d(
    graph: ThreeLoopGraph,
    route_ids: torch.Tensor,
    s_m: torch.Tensor,
    h_origin: float = 0.077,
) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
    """Sample smooth 3D pose `(pos_local_3d, quat_wxyz, travel_yaw)` along `graph` routes.

    Returns `+X` nose-forward orientation (`travel_yaw = wrap(wp_yaw - pi)`) with right-handed
    Z-up climb pitch `theta_y = -alpha` (`q = q_z(yaw) * q_y(-alpha)`) and road-normal lift
    `h_origin` (`0.077 m` wheel-bottom to chassis origin). Supports arbitrary tensor batch shapes.
    """
    orig_shape = route_ids.shape
    rids = route_ids.reshape(-1).long().clamp(0, NUM_ROUTES - 1)
    max_idx = (graph.route_lengths[rids] - 1).to(dtype=torch.float32)
    idx_f = torch.clamp(
        s_m.reshape(-1).to(device=graph.device, dtype=torch.float32) / graph.ds,
        min=torch.zeros_like(max_idx),
        max=max_idx,
    )
    i0 = torch.floor(idx_f).long()
    i1 = torch.minimum(i0 + 1, graph.route_lengths[rids] - 1)
    frac = idx_f - i0.to(dtype=torch.float32)

    wp0 = graph.route_waypoints[rids, i0]
    wp1 = graph.route_waypoints[rids, i1]
    x = wp0[:, 0] + frac * (wp1[:, 0] - wp0[:, 0])
    y = wp0[:, 1] + frac * (wp1[:, 1] - wp0[:, 1])

    z0 = graph.route_z[rids, i0]
    z1 = graph.route_z[rids, i1]
    z = z0 + frac * (z1 - z0)

    p0 = graph.route_pitch[rids, i0]
    p1 = graph.route_pitch[rids, i1]
    alpha = p0 + frac * (p1 - p0)

    # Convert legacy rear-wing wp_yaw to +X nose-forward travel heading with circular interpolation
    y0 = wp0[:, 2] - math.pi
    y1 = wp1[:, 2] - math.pi
    dyaw = torch.atan2(torch.sin(y1 - y0), torch.cos(y1 - y0))
    travel_yaw = torch.atan2(
        torch.sin(y0 + frac * dyaw), torch.cos(y0 + frac * dyaw)
    )

    # Road surface normal for climb angle alpha along travel_yaw (roll = 0)
    sin_a = torch.sin(alpha)
    cos_a = torch.cos(alpha)
    cos_y = torch.cos(travel_yaw)
    sin_y = torch.sin(travel_yaw)
    px = x + h_origin * (-sin_a * cos_y)
    py = y + h_origin * (-sin_a * sin_y)
    pz = z + h_origin * cos_a

    # Compose q = q_z(travel_yaw) * q_y(theta_y = -alpha) in WXYZ
    theta_y = -alpha
    cy = torch.cos(0.5 * travel_yaw)
    sy = torch.sin(0.5 * travel_yaw)
    cp = torch.cos(0.5 * theta_y)
    sp = torch.sin(0.5 * theta_y)
    qw = cy * cp
    qx = -sy * sp
    qy = cy * sp
    qz = sy * cp

    pos_3d = torch.stack([px, py, pz], dim=-1).view(*orig_shape, 3)
    quat = torch.stack([qw, qx, qy, qz], dim=-1).view(*orig_shape, 4)
    return pos_3d, quat, travel_yaw.view(*orig_shape)


_THREE_LOOP_GRAPH_CACHE: Dict[str, ThreeLoopGraph] = {}


def load_three_loop_graph(
    device: str | torch.device = "cpu",
    bounds_path: str | None = None,
    cache_path: str | None = None,
    force_rebuild: bool = False,
) -> ThreeLoopGraph:
    """Load or deterministically build and cache the 3-Loop Directed Road Graph on `device`."""
    dev_key = str(torch.device(device))
    if not force_rebuild and dev_key in _THREE_LOOP_GRAPH_CACHE:
        return _THREE_LOOP_GRAPH_CACHE[dev_key]

    mdp_dir = os.path.dirname(os.path.abspath(__file__))
    if bounds_path is None:
        bounds_path = os.path.join(mdp_dir, "track_boundaries_1x.npz")
    if cache_path is None:
        cache_path = os.path.join(mdp_dir, "track_graph_3loop.npz")

    arrays: Dict[str, np.ndarray] | None = None
    if not force_rebuild and os.path.isfile(cache_path) and os.path.isfile(bounds_path):
        try:
            src_mtime = max(
                os.path.getmtime(bounds_path),
                os.path.getmtime(os.path.abspath(__file__)),
            )
            if os.path.getmtime(cache_path) >= src_mtime:
                loaded = np.load(cache_path)
                if (
                    "version" in loaded
                    and int(loaded["version"][0]) == GRAPH_CACHE_VERSION
                    and "route_waypoints" in loaded
                    and "route_z" in loaded
                    and "route_pitch" in loaded
                    and "spawns" in loaded
                ):
                    arrays = {k: loaded[k] for k in loaded.files}
        except Exception:
            arrays = None

    if arrays is None:
        arrays = build_three_loop_graph_arrays(bounds_path, ds=GRAPH_DS)
        try:
            np.savez_compressed(cache_path, **arrays)
        except Exception:
            pass

    graph = ThreeLoopGraph(arrays, device=device)
    _THREE_LOOP_GRAPH_CACHE[dev_key] = graph
    return graph


sys.modules.setdefault("mdp.track_graph", sys.modules[__name__])
sys.modules.setdefault("arcproLab.mdp.track_graph", sys.modules[__name__])
