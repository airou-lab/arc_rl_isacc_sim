"""High-density photorealistic 3DGS scenery & track synthesis for NuRec preview (M009).

CRITICAL: Zero top-level `isaaclab`, `omni`, `pxr`, `carb`, or `msgpack` imports so
pure-CPU tests and offline tooling execute cleanly without Isaac Sim.
"""

from __future__ import annotations

import math
import os
import sys
from typing import Any

import numpy as np
from scipy.spatial import cKDTree

_ARCPRO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _ARCPRO_DIR not in sys.path:
    sys.path.insert(0, _ARCPRO_DIR)

from mdp.nurec_utils import rgb_to_sh_dc  # noqa: E402
from mdp.track_graph import (  # noqa: E402
    JUNCTION_18_CENTER,
    JUNCTION_55_CENTER,
    NUM_EDGES,
    ThreeLoopGraph,
    build_three_loop_graph_arrays,
    load_three_loop_graph,
)


def _slope_quats(yaw: np.ndarray, pitch: np.ndarray) -> np.ndarray:
    cy, sy = np.cos(0.5 * yaw), np.sin(0.5 * yaw)
    cp, sp = np.cos(-0.5 * pitch), np.sin(-0.5 * pitch)
    q = np.stack([cy * cp, -sy * sp, cy * sp, sy * cp], axis=1)
    return (q / np.maximum(np.linalg.norm(q, axis=1, keepdims=True), 1e-8)).astype(np.float32)


def _chunk(
    pos: np.ndarray, rot: np.ndarray, scale_xyz: np.ndarray | tuple[float, float, float], opacity: float, rgb: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    n = pos.shape[0]
    p = min(max(float(opacity), 1e-5), 1.0 - 1e-5)
    scl_arr = np.asarray(scale_xyz, dtype=np.float32)
    scl = np.broadcast_to(np.log(np.maximum(scl_arr, 1e-4)), (n, 3)).copy()
    den = np.full((n, 1), math.log(p / (1.0 - p)), dtype=np.float32)
    alb = rgb_to_sh_dc(np.clip(rgb, 0.0, 1.0).astype(np.float32))
    return pos.astype(np.float32), rot.astype(np.float32), scl, den, alb


def _synthesize_trees(
    meadow_xy: np.ndarray, d_road: np.ndarray, j55: np.ndarray, j18: np.ndarray, rng: np.random.Generator,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Sample well-spaced 3D pine/oak trees strictly >= 2.2 m clear of all lanes & intersections."""
    cand_mask = (d_road >= 2.2) & (np.linalg.norm(meadow_xy - j55, axis=1) >= 3.2) & (np.linalg.norm(meadow_xy - j18, axis=1) >= 3.2)
    cands = meadow_xy[cand_mask]
    if len(cands) == 0:
        emp3, emp4 = np.zeros((0, 3), dtype=np.float32), np.zeros((0, 4), dtype=np.float32)
        return emp3, emp4, emp3, emp3, emp3, emp4, emp3, emp3
    perm = rng.permutation(len(cands))
    centers: list[np.ndarray] = []
    for idx in perm:
        pt = cands[idx]
        if all(float(np.linalg.norm(pt - c)) >= 3.2 for c in centers):
            centers.append(pt)
            if len(centers) >= 85:
                break
    tr_p, tr_s, tr_c, lf_p, lf_s, lf_c = [], [], [], [], [], []
    for cxy in centers:
        h = float(rng.uniform(2.0, 3.8))
        r_cr = float(rng.uniform(0.75, 1.25))
        n_tk = 7
        tz = np.linspace(0.05, h * 0.42, n_tk)
        t_pos = np.column_stack([np.full(n_tk, cxy[0]), np.full(n_tk, cxy[1]), tz])
        tr_p.append(t_pos)
        tr_s.append(np.tile([0.09, 0.09, h * 0.08], (n_tk, 1)))
        tr_c.append(np.array([0.23, 0.16, 0.10], dtype=np.float32) + rng.uniform(-0.03, 0.03, (n_tk, 3)))

        n_lf = 175
        u = rng.uniform(0.0, 1.0, n_lf)
        ang = rng.uniform(0.0, 2.0 * math.pi, n_lf)
        elev = u * h * 0.72 + h * 0.28
        rad = r_cr * (1.0 - 0.65 * u) * rng.uniform(0.25, 1.05, n_lf)
        l_pos = np.column_stack([cxy[0] + rad * np.cos(ang), cxy[1] + rad * np.sin(ang), elev])
        shade = np.clip(0.38 + 0.62 * u + rng.uniform(-0.12, 0.12, n_lf), 0.20, 1.15)[:, None]
        base_leaf = np.array([0.14, 0.28, 0.08], dtype=np.float32) * shade + rng.uniform(-0.025, 0.025, (n_lf, 3))
        lf_p.append(l_pos)
        lf_s.append(rng.uniform(0.11, 0.20, (n_lf, 3)))
        lf_c.append(base_leaf)
    tr_pa, lf_pa = np.vstack(tr_p), np.vstack(lf_p)
    q_tr = np.tile(np.array([[1.0, 0.0, 0.0, 0.0]], dtype=np.float32), (len(tr_pa), 1))
    q_lf = np.tile(np.array([[1.0, 0.0, 0.0, 0.0]], dtype=np.float32), (len(lf_pa), 1))
    return (
        tr_pa, q_tr, np.vstack(tr_s), np.vstack(tr_c),
        lf_pa, q_lf, np.vstack(lf_s), np.vstack(lf_c),
    )


def synthesize_photoreal_track_gaussians(
    npz_path: str, voxel_size: float = 0.018, asphalt_step: float = 0.055, seed: int = 42,
) -> dict[str, Any]:
    """Synthesize dense, crisp 3DGS track surfels + grass meadow + 3D embankments + trees."""
    try:
        from nurec_track_builder import voxel_downsample_3d
    except ImportError:
        from arcproLab.scripts.nurec_track_builder import voxel_downsample_3d

    rng = np.random.default_rng(seed)
    data = np.load(npz_path)
    y_raw, w_raw, g_raw = data["yellow"], data["white"], data["gate"]
    default_npz = os.path.join(_ARCPRO_DIR, "mdp", "track_boundaries_1x.npz")
    graph = (
        load_three_loop_graph(device="cpu", bounds_path=npz_path)
        if os.path.abspath(npz_path) == os.path.abspath(default_npz)
        else ThreeLoopGraph(build_three_loop_graph_arrays(npz_path), device="cpu")
    )

    step = max(1, int(round(min(0.065, float(asphalt_step)) / graph.ds)))
    lane_offs = (-0.19, -0.145, -0.10, -0.055, -0.015, 0.025, 0.065, 0.105, 0.145, 0.185)
    centers, quats_l, asp_p_l, asp_r_l, asp_c_l, curb_p_l, curb_r_l, berm_p_l, berm_r_l = [], [], [], [], [], [], [], [], []
    q_id = np.array([[1.0, 0.0, 0.0, 0.0]], dtype=np.float32)

    for eid in range(NUM_EDGES):
        rid = eid * 3 + 1
        end = int(graph.route_edge_end_idx[rid])
        idx = np.arange(0, end + 1, step, dtype=np.int64)
        if idx[-1] != end:
            idx = np.append(idx, end)
        xy = graph.route_waypoints[rid, idx, :2].cpu().numpy().astype(np.float64)
        z = graph.route_z[rid, idx].cpu().numpy().astype(np.float64)
        pitch = graph.route_pitch[rid, idx].cpu().numpy().astype(np.float64)
        dxy = np.gradient(xy, axis=0) if len(xy) >= 2 else np.array([[1.0, 0.0]])
        tang = dxy / np.maximum(np.linalg.norm(dxy, axis=1, keepdims=True), 1e-8)
        right_n = np.stack([tang[:, 1], -tang[:, 0]], axis=1)
        quats = _slope_quats(np.arctan2(tang[:, 1], tang[:, 0]), pitch)
        centers.append(np.column_stack([xy, z]))
        quats_l.append(quats)

        for off in lane_offs:
            pxy = xy + off * right_n
            asp_p_l.append(np.column_stack([pxy + rng.uniform(-0.012, 0.012, pxy.shape), z - 0.004]))
            asp_r_l.append(quats)
            wear = -0.025 if abs(abs(off) - 0.08) < 0.035 else 0.0
            agg = 0.014 * np.sin(9.7 * pxy[:, 0] + 6.3 * pxy[:, 1]) * np.cos(7.1 * pxy[:, 1] - 8.9 * pxy[:, 0])
            base = np.array([0.195, 0.195, 0.205], dtype=np.float32) + wear + agg[:, None]
            asp_c_l.append(base + rng.uniform(-0.030, 0.030, (len(pxy), 1)) + rng.uniform(-0.007, 0.007, (len(pxy), 3)))

        for off in (0.28, 0.35, 0.42):
            curb_p_l.append(np.column_stack([xy + off * right_n, z + 0.002]))
            curb_r_l.append(quats)

        hi_m = z > 0.10
        if np.any(hi_m):
            for boff, zfrac in ((0.55, 0.85), (0.82, 0.58), (1.12, 0.30), (1.42, 0.06)):
                bp = np.column_stack([xy[hi_m] + boff * right_n[hi_m], z[hi_m] * zfrac - 0.02])
                berm_p_l.append(bp)
                berm_r_l.append(quats[hi_m])

    centers_3d, quats_all = np.vstack(centers), np.vstack(quats_l)
    center_tree_3d = cKDTree(centers_3d)
    road_tree_2d = cKDTree(centers_3d[:, :2])
    j55, j18 = np.asarray(JUNCTION_55_CENTER, dtype=np.float64), np.asarray(JUNCTION_18_CENTER, dtype=np.float64)

    def _clear_road_mask(pts_xy: np.ndarray, min_d_road: float = 0.28, min_d_jct: float = 1.25) -> np.ndarray:
        dr, _ = road_tree_2d.query(pts_xy)
        return (dr >= min_d_road) & (np.linalg.norm(pts_xy - j55, axis=1) >= min_d_jct) & (np.linalg.norm(pts_xy - j18, axis=1) >= min_d_jct)

    curb_all, curb_r_all = np.vstack(curb_p_l), np.vstack(curb_r_l)
    c_keep = _clear_road_mask(curb_all[:, :2], min_d_road=0.25, min_d_jct=1.18)
    curb_p, curb_r = curb_all[c_keep], curb_r_all[c_keep]
    seam = ((np.sin(curb_p[:, 0] * 3.5 + curb_p[:, 1] * 2.1)) > 0.94).astype(np.float32)[:, None] * -0.08
    curb_c = np.array([0.44, 0.42, 0.38], dtype=np.float32) + seam + rng.uniform(-0.024, 0.024, (len(curb_p), 1))

    berm_all, berm_r_all = (np.vstack(berm_p_l), np.vstack(berm_r_l)) if berm_p_l else (np.zeros((0, 3)), np.zeros((0, 4), dtype=np.float32))
    b_keep = _clear_road_mask(berm_all[:, :2], min_d_road=0.42, min_d_jct=1.25) if len(berm_all) else np.zeros(0, dtype=bool)
    berm_p, berm_r = berm_all[b_keep], berm_r_all[b_keep]
    berm_c = np.array([0.19, 0.27, 0.10], dtype=np.float32) + rng.uniform(-0.04, 0.04, (len(berm_p), 3))

    # Flat intersection aprons at crisp 5.5cm spacing
    g1d = np.linspace(-1.15, 1.15, int(round(2.30 / 0.055)) + 1)
    gx, gy = np.meshgrid(g1d, g1d, indexing="ij")
    apron_xy = np.vstack([np.column_stack([c[0] + gx.ravel(), c[1] + gy.ravel()]) for c in (j55, j18)])
    apron_xy = apron_xy + rng.uniform(-0.012, 0.012, apron_xy.shape)
    apron_p = np.column_stack([apron_xy, np.full(len(apron_xy), -0.004, dtype=np.float64)])
    apr_agg = 0.014 * np.sin(9.7 * apron_xy[:, 0] + 6.3 * apron_xy[:, 1]) * np.cos(7.1 * apron_xy[:, 1] - 8.9 * apron_xy[:, 0])
    apron_c = np.array([0.195, 0.195, 0.205], dtype=np.float32) + apr_agg[:, None] + rng.uniform(-0.025, 0.025, (len(apron_p), 1))

    # Multi-resolution rolling grass meadow filling [-36.5, +20.5] x [-24.5, +29.5] (zero void, < 60m env spacing)
    def _build_grass(step_m: float, d_lo: float, d_hi: float) -> tuple[np.ndarray, np.ndarray]:
        xs = np.arange(-36.5, 20.5 + 1e-4, step_m)
        ys = np.arange(-24.5, 29.5 + 1e-4, step_m)
        mx, my = np.meshgrid(xs, ys, indexing="ij")
        mxy = np.column_stack([mx.ravel(), my.ravel()]) + rng.uniform(-0.28 * step_m, 0.28 * step_m, (mx.size, 2))
        dr, n_idx = road_tree_2d.query(mxy)
        keep = (dr > d_lo) & (dr <= d_hi) & (np.linalg.norm(mxy - j55, axis=1) >= 1.25) & (np.linalg.norm(mxy - j18, axis=1) >= 1.25)
        mxy, dr = mxy[keep], dr[keep]
        near_z = np.where(dr <= 2.2, centers_3d[n_idx[keep], 2] * 0.25, 0.0)
        knoll = np.clip((dr - 3.2) / 14.0, 0.0, 1.0) * (0.35 + 0.25 * np.sin(0.28 * mxy[:, 0]) * np.cos(0.28 * mxy[:, 1]))
        gz = np.where(near_z > 0.05, near_z * 0.15, knoll) - 0.022 + rng.uniform(-0.012, 0.018, len(mxy))
        patch = 0.035 * np.sin(0.65 * mxy[:, 0] + 0.4 * mxy[:, 1]) + 0.025 * np.cos(1.3 * mxy[:, 0] - 0.9 * mxy[:, 1])
        col = np.array([0.19, 0.33, 0.10], dtype=np.float32) + np.column_stack([0.8 * patch, 1.2 * patch, 0.35 * patch])
        col += rng.uniform(-0.035, 0.045, (len(mxy), 1)) + rng.uniform(-0.012, 0.012, (len(mxy), 3))
        return np.column_stack([mxy, gz]), col

    gn_p, gn_c = _build_grass(0.115, 0.42, 2.25)
    gf_p, gf_c = _build_grass(0.26, 2.25, 45.0)
    dr_gf, _ = road_tree_2d.query(gf_p[:, :2])
    tr_p, tr_r, tr_s, tr_c, lf_p, lf_r, lf_s, lf_c = _synthesize_trees(gf_p[:, :2], dr_gf, j55, j18, rng)

    def _marking_quats(pts: np.ndarray) -> np.ndarray:
        dist, nearest = center_tree_3d.query(pts)
        return np.where((dist <= 0.65)[:, None], quats_all[nearest], np.tile(q_id, (len(pts), 1)))

    m_vs = min(0.018, float(voxel_size))
    y_pts = voxel_downsample_3d(y_raw, m_vs) + np.array([0.0, 0.0, 0.004], dtype=np.float32)
    w_pts = voxel_downsample_3d(w_raw, m_vs) + np.array([0.0, 0.0, 0.004], dtype=np.float32)
    g_pts = voxel_downsample_3d(g_raw, min(0.018, m_vs)) + np.array([0.0, 0.0, 0.005], dtype=np.float32)

    asp_p, asp_r, asp_c = np.vstack(asp_p_l), np.vstack(asp_r_l), np.vstack(asp_c_l)
    chunks = [
        _chunk(asp_p, asp_r, (0.030, 0.026, 0.004), 0.995, asp_c),
        _chunk(apron_p, np.tile(q_id, (len(apron_p), 1)), (0.038, 0.038, 0.004), 0.995, apron_c),
        _chunk(curb_p, curb_r, (0.034, 0.030, 0.006), 0.99, curb_c),
        _chunk(gn_p, np.tile(q_id, (len(gn_p), 1)), (0.085, 0.085, 0.018), 0.985, gn_c),
        _chunk(gf_p, np.tile(q_id, (len(gf_p), 1)), (0.20, 0.20, 0.035), 0.98, gf_c),
        _chunk(y_pts, _marking_quats(y_pts), (0.018, 0.006, 0.0035), 0.995, np.tile([0.96, 0.80, 0.11], (len(y_pts), 1))),
        _chunk(w_pts, _marking_quats(w_pts), (0.020, 0.008, 0.0035), 0.995, np.tile([0.96, 0.96, 0.95], (len(w_pts), 1))),
        _chunk(g_pts, _marking_quats(g_pts), (0.010, 0.018, 0.0035), 0.995, np.tile([0.98, 0.98, 0.97], (len(g_pts), 1))),
    ]
    if len(berm_p):
        chunks.append(_chunk(berm_p, berm_r, (0.16, 0.16, 0.05), 0.97, berm_c))
    if len(tr_p):
        chunks.append(_chunk(tr_p, tr_r, tr_s, 0.99, tr_c))
        chunks.append(_chunk(lf_p, lf_r, lf_s, 0.94, lf_c))

    names = ("positions", "rotations", "scales", "densities", "features_albedo")
    out: dict[str, Any] = {k: np.vstack([c[i] for c in chunks]).astype(np.float32) for i, k in enumerate(names)}
    out["features_specular"] = np.zeros((out["positions"].shape[0], 45), dtype=np.float32)
    out["counts"] = {
        "asphalt_lanes": len(asp_p) + len(apron_p), "curbs": len(curb_p),
        "grass_meadow": len(gn_p) + len(gf_p), "berms": len(berm_p),
        "trees": len(tr_p) + len(lf_p), "markings": len(y_pts) + len(w_pts) + len(g_pts),
        "total": int(out["positions"].shape[0]),
    }
    return out


sys.modules.setdefault("mdp.nurec_photoreal", sys.modules[__name__])
sys.modules.setdefault("arcproLab.mdp.nurec_photoreal", sys.modules[__name__])
