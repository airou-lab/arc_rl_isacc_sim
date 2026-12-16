#!/usr/bin/env python3
"""NVIDIA Omniverse NuRec 3DGS Track Builder, PLY Packager & 6-DoF Alignment CLI (M009).

CRITICAL: Zero top-level `isaaclab`, `omni`, `pxr`, `carb`, or `msgpack` imports so
pure-CPU tests and offline tooling import cleanly via both `./venv/bin/python` and
`/home/arika/IsaacLab/_isaac_sim/python.sh`.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shlex
import subprocess
import sys
from typing import Any

import numpy as np
from scipy.spatial import cKDTree

_ARCPRO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _ARCPRO_DIR not in sys.path:
    sys.path.insert(0, _ARCPRO_DIR)

from mdp.nurec_indoor import resolve_sh_degree, run_auto_level_mode  # noqa: E402
from mdp.nurec_utils import (  # noqa: E402
    DEFAULT_NUREC_TRACK_RELPATH, NuRecAlignment, fit_rigid_alignment_3d, load_alignment,
    read_ply_gaussians, rgb_to_sh_dc, save_alignment, validate_nurec_usdz, write_nurec_usdz,
)
from mdp.track_graph import (  # noqa: E402
    JUNCTION_18_CENTER, JUNCTION_55_CENTER, NUM_EDGES, ThreeLoopGraph, build_three_loop_graph_arrays, load_three_loop_graph,
)

DEFAULT_NPZ_RELPATH: str = os.path.join("arcproLab", "mdp", "track_boundaries_1x.npz")
DEFAULT_ALIGN_RELPATH: str = os.path.join("openStreetUSD", "arcpro_nurec_align.json")
_ISAAC_PYTHON: str = "/home/arika/IsaacLab/_isaac_sim/python.sh"

# Canonical metric (x, y, z) landmarks in ARCPro USD world space for 6-DoF/7-DoF registration.
ARCPro_LANDMARK_PRESETS: dict[str, tuple[float, float, float]] = {
    "J55": (float(JUNCTION_55_CENTER[0]), float(JUNCTION_55_CENTER[1]), 0.0),
    "J18": (float(JUNCTION_18_CENTER[0]), float(JUNCTION_18_CENTER[1]), 0.0),
    "WEST_APEX": (-29.9929, 0.0, 0.0),
    "EAST_HAIRPIN": (-2.5575, 0.0, 0.625),
    "OUTER_HILL_PEAK": (13.7455, 0.0, 2.5),
}


def build_arg_parser() -> argparse.ArgumentParser:
    """Create the CLI argument parser supporting all 5 M009/M010 NuRec builder modes."""
    p = argparse.ArgumentParser(description="M009 NVIDIA NuRec 3DGS track builder & alignment tool.")
    p.add_argument("--mode", type=str, choices=["port_track", "ply_to_usdz", "fit_alignment", "auto_level", "video_pipeline"], default="port_track")
    p.add_argument("--output", type=str, default="", help=f"Default '{DEFAULT_NUREC_TRACK_RELPATH}' or '{DEFAULT_ALIGN_RELPATH}'.")
    p.add_argument("--npz_path", type=str, default=DEFAULT_NPZ_RELPATH)
    p.add_argument("--ply_path", type=str, default="")
    p.add_argument("--align_json", type=str, default="")
    p.add_argument("--bake_alignment", action="store_true", default=False)
    p.add_argument("--sh_degree", type=int, default=-1, help="Active SH degree 0..3 (-1 = auto-detect from features_specular).")
    p.add_argument("--flat_scale", type=float, default=1.0, help="Metric scale factor for --mode auto_level.")
    p.add_argument("--no_center_xy", action="store_true", default=False, help="Keep original XY origin in --mode auto_level.")
    p.add_argument("--voxel_size", type=float, default=0.035)
    p.add_argument("--asphalt_step", type=float, default=0.10)
    p.add_argument("--style", type=str, choices=["usd_match", "dark_asphalt", "photoreal"], default="usd_match")
    p.add_argument("--src_landmarks", type=str, default="")
    p.add_argument("--dst_landmarks", type=str, default="")
    p.add_argument("--allow_scale", action=argparse.BooleanOptionalAction, default=True)
    p.add_argument("--video_path", type=str, default="")
    p.add_argument("--work_dir", type=str, default="logs/nurec_recon")
    p.add_argument("--fps", type=float, default=2.0)
    p.add_argument("--max_gaussians", type=int, default=300000)
    p.add_argument("--dry_run", action="store_true", default=False)
    return p


def voxel_downsample_3d(pts: np.ndarray, voxel_size: float) -> np.ndarray:
    """Fast vectorized 3D voxel centroid downsampling in pure NumPy."""
    arr = np.asarray(pts, dtype=np.float64).reshape(-1, 3)
    if arr.shape[0] == 0 or voxel_size <= 0.0:
        return arr.astype(np.float32, copy=True)
    keys = np.floor(arr / float(voxel_size)).astype(np.int64)
    shifted = keys - keys.min(axis=0)
    span = shifted.max(axis=0) + 1
    if int(span.max()) < 1_000_000:
        packed = (shifted[:, 0] * span[1] + shifted[:, 1]) * span[2] + shifted[:, 2]
        _, inv, counts = np.unique(packed, return_inverse=True, return_counts=True)
    else:
        _, inv, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inv = inv.reshape(-1)
    return np.column_stack([np.bincount(inv, weights=arr[:, d]) / counts for d in range(3)]).astype(np.float32)


def _slope_quats_wxyz(yaw: np.ndarray, pitch: np.ndarray) -> np.ndarray:
    """Compose WXYZ `q_z(yaw) * q_y(-pitch)` aligning +Z to `(-sin(pitch)*tx, -sin(pitch)*ty, cos(pitch))`."""
    cy, sy = np.cos(0.5 * yaw), np.sin(0.5 * yaw)
    cp, sp = np.cos(-0.5 * pitch), np.sin(-0.5 * pitch)
    q = np.stack([cy * cp, -sy * sp, cy * sp, sy * cp], axis=1)
    return (q / np.maximum(np.linalg.norm(q, axis=1, keepdims=True), 1e-8)).astype(np.float32)


def _quat_wxyz_to_rotmat(q: tuple[float, float, float, float]) -> np.ndarray:
    w, x, y, z = (float(v) for v in q)
    n = max(math.sqrt(w * w + x * x + y * y + z * z), 1e-12)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float64)


def _make_surfel_chunk(
    pos: np.ndarray, rot: np.ndarray, scale_xyz: tuple[float, float, float], opacity: float, rgb: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    n, p = pos.shape[0], min(max(float(opacity), 1e-5), 1.0 - 1e-5)
    scl = np.broadcast_to(np.log(np.asarray(scale_xyz, dtype=np.float32)), (n, 3)).copy()
    return pos.astype(np.float32), rot.astype(np.float32), scl, np.full((n, 1), math.log(p / (1.0 - p)), dtype=np.float32), rgb_to_sh_dc(np.clip(rgb, 0.0, 1.0).astype(np.float32))


def synthesize_arcpro_track_gaussians(
    npz_path: str, voxel_size: float = 0.035, asphalt_step: float = 0.10, seed: int = 42, style: str = "usd_match",
) -> dict[str, Any]:
    """Synthesize metric, slope-aligned 3DGS surfels across all 8 ARCPro lanes and the 2.50 m hill."""
    if (style or "").strip().lower() == "photoreal":
        from mdp.nurec_photoreal import synthesize_photoreal_track_gaussians
        return synthesize_photoreal_track_gaussians(npz_path, voxel_size=voxel_size, asphalt_step=asphalt_step, seed=seed)
    rng, is_usd = np.random.default_rng(seed), (style or "usd_match").strip().lower() == "usd_match"
    data, default_npz = np.load(npz_path), os.path.join(_ARCPRO_DIR, "mdp", "track_boundaries_1x.npz")
    y_raw, w_raw, g_raw = data["yellow"], data["white"], data["gate"]
    graph = load_three_loop_graph(device="cpu", bounds_path=npz_path) if os.path.abspath(npz_path) == os.path.abspath(default_npz) else ThreeLoopGraph(build_three_loop_graph_arrays(npz_path), device="cpu")

    step = max(1, int(round(float(asphalt_step) / graph.ds)))
    lane_offs = (-0.20, -0.10, 0.0, 0.10, 0.19) if is_usd else (-0.11, 0.0, 0.11)
    sh_z_off = -0.014 if is_usd else -0.008
    lane_centers, lane_quats, asp_p_list, asp_r_list, sh_p_list, sh_r_list = [], [], [], [], [], []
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
        quats = _slope_quats_wxyz(np.arctan2(tang[:, 1], tang[:, 0]), pitch)
        lane_centers.append(np.column_stack([xy, z]))
        lane_quats.append(quats)
        asp_p_list.extend(np.column_stack([xy + off * right_n, z - 0.005]) for off in lane_offs)
        asp_r_list.extend([quats] * len(lane_offs))
        sh_p_list.extend(np.column_stack([xy + off * right_n, z + sh_z_off]) for off in (0.36, 0.56))
        sh_r_list.extend((quats, quats))

    centers_3d, quats_all = np.vstack(lane_centers), np.vstack(lane_quats)
    center_tree_3d = cKDTree(centers_3d)
    j55, j18 = np.asarray(JUNCTION_55_CENTER, dtype=np.float64), np.asarray(JUNCTION_18_CENTER, dtype=np.float64)

    sh_all, sh_r_all = np.vstack(sh_p_list), np.vstack(sh_r_list)
    dy_sh, _ = cKDTree(y_raw[:, :2]).query(sh_all[:, :2])
    dw_sh, _ = cKDTree(w_raw[:, :2]).query(sh_all[:, :2])
    dc_sh, _ = cKDTree(centers_3d[:, :2]).query(sh_all[:, :2])
    sh_keep = (
        (np.linalg.norm(sh_all[:, :2] - j55, axis=1) >= 1.25)
        & (np.linalg.norm(sh_all[:, :2] - j18, axis=1) >= 1.25)
        & (dy_sh >= 0.30) & (dw_sh >= 0.08) & (dc_sh >= 0.28)
    )
    sh_p, sh_r = sh_all[sh_keep], sh_r_all[sh_keep]

    apron_lim, apron_step = (1.10, 0.11) if is_usd else (1.25, 0.15)
    g1d = np.linspace(-apron_lim, apron_lim, int(round(2.0 * apron_lim / apron_step)) + 1)
    gx, gy = np.meshgrid(g1d, g1d, indexing="ij")
    apron_xy = np.vstack([np.column_stack([c[0] + gx.ravel(), c[1] + gy.ravel()]) for c in (j55, j18)])
    apron_p = np.column_stack([apron_xy, np.full(len(apron_xy), -0.005, dtype=np.float64)])
    q_id = np.array([[1.0, 0.0, 0.0, 0.0]], dtype=np.float32)

    def _marking_quats(pts: np.ndarray) -> np.ndarray:
        dist, nearest = center_tree_3d.query(pts)
        return np.where((dist <= 0.65)[:, None], quats_all[nearest], np.tile(q_id, (len(pts), 1)))

    y_vs = min(0.018, float(voxel_size)) if is_usd else float(voxel_size)
    w_vs = min(0.025, float(voxel_size)) if is_usd else float(voxel_size)
    y_pts = voxel_downsample_3d(y_raw, y_vs) + np.array([0.0, 0.0, 0.003], dtype=np.float32)
    w_pts = voxel_downsample_3d(w_raw, w_vs) + np.array([0.0, 0.0, 0.003], dtype=np.float32)
    g_pts = voxel_downsample_3d(g_raw, min(0.022, float(voxel_size))) + np.array([0.0, 0.0, 0.004], dtype=np.float32)

    asp_p, asp_r = np.vstack(asp_p_list), np.vstack(asp_r_list)
    if is_usd:
        asp_b, sh_b = np.array([0.485, 0.480, 0.445], dtype=np.float32), np.array([0.19, 0.19, 0.19], dtype=np.float32)
        asp_rgb = asp_b + rng.uniform(-0.075, 0.075, (len(asp_p), 1)) + rng.uniform(-0.022, 0.022, (len(asp_p), 3))
        apr_rgb = asp_b + rng.uniform(-0.075, 0.075, (len(apron_p), 1)) + rng.uniform(-0.022, 0.022, (len(apron_p), 3))
        asp_scl, sh_scl, y_scl, w_scl, g_scl = (0.075, 0.060, 0.006), (0.14, 0.14, 0.008), (0.024, 0.0065, 0.004), (0.032, 0.009, 0.004), (0.012, 0.024, 0.004)
        y_col, w_col, g_col = [0.88, 0.78, 0.10], [0.95, 0.94, 0.92], [0.96, 0.95, 0.93]
    else:
        asp_b, sh_b = np.array([0.18, 0.18, 0.19], dtype=np.float32), np.array([0.42, 0.40, 0.36], dtype=np.float32)
        asp_rgb, apr_rgb = asp_b + rng.uniform(-0.018, 0.018, (len(asp_p), 1)), asp_b + rng.uniform(-0.018, 0.018, (len(apron_p), 1))
        asp_scl, sh_scl, y_scl, w_scl, g_scl = (0.11, 0.11, 0.008), (0.14, 0.14, 0.010), (0.024, 0.024, 0.006), (0.024, 0.024, 0.006), (0.022, 0.022, 0.006)
        y_col, w_col, g_col = [0.95, 0.78, 0.10], [0.95, 0.95, 0.95], [0.97, 0.97, 0.97]
    chunks = [
        _make_surfel_chunk(asp_p, asp_r, asp_scl, 0.99, asp_rgb),
        _make_surfel_chunk(apron_p, np.tile(q_id, (len(apron_p), 1)), asp_scl, 0.99, apr_rgb),
        _make_surfel_chunk(sh_p, sh_r, sh_scl, 0.95, sh_b + rng.uniform(-0.015, 0.015, (len(sh_p), 1))),
        _make_surfel_chunk(y_pts, _marking_quats(y_pts), y_scl, 0.995, np.tile(y_col, (len(y_pts), 1))),
        _make_surfel_chunk(w_pts, _marking_quats(w_pts), w_scl, 0.995, np.tile(w_col, (len(w_pts), 1))),
        _make_surfel_chunk(g_pts, _marking_quats(g_pts), g_scl, 0.995, np.tile(g_col, (len(g_pts), 1))),
    ]
    names = ("positions", "rotations", "scales", "densities", "features_albedo")
    out: dict[str, Any] = {k: np.vstack([c[i] for c in chunks]).astype(np.float32) for i, k in enumerate(names)}
    out["features_specular"] = np.zeros((out["positions"].shape[0], 45), dtype=np.float32)
    out["counts"] = {
        "asphalt_lanes": len(asp_p), "asphalt_junctions": len(apron_p), "shoulders": len(sh_p),
        "yellow": len(y_pts), "white": len(w_pts), "gate": len(g_pts), "total": int(out["positions"].shape[0]),
    }
    for k in (*names, "features_specular"):
        if not np.all(np.isfinite(out[k])):
            raise ValueError(f"Non-finite values detected in synthesized '{k}'")
    return out


def apply_alignment_to_gaussians(g: dict[str, Any], align: NuRecAlignment) -> dict[str, Any]:
    """Bake similarity transform `(pos, rot_wxyz, scale)` directly into Gaussian arrays."""
    out = {k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in g.items()}
    rot_m = _quat_wxyz_to_rotmat(align.rot_wxyz)
    s_vec, t_vec = np.asarray(align.scale, dtype=np.float64), np.asarray(align.pos, dtype=np.float64)
    out["positions"] = ((np.asarray(g["positions"], dtype=np.float64) * s_vec) @ rot_m.T + t_vec).astype(np.float32)

    qa = np.asarray(align.rot_wxyz, dtype=np.float64)
    aw, ax, ay, az = qa / max(float(np.linalg.norm(qa)), 1e-12)
    qi = np.asarray(g["rotations"], dtype=np.float64)
    qi = qi / np.maximum(np.linalg.norm(qi, axis=1, keepdims=True), 1e-12)
    w, x, y, z = qi[:, 0], qi[:, 1], qi[:, 2], qi[:, 3]
    q_new = np.stack([
        aw * w - ax * x - ay * y - az * z, aw * x + ax * w + ay * z - az * y,
        aw * y - ax * z + ay * w + az * x, aw * z + ax * y - ay * x + az * w,
    ], axis=1)
    out["rotations"] = (q_new / np.maximum(np.linalg.norm(q_new, axis=1, keepdims=True), 1e-12)).astype(np.float32)
    s_iso = float(np.cbrt(max(abs(float(s_vec[0] * s_vec[1] * s_vec[2])), 1e-18)))
    out["scales"] = (np.asarray(g["scales"], dtype=np.float64) + math.log(s_iso)).astype(np.float32)
    return out


def build_video_pipeline_commands(
    video_path: str, work_dir: str, output_usdz: str, fps: float = 2.0, max_gaussians: int = 300000,
) -> list[list[str]]:
    """Build 4 reproducible commands: ffmpeg -> COLMAP SfM -> 3DGRUT Docker -> ply_to_usdz."""
    work_abs = os.path.abspath(work_dir)
    frames_dir, colmap_dir = os.path.join(work_abs, "frames"), os.path.join(work_abs, "colmap")
    ply_out = os.path.join(work_abs, "3dgrut_out", "point_cloud.ply")
    py_exe = _ISAAC_PYTHON if os.path.isfile(_ISAAC_PYTHON) else sys.executable
    return [
        ["ffmpeg", "-y", "-i", video_path, "-vf", f"fps={fps:g}", "-qscale:v", "2", os.path.join(frames_dir, "frame_%05d.jpg")],
        ["colmap", "automatic_reconstructor", "--workspace_path", colmap_dir, "--image_path", frames_dir, "--camera_model", "OPENCV", "--single_camera", "1", "--dense", "0"],
        [
            "docker", "run", "--rm", "--gpus", "all", "-v", f"{work_abs}:/workspace/data",
            "nv-tlabs/3dgrut:latest", "python", "train.py", "--config-name", "apps/colmap_3dgut.yaml",
            "path=/workspace/data/colmap", "out_dir=/workspace/data/3dgrut_out",
            f"model.max_gaussians={int(max_gaussians)}", "export_ply.enabled=true",
            "export_ply.path=/workspace/data/3dgrut_out/point_cloud.ply",
        ],
        [py_exe, os.path.abspath(__file__), "--mode", "ply_to_usdz", "--ply_path", ply_out, "--output", output_usdz],
    ]


def _resolve_dst_point(val: Any) -> list[float]:
    if isinstance(val, str):
        key = val.strip().upper()
        if key not in ARCPro_LANDMARK_PRESETS:
            raise KeyError(f"Unknown ARCPro landmark preset '{val}'. Available: {sorted(ARCPro_LANDMARK_PRESETS)}")
        return list(ARCPro_LANDMARK_PRESETS[key])
    return [float(c) for c in val]


def _load_landmark_pairs(src_path: str, dst_path: str) -> tuple[np.ndarray, np.ndarray, list[str]]:
    if not src_path:
        raise ValueError("--src_landmarks is required for --mode fit_alignment")
    with open(src_path, encoding="utf-8") as fp:
        src_raw = json.load(fp)
    if not dst_path:
        dst_raw: Any = None
    elif os.path.isfile(dst_path):
        with open(dst_path, encoding="utf-8") as fp:
            dst_raw = json.load(fp)
    else:
        dst_raw = [tok.strip() for tok in dst_path.split(",") if tok.strip()]

    if isinstance(src_raw, dict):
        names = list(src_raw.keys())
        src_pts = np.asarray([[float(c) for c in src_raw[k]] for k in names], dtype=np.float64)
        if dst_raw is None:
            vals = names
        elif isinstance(dst_raw, dict):
            vals = [dst_raw.get(k, k) for k in names]
        elif isinstance(dst_raw, list) and len(dst_raw) == len(names):
            vals = dst_raw
        else:
            raise ValueError("Mismatched --dst_landmarks format/length relative to --src_landmarks dict.")
        return src_pts, np.asarray([_resolve_dst_point(v) for v in vals], dtype=np.float64), names
    if isinstance(src_raw, list) and isinstance(dst_raw, (list, dict)):
        names = [v.strip().upper() if isinstance(v, str) else f"P{i}" for i, v in enumerate(dst_raw)] if isinstance(dst_raw, list) else list(dst_raw.keys())
        vals = dst_raw if isinstance(dst_raw, list) else [dst_raw[k] for k in names]
        return np.asarray(src_raw, dtype=np.float64), np.asarray([_resolve_dst_point(v) for v in vals], dtype=np.float64), names
    raise ValueError("Invalid --src_landmarks/--dst_landmarks JSON structure.")


def main(argv: list[str] | None = None) -> int:
    """CLI entrypoint for `port_track`, `ply_to_usdz`, `fit_alignment`, `auto_level`, and `video_pipeline`."""
    args = build_arg_parser().parse_args(argv)
    out_path = args.output.strip() or (DEFAULT_ALIGN_RELPATH if args.mode in ("fit_alignment", "auto_level") else DEFAULT_NUREC_TRACK_RELPATH)
    if args.mode == "auto_level":
        return run_auto_level_mode(args, out_path, apply_alignment_to_gaussians)
    if args.mode in ("port_track", "ply_to_usdz"):
        if args.mode == "port_track":
            g = synthesize_arcpro_track_gaussians(args.npz_path, voxel_size=args.voxel_size, asphalt_step=args.asphalt_step, style=args.style)
        else:
            if not args.ply_path:
                raise ValueError("--ply_path is required for --mode ply_to_usdz")
            g = read_ply_gaussians(args.ply_path)
        if args.align_json and args.bake_alignment:
            g = apply_alignment_to_gaussians(g, load_alignment(args.align_json))
        sh_deg = resolve_sh_degree(g.get("features_specular"), args.sh_degree)
        write_nurec_usdz(out_path, g["positions"], g["rotations"], g["scales"], g["densities"], g["features_albedo"], g["features_specular"], n_active_features=sh_deg)
        info = validate_nurec_usdz(out_path)
        print(f"[NuRec] {args.mode}: {g['positions'].shape[0]} Gaussians (SH={sh_deg}) -> {out_path} ({info['usdz_bytes'] / 1048576:.2f} MB)")
        return 0

    if args.mode == "fit_alignment":
        src_pts, dst_pts, names = _load_landmark_pairs(args.src_landmarks, args.dst_landmarks)
        align = fit_rigid_alignment_3d(src_pts, dst_pts, allow_scale=args.allow_scale, landmarks=names, source_path=args.ply_path or args.src_landmarks)
        save_alignment(align, out_path)
        print(f"[NuRec] fit_alignment: {len(names)} landmarks, RMSE={align.rmse_m:.4f} m -> {out_path}")
        return 0

    video_path = args.video_path.strip() or ("track.mp4" if args.dry_run else "")
    if not video_path:
        raise ValueError("--video_path is required for --mode video_pipeline")
    cmds = build_video_pipeline_commands(video_path, args.work_dir, out_path, fps=args.fps, max_gaussians=args.max_gaussians)
    for i, cmd in enumerate(cmds, 1):
        print(f"[Step {i}/4] {shlex.join(cmd)}")
    if not args.dry_run:
        for sub in ("frames", "colmap", "3dgrut_out"):
            os.makedirs(os.path.join(os.path.abspath(args.work_dir), sub), exist_ok=True)
        for cmd in cmds:
            subprocess.run(cmd, check=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
