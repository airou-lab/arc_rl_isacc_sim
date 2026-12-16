"""Pure-CPU Indoor NuRec Helpers: SH-3 Auto-Detection & RANSAC Ground-Plane Auto-Leveling.

CRITICAL: Zero top-level `isaaclab`, `omni`, `pxr`, `carb`, or `msgpack` imports so
pure-CPU tests and offline tooling execute cleanly without Isaac Sim.
"""

from __future__ import annotations

import math
import os
import sys
from typing import Any, Callable

import numpy as np

try:
    from mdp.nurec_utils import (
        NuRecAlignment,
        read_ply_gaussians,
        rotmat_to_quat_wxyz,
        save_alignment,
        validate_nurec_usdz,
        write_nurec_usdz,
    )
except ImportError:
    from arcproLab.mdp.nurec_utils import (
        NuRecAlignment,
        read_ply_gaussians,
        rotmat_to_quat_wxyz,
        save_alignment,
        validate_nurec_usdz,
        write_nurec_usdz,
    )

DEFAULT_FLAT_INDOOR_COLLISION_RELPATH: str = os.path.join("openStreetUSD", "track_collision_flat_indoor.usda")


def detect_sh_degree(features_specular: np.ndarray | None, eps: float = 1e-6) -> int:
    """Auto-detect active spherical harmonics degree (0..3) from `(N, C)` specular coefficients."""
    if features_specular is None:
        return 0
    arr = np.asarray(features_specular, dtype=np.float32)
    if arr.size == 0 or arr.ndim != 2:
        return 0
    cols = int(arr.shape[1])
    if cols < 9:
        return 0
    # SH specular bands occupy 3*((deg+1)^2 - 1) columns: deg1=[0:9], deg2=[9:24], deg3=[24:45].
    for deg, lo, hi in ((3, 24, 45), (2, 9, 24), (1, 0, 9)):
        if cols >= hi:
            band = arr[:, lo:hi]
            if np.isfinite(band).any() and float(np.nanmax(np.abs(band))) > eps:
                return deg
    return 0


def resolve_sh_degree(features_specular: np.ndarray | None, requested_degree: int = -1) -> int:
    """Return explicit `[0..3]` SH degree if requested >= 0, else auto-detect from `features_specular`."""
    req = int(requested_degree)
    if req >= 0:
        return max(0, min(3, req))
    return detect_sh_degree(features_specular)


def rotation_aligning_vectors(src_vec: np.ndarray, dst_vec: np.ndarray) -> np.ndarray:
    """Compute proper SO(3) rotation matrix `R` (`det(R)=+1`) mapping unit `src_vec` -> `dst_vec`."""
    a = np.asarray(src_vec, dtype=np.float64).reshape(3)
    b = np.asarray(dst_vec, dtype=np.float64).reshape(3)
    a = a / max(float(np.linalg.norm(a)), 1e-12)
    b = b / max(float(np.linalg.norm(b)), 1e-12)
    c = float(np.clip(np.dot(a, b), -1.0, 1.0))
    if c > 1.0 - 1e-12:
        return np.eye(3, dtype=np.float64)
    if c < -1.0 + 1e-12:
        ref = np.array([1.0, 0.0, 0.0], dtype=np.float64) if abs(a[0]) < 0.9 else np.array([0.0, 1.0, 0.0], dtype=np.float64)
        axis = np.cross(a, ref)
        axis /= max(float(np.linalg.norm(axis)), 1e-12)
        return 2.0 * np.outer(axis, axis) - np.eye(3, dtype=np.float64)
    v = np.cross(a, b)
    s = float(np.linalg.norm(v))
    vx = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]], dtype=np.float64)
    return np.eye(3, dtype=np.float64) + vx + (vx @ vx) * ((1.0 - c) / max(s * s, 1e-12))


def estimate_ground_plane_ransac(
    positions: np.ndarray,
    *,
    densities: np.ndarray | None = None,
    opacity_min: float = 0.25,
    distance_thresh: float = 0.03,
    max_iters: int = 300,
    max_sample_pts: int = 20000,
    seed: int = 42,
    up_hint: tuple[float, float, float] | None = None,
) -> dict[str, Any]:
    """Fit the dominant floor plane via vectorized RANSAC + SVD refinement and resolve upward normal."""
    pts = np.asarray(positions, dtype=np.float64).reshape(-1, 3)
    finite_mask = np.all(np.isfinite(pts), axis=1)
    pts = pts[finite_mask]
    if densities is not None:
        den = np.asarray(densities, dtype=np.float64).reshape(-1)[finite_mask]
        # Safe sigmoid without overflow on extreme logits
        op = np.where(den >= 0.0, 1.0 / (1.0 + np.exp(-np.clip(den, -40.0, 40.0))), np.exp(np.clip(den, -40.0, 40.0)) / (1.0 + np.exp(np.clip(den, -40.0, 40.0))))
        opaque = pts[op >= float(opacity_min)]
        if opaque.shape[0] >= 30:
            pts = opaque
    if pts.shape[0] < 3:
        raise ValueError(f"Need >=3 finite Gaussian positions for plane fitting, got {pts.shape[0]}")

    rng = np.random.default_rng(int(seed))
    if pts.shape[0] > max_sample_pts:
        sel = rng.choice(pts.shape[0], size=int(max_sample_pts), replace=False)
        sample = pts[sel]
    else:
        sample = pts

    n_pts = sample.shape[0]
    best_count = -1
    best_normal = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    best_point = sample.mean(axis=0)
    thresh = max(float(distance_thresh), 1e-5)

    for _ in range(max(1, int(max_iters))):
        idx = rng.choice(n_pts, size=3, replace=False)
        p0, p1, p2 = sample[idx[0]], sample[idx[1]], sample[idx[2]]
        n = np.cross(p1 - p0, p2 - p0)
        norm_n = float(np.linalg.norm(n))
        if norm_n < 1e-9:
            continue
        n /= norm_n
        dists = np.abs((sample - p0) @ n)
        cnt = int(np.count_nonzero(dists <= thresh))
        if cnt > best_count:
            best_count = cnt
            best_normal = n
            best_point = p0

    # Refine on full sample inliers via SVD
    inlier_mask = np.abs((sample - best_point) @ best_normal) <= thresh
    inliers = sample[inlier_mask] if int(inlier_mask.sum()) >= 3 else sample
    p_mean = inliers.mean(axis=0)
    _, _, vt = np.linalg.svd(inliers - p_mean, full_matrices=False)
    normal = vt[-1]
    normal /= max(float(np.linalg.norm(normal)), 1e-12)

    # Orient normal into the room interior (majority of off-floor structure lies above the floor)
    signed_h = (sample - p_mean) @ normal
    off_floor = signed_h[np.abs(signed_h) > thresh]
    if off_floor.size >= 10:
        if float(np.median(off_floor)) < 0.0:
            normal = -normal
    else:
        hint = np.asarray(up_hint if up_hint is not None else (0.0, 0.0, 1.0), dtype=np.float64)
        if float(np.dot(normal, hint)) < 0.0:
            normal = -normal

    residuals = np.abs((inliers - p_mean) @ normal)
    rmse = float(np.sqrt(np.mean(residuals * residuals))) if residuals.size else 0.0
    return {
        "normal": normal,
        "point": p_mean,
        "inliers": inliers,
        "inlier_count": int(inliers.shape[0]),
        "inlier_ratio": float(inliers.shape[0]) / float(max(n_pts, 1)),
        "rmse_m": rmse,
    }


def compute_auto_level_alignment(
    positions: np.ndarray,
    *,
    densities: np.ndarray | None = None,
    scale: float = 1.0,
    center_xy: bool = True,
    z_offset_m: float = 0.0,
    distance_thresh: float = 0.03,
    max_iters: int = 300,
    seed: int = 42,
    up_hint: tuple[float, float, float] | None = None,
    source_path: str = "",
) -> NuRecAlignment:
    """Compute a `NuRecAlignment` rotating the scanned floor plane to `Z = z_offset_m` with `+Z` up."""
    s = float(scale)
    if not math.isfinite(s) or s <= 0.0:
        raise ValueError(f"Auto-level scale must be positive finite, got {scale}")
    plane = estimate_ground_plane_ransac(
        positions,
        densities=densities,
        distance_thresh=distance_thresh,
        max_iters=max_iters,
        seed=seed,
        up_hint=up_hint,
    )
    rot = rotation_aligning_vectors(plane["normal"], np.array([0.0, 0.0, 1.0], dtype=np.float64))
    p_rot = s * (rot @ plane["point"])
    if center_xy:
        inliers_rot = s * (plane["inliers"] @ rot.T)
        cx, cy = float(np.median(inliers_rot[:, 0])), float(np.median(inliers_rot[:, 1]))
        t = np.array([-cx, -cy, float(z_offset_m) - float(p_rot[2])], dtype=np.float64)
    else:
        t = np.array([0.0, 0.0, float(z_offset_m) - float(p_rot[2])], dtype=np.float64)
    return NuRecAlignment(
        pos=(float(t[0]), float(t[1]), float(t[2])),
        rot_wxyz=rotmat_to_quat_wxyz(rot),
        scale=(s, s, s),
        rmse_m=float(plane["rmse_m"]) * s,
        landmarks=("AUTO_LEVEL_GROUND",),
        source_path=source_path,
    )


def run_auto_level_mode(
    args: Any,
    out_path: str,
    apply_alignment_fn: Callable[[dict[str, Any], NuRecAlignment], dict[str, Any]],
) -> int:
    """Execute `nurec_track_builder.py --mode auto_level` to level a PLY scan onto flat `Z=0`."""
    if not args.ply_path:
        raise ValueError("--ply_path is required for --mode auto_level")
    g = read_ply_gaussians(args.ply_path)
    align = compute_auto_level_alignment(
        g["positions"],
        densities=g.get("densities"),
        scale=float(getattr(args, "flat_scale", 1.0)),
        center_xy=not bool(getattr(args, "no_center_xy", False)),
        source_path=args.ply_path,
    )
    if out_path.lower().endswith(".usdz"):
        align_out = args.align_json.strip() or (os.path.splitext(out_path)[0] + "_align.json")
        save_alignment(align, align_out)
        baked = apply_alignment_fn(g, align)
        sh_deg = resolve_sh_degree(baked.get("features_specular"), getattr(args, "sh_degree", -1))
        write_nurec_usdz(
            out_path,
            baked["positions"],
            baked["rotations"],
            baked["scales"],
            baked["densities"],
            baked["features_albedo"],
            baked["features_specular"],
            n_active_features=sh_deg,
        )
        info = validate_nurec_usdz(out_path)
        print(
            f"[NuRec] auto_level: {baked['positions'].shape[0]} Gaussians (SH={sh_deg}, floor RMSE={align.rmse_m:.4f} m) -> "
            f"{out_path} ({info['usdz_bytes'] / 1048576:.2f} MB), align={align_out}"
        )
    else:
        save_alignment(align, out_path)
        print(f"[NuRec] auto_level: floor RMSE={align.rmse_m:.4f} m -> {out_path}")
    return 0


sys.modules.setdefault("mdp.nurec_indoor", sys.modules[__name__])
sys.modules.setdefault("arcproLab.mdp.nurec_indoor", sys.modules[__name__])
