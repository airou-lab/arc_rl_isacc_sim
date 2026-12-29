"""Pure-CPU 3DGUT Indoor Mini-City RHD Lane Extraction, Spawn Selection & GUI RTX Helpers (M010).

CRITICAL: Zero top-level `isaaclab`, `omni`, `pxr`, `carb`, `gsplat`, or `torch` imports so
`./venv/bin/pytest -m cpu` executes cleanly without Isaac Sim or GPU rendering dependencies.
"""

from __future__ import annotations

import contextlib
import json
import math
import sys
from collections.abc import Sequence
from pathlib import Path
from typing import Any

import numpy as np
from scipy.ndimage import median_filter

try:
    from mdp.minicity_skeleton import (
        compute_polyline_kinematics,
        skeleton_to_polylines_world,
        zhang_suen_thin,
    )
    from mdp.nurec_utils import configure_rtx_nurec_settings
except ImportError:
    from arcproLab.mdp.minicity_skeleton import (
        compute_polyline_kinematics,
        skeleton_to_polylines_world,
        zhang_suen_thin,
    )
    from arcproLab.mdp.nurec_utils import configure_rtx_nurec_settings

__all__ = [
    "CRISP_NUREC_GUI_RTX_OVERRIDES",
    "F1TENTH_CAM_FWD_M",
    "F1TENTH_CAM_Z_M",
    "F1TENTH_HFOV_DEG",
    "F1TENTH_LENGTH_M",
    "F1TENTH_PITCH_DEG",
    "F1TENTH_SPAWN_Z_M",
    "F1TENTH_WIDTH_M",
    "build_directed_rhd_lanes",
    "check_car_footprint_clear",
    "compute_polyline_kinematics",
    "configure_nurec_gui_rtx_settings",
    "load_lanes_and_spawns",
    "resolve_spawn_poses",
    "select_car_spawn_poses",
    "skeleton_to_polylines_world",
    "straight_nose_clearance_m",
    "zhang_suen_thin",
]

F1TENTH_LENGTH_M: float = 0.450
F1TENTH_WIDTH_M: float = 0.285
F1TENTH_SPAWN_Z_M: float = 0.088
F1TENTH_CAM_Z_M: float = 0.257
F1TENTH_CAM_FWD_M: float = 0.220
F1TENTH_HFOV_DEG: float = 2.0 * math.degrees(math.atan(6.06 / (2.0 * 1.93)))
F1TENTH_PITCH_DEG: float = 15.0

CRISP_NUREC_GUI_RTX_OVERRIDES: dict[str, Any] = {
    "/rtx/post/aa/op": 0,  # 0=Off (disables DLSS/TAA/DLAA/FXAA temporal blur on 3DGUT splats)
    "/rtx/post/taa/enabled": False,
    "/rtx-transient/dlssg/enabled": False,
}


def configure_nurec_gui_rtx_settings(
    carb_settings: Any = None,
    *,
    disable_dlss_taa: bool = True,
) -> dict[str, Any]:
    """Configure Isaac Sim 5.1 NuRec RTX settings with optional native-res DLSS/TAA disable."""
    applied = dict(configure_rtx_nurec_settings(carb_settings))
    if not disable_dlss_taa:
        return applied
    applied.update(CRISP_NUREC_GUI_RTX_OVERRIDES)
    settings = carb_settings
    if settings is None:
        try:
            import carb.settings  # type: ignore[import-not-found]

            settings = carb.settings.get_settings()
        except (ImportError, RuntimeError, AttributeError):
            return applied
    for k, v in CRISP_NUREC_GUI_RTX_OVERRIDES.items():
        with contextlib.suppress(RuntimeError, AttributeError, TypeError):
            settings.set(k, v)
    return applied


def _compass_label(p_start: np.ndarray, p_end: np.ndarray, bbox_center: np.ndarray) -> str:
    rel = 0.5 * (p_start + p_end) - bbox_center
    if rel[0] > 1.3:
        region = "EAST_LOOP"
    elif rel[0] < -2.3:
        region = "WEST"
    elif rel[1] > 1.3:
        region = "NORTH"
    elif rel[1] < -1.1:
        region = "SOUTH"
    elif rel[0] > -0.3:
        region = "CENTRAL_E"
    else:
        region = "INTERIOR"
    ang = math.degrees(math.atan2(float(p_end[1] - p_start[1]), float(p_end[0] - p_start[0])))
    dirs = ("EB", "NE", "NB", "NW", "WB", "SW", "SB", "SE")
    return f"{region}_{dirs[math.floor(((ang + 22.5) % 360.0) / 45.0) % 8]}"


def _sample_grid(grid: np.ndarray, u: float, v: float) -> float:
    h, w = grid.shape[:2]
    return float(grid[int(np.clip(round(v), 0, h - 1)), int(np.clip(round(u), 0, w - 1))])


def check_car_footprint_clear(
    x: float,
    y: float,
    yaw: float,
    *,
    cx: float,
    cy: float,
    w_map: int,
    px_per_m: float,
    building_mask: np.ndarray,
    bridge_mask: np.ndarray,
    road_surface: np.ndarray,
    pad_l: float = 0.05,
    pad_w: float = 0.035,
) -> tuple[bool, bool, float]:
    """Check full oriented F1Tenth footprint `(0.45+2*pad_l) x (0.285+2*pad_w)` against masks."""
    hl, hw = 0.5 * F1TENTH_LENGTH_M + pad_l, 0.5 * F1TENTH_WIDTH_M + pad_w
    gl, gw = np.meshgrid(np.linspace(-hl, hl, 7), np.linspace(-hw, hw, 5))
    gl, gw = gl.ravel(), gw.ravel()
    c, s = math.cos(yaw), math.sin(yaw)
    us = np.clip(np.round(w_map / 2.0 + (x + c * gl - s * gw - cx) * px_per_m).astype(int), 0, w_map - 1)
    vs = np.clip(np.round(w_map / 2.0 - (y + s * gl + c * gw - cy) * px_per_m).astype(int), 0, w_map - 1)
    return (
        not bool(np.any(building_mask[vs, us])),
        not bool(np.any(bridge_mask[vs, us])),
        float(np.mean(road_surface[vs, us])),
    )


def straight_nose_clearance_m(
    x: float,
    y: float,
    yaw: float,
    *,
    cx: float,
    cy: float,
    w_map: int,
    px_per_m: float,
    obstacle_mask: np.ndarray,
    max_d: float = 1.60,
    half_w: float = 0.16,
) -> float:
    """Measure unobstructed straight-ahead distance `(m)` from front bumper against obstacles."""
    c, s = math.cos(yaw), math.sin(yaw)
    ws = np.array([-half_w, 0.0, half_w], dtype=np.float64)
    for d in np.arange(0.22, max_d + 0.01, 0.04, dtype=np.float64):
        us = np.clip(np.round(w_map / 2.0 + (x + c * d - s * ws - cx) * px_per_m).astype(int), 0, w_map - 1)
        vs = np.clip(np.round(w_map / 2.0 - (y + s * d + c * ws - cy) * px_per_m).astype(int), 0, w_map - 1)
        if np.any(obstacle_mask[vs, us]):
            return float(d - 0.22)
    return float(max_d - 0.22)


def build_directed_rhd_lanes(
    median_polylines: Sequence[np.ndarray],
    *,
    cx: float,
    cy: float,
    w_map: int,
    m_per_px: float,
    road_surface: np.ndarray,
    white_solid: np.ndarray,
    white_dashed: np.ndarray,
    crosswalk_mask: np.ndarray,
    yellow_mask: np.ndarray,
    building_mask: np.ndarray,
    bridge_mask: np.ndarray,
    dt_building_m: np.ndarray,
    dt_bridge_m: np.ndarray,
    dt_yellow_m: np.ndarray,
    dt_white_m: np.ndarray,
    bbox_center: np.ndarray,
) -> list[dict[str, Any]]:
    """Construct BOTH directed RHD lanes (yellow on left, white curb on right) per median edge."""
    px_per_m = 1.0 / m_per_px
    lanes: list[dict[str, Any]] = []
    label_counts: dict[str, int] = {}
    ray_ds = np.arange(0.06, 0.96, 0.015, dtype=np.float64)

    for med_idx, med_xy in enumerate(median_polylines):
        is_closed = float(np.hypot(med_xy[0, 0] - med_xy[-1, 0], med_xy[0, 1] - med_xy[-1, 1])) < 0.16
        for dir_idx, pts in enumerate((med_xy, med_xy[::-1].copy())):
            n_pts = pts.shape[0]
            if n_pts < 8:
                continue
            med_yaw, _, _ = compute_polyline_kinematics(pts, is_closed=is_closed)
            rx, ry = np.sin(med_yaw), -np.cos(med_yaw)

            measured_widths = np.full(n_pts, np.nan, dtype=np.float64)
            hits_bridge, has_dash, on_road_ray = np.zeros(n_pts, dtype=bool), np.zeros(n_pts, dtype=bool), np.zeros(n_pts, dtype=bool)
            for k in range(n_pts):
                us = np.clip(np.round(w_map / 2.0 + (pts[k, 0] + ray_ds * rx[k] - cx) * px_per_m).astype(int), 0, w_map - 1)
                vs = np.clip(np.round(w_map / 2.0 - (pts[k, 1] + ray_ds * ry[k] - cy) * px_per_m).astype(int), 0, w_map - 1)
                stop = white_solid[vs, us] | building_mask[vs, us] | (~road_surface[vs, us]) | (yellow_mask[vs, us] & (ray_ds > 0.18))
                w_m = float(ray_ds[int(np.argmax(stop))]) if np.any(stop) else 0.68
                band = (ray_ds >= 0.08) & (ray_ds <= max(0.26, min(w_m, 0.56)))
                if np.any(band):
                    hits_bridge[k] = float(np.mean(bridge_mask[vs[band], us[band]])) > 0.12
                    on_road_ray[k] = (float(np.mean(road_surface[vs[band], us[band]])) >= 0.60) or hits_bridge[k]
                    has_dash[k] = bool(np.any(white_dashed[vs[band], us[band]]))
                if w_m >= 0.30:
                    measured_widths[k] = w_m

            if float(np.mean(on_road_ray)) < 0.50:
                continue

            valid_w = measured_widths[np.isfinite(measured_widths) & (measured_widths >= 0.36) & (measured_widths <= 0.85)]
            med_w = float(np.median(valid_w)) if valid_w.size >= 3 else 0.56
            widths = np.clip(np.where(np.isfinite(measured_widths), measured_widths, med_w), 0.38, 0.78)
            if widths.size >= 5:
                widths = median_filter(widths, size=min(9, widths.size | 1), mode="nearest")

            rhd_offs = np.clip(0.50 * widths, 0.21, 0.35)
            mode = "wrap" if is_closed else "edge"
            if rhd_offs.size > 11:
                gk = np.exp(-0.5 * (np.arange(-5, 6) / 2.2) ** 2)
                gk /= gk.sum()
                rhd_offs = np.convolve(np.pad(rhd_offs, 5, mode=mode), gk, mode="valid")

            lx, ly = pts[:, 0] + rhd_offs * rx, pts[:, 1] + rhd_offs * ry
            if lx.size > 11:
                gk = np.exp(-0.5 * (np.arange(-5, 6) / 2.0) ** 2)
                gk /= gk.sum()
                lx = np.convolve(np.pad(lx, 5, mode=mode), gk, mode="valid")
                ly = np.convolve(np.pad(ly, 5, mode=mode), gk, mode="valid")

            lane_xy = np.column_stack([lx, ly])
            lane_yaw, lane_kappa, lane_s = compute_polyline_kinematics(lane_xy, is_closed=is_closed)
            length_m = float(lane_s[-1]) if lane_s.size else 0.0
            if length_m < 0.50:
                continue

            wp_flat, wp_bridge, wp_cw = np.zeros(n_pts, dtype=bool), np.zeros(n_pts, dtype=bool), np.zeros(n_pts, dtype=bool)
            wp_clr, wp_dy, wp_dw = np.zeros(n_pts, dtype=np.float32), np.zeros(n_pts, dtype=np.float32), np.zeros(n_pts, dtype=np.float32)
            for k in range(n_pts):
                u, v = w_map / 2.0 + (lx[k] - cx) * px_per_m, w_map / 2.0 - (ly[k] - cy) * px_per_m
                b_clr, br_clr, r_frac = check_car_footprint_clear(
                    float(lx[k]), float(ly[k]), float(lane_yaw[k]),
                    cx=cx, cy=cy, w_map=w_map, px_per_m=px_per_m,
                    building_mask=building_mask, bridge_mask=bridge_mask, road_surface=road_surface,
                )
                d_b, d_br = _sample_grid(dt_building_m, u, v), _sample_grid(dt_bridge_m, u, v)
                d_y, d_w = _sample_grid(dt_yellow_m, u, v), _sample_grid(dt_white_m, u, v)
                ui, vi = int(np.clip(round(u), 0, w_map - 1)), int(np.clip(round(v), 0, w_map - 1))
                wp_bridge[k] = (not br_clr) or hits_bridge[k] or (d_br < 0.18)
                wp_cw[k] = bool(crosswalk_mask[vi, ui])
                wp_clr[k], wp_dy[k], wp_dw[k] = min(d_b, d_br), d_y, d_w
                wp_flat[k] = b_clr and (not wp_bridge[k]) and (r_frac >= 0.80) and (d_b >= 0.18) and (d_y >= 0.13)

            flat_frac, bridge_frac = float(np.mean(wp_flat)), float(np.mean(wp_bridge))
            if flat_frac < 0.25 and bridge_frac < 0.25:
                continue

            base_lbl = _compass_label(lane_xy[0], lane_xy[-1], bbox_center)
            label_counts[base_lbl] = label_counts.get(base_lbl, 0) + 1
            lanes.append({
                "lane_id": len(lanes), "name": f"{base_lbl}_{label_counts[base_lbl]}",
                "median_edge_id": int(med_idx), "direction_idx": int(dir_idx),
                "is_closed": bool(is_closed), "is_elevated_bridge": bool(bridge_frac >= 0.25),
                "has_sublane_dashes": bool(np.mean(has_dash) >= 0.12), "length_m": round(length_m, 3),
                "median_width_m": round(float(np.median(widths)), 3), "mean_rhd_offset_m": round(float(np.mean(rhd_offs)), 3),
                "flat_valid_frac": round(flat_frac, 4), "bridge_overlap_frac": round(bridge_frac, 4),
                "xy": lane_xy.astype(np.float32), "yaw": lane_yaw.astype(np.float32), "kappa": lane_kappa.astype(np.float32),
                "s": lane_s.astype(np.float32), "widths_m": widths.astype(np.float32), "flat_valid": wp_flat,
                "bridge_flag": wp_bridge, "crosswalk_flag": wp_cw, "obs_clearance_m": wp_clr,
                "dist_yellow_m": wp_dy, "dist_white_m": wp_dw,
            })
    return lanes


def select_car_spawn_poses(
    lanes: Sequence[dict[str, Any]],
    junctions_world: Sequence[np.ndarray],
    *,
    cx: float,
    cy: float,
    w_map: int,
    px_per_m: float,
    obstacle_mask: np.ndarray,
    min_spacing_m: float = 0.85,
    max_spawns: int = 16,
    max_abs_kappa: float = 0.65,
) -> list[dict[str, Any]]:
    """Select well-spaced, high-clearance, flat RHD F1Tenth spawn poses across drivable lanes."""
    junc_arr = np.asarray(junctions_world, dtype=np.float64) if junctions_world else np.zeros((0, 2), dtype=np.float64)
    candidates: list[dict[str, Any]] = []

    for lane in lanes:
        if lane["is_elevated_bridge"] and lane["flat_valid_frac"] < 0.50:
            continue
        xy, yaw, kappa, s = lane["xy"], lane["yaw"], lane["kappa"], lane["s"]
        valid, cw = lane["flat_valid"], lane["crosswalk_flag"]
        clr, dy, dw = lane["obs_clearance_m"], lane["dist_yellow_m"], lane["dist_white_m"]
        n_pts, total_len = xy.shape[0], (float(s[-1]) if xy.shape[0] else 0.0)
        if n_pts < 10 or total_len < 0.65:
            continue

        for k in range(n_pts):
            if (not valid[k]) or cw[k] or abs(float(kappa[k])) > max_abs_kappa:
                continue
            if junc_arr.shape[0] > 0 and float(np.min(np.hypot(junc_arr[:, 0] - xy[k, 0], junc_arr[:, 1] - xy[k, 1]))) < 0.40:
                continue
            fwd_clear = 0.0
            for j in range(k + 1, n_pts):
                if not valid[j]:
                    break
                fwd_clear = float(s[j] - s[k])
            if lane["is_closed"] and fwd_clear < 1.0:
                for j in range(k):
                    if not valid[j]:
                        break
                    fwd_clear = (total_len - float(s[k])) + float(s[j])
                    if fwd_clear >= 2.0:
                        break
            if fwd_clear < 0.55 or float(dy[k]) < 0.16 or float(clr[k]) < 0.24:
                continue
            nose_clear = straight_nose_clearance_m(
                float(xy[k, 0]), float(xy[k, 1]), float(yaw[k]),
                cx=cx, cy=cy, w_map=w_map, px_per_m=px_per_m, obstacle_mask=obstacle_mask,
            )
            if nose_clear < 0.68:
                continue

            lat_bal = 1.0 - min(1.0, abs(float(dy[k]) - 0.26) / 0.22)
            straight = 1.0 / (1.0 + 1.8 * abs(float(kappa[k])))
            score = (
                1.2 * min(fwd_clear, 2.2) + 1.0 * min(nose_clear, 1.4) + 1.0 * min(float(clr[k]), 0.60)
                + 0.9 * straight + 0.8 * lat_bal + (0.35 if float(dw[k]) >= 0.18 else -0.4)
            )
            yr = float(yaw[k])
            candidates.append({
                "lane_id": int(lane["lane_id"]), "lane_name": str(lane["name"]),
                "wp_idx": int(k), "s_m": round(float(s[k]), 3),
                "pos_xyz": [round(float(xy[k, 0]), 4), round(float(xy[k, 1]), 4), F1TENTH_SPAWN_Z_M],
                "travel_yaw_rad": round(yr, 5), "travel_yaw_deg": round(math.degrees(yr), 2),
                "quat_wxyz": [round(math.cos(0.5 * yr), 6), 0.0, 0.0, round(math.sin(0.5 * yr), 6)],
                "kappa": round(float(kappa[k]), 4), "lane_width_m": round(float(lane["widths_m"][k]), 3),
                "dist_yellow_left_m": round(float(dy[k]), 3), "dist_white_right_m": round(float(dw[k]), 3),
                "obstacle_clearance_m": round(float(clr[k]), 3), "nose_clear_m": round(nose_clear, 3),
                "forward_clear_m": round(fwd_clear, 3), "score": round(score, 4),
            })

    candidates.sort(key=lambda c: c["score"], reverse=True)
    selected: list[dict[str, Any]] = []

    def _far_enough(cand: dict[str, Any]) -> bool:
        for s_item in selected:
            dist = math.hypot(cand["pos_xyz"][0] - s_item["pos_xyz"][0], cand["pos_xyz"][1] - s_item["pos_xyz"][1])
            dyaw = abs(math.atan2(math.sin(cand["travel_yaw_rad"] - s_item["travel_yaw_rad"]), math.cos(cand["travel_yaw_rad"] - s_item["travel_yaw_rad"])))
            if dist < (0.52 if dyaw > 2.2 else min_spacing_m):
                return False
        return True

    seen_lanes: set[int] = set()
    for pass_i in (0, 1):
        for cand in candidates:
            if len(selected) >= max_spawns:
                break
            if pass_i == 0 and cand["lane_id"] in seen_lanes:
                continue
            if _far_enough(cand):
                seen_lanes.add(cand["lane_id"])
                selected.append(cand)

    selected.sort(key=lambda c: (c["lane_id"], c["s_m"]))
    for idx, sp in enumerate(selected):
        sp["spawn_id"] = f"S{idx:02d}"
    return selected


def load_lanes_and_spawns(path: str | Path) -> dict[str, Any]:
    """Load extracted Mini-City lanes & spawns from `.json` or `.npz` into a uniform dict."""
    p = Path(path)
    if p.suffix.lower() == ".json":
        data = json.loads(p.read_text(encoding="utf-8"))
        flat_xy, flat_yaw, flat_kappa, flat_lid = [], [], [], []
        for ln in data.get("lanes", []):
            xy = np.asarray(ln.get("waypoints_xy", []), dtype=np.float32)
            yaw = np.asarray(ln.get("waypoints_yaw_rad", []), dtype=np.float32)
            kap = np.asarray(ln.get("waypoints_kappa", []), dtype=np.float32)
            fv = np.asarray(ln.get("waypoints_flat_valid", [True] * len(xy)), dtype=np.bool_)
            if xy.ndim == 2 and xy.shape[0] > 0:
                mask = fv if (not ln.get("is_elevated_bridge", False)) else np.zeros(xy.shape[0], dtype=np.bool_)
                if np.any(mask):
                    flat_xy.append(xy[mask])
                    flat_yaw.append(yaw[mask])
                    flat_kappa.append(kap[mask])
                    flat_lid.append(np.full((int(mask.sum()),), int(ln["lane_id"]), dtype=np.int32))
        data["_flat_xy"] = np.vstack(flat_xy) if flat_xy else np.zeros((0, 2), dtype=np.float32)
        data["_flat_yaw"] = np.concatenate(flat_yaw) if flat_yaw else np.zeros((0,), dtype=np.float32)
        data["_flat_kappa"] = np.concatenate(flat_kappa) if flat_kappa else np.zeros((0,), dtype=np.float32)
        data["_flat_lane_ids"] = np.concatenate(flat_lid) if flat_lid else np.zeros((0,), dtype=np.int32)
        return data

    if p.suffix.lower() == ".npz":
        z = np.load(str(p))
        s_xyz, s_yaw, s_quat, s_lid = np.asarray(z["spawn_xyz"], dtype=np.float32), np.asarray(z["spawn_yaw"], dtype=np.float32), np.asarray(z["spawn_quat_wxyz"], dtype=np.float32), np.asarray(z["spawn_lane_ids"], dtype=np.int32)
        spawns = [
            {
                "spawn_id": f"S{i:02d}", "lane_id": int(s_lid[i]), "lane_name": f"LANE_{int(s_lid[i])}",
                "pos_xyz": [float(v) for v in s_xyz[i].tolist()], "travel_yaw_rad": float(s_yaw[i]),
                "travel_yaw_deg": round(math.degrees(float(s_yaw[i])), 2), "quat_wxyz": [float(v) for v in s_quat[i].tolist()],
            }
            for i in range(s_xyz.shape[0])
        ]
        fv = np.asarray(z["lane_waypoints_flat_valid"], dtype=np.bool_)
        return {
            "spawn_poses": spawns,
            "_flat_xy": np.asarray(z["lane_waypoints_xy"], dtype=np.float32)[fv],
            "_flat_yaw": np.asarray(z["lane_waypoints_yaw"], dtype=np.float32)[fv],
            "_flat_kappa": np.asarray(z["lane_waypoints_kappa"], dtype=np.float32)[fv],
            "_flat_lane_ids": np.asarray(z["lane_waypoints_id"], dtype=np.int32)[fv],
        }
    raise ValueError(f"Unsupported lanes/spawns file format: {p}")


def resolve_spawn_poses(
    data: dict[str, Any],
    *,
    spawn_spec: str = "auto",
    num_agents: int = 2,
    min_pair_sep_m: float = 1.20,
) -> list[dict[str, Any]]:
    """Resolve `num_agents` non-colliding spawn poses from `spawn_spec` (`auto`, `S03`, `S03,S12`, or index)."""
    spawns: list[dict[str, Any]] = list(data.get("spawn_poses", []))
    if not spawns:
        raise ValueError("No spawn_poses found in loaded lanes/spawns data.")
    by_id = {str(sp["spawn_id"]).upper(): sp for sp in spawns}
    spec = (spawn_spec or "auto").strip()
    chosen: list[dict[str, Any]] = []
    if spec and spec.lower() != "auto":
        for tok in [t.strip() for t in spec.split(",") if t.strip()]:
            if tok.upper() in by_id:
                chosen.append(by_id[tok.upper()])
            elif tok.isdigit() and 0 <= int(tok) < len(spawns):
                chosen.append(spawns[int(tok)])
            else:
                raise ValueError(f"Unknown spawn_id '{tok}'. Available: {', '.join(sp['spawn_id'] for sp in spawns)}")

    ranked = sorted(spawns, key=lambda sp: float(sp.get("score", 0.0)), reverse=True)
    while len(chosen) < num_agents:
        picked = None
        for sep in (min_pair_sep_m, 0.70, 0.0):
            for cand in ranked:
                if any(c["spawn_id"] == cand["spawn_id"] for c in chosen):
                    continue
                if all(math.hypot(cand["pos_xyz"][0] - c["pos_xyz"][0], cand["pos_xyz"][1] - c["pos_xyz"][1]) >= sep for c in chosen):
                    picked = cand
                    break
            if picked is not None:
                break
        chosen.append(picked if picked is not None else spawns[len(chosen) % len(spawns)])
    return chosen[:num_agents]


sys.modules.setdefault("mdp.minicity_lanes", sys.modules[__name__])
sys.modules.setdefault("arcproLab.mdp.minicity_lanes", sys.modules[__name__])
