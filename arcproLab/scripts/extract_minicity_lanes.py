#!/usr/bin/env python3
"""Extract ALL directed RHD lanes, road markings, bridge/building clearance masks, and
verified obstacle-free F1Tenth car spawn poses directly from a leveled metric 3DGUT/3DGS `.ply`.

Run via the 3DGS reconstruction venv (which includes `gsplat`):
  logs/nurec_recon/.venv_recon/bin/python arcproLab/scripts/extract_minicity_lanes.py \
      --work_dir logs/nurec_recon/minicity_20261225 --use_3dgut --max_spawns 16

Works generically on any leveled metric indoor Mini-City `.ply` (v1 or high-res v2) with
zero hardcoded room coordinates. Pure-CPU geometry lives in `arcproLab/mdp/minicity_lanes.py`.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from scipy.ndimage import binary_dilation, binary_fill_holes, distance_transform_edt

_REPO_ROOT = Path(__file__).resolve().parents[2]
_ARCPRO_DIR = _REPO_ROOT / "arcproLab"
for _p in (str(_REPO_ROOT), str(_ARCPRO_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from arcproLab.mdp.minicity_lanes import (
    F1TENTH_CAM_FWD_M,
    F1TENTH_CAM_Z_M,
    F1TENTH_HFOV_DEG,
    F1TENTH_LENGTH_M,
    F1TENTH_PITCH_DEG,
    F1TENTH_SPAWN_Z_M,
    F1TENTH_WIDTH_M,
    build_directed_rhd_lanes,
    select_car_spawn_poses,
    skeleton_to_polylines_world,
    zhang_suen_thin,
)
from arcproLab.mdp.nurec_utils import read_ply_gaussians


def draw_f1tenth_box(
    img: np.ndarray,
    x: float,
    y: float,
    yaw: float,
    label: str,
    *,
    cx: float,
    cy: float,
    w_map: int,
    px_per_m: float,
    color: tuple[int, int, int] = (40, 255, 90),
) -> None:
    """Draw exact `0.45 x 0.285 m` oriented F1Tenth box + nose arrow + spawn label onto an ortho map."""
    hl, hw = 0.5 * F1TENTH_LENGTH_M, 0.5 * F1TENTH_WIDTH_M
    c, s = math.cos(yaw), math.sin(yaw)
    corners_w = np.array([[hl, -hw], [hl, hw], [-hl, hw], [-hl, -hw]], dtype=np.float64) @ np.array([[c, s], [-s, c]]) + np.array([x, y])
    pts_px = np.column_stack([np.round(w_map / 2.0 + (corners_w[:, 0] - cx) * px_per_m), np.round(w_map / 2.0 - (corners_w[:, 1] - cy) * px_per_m)]).astype(np.int32)
    cv2.polylines(img, [pts_px], isClosed=True, color=color, thickness=3, lineType=cv2.LINE_AA)
    u0, v0 = round(w_map / 2.0 + (x - cx) * px_per_m), round(w_map / 2.0 - (y - cy) * px_per_m)
    u1, v1 = round(w_map / 2.0 + (x + 0.34 * c - cx) * px_per_m), round(w_map / 2.0 - (y + 0.34 * s - cy) * px_per_m)
    cv2.arrowedLine(img, (u0, v0), (u1, v1), (255, 255, 255), 2, tipLength=0.38, line_type=cv2.LINE_AA)
    tx, ty = max(10, min(w_map - 55, u0 - 16)), max(22, min(w_map - 10, v0 - 16))
    cv2.rectangle(img, (tx - 3, ty - 14), (tx + 38, ty + 4), (10, 10, 10), -1)
    cv2.putText(img, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)


def look_at_viewmat(
    eye: np.ndarray,
    target: np.ndarray,
    up: np.ndarray | None = None,
) -> np.ndarray:
    """Build OpenCV-convention world-to-camera 4x4 view matrix."""
    up_vec = np.array([0.0, 0.0, 1.0], dtype=np.float32) if up is None else up
    z_axis = target - eye
    z_axis = z_axis / max(float(np.linalg.norm(z_axis)), 1e-8)
    x_axis = np.cross(z_axis, up_vec)
    if float(np.linalg.norm(x_axis)) < 1e-6:
        x_axis = np.cross(z_axis, np.array([0.0, 1.0, 0.0], dtype=np.float32))
    x_axis = x_axis / max(float(np.linalg.norm(x_axis)), 1e-8)
    y_axis = np.cross(z_axis, x_axis)
    R = np.stack([x_axis, y_axis, z_axis], axis=0).astype(np.float32)
    M = np.eye(4, dtype=np.float32)
    M[:3, :3] = R
    M[:3, 3] = (-R @ eye.astype(np.float32)).reshape(3)
    return M


def render_views_batch(
    g: dict[str, np.ndarray],
    requests: list[dict[str, Any]],
    *,
    use_3dgut: bool = True,
    z_min_clip: float | None = None,
    z_max_clip: float | None = None,
) -> list[np.ndarray]:
    """Upload metric SH-3 Gaussians once and render views via `gsplat` (lazy GPU import)."""
    import torch
    import torch.nn.functional as F
    from gsplat import rasterization  # type: ignore[import-not-found]

    pos = g["positions"]
    keep = np.ones(pos.shape[0], dtype=bool)
    if z_min_clip is not None:
        keep &= pos[:, 2] >= float(z_min_clip)
    if z_max_clip is not None:
        keep &= pos[:, 2] <= float(z_max_clip)

    with torch.no_grad():
        means = torch.from_numpy(pos[keep]).cuda().float()
        quats = F.normalize(torch.from_numpy(g["rotations"][keep]).cuda().float(), dim=-1)
        scales = torch.exp(torch.from_numpy(g["scales"][keep]).cuda().float())
        opacities = torch.sigmoid(torch.from_numpy(g["densities"][keep]).cuda().float().reshape(-1))
        sh0 = torch.from_numpy(g["features_albedo"][keep]).cuda().float().reshape(-1, 1, 3)
        shN = torch.from_numpy(g["features_specular"][keep]).cuda().float().reshape(-1, 15, 3)
        colors = torch.cat([sh0, shN], dim=1)
        bg = torch.zeros((1, 3), dtype=torch.float32, device="cuda")

        kw: dict[str, Any] = (
            {"with_ut": True, "with_eval3d": True, "packed": False, "render_mode": "RGB"}
            if use_3dgut
            else {"rasterize_mode": "antialiased", "packed": False, "render_mode": "RGB"}
        )
        out_imgs: list[np.ndarray] = []
        for req in requests:
            vm = torch.from_numpy(req["viewmat"]).cuda()[None]
            K = torch.from_numpy(req["K"]).cuda()[None]
            renders, _, _ = rasterization(
                means, quats, scales, opacities, colors, vm, K,
                int(req["width"]), int(req["height"]), sh_degree=3, backgrounds=bg, **kw,
            )
            out_imgs.append((renders[0].clamp(0.0, 1.0).cpu().numpy() * 255.0).round().astype(np.uint8))

    del means, quats, scales, opacities, sh0, shN, colors
    torch.cuda.empty_cache()
    return out_imgs


def _splats_to_coarse_grid(
    pts_xyz: np.ndarray,
    *,
    cx: float,
    cy: float,
    g_coarse: int,
    cells_per_m: float,
) -> np.ndarray:
    grid = np.zeros((g_coarse, g_coarse), dtype=np.uint16)
    if pts_xyz.shape[0] == 0:
        return grid
    us = np.round(g_coarse / 2.0 + (pts_xyz[:, 0] - cx) * cells_per_m).astype(np.int32)
    vs = np.round(g_coarse / 2.0 - (pts_xyz[:, 1] - cy) * cells_per_m).astype(np.int32)
    in_b = (us >= 0) & (us < g_coarse) & (vs >= 0) & (vs < g_coarse)
    np.add.at(grid, (vs[in_b], us[in_b]), 1)
    return grid


def extract_3d_building_and_bridge_masks(
    pos: np.ndarray,
    opaque_mask: np.ndarray,
    lum_all: np.ndarray,
    sat_all: np.ndarray,
    *,
    cx: float,
    cy: float,
    view_span_m: float,
    w_map: int,
    g_coarse: int = 256,
) -> tuple[np.ndarray, np.ndarray]:
    """Separate tall perimeter walls/buildings (`Z > 0.80 m`) from interior elevated bridge decks."""
    m_per_cell = view_span_m / float(g_coarse)
    cells_per_m = 1.0 / m_per_cell

    tall_pts = pos[opaque_mask & (pos[:, 2] >= 0.80) & (pos[:, 2] <= 2.20)]
    tall_c = _splats_to_coarse_grid(tall_pts, cx=cx, cy=cy, g_coarse=g_coarse, cells_per_m=cells_per_m)
    tall_wall_c = cv2.dilate((tall_c >= 2).astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))) > 0

    bridge_pts = pos[opaque_mask & (pos[:, 2] >= 0.12) & (pos[:, 2] <= 0.72) & (lum_all < 0.36) & (sat_all < 0.25)]
    br_c = _splats_to_coarse_grid(bridge_pts, cx=cx, cy=cy, g_coarse=g_coarse, cells_per_m=cells_per_m)
    br_bin = ((br_c >= 2) & (~tall_wall_c)).astype(np.uint8)
    br_bin = cv2.morphologyEx(br_bin, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    br_bin = cv2.morphologyEx(br_bin, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
    n_bc, b_lbl, b_st, _ = cv2.connectedComponentsWithStats(br_bin)
    bridge_c = np.zeros((g_coarse, g_coarse), dtype=bool)
    min_bridge_cells = max(120, round(0.35 / (m_per_cell * m_per_cell)))
    for ci in range(1, n_bc):
        if int(b_st[ci, cv2.CC_STAT_AREA]) >= min_bridge_cells:
            comp = b_lbl == ci
            by, bx = np.nonzero(comp)
            bw_m = (bx.max() - bx.min() + 1) * m_per_cell
            bh_m = (by.max() - by.min() + 1) * m_per_cell
            if max(bw_m, bh_m) >= 1.20 and min(bw_m, bh_m) >= 0.40 and max(bw_m, bh_m) <= 4.50:
                bridge_c |= comp
    bridge_c = binary_fill_holes(bridge_c)
    bridge_c_pad = cv2.dilate(bridge_c.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))) > 0
    bridge_mask = cv2.resize(bridge_c_pad.astype(np.uint8) * 255, (w_map, w_map), interpolation=cv2.INTER_NEAREST) > 127

    obs_pts = pos[opaque_mask & (pos[:, 2] >= 0.11) & (pos[:, 2] <= 1.60)]
    obs_c = _splats_to_coarse_grid(obs_pts, cx=cx, cy=cy, g_coarse=g_coarse, cells_per_m=cells_per_m)
    obs_bin = (((obs_c >= 3) | tall_wall_c) & (~bridge_c_pad)).astype(np.uint8)
    obs_bin = cv2.morphologyEx(obs_bin, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    obs_bin = cv2.morphologyEx(obs_bin, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
    n_oc, o_lbl, _, _ = cv2.connectedComponentsWithStats(obs_bin)
    bldg_c = obs_bin > 0
    for ci in range(1, n_oc):
        filled = binary_fill_holes(o_lbl == ci)
        if float(np.sum(filled)) * (m_per_cell * m_per_cell) < 3.5:
            bldg_c |= filled
    building_mask = cv2.resize(bldg_c.astype(np.uint8) * 255, (w_map, w_map), interpolation=cv2.INTER_NEAREST) > 127
    building_mask &= ~bridge_mask
    return building_mask, bridge_mask


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Extract ALL directed RHD lanes & F1Tenth spawn poses from metric Mini-City PLY.")
    p.add_argument("--work_dir", type=str, default="logs/nurec_recon/minicity_20261225")
    p.add_argument("--ply_path", type=str, default="")
    p.add_argument("--use_3dgut", action="store_true", default=True)
    p.add_argument("--map_res", type=int, default=2048, help="Orthographic map resolution (px)")
    p.add_argument("--max_spawns", type=int, default=16, help="Maximum spawn poses to select")
    return p


def main() -> int:
    args = build_arg_parser().parse_args()
    work_dir = Path(args.work_dir).resolve()
    ply_path = Path(args.ply_path).resolve() if args.ply_path else (work_dir / "gsplat_out" / "minicity_metric_sh3.ply")
    out_dir = work_dir / "renders"
    out_dir.mkdir(parents=True, exist_ok=True)

    print(f"[Lanes] Loading metric SH-3 PLY: {ply_path}", flush=True)
    g = read_ply_gaussians(str(ply_path))
    pos = g["positions"]
    op = 1.0 / (1.0 + np.exp(-np.clip(g["densities"].reshape(-1), -30.0, 30.0)))
    rgb_all = np.clip(g["features_albedo"] * 0.28209479177387814 + 0.5, 0.0, 1.0)
    lum_all, sat_all = rgb_all.mean(axis=1), rgb_all.max(axis=1) - rgb_all.min(axis=1)

    opaque_mask = op >= 0.40
    floor_pts = pos[opaque_mask][np.abs(pos[opaque_mask, 2]) <= 0.12]
    p04, p96 = np.percentile(floor_pts, 4, axis=0), np.percentile(floor_pts, 96, axis=0)
    cx, cy = 0.5 * float(p04[0] + p96[0]), 0.5 * float(p04[1] + p96[1])
    span_x, span_y = float(p96[0] - p04[0]), float(p96[1] - p04[1])
    span_xy = max(span_x, span_y, 2.0)

    W_map = int(args.map_res)
    cam_h, view_span_m = 8.0 * span_xy, 1.18 * span_xy
    f_map = cam_h * W_map / view_span_m
    K_map = np.array([[f_map, 0.0, W_map / 2.0], [0.0, f_map, W_map / 2.0], [0.0, 0.0, 1.0]], dtype=np.float32)
    vm_top = look_at_viewmat(
        np.array([cx, cy, cam_h], dtype=np.float32),
        np.array([cx, cy, 0.0], dtype=np.float32),
        up=np.array([0.0, 1.0, 0.0], dtype=np.float32),
    )
    m_per_px, px_per_m = cam_h / f_map, f_map / cam_h
    print(f"[Lanes] Rendering {W_map}x{W_map} floor-only (Z<=0.11m) & scene (Z<=0.75m) 3DGUT ortho maps ({m_per_px*1000:.2f} mm/px)...", flush=True)

    floor_rgb = render_views_batch(g, [{"viewmat": vm_top, "K": K_map, "width": W_map, "height": W_map}], use_3dgut=args.use_3dgut, z_min_clip=-0.10, z_max_clip=0.11)[0]
    scene_rgb = render_views_batch(g, [{"viewmat": vm_top, "K": K_map, "width": W_map, "height": W_map}], use_3dgut=args.use_3dgut, z_min_clip=-0.10, z_max_clip=0.75)[0]
    cv2.imwrite(str(out_dir / "minicity_floor_ortho.jpg"), cv2.cvtColor(floor_rgb, cv2.COLOR_RGB2BGR), [int(cv2.IMWRITE_JPEG_QUALITY), 95])

    building_mask, bridge_mask = extract_3d_building_and_bridge_masks(
        pos, opaque_mask, lum_all, sat_all, cx=cx, cy=cy, view_span_m=view_span_m, w_map=W_map,
    )

    hsv = cv2.cvtColor(floor_rgb, cv2.COLOR_RGB2HSV)
    H, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    road_dark = (S < 68) & (V >= 10) & (V <= 112) & (~building_mask)
    road_clean = cv2.morphologyEx(road_dark.astype(np.uint8) * 255, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    road_clean = cv2.morphologyEx(road_clean, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (max(17, round(0.14 * px_per_m) | 1),) * 2)) > 0
    n_rc, r_lbl, r_st, _ = cv2.connectedComponentsWithStats(road_clean.astype(np.uint8))
    road_surface = np.zeros((W_map, W_map), dtype=bool)
    min_road_px = round(0.50 / (m_per_px * m_per_px))
    for ci in range(1, n_rc):
        if int(r_st[ci, cv2.CC_STAT_AREA]) >= min_road_px:
            road_surface |= (r_lbl == ci)

    interior_holes = binary_fill_holes(road_surface | bridge_mask) & (~road_surface) & (~bridge_mask)
    n_ih, ih_lbl, ih_st, _ = cv2.connectedComponentsWithStats(interior_holes.astype(np.uint8))
    for ci in range(1, n_ih):
        comp = ih_lbl == ci
        area_m2 = float(ih_st[ci, cv2.CC_STAT_AREA]) * (m_per_px * m_per_px)
        if 0.08 <= area_m2 <= 3.5 and float(np.mean(building_mask[comp])) >= 0.08:
            building_mask |= comp
    road_surface &= ~building_mask

    wall_r = max(9, round(0.16 * px_per_m) | 1)
    wall_pad = cv2.dilate(building_mask.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (wall_r, wall_r))) > 0
    road_zone = binary_dilation(road_surface, iterations=max(5, round(0.06 * px_per_m))) & (~building_mask)

    median_raw = road_zone & (~wall_pad) & (((H >= 15) & (H <= 44) & (S >= 78) & (V >= 85)) | ((H >= 5) & (H < 15) & (S >= 95) & (V >= 90)))
    median_u8 = cv2.morphologyEx(median_raw.astype(np.uint8) * 255, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n_yc, y_lbl, y_st, _ = cv2.connectedComponentsWithStats((median_u8 > 0).astype(np.uint8))
    yellow_clean = np.zeros((W_map, W_map), dtype=bool)
    min_y_px = max(25, round(0.0015 / (m_per_px * m_per_px)))
    for ci in range(1, n_yc):
        if int(y_st[ci, cv2.CC_STAT_AREA]) >= min_y_px:
            yellow_clean |= (y_lbl == ci)

    white_u8 = cv2.morphologyEx((road_zone & (S < 50) & (V >= 152)).astype(np.uint8) * 255, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n_wc, w_lbl, w_st, _ = cv2.connectedComponentsWithStats((white_u8 > 0).astype(np.uint8))
    white_solid, white_short = np.zeros((W_map, W_map), dtype=bool), np.zeros((W_map, W_map), dtype=bool)
    for ci in range(1, n_wc):
        area = int(w_st[ci, cv2.CC_STAT_AREA])
        diag_m = math.hypot(int(w_st[ci, cv2.CC_STAT_WIDTH]), int(w_st[ci, cv2.CC_STAT_HEIGHT])) * m_per_px
        if area >= 220 and diag_m >= 0.45:
            white_solid |= (w_lbl == ci)
        elif 16 <= area < 900 and 0.05 <= diag_m < 0.45:
            white_short |= (w_lbl == ci)

    cw_dil = cv2.dilate(white_short.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (max(13, round(0.13 * px_per_m) | 1),) * 2))
    n_cw, cw_lbl, _, _ = cv2.connectedComponentsWithStats(cw_dil)
    crosswalk_zone = np.zeros((W_map, W_map), dtype=bool)
    cw_centers: list[np.ndarray] = []
    for ci in range(1, n_cw):
        comp = cw_lbl == ci
        n_bars, _, _, _ = cv2.connectedComponentsWithStats((white_short & comp).astype(np.uint8))
        if (n_bars - 1) >= 4:
            crosswalk_zone |= comp
            cy_i, cx_i = np.nonzero(comp)
            cw_centers.append(np.array([cx + (float(cx_i.mean()) - W_map / 2.0) * m_per_px, cy - (float(cy_i.mean()) - W_map / 2.0) * m_per_px]))
    white_dashed = white_short & (~crosswalk_zone)

    inter_box_mask = np.zeros((W_map, W_map), dtype=bool)
    inter_centers: list[np.ndarray] = []
    if len(cw_centers) >= 2:
        cw_arr, used = np.asarray(cw_centers, dtype=np.float64), set()
        for i in range(len(cw_arr)):
            if i in used:
                continue
            grp = np.nonzero(np.hypot(cw_arr[:, 0] - cw_arr[i, 0], cw_arr[:, 1] - cw_arr[i, 1]) <= 1.45)[0]
            if grp.size >= 2:
                used.update(int(g_i) for g_i in grp)
                ic = cw_arr[grp].mean(axis=0)
                inter_centers.append(ic)
                cv2.circle(inter_box_mask.view(np.uint8), (round(W_map / 2.0 + (ic[0] - cx) * px_per_m), round(W_map / 2.0 - (ic[1] - cy) * px_per_m)), round(0.42 * px_per_m), 1, -1)

    S_grid = 1024
    m_per_px_s = m_per_px * (W_map / float(S_grid))
    y_small = cv2.resize((yellow_clean & (~inter_box_mask)).astype(np.uint8) * 255, (S_grid, S_grid), interpolation=cv2.INTER_AREA) > 35
    gap_k = max(5, round(0.14 / m_per_px_s) | 1)
    y_bridged = cv2.morphologyEx(y_small.astype(np.uint8) * 255, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (gap_k, gap_k))) > 0
    skel_yellow = zhang_suen_thin(cv2.dilate(y_bridged.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)

    median_polylines, junctions_world = skeleton_to_polylines_world(skel_yellow, cx=cx, cy=cy, w_img=S_grid, m_per_px=m_per_px_s)
    junctions_world.extend(inter_centers)

    lanes = build_directed_rhd_lanes(
        median_polylines, cx=cx, cy=cy, w_map=W_map, m_per_px=m_per_px,
        road_surface=road_surface, white_solid=white_solid, white_dashed=white_dashed,
        crosswalk_mask=crosswalk_zone, yellow_mask=yellow_clean,
        building_mask=building_mask, bridge_mask=bridge_mask,
        dt_building_m=distance_transform_edt(~building_mask).astype(np.float32) * float(m_per_px),
        dt_bridge_m=distance_transform_edt(~bridge_mask).astype(np.float32) * float(m_per_px),
        dt_yellow_m=distance_transform_edt(~yellow_clean).astype(np.float32) * float(m_per_px),
        dt_white_m=distance_transform_edt(~white_solid).astype(np.float32) * float(m_per_px),
        bbox_center=np.array([cx, cy], dtype=np.float64),
    )
    flat_lanes = [ln for ln in lanes if not ln["is_elevated_bridge"]]
    bridge_lanes = [ln for ln in lanes if ln["is_elevated_bridge"]]
    total_flat_len = sum(ln["length_m"] for ln in flat_lanes)

    spawns = select_car_spawn_poses(
        lanes, junctions_world, cx=cx, cy=cy, w_map=W_map, px_per_m=px_per_m,
        obstacle_mask=(building_mask | bridge_mask), min_spacing_m=0.85, max_spawns=int(args.max_spawns),
    )
    print(f"[Lanes] {len(median_polylines)} median edges -> {len(lanes)} RHD lanes ({len(flat_lanes)} flat = {total_flat_len:.2f} m, {len(bridge_lanes)} bridge) | {len(spawns)} spawns.", flush=True)

    # Diagnostic 4-panel + full-scene overlay + first-person 3DGUT spawn proof sheet
    p_sz = 768
    p1 = cv2.resize(floor_rgb, (p_sz, p_sz), interpolation=cv2.INTER_AREA)
    cv2.putText(p1, "1. Floor-Sliced 3DGUT Ortho (Z <= 0.11m)", (14, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (255, 255, 120), 2, cv2.LINE_AA)
    seg_vis = (floor_rgb.astype(np.float32) * 0.35).astype(np.uint8)
    seg_vis[road_surface] = np.clip(seg_vis[road_surface].astype(np.int32) + np.array([18, 30, 48]), 0, 255).astype(np.uint8)
    seg_vis[white_solid], seg_vis[white_dashed], seg_vis[crosswalk_zone], seg_vis[yellow_clean] = (245, 245, 255), (180, 220, 255), (0, 220, 255), (255, 235, 0)
    p2 = cv2.resize(seg_vis, (p_sz, p_sz), interpolation=cv2.INTER_AREA)
    cv2.putText(p2, "2. Road / Yellow / White / All Crosswalks", (14, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (255, 255, 120), 2, cv2.LINE_AA)
    obs_vis = (scene_rgb.astype(np.float32) * 0.45).astype(np.uint8)
    obs_vis[building_mask] = np.clip(obs_vis[building_mask].astype(np.int32) + np.array([165, 20, 20]), 0, 255).astype(np.uint8)
    obs_vis[bridge_mask] = np.clip(obs_vis[bridge_mask].astype(np.int32) + np.array([210, 110, 0]), 0, 255).astype(np.uint8)
    p3 = cv2.resize(obs_vis, (p_sz, p_sz), interpolation=cv2.INTER_AREA)
    cv2.putText(p3, "3. 3D Buildings (Red) & Elevated Bridge (Orange)", (14, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.68, (255, 255, 120), 2, cv2.LINE_AA)
    skel_vis = (cv2.resize(floor_rgb, (S_grid, S_grid), interpolation=cv2.INTER_AREA).astype(np.float32) * 0.45).astype(np.uint8)
    skel_vis[cv2.dilate(skel_yellow.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0] = (255, 240, 0)
    for jw in junctions_world:
        cv2.circle(skel_vis, (round(S_grid / 2.0 + (jw[0] - cx) / m_per_px_s), round(S_grid / 2.0 - (jw[1] - cy) / m_per_px_s)), 9, (0, 255, 255), 2)
    p4 = cv2.resize(skel_vis, (p_sz, p_sz), interpolation=cv2.INTER_AREA)
    cv2.putText(p4, "4. Clean Yellow-Median Skeleton & Junctions", (14, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.68, (255, 255, 120), 2, cv2.LINE_AA)
    cv2.imwrite(str(out_dir / "minicity_floor_diagnostic.jpg"), cv2.cvtColor(np.vstack([np.hstack([p1, p2]), np.hstack([p3, p4])]), cv2.COLOR_RGB2BGR), [int(cv2.IMWRITE_JPEG_QUALITY), 93])

    overlay = (scene_rgb.astype(np.float32) * 0.55).astype(np.uint8)
    overlay[bridge_mask] = np.clip(overlay[bridge_mask].astype(np.int32) + np.array([120, 50, 0]), 0, 255).astype(np.uint8)
    overlay[yellow_clean], overlay[white_solid] = (255, 230, 0), (230, 235, 255)
    palette = [(40, 235, 255), (60, 255, 130), (255, 150, 255), (120, 200, 255), (170, 255, 70), (255, 200, 90), (90, 255, 210), (200, 165, 255)]
    for ln in lanes:
        lxy = ln["xy"]
        poly = np.column_stack([np.clip(np.round(W_map / 2.0 + (lxy[:, 0] - cx) * px_per_m).astype(np.int32), 0, W_map - 1), np.clip(np.round(W_map / 2.0 - (lxy[:, 1] - cy) * px_per_m).astype(np.int32), 0, W_map - 1)])
        col = (255, 75, 45) if ln["is_elevated_bridge"] else palette[ln["lane_id"] % len(palette)]
        cv2.polylines(overlay, [poly], isClosed=ln["is_closed"], color=col, thickness=3, lineType=cv2.LINE_AA)
        for k in range(3, max(4, len(poly) - 3), max(5, round(0.95 / 0.04))):
            cv2.arrowedLine(overlay, tuple(poly[k].tolist()), tuple(poly[min(len(poly) - 1, k + 3)].tolist()), col, 3, tipLength=0.5, line_type=cv2.LINE_AA)
    for sp in spawns:
        draw_f1tenth_box(overlay, sp["pos_xyz"][0], sp["pos_xyz"][1], sp["travel_yaw_rad"], sp["spawn_id"], cx=cx, cy=cy, w_map=W_map, px_per_m=px_per_m)
    cv2.rectangle(overlay, (16, 16), (1440, 62), (14, 14, 14), -1)
    cv2.putText(overlay, f"AIROU Mini-City RHD Lanes ({len(flat_lanes)} flat, {len(bridge_lanes)} bridge-red) | {len(spawns)} Verified F1Tenth Spawns (Green 0.45x0.285m)", (28, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (240, 240, 240), 2, cv2.LINE_AA)
    cv2.imwrite(str(out_dir / "minicity_lanes_overlay.jpg"), cv2.cvtColor(overlay, cv2.COLOR_RGB2BGR), [int(cv2.IMWRITE_JPEG_QUALITY), 95])

    if spawns:
        W_car, H_car = 384, 384
        f_car = 0.5 * W_car / math.tan(0.5 * math.radians(F1TENTH_HFOV_DEG))
        K_car = np.array([[f_car, 0.0, W_car / 2.0], [0.0, f_car, H_car / 2.0], [0.0, 0.0, 1.0]], dtype=np.float32)
        pitch_rad = math.radians(-F1TENTH_PITCH_DEG)
        car_reqs = []
        for sp in spawns[:16]:
            yr, sx, sy = sp["travel_yaw_rad"], sp["pos_xyz"][0], sp["pos_xyz"][1]
            eye = np.array([sx + F1TENTH_CAM_FWD_M * math.cos(yr), sy + F1TENTH_CAM_FWD_M * math.sin(yr), F1TENTH_CAM_Z_M], dtype=np.float32)
            fwd = np.array([math.cos(pitch_rad) * math.cos(yr), math.cos(pitch_rad) * math.sin(yr), math.sin(pitch_rad)], dtype=np.float32)
            car_reqs.append({"viewmat": look_at_viewmat(eye, eye + fwd), "K": K_car, "width": W_car, "height": H_car})
        frames = render_views_batch(g, car_reqs, use_3dgut=args.use_3dgut)
        tiles = []
        for idx_f, sp in enumerate(spawns[:16]):
            tile = frames[idx_f].copy()
            cv2.rectangle(tile, (0, 0), (W_car, 42), (16, 16, 16), -1)
            cv2.putText(tile, f"{sp['spawn_id']} {sp['lane_name']}", (8, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (80, 255, 110), 1, cv2.LINE_AA)
            cv2.putText(tile, f"({sp['pos_xyz'][0]:+.2f},{sp['pos_xyz'][1]:+.2f}) yaw={sp['travel_yaw_deg']:+.0f}d nose={sp['nose_clear_m']:.2f}m", (8, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (230, 230, 170), 1, cv2.LINE_AA)
            tiles.append(tile)
        cols = 4
        rows = math.ceil(len(tiles) / cols)
        tiles.extend(np.zeros((H_car, W_car, 3), dtype=np.uint8) for _ in range(rows * cols - len(tiles)))
        grid_img = np.concatenate([np.concatenate(tiles[r * cols : (r + 1) * cols], axis=1) for r in range(rows)], axis=0)
        cv2.imwrite(str(out_dir / "minicity_spawn_views.jpg"), cv2.cvtColor(grid_img, cv2.COLOR_RGB2BGR), [int(cv2.IMWRITE_JPEG_QUALITY), 94])

    json_payload = {
        "ply_source": str(ply_path),
        "coord_frame": "minicity_metric_sh3_world_z0_flat_indoor",
        "f1tenth_spawn_convention": {
            "spawn_z_m": F1TENTH_SPAWN_Z_M, "settled_z_m": 0.0771,
            "yaw_convention": "+X nose-forward travel_yaw_rad; quat_wxyz = [cos(yaw/2), 0, 0, sin(yaw/2)]",
            "dimensions_m": {"length": F1TENTH_LENGTH_M, "width": F1TENTH_WIDTH_M},
        },
        "map_meta": {"center_xy_m": [round(cx, 4), round(cy, 4)], "span_xy_m": [round(span_x, 3), round(span_y, 3)], "m_per_px": round(float(m_per_px), 6)},
        "junctions_xy_m": [[round(float(j[0]), 4), round(float(j[1]), 4)] for j in junctions_world],
        "crosswalk_intersections_xy_m": [[round(float(j[0]), 4), round(float(j[1]), 4)] for j in inter_centers],
        "summary": {"num_median_edges": len(median_polylines), "num_lanes_total": len(lanes), "num_lanes_flat": len(flat_lanes), "num_lanes_bridge": len(bridge_lanes), "total_flat_lane_length_m": round(total_flat_len, 3), "num_spawns": len(spawns)},
        "spawn_poses": spawns,
        "lanes": [
            {
                "lane_id": ln["lane_id"], "name": ln["name"], "median_edge_id": ln["median_edge_id"],
                "direction_idx": ln["direction_idx"], "is_closed": ln["is_closed"],
                "is_elevated_bridge": ln["is_elevated_bridge"], "has_sublane_dashes": ln["has_sublane_dashes"],
                "length_m": ln["length_m"], "median_width_m": ln["median_width_m"], "mean_rhd_offset_m": ln["mean_rhd_offset_m"],
                "flat_valid_frac": ln["flat_valid_frac"], "bridge_overlap_frac": ln["bridge_overlap_frac"],
                "num_waypoints": int(ln["xy"].shape[0]),
                "waypoints_xy": [[round(float(p[0]), 4), round(float(p[1]), 4)] for p in ln["xy"]],
                "waypoints_yaw_rad": [round(float(v), 5) for v in ln["yaw"]],
                "waypoints_kappa": [round(float(v), 4) for v in ln["kappa"]],
                "waypoints_s_m": [round(float(v), 4) for v in ln["s"]],
                "waypoints_flat_valid": [bool(v) for v in ln["flat_valid"]],
            }
            for ln in lanes
        ],
    }
    json_path = out_dir / "minicity_lanes_and_spawns.json"
    json_path.write_text(json.dumps(json_payload, indent=2), encoding="utf-8")

    npz_path = out_dir / "minicity_lanes_and_spawns.npz"
    np.savez_compressed(
        str(npz_path),
        spawn_xyz=np.array([sp["pos_xyz"] for sp in spawns], dtype=np.float32) if spawns else np.zeros((0, 3), dtype=np.float32),
        spawn_yaw=np.array([sp["travel_yaw_rad"] for sp in spawns], dtype=np.float32) if spawns else np.zeros((0,), dtype=np.float32),
        spawn_quat_wxyz=np.array([sp["quat_wxyz"] for sp in spawns], dtype=np.float32) if spawns else np.zeros((0, 4), dtype=np.float32),
        spawn_lane_ids=np.array([sp["lane_id"] for sp in spawns], dtype=np.int32) if spawns else np.zeros((0,), dtype=np.int32),
        lane_waypoints_xy=np.vstack([ln["xy"] for ln in lanes]).astype(np.float32) if lanes else np.zeros((0, 2), dtype=np.float32),
        lane_waypoints_yaw=np.concatenate([ln["yaw"] for ln in lanes]).astype(np.float32) if lanes else np.zeros((0,), dtype=np.float32),
        lane_waypoints_kappa=np.concatenate([ln["kappa"] for ln in lanes]).astype(np.float32) if lanes else np.zeros((0,), dtype=np.float32),
        lane_waypoints_id=np.concatenate([np.full((ln["xy"].shape[0],), ln["lane_id"], dtype=np.int32) for ln in lanes]) if lanes else np.zeros((0,), dtype=np.int32),
        lane_waypoints_flat_valid=np.concatenate([ln["flat_valid"].astype(np.bool_) for ln in lanes]) if lanes else np.zeros((0,), dtype=np.bool_),
        junctions_xy=np.asarray(junctions_world, dtype=np.float32) if junctions_world else np.zeros((0, 2), dtype=np.float32),
    )
    print(f"[Lanes] Saved -> {json_path} & {npz_path}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
