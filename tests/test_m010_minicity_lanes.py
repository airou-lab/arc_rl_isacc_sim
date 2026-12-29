"""Pure-CPU Contract & Geometry Suite for M010 Mini-City RHD Lane Extraction & GUI Spawner."""

from __future__ import annotations

import ast
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.ndimage import distance_transform_edt

ROOT_DIR = Path(__file__).resolve().parent.parent
ARCPRO_LAB_DIR = ROOT_DIR / "arcproLab"
for _p in (str(ROOT_DIR), str(ARCPRO_LAB_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from arcproLab.mdp.minicity_lanes import (
    F1TENTH_SPAWN_Z_M,
    build_directed_rhd_lanes,
    configure_nurec_gui_rtx_settings,
    load_lanes_and_spawns,
    resolve_spawn_poses,
    select_car_spawn_poses,
    skeleton_to_polylines_world,
    zhang_suen_thin,
)
from arcproLab.scripts.extract_minicity_lanes import (
    extract_3d_building_and_bridge_masks,
)

pytestmark = pytest.mark.cpu


class _MockCarbSettings:
    def __init__(self) -> None:
        self.values: dict[str, object] = {}

    def set(self, key: str, value: object) -> None:
        self.values[key] = value


def _top_level_imported_modules(py_path: Path) -> set[str]:
    tree = ast.parse(py_path.read_text(encoding="utf-8"), filename=str(py_path))
    mods: set[str] = set()
    for node in tree.body:
        if isinstance(node, ast.Import):
            for alias in node.names:
                mods.add(alias.name.split(".")[0])
        elif isinstance(node, ast.ImportFrom) and node.module:
            mods.add(node.module.split(".")[0])
    return mods


def test_pure_cpu_import_hygiene_and_loc_caps():
    """Verify zero top-level GPU/Isaac/gsplat imports and Grug <500 LOC cap."""
    skel_mod = ARCPRO_LAB_DIR / "mdp" / "minicity_skeleton.py"
    lanes_mod = ARCPRO_LAB_DIR / "mdp" / "minicity_lanes.py"
    extract_cli = ARCPRO_LAB_DIR / "scripts" / "extract_minicity_lanes.py"
    gui_cli = ARCPRO_LAB_DIR / "scripts" / "view_minicity_gui.py"

    forbidden_core = {"isaaclab", "omni", "pxr", "carb", "gsplat", "torch"}
    assert not (_top_level_imported_modules(skel_mod) & forbidden_core)
    assert not (_top_level_imported_modules(lanes_mod) & forbidden_core)

    forbidden_cli = {"isaaclab", "omni", "pxr", "carb", "gsplat"}
    assert not (_top_level_imported_modules(extract_cli) & forbidden_cli)
    assert not (_top_level_imported_modules(gui_cli) & forbidden_cli)

    for p in (skel_mod, lanes_mod, extract_cli, gui_cli):
        loc = len(p.read_text(encoding="utf-8").splitlines())
        assert loc < 500, f"{p.name} exceeded 500 LOC target ({loc} lines)"


def test_zhang_suen_thin_and_skeleton_graph_cleanup():
    """Verify thinning reduces thick ribbons to 1px and prunes micro-spurs cleanly."""
    mask = np.zeros((256, 256), dtype=np.uint8)
    # 5px thick horizontal road median (length ~2.0 m at 0.01 m/px)
    mask[126:131, 20:220] = 1
    # Short 12px (0.12 m) noise spur attached to the middle (< min_spur_m=0.35 m)
    mask[114:127, 120:123] = 1

    skel = zhang_suen_thin(mask)
    assert skel.dtype == np.bool_
    assert int(skel.sum()) > 150
    assert int(skel.sum()) < 260

    polylines, _ = skeleton_to_polylines_world(
        skel,
        cx=0.0,
        cy=0.0,
        w_img=256,
        m_per_px=0.01,
        min_spur_m=0.35,
        min_edge_m=0.55,
    )
    assert len(polylines) == 1
    poly = polylines[0]
    span_x = float(poly[:, 0].max() - poly[:, 0].min())
    span_y = float(poly[:, 1].max() - poly[:, 1].min())
    assert span_x > 1.75
    assert span_y < 0.06  # Spur cleanly pruned without pulling median off-axis


def test_directed_rhd_lanes_bridge_flagging_and_spawn_selection():
    """Synthetic 2-way road: yellow median along Y=0, flat South EB lane, bridge on North WB lane."""
    w_map = 512
    m_per_px = 0.01  # 5.12 m x 5.12 m world
    px_per_m = 1.0 / m_per_px
    cx, cy = 0.0, 0.0

    def _fill_rect(mask: np.ndarray, x0: float, x1: float, y0: float, y1: float) -> None:
        u0 = max(0, round(w_map / 2.0 + (x0 - cx) * px_per_m))
        u1 = min(w_map, round(w_map / 2.0 + (x1 - cx) * px_per_m))
        v0 = max(0, round(w_map / 2.0 - (y1 - cy) * px_per_m))
        v1 = min(w_map, round(w_map / 2.0 - (y0 - cy) * px_per_m))
        mask[v0:v1, u0:u1] = True

    road_surface = np.zeros((w_map, w_map), dtype=bool)
    yellow_mask = np.zeros((w_map, w_map), dtype=bool)
    white_solid = np.zeros((w_map, w_map), dtype=bool)
    white_dashed = np.zeros((w_map, w_map), dtype=bool)
    crosswalk_mask = np.zeros((w_map, w_map), dtype=bool)
    building_mask = np.zeros((w_map, w_map), dtype=bool)
    bridge_mask = np.zeros((w_map, w_map), dtype=bool)

    # 2-way road: X in [-2.0, +2.0], Y in [-0.62, +0.62]
    _fill_rect(road_surface, -2.0, 2.0, -0.62, 0.62)
    _fill_rect(yellow_mask, -1.9, 1.9, -0.02, 0.02)
    _fill_rect(white_solid, -1.9, 1.9, -0.60, -0.57)  # South outer white line (EB right border)
    _fill_rect(white_solid, -1.9, 1.9, 0.57, 0.60)    # North outer white line (WB right border)
    # Crosswalk across X in [-0.30, +0.30]
    _fill_rect(crosswalk_mask, -0.30, 0.30, -0.60, 0.60)
    # Elevated bridge occupying the entire North (WB) half-road Y in [+0.06, +0.58]
    _fill_rect(bridge_mask, -1.8, 1.8, 0.06, 0.58)
    # Outer walls beyond +-0.90 m
    _fill_rect(building_mask, -2.5, 2.5, -2.5, -0.95)
    _fill_rect(building_mask, -2.5, 2.5, 0.95, 2.5)

    xs = np.linspace(-1.8, 1.8, 91)
    median_poly = np.column_stack([xs, np.zeros_like(xs)])

    lanes = build_directed_rhd_lanes(
        [median_poly],
        cx=cx,
        cy=cy,
        w_map=w_map,
        m_per_px=m_per_px,
        road_surface=road_surface,
        white_solid=white_solid,
        white_dashed=white_dashed,
        crosswalk_mask=crosswalk_mask,
        yellow_mask=yellow_mask,
        building_mask=building_mask,
        bridge_mask=bridge_mask,
        dt_building_m=distance_transform_edt(~building_mask).astype(np.float32) * m_per_px,
        dt_bridge_m=distance_transform_edt(~bridge_mask).astype(np.float32) * m_per_px,
        dt_yellow_m=distance_transform_edt(~yellow_mask).astype(np.float32) * m_per_px,
        dt_white_m=distance_transform_edt(~white_solid).astype(np.float32) * m_per_px,
        bbox_center=np.array([0.0, 0.0]),
    )
    assert len(lanes) == 2
    eb_lane = next(ln for ln in lanes if float(np.cos(ln["yaw"][len(ln["yaw"]) // 2])) > 0.9)
    wb_lane = next(ln for ln in lanes if float(np.cos(ln["yaw"][len(ln["yaw"]) // 2])) < -0.9)

    # Exact RHD geometry: EB travels +X -> sits on South side (Y < 0, yellow on LEFT)
    assert float(np.median(eb_lane["xy"][:, 1])) < -0.20
    assert not eb_lane["is_elevated_bridge"]
    assert eb_lane["flat_valid_frac"] > 0.85

    # WB travels -X -> sits on North side (Y > 0), which is occupied by the elevated bridge!
    assert float(np.median(wb_lane["xy"][:, 1])) > 0.20
    assert wb_lane["is_elevated_bridge"]

    spawns = select_car_spawn_poses(
        lanes,
        [],
        cx=cx,
        cy=cy,
        w_map=w_map,
        px_per_m=px_per_m,
        obstacle_mask=(building_mask | bridge_mask),
        min_spacing_m=0.80,
        max_spawns=8,
    )
    assert len(spawns) >= 2
    for sp in spawns:
        # Every selected spawn must lie on the flat EB lane, outside the crosswalk, with valid unit WXYZ quat
        assert sp["lane_id"] == eb_lane["lane_id"]
        assert sp["pos_xyz"][1] < -0.20
        assert abs(sp["pos_xyz"][2] - F1TENTH_SPAWN_Z_M) < 1e-6
        assert not (-0.30 <= sp["pos_xyz"][0] <= 0.30)  # Crosswalk strictly excluded
        qw, qx, qy, qz = sp["quat_wxyz"]
        assert abs(math.hypot(qw, qx, qy, qz) - 1.0) < 1e-5
        assert abs(qw - math.cos(0.5 * sp["travel_yaw_rad"])) < 1e-4
        assert abs(qz - math.sin(0.5 * sp["travel_yaw_rad"])) < 1e-4


def test_3d_tall_walls_separated_from_low_bridge_deck():
    """Verify tall perimeter walls (Z > 0.80m) go into building_mask and NOT bridge_mask."""
    rng = np.random.default_rng(7)
    # 1) Low dark interior bridge deck: X in [0.2, 1.0], Y in [-1.0, +1.0], Z in [0.20, 0.55]
    n_br = 8000
    br_pts = np.column_stack([rng.uniform(0.2, 1.0, n_br), rng.uniform(-1.0, 1.0, n_br), rng.uniform(0.20, 0.55, n_br)])
    # 2) Tall dark west perimeter wall: X in [-3.2, -3.0], Y in [-2.5, +2.5], Z in [0.15, 1.80]
    n_wl = 12000
    wl_pts = np.column_stack([rng.uniform(-3.2, -3.0, n_wl), rng.uniform(-2.5, 2.5, n_wl), rng.uniform(0.15, 1.80, n_wl)])

    pos = np.vstack([br_pts, wl_pts]).astype(np.float32)
    opaque = np.ones(pos.shape[0], dtype=bool)
    lum = np.full(pos.shape[0], 0.18, dtype=np.float32)
    sat = np.full(pos.shape[0], 0.05, dtype=np.float32)

    bldg_mask, bridge_mask = extract_3d_building_and_bridge_masks(
        pos, opaque, lum, sat, cx=0.0, cy=0.0, view_span_m=8.0, w_map=512, g_coarse=256,
    )
    # Sample center of bridge (0.6, 0.0) and center of west wall (-3.1, 0.0)
    px_per_m = 512.0 / 8.0
    u_br, v_br = round(256 + 0.6 * px_per_m), 256
    u_wl, v_wl = round(256 - 3.1 * px_per_m), 256
    assert bridge_mask[v_br, u_br], "Interior low elevated bridge must be detected in bridge_mask"
    assert not bridge_mask[v_wl, u_wl], "Tall perimeter wall must NOT leak into bridge_mask"
    assert bldg_mask[v_wl, u_wl], "Tall perimeter wall must be classified in building_mask"


def test_load_resolve_spawns_and_crisp_rtx_and_cli(tmp_path: Path):
    """Verify JSON/NPZ loading, --spawn_id resolution, DLSS/TAA-off RTX settings, and --list_spawns CLI."""
    sample = {
        "spawn_poses": [
            {"spawn_id": "S00", "lane_id": 0, "lane_name": "SOUTH_EB_1", "pos_xyz": [-2.0, -1.8, 0.088], "travel_yaw_rad": 0.0, "travel_yaw_deg": 0.0, "quat_wxyz": [1.0, 0.0, 0.0, 0.0], "lane_width_m": 0.6, "nose_clear_m": 1.38, "score": 6.2},
            {"spawn_id": "S01", "lane_id": 1, "lane_name": "NORTH_WB_1", "pos_xyz": [-0.2, 2.8, 0.088], "travel_yaw_rad": 3.14, "travel_yaw_deg": 180.0, "quat_wxyz": [0.0, 0.0, 0.0, 1.0], "lane_width_m": 0.7, "nose_clear_m": 1.38, "score": 5.1},
            {"spawn_id": "S02", "lane_id": 2, "lane_name": "EAST_NB_1", "pos_xyz": [3.1, -0.3, 0.088], "travel_yaw_rad": 1.57, "travel_yaw_deg": 90.0, "quat_wxyz": [0.7071, 0.0, 0.0, 0.7071], "lane_width_m": 0.6, "nose_clear_m": 1.38, "score": 6.0},
        ],
        "lanes": [
            {"lane_id": 0, "is_elevated_bridge": False, "waypoints_xy": [[-2.0, -1.8], [-1.0, -1.8]], "waypoints_yaw_rad": [0.0, 0.0], "waypoints_kappa": [0.0, 0.0], "waypoints_flat_valid": [True, True]},
        ],
    }
    json_p = tmp_path / "lanes.json"
    json_p.write_text(json.dumps(sample), encoding="utf-8")
    loaded = load_lanes_and_spawns(json_p)
    assert loaded["_flat_xy"].shape == (2, 2)

    # Explicit single, multi, auto, and unknown spawn_id handling
    s_pair = resolve_spawn_poses(loaded, spawn_spec="S02,S00", num_agents=2)
    assert [s["spawn_id"] for s in s_pair] == ["S02", "S00"]
    s_auto = resolve_spawn_poses(loaded, spawn_spec="auto", num_agents=2)
    assert len(s_auto) == 2 and s_auto[0]["spawn_id"] != s_auto[1]["spawn_id"]
    with pytest.raises(ValueError, match="Unknown spawn_id"):
        resolve_spawn_poses(loaded, spawn_spec="S99", num_agents=1)

    # NPZ round-trip loader check
    npz_p = tmp_path / "lanes.npz"
    np.savez_compressed(
        str(npz_p),
        spawn_xyz=np.array([[-2.0, -1.8, 0.088], [3.1, -0.3, 0.088]], dtype=np.float32),
        spawn_yaw=np.array([0.0, 1.57], dtype=np.float32),
        spawn_quat_wxyz=np.array([[1, 0, 0, 0], [0.7071, 0, 0, 0.7071]], dtype=np.float32),
        spawn_lane_ids=np.array([0, 2], dtype=np.int32),
        lane_waypoints_xy=np.array([[-2.0, -1.8], [-1.0, -1.8]], dtype=np.float32),
        lane_waypoints_yaw=np.array([0.0, 0.0], dtype=np.float32),
        lane_waypoints_kappa=np.array([0.0, 0.0], dtype=np.float32),
        lane_waypoints_id=np.array([0, 0], dtype=np.int32),
        lane_waypoints_flat_valid=np.array([True, True], dtype=np.bool_),
    )
    loaded_npz = load_lanes_and_spawns(npz_p)
    assert len(loaded_npz["spawn_poses"]) == 2
    assert loaded_npz["_flat_xy"].shape == (2, 2)

    # Crisp NuRec GUI RTX settings: DLSS & TAA strictly disabled by default
    mock_carb = _MockCarbSettings()
    applied = configure_nurec_gui_rtx_settings(mock_carb, disable_dlss_taa=True)
    assert mock_carb.values["/rtx/post/aa/op"] == 0
    assert mock_carb.values["/rtx/post/taa/enabled"] is False
    assert mock_carb.values["/rtx-transient/dlssg/enabled"] is False
    assert applied["/rtx/post/aa/op"] == 0

    mock_keep = _MockCarbSettings()
    configure_nurec_gui_rtx_settings(mock_keep, disable_dlss_taa=False)
    assert "/rtx/post/aa/op" not in mock_keep.values

    # Pure-CPU CLI --list_spawns smoke check (never touches Isaac Sim)
    cli = ARCPRO_LAB_DIR / "scripts" / "view_minicity_gui.py"
    res = subprocess.run(
        [sys.executable, str(cli), "--list_spawns", "--lanes_json", str(json_p)],
        capture_output=True,
        text=True,
        check=True,
    )
    assert "SOUTH_EB_1" in res.stdout and "EAST_NB_1" in res.stdout
