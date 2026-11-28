#!/usr/bin/env python3
"""Adversarial Pure-CPU Regression & Contract Suite for Milestone M006 Stage 2 & Phase 02
(`tests/test_stage2_and_phase02_contracts.py`).

Covers all 8 bug fixes across Stage 2 (3-branch Right-turn & RHD safety) and Phase 02
(Stop-Bar FSM, VisualStopLineDetector pinhole calibration, action throttle gating,
red-light reward budget, post-dwell stationary timer, and ARCProCritic symmetry/variance healing).
"""

from __future__ import annotations

import math
import os
import sys

import gymnasium as gym
import numpy as np
import pytest
import torch

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARCPRO_LAB_DIR = os.path.join(ROOT_DIR, "arcproLab")
SCRIPTS_DIR = os.path.join(ARCPRO_LAB_DIR, "scripts")
for _p in (ROOT_DIR, ARCPRO_LAB_DIR, SCRIPTS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import mdp.go_signal_manager as gsm_mod  # noqa: E402
import mdp.rewards as mdp_rew  # noqa: E402
import mdp.road_manager as rm_mod  # noqa: E402
import mdp.terminations as mdp_term  # noqa: E402
import mdp.track_manager as tm_mod  # noqa: E402
from agents.skrl_models import VISUAL_FEATURE_DIM, ARCProCritic  # noqa: E402
from arcpro_env_cfg import ARCProSceneCfg  # noqa: E402
from mdp.actions import (  # noqa: E402
    AckermannDifferentialVelocityAction,
    AckermannDifferentialVelocityActionCfg,
    AckermannSteeringAction,
    AckermannSteeringActionCfg,
    CombinedDriveAction,
    CombinedDriveActionCfg,
    GroupedJointVelocityAction,
    GroupedJointVelocityActionCfg,
    get_normalized_actions,
)
from mdp.go_signal_manager import (  # noqa: E402
    GoSignalManager,
    StopLineDetectionContext,
    StopLineDetectorConfig,
    VisualStopLineDetector,
    _State,
    default_arcpro_detector_config,
    get_go_signal_manager,
)
from mdp.road_manager import get_road_manager  # noqa: E402
from mdp.track_graph import NUM_ROUTES, load_three_loop_graph  # noqa: E402
from mdp.track_manager import get_track_manager  # noqa: E402
from mdp.track_topology import (  # noqa: E402
    BOUNDARY_WARN_MARGIN,
    TELEMETRY_DIM,
    TELEMETRY_MIRROR_SIGNS,
    in_four_way_junction,
    in_stop_bar_approach,
)

pytestmark = pytest.mark.cpu


@pytest.fixture(autouse=True)
def _isolate_singletons_and_env(monkeypatch):
    """Reset global singletons and environment variables around every test."""
    for key in (
        "ARCPRO_ENABLE_GO_SIGNAL",
        "ARCPRO_STOP_DWELL_STEPS",
        "ARCPRO_RANDOMIZE_TURN_TOKENS",
        "ARCPRO_MULTI_BRANCH",
        "ARCPRO_THREE_LOOP_GRAPH",
        "ARCPRO_ALLOWED_TOKENS",
        "ARCPRO_FORCE_TURN_TOKEN",
        "ARCPRO_FORCE_EDGE",
        "ARCPRO_FORCE_SECTOR",
    ):
        monkeypatch.delenv(key, raising=False)
    gsm_mod._GO_SIGNAL_MANAGER = None
    rm_mod._ROAD_MANAGER = None
    tm_mod._TRACK_MANAGER = None
    yield
    gsm_mod._GO_SIGNAL_MANAGER = None
    rm_mod._ROAD_MANAGER = None
    tm_mod._TRACK_MANAGER = None


class _DummyRobotData:
    def __init__(self, num_envs: int, device: str = "cpu"):
        self.root_pos_w = torch.zeros((num_envs, 3), dtype=torch.float32, device=device)
        self.root_quat_w = torch.tensor(
            [[1.0, 0.0, 0.0, 0.0]] * num_envs, dtype=torch.float32, device=device
        )
        self.root_lin_vel_b = torch.zeros(
            (num_envs, 3), dtype=torch.float32, device=device
        )
        self.root_lin_vel_b[:, 0] = 0.45
        self.root_ang_vel_b = torch.zeros(
            (num_envs, 3), dtype=torch.float32, device=device
        )


class _DummyRobot:
    def __init__(self, num_envs: int, device: str = "cpu"):
        self.data = _DummyRobotData(num_envs, device)
        self.last_vel_target = None
        self.last_pos_target = None

    def find_joints(self, joint_names):
        if len(joint_names) == 2 and any("Steer" in n for n in joint_names):
            return [0, 1], ["Joint_Steer_L", "Joint_Steer_R"]
        return [0, 1, 2, 3], [
            "Joint_Drive_FL",
            "Joint_Drive_FR",
            "Joint_Drive_RL",
            "Joint_Drive_RR",
        ]

    def set_joint_velocity_target(self, target, joint_ids=None):
        self.last_vel_target = target.clone()

    def set_joint_position_target(self, target, joint_ids=None):
        self.last_pos_target = target.clone()


class _DummyActionManager:
    def __init__(self, num_envs: int, device: str = "cpu"):
        self.action = torch.zeros((num_envs, 2), dtype=torch.float32, device=device)
        self._terms = {}

    def get_term(self, name: str):
        return self._terms.get(name, None)


class _DummyScene(dict):
    def __init__(self, num_envs: int, device: str = "cpu"):
        super().__init__(robot=_DummyRobot(num_envs, device), sensors={})
        self.num_envs = num_envs
        self.env_origins = torch.zeros(
            (num_envs, 3), dtype=torch.float32, device=device
        )


class _DummyEnv:
    def __init__(self, num_envs: int = 1, device: str = "cpu", with_scene: bool = True):
        self.num_envs = num_envs
        self.device = device
        self.step_dt = 0.02
        self.common_step_counter = 1
        self.extras = {}
        self.scene = _DummyScene(num_envs, device) if with_scene else None
        self.action_manager = _DummyActionManager(num_envs, device)
        self.reset_terminated = torch.zeros(num_envs, dtype=torch.bool, device=device)
        self.episode_length_buf = torch.full(
            (num_envs,), 50, dtype=torch.long, device=device
        )


def _synthesize_stop_bar_frame(
    row: int = 121,
    width_px: int = 60,
    thickness_px: int = 3,
    batch_size: int | None = None,
) -> np.ndarray | torch.Tensor:
    """Synthesize a (224, 224, 3) uint8 road frame with a transverse white stop bar at `row`."""
    img = np.zeros((224, 224, 3), dtype=np.uint8)
    r0 = max(0, row)
    r1 = min(224, r0 + thickness_px)
    c0 = (224 - width_px) // 2
    c1 = c0 + width_px
    img[r0:r1, c0:c1, :] = 255
    if batch_size is not None:
        return torch.from_numpy(img).unsqueeze(0).repeat(batch_size, 1, 1, 1)
    return img


# =============================================================================
# 1. Camera Intrinsics & Pinhole Projection (`default_arcpro_detector_config`)
# =============================================================================


def test_camera_intrinsics_and_pinhole_stop_bar_projection():
    """Verify default_arcpro_detector_config() matches ARCProSceneCfg.tiled_camera and projects 0.44m bar accurately."""
    cfg = default_arcpro_detector_config()
    cam_cfg = ARCProSceneCfg.tiled_camera

    assert cfg.img_width == cam_cfg.width == 224
    assert cfg.img_height == cam_cfg.height == 224
    assert math.isclose(
        cfg.horizontal_aperture, cam_cfg.spawn.horizontal_aperture, rel_tol=1e-6
    )
    assert math.isclose(cfg.horizontal_aperture, 6.06, rel_tol=1e-6)
    assert math.isclose(cfg.focal_length, cam_cfg.spawn.focal_length, rel_tol=1e-6)
    assert math.isclose(cfg.focal_length, 1.93, rel_tol=1e-6)
    assert math.isclose(cfg.camera_height_m, cam_cfg.offset.pos[2], rel_tol=1e-6)
    assert math.isclose(cfg.camera_height_m, 0.18, rel_tol=1e-6)

    w_q, _, y_q, _ = cam_cfg.offset.rot
    expected_pitch_rad = 2.0 * math.atan2(y_q, w_q)
    assert math.isclose(cfg.camera_pitch_rad, expected_pitch_rad, rel_tol=1e-6)
    assert math.isclose(math.degrees(cfg.camera_pitch_rad), 15.0, abs_tol=0.05)

    assert math.isclose(cfg.roi_top_ratio, 0.45, rel_tol=1e-6)
    assert cfg.min_line_width_px == 32
    assert cfg.max_line_thickness_px == 40
    assert math.isclose(cfg.min_fraction, 0.15, rel_tol=1e-6)

    # Synthesize 60px-wide (0.407m lane at 0.45m under 115 deg HFOV), 3px-thick white bar at row=121
    synth_img = _synthesize_stop_bar_frame(row=121, width_px=60, thickness_px=3)
    ctx = StopLineDetectionContext(image=synth_img, active=True)

    cal_detector = VisualStopLineDetector(cfg)
    cal_res = cal_detector.detect(ctx)
    assert cal_res.detected is True
    assert 0.38 <= cal_res.distance_m < 0.45, (
        f"Expected calibrated distance in [0.38, 0.45), got {cal_res.distance_m:.4f}m"
    )

    # Uncalibrated default StopLineDetectorConfig() either misses (60/224 < 0.35 min_fraction) or mis-projects > 3.0m
    uncal_detector = VisualStopLineDetector(StopLineDetectorConfig())
    uncal_res = uncal_detector.detect(ctx)
    assert (not uncal_res.detected) or (uncal_res.distance_m > 3.0)


# =============================================================================
# 2. GoSignalManager Opt-In, Approach `active_mask`, and `_stopped_in_zone` Latch
# =============================================================================


def test_go_signal_manager_opt_in_and_stopped_in_zone_double_stop_latch(monkeypatch):
    """Verify ARCPRO_ENABLE_GO_SIGNAL opt-in and _stopped_in_zone single-stop latch per junction approach."""
    bar_batch = _synthesize_stop_bar_frame(
        row=121, width_px=60, thickness_px=3, batch_size=1
    )
    clear_batch = torch.zeros((1, 224, 224, 3), dtype=torch.uint8)

    # 1. Default when ARCPRO_ENABLE_GO_SIGNAL is unset: disabled, returns 1.0 without running vision
    mgr_default = get_go_signal_manager(num_envs=1, device="cpu")
    assert mgr_default.is_enabled() is False
    sig = mgr_default.update(bar_batch, active_mask=torch.tensor([True]))
    assert torch.equal(sig, torch.tensor([1.0]))
    assert int(mgr_default.state[0].item()) == int(_State.APPROACH)

    # 2. Enabled when ARCPRO_ENABLE_GO_SIGNAL=1
    gsm_mod._GO_SIGNAL_MANAGER = None
    monkeypatch.setenv("ARCPRO_ENABLE_GO_SIGNAL", "1")
    mgr_env = get_go_signal_manager(num_envs=1, device="cpu")
    assert mgr_env.is_enabled() is True

    # 3. _stopped_in_zone latch prevents double-stop while active_mask remains True
    mgr = GoSignalManager(
        num_envs=1,
        device="cpu",
        dwell_steps=3,
        depart_clear_steps=2,
        enabled=True,
    )
    active_true = torch.tensor([True])
    active_false = torch.tensor([False])

    # Step 1: APPROACH -> STOP
    sig = mgr.update(bar_batch, active_mask=active_true)
    assert float(sig[0].item()) == 0.0
    assert int(mgr.state[0].item()) == int(_State.STOP)
    assert bool(mgr._stopped_in_zone[0].item()) is True

    # Steps 2 & 3: Dwelling at STOP (dwell_counter = 1, 2 < 3)
    for expected_dwell in (1, 2):
        sig = mgr.update(bar_batch, active_mask=active_true)
        assert float(sig[0].item()) == 0.0
        assert int(mgr.state[0].item()) == int(_State.STOP)
        assert int(mgr.dwell_counter[0].item()) == expected_dwell

    # Step 4: dwell_counter reaches 3 -> DEPART (go_signal = 1.0)
    sig = mgr.update(bar_batch, active_mask=active_true)
    assert float(sig[0].item()) == 1.0
    assert int(mgr.state[0].item()) == int(_State.DEPART)

    # Steps 5 & 6: 2 clear frames -> DEPART -> APPROACH while still inside active_mask=True
    sig = mgr.update(clear_batch, active_mask=active_true)
    assert int(mgr.state[0].item()) == int(_State.DEPART)
    sig = mgr.update(clear_batch, active_mask=active_true)
    assert int(mgr.state[0].item()) == int(_State.APPROACH)
    assert float(sig[0].item()) == 1.0
    assert bool(mgr._stopped_in_zone[0].item()) is True

    # Step 7: Bar still in view while active_mask stays True -> MUST NOT re-trigger STOP!
    sig = mgr.update(bar_batch, active_mask=active_true)
    assert float(sig[0].item()) == 1.0
    assert int(mgr.state[0].item()) == int(_State.APPROACH)

    # Step 8: Vehicle exits approach zone (active_mask: True -> False) -> clears _stopped_in_zone latch
    sig = mgr.update(clear_batch, active_mask=active_false)
    assert bool(mgr._stopped_in_zone[0].item()) is False
    assert float(sig[0].item()) == 1.0

    # Step 9: Vehicle enters next junction approach (active_mask: False -> True) -> triggers STOP normally
    sig = mgr.update(bar_batch, active_mask=active_true)
    assert float(sig[0].item()) == 0.0
    assert int(mgr.state[0].item()) == int(_State.STOP)
    assert bool(mgr._stopped_in_zone[0].item()) is True

    # Also verify 8-arm RHD spatial pre-gate activates on J55 North approach and rejects mid-straightaway
    assert bool(in_stop_bar_approach(-16.20, -5.50, 0.50).item()) is True
    assert bool(in_stop_bar_approach(-10.00, -7.10, 5.00).item()) is False


# =============================================================================
# 3. `actions.py` `_processed_actions` Throttle Gate (`_apply_go_signal_gate`)
# =============================================================================


def test_action_terms_go_signal_throttle_gate_preserves_raw_actions():
    """Verify go_signal=0 zeroes wheel velocities and sets normalized_actions=-1 while keeping raw_actions intact."""
    env = _DummyEnv(num_envs=2, device="cpu")
    env.extras["go_signal"] = torch.tensor([1.0, 0.0], dtype=torch.float32)

    steer_cfg = AckermannSteeringActionCfg(
        asset_name="robot",
        joint_names=["Joint_Steer_L", "Joint_Steer_R"],
        wheelbase=0.33,
        track_width=0.28,
        max_steering_angle=0.68,
    )
    steer_term = AckermannSteeringAction(steer_cfg, env)
    steer_term.process_actions(torch.tensor([[0.25], [-0.30]], dtype=torch.float32))
    env.action_manager._terms["a_steering"] = steer_term

    raw_drive = torch.tensor([[0.5], [0.8]], dtype=torch.float32)

    for cfg_cls, term_cls in (
        (GroupedJointVelocityActionCfg, GroupedJointVelocityAction),
        (AckermannDifferentialVelocityActionCfg, AckermannDifferentialVelocityAction),
    ):
        cfg = cfg_cls(
            asset_name="robot",
            joint_names=["Joint_Drive_.*"],
            scale=20.0,
            offset=20.0,
        )
        term = term_cls(cfg, env)
        term.process_actions(raw_drive.clone())

        # Env 0 (go_signal=1.0): positive wheel velocity, normalized_actions == 0.5
        assert bool((term.processed_actions[0] > 0.0).all().item()) is True
        assert math.isclose(float(term.raw_actions[0, 0].item()), 0.5, rel_tol=1e-6)
        assert math.isclose(
            float(term.normalized_actions[0, 0].item()), 0.5, rel_tol=1e-6
        )

        # Env 1 (go_signal=0.0): 0.0 rad/s wheel velocity, raw_actions un-mutated (0.8), normalized_actions == -1.0
        assert torch.allclose(
            term.processed_actions[1], torch.zeros_like(term.processed_actions[1])
        )
        assert math.isclose(float(term.raw_actions[1, 0].item()), 0.8, rel_tol=1e-6)
        assert math.isclose(
            float(term.normalized_actions[1, 0].item()), -1.0, rel_tol=1e-6
        )

        env.action_manager._terms["b_drive"] = term
        norm_act = get_normalized_actions(env)
        assert math.isclose(float(norm_act[0, 1].item()), 0.5, rel_tol=1e-6)
        assert math.isclose(float(norm_act[1, 1].item()), -1.0, rel_tol=1e-6)

    # CombinedDriveAction (2D [throttle, brake] in [0, 1])
    comb_cfg = CombinedDriveActionCfg(
        asset_name="robot",
        joint_names=["Joint_Drive_.*"],
        scale=20.0,
        offset=20.0,
    )
    comb_term = CombinedDriveAction(comb_cfg, env)
    raw_comb = torch.tensor([[0.6, 0.0], [0.9, 0.0]], dtype=torch.float32)
    comb_term.process_actions(raw_comb.clone())
    assert bool((comb_term.processed_actions[0] > 0.0).all().item()) is True
    assert torch.allclose(
        comb_term.processed_actions[1], torch.zeros_like(comb_term.processed_actions[1])
    )
    assert torch.allclose(comb_term.raw_actions[1], torch.tensor([0.9, 0.0]))
    assert torch.allclose(comb_term.normalized_actions[1], torch.tensor([0.0, 1.0]))


# =============================================================================
# 4. Stage 2 Right-Turn Inner-Apex White-Curb Protection & RHD Oncoming Guard
# =============================================================================


def test_stage2_right_turn_white_curb_protection_and_24_route_clearance():
    """Verify J55 white corner curbs terminate and penalize in graph_mode while all 24 route centerlines pass."""
    # 1. Inside J55 (e.g. (-16.20, -6.50)), graph_mode_active=True must NOT mask white curb contact or warning margin
    env = _DummyEnv(num_envs=1, device="cpu", with_scene=False)
    env.episode_length_buf[:] = 50
    env.extras.update(
        {
            "local_pos": torch.tensor([[-16.20, -6.50, 0.12]], dtype=torch.float32),
            "lat_err": torch.tensor([-0.19], dtype=torch.float32),
            "head_err": torch.tensor([0.0], dtype=torch.float32),
            "kappa": torch.tensor([-1.5], dtype=torch.float32),
            "lookahead_kappa": torch.tensor([-1.5], dtype=torch.float32),
            "dist_y": torch.tensor([0.25], dtype=torch.float32),
            "dist_w": torch.tensor(
                [0.005], dtype=torch.float32
            ),  # < BOUNDARY_CONTACT_WHITE_CORNER (0.012)
            "dist_g": torch.tensor([0.20], dtype=torch.float32),
            "turn_token": torch.tensor([1.0], dtype=torch.float32),
            "branch_token": torch.tensor([1.0], dtype=torch.float32),
            "go_signal": torch.tensor([1.0], dtype=torch.float32),
            "multi_branch_active": True,
            "graph_mode_active": True,
        }
    )
    assert bool(in_four_way_junction(-16.20, -6.50).item()) is True
    terminated = mdp_term.white_line_contact(env)
    assert bool(terminated[0].item()) is True, (
        "Right-turn inner-apex white curb contact inside J55 must terminate in graph_mode_active=True!"
    )

    env.extras["dist_w"] = torch.tensor(
        [0.10], dtype=torch.float32
    )  # < BOUNDARY_WARN_MARGIN (0.170)
    b_pen = mdp_rew.boundary_penalty(env)
    expected_pen = -(BOUNDARY_WARN_MARGIN - 0.10) * 160.0
    assert math.isclose(float(b_pen[0].item()), expected_pen, rel_tol=1e-5)

    # 2. All 24 route centerlines have zero white-line terminations in graph_mode_active=True
    graph = load_three_loop_graph(device="cpu")
    tm = get_track_manager(device="cpu")
    for r_id in range(NUM_ROUTES):
        r_len = int(graph.route_lengths[r_id].item())
        pts_xy = graph.route_waypoints[r_id, :r_len:25, :2]
        pts_3d = torch.zeros((pts_xy.shape[0], 3), dtype=torch.float32)
        pts_3d[:, :2] = pts_xy
        dist_y, dist_w, dist_g = tm.compute_marker_distances(pts_3d)
        kappas = graph.route_curvatures[r_id, :r_len:25]

        env_r = _DummyEnv(num_envs=pts_xy.shape[0], device="cpu", with_scene=False)
        env_r.episode_length_buf[:] = 50
        env_r.extras.update(
            {
                "local_pos": pts_3d,
                "lat_err": torch.zeros_like(dist_w),
                "head_err": torch.zeros_like(dist_w),
                "kappa": kappas,
                "lookahead_kappa": kappas,
                "dist_y": dist_y,
                "dist_w": dist_w,
                "dist_g": dist_g,
                "turn_token": torch.zeros_like(dist_w),
                "branch_token": torch.zeros_like(dist_w),
                "go_signal": torch.ones_like(dist_w),
                "multi_branch_active": True,
                "graph_mode_active": True,
            }
        )
        term_r = mdp_term.white_line_contact(env_r)
        assert not bool(term_r.any().item()), (
            f"Route {r_id} centerline triggered false white_line_contact!"
        )


def test_universal_rhd_oncoming_lane_guard_and_pre_turn_lead_window():
    """Verify oncoming lane termination/centering penalty, handoff lat_err guard, and 65/45 WP pre_turn_lead."""
    # 1. Oncoming lane outside J55/J18 (lat_err = +0.32m, dist_y = 0.12m, dist_w = 0.28m)
    env = _DummyEnv(num_envs=1, device="cpu", with_scene=False)
    env.scene = _DummyScene(1, "cpu")
    env.scene["robot"].data.root_lin_vel_b[0, 0] = 0.45
    env.episode_length_buf[:] = 50
    env.extras.update(
        {
            "_road_state_cache_valid": True,
            "local_pos": torch.tensor([[-10.0, -7.10, 0.12]], dtype=torch.float32),
            "lat_err": torch.tensor([0.32], dtype=torch.float32),
            "head_err": torch.tensor([0.0], dtype=torch.float32),
            "kappa": torch.tensor([0.0], dtype=torch.float32),
            "lookahead_kappa": torch.tensor([0.0], dtype=torch.float32),
            "dist_y": torch.tensor([0.12], dtype=torch.float32),
            "dist_w": torch.tensor([0.28], dtype=torch.float32),
            "dist_g": torch.tensor([10.0], dtype=torch.float32),
            "turn_token": torch.tensor([0.0], dtype=torch.float32),
            "branch_token": torch.tensor([0.0], dtype=torch.float32),
            "go_signal": torch.tensor([1.0], dtype=torch.float32),
            "multi_branch_active": True,
            "graph_mode_active": True,
        }
    )
    # Use scene=None for white_line_contact fallback state check so exact synthetic distances are evaluated
    env_no_scene = _DummyEnv(num_envs=1, device="cpu", with_scene=False)
    env_no_scene.episode_length_buf[:] = 50
    env_no_scene.extras.update(env.extras)
    assert bool(mdp_term.white_line_contact(env_no_scene)[0].item()) is True

    # lane_centering_reward must return -1.0 (not positive centering reward)
    r_cent = mdp_rew.lane_centering_reward(env)
    assert math.isclose(float(r_cent[0].item()), -1.0, rel_tol=1e-5)

    # 2. RoadManager rejects route handoff when |lat_err| > 0.25 and accepts when |lat_err| <= 0.25
    tm = get_track_manager(device="cpu")
    graph = tm.ensure_graph_loaded()
    rm = get_road_manager(num_envs=1, num_agents=1, device="cpu")
    rm.set_route_state(edge_ids=0, mission_tokens=-1.0)
    route_id = int(rm.get_active_route_ids()[0].item())
    handoff_idx = int(graph.route_handoff_idx[route_id].item())
    wp = graph.route_waypoints[route_id, handoff_idx]
    wp_yaw = float(wp[2].item())
    normal_x, normal_y = math.sin(wp_yaw), -math.cos(wp_yaw)

    tm.last_indices = torch.tensor([handoff_idx], dtype=torch.long)
    tm.last_route_ids = torch.tensor([route_id], dtype=torch.long)

    # Offset by +0.32m into oncoming lane -> handoff rejected
    bad_pos = torch.tensor(
        [
            [
                float(wp[0].item()) + 0.32 * normal_x,
                float(wp[1].item()) + 0.32 * normal_y,
            ]
        ],
        dtype=torch.float32,
    )
    rm._update_graph_mode(bad_pos)
    assert bool(rm.just_exited[0].item()) is False
    assert int(rm.junction_completions[0].item()) == 0

    # Centered (lat_err = 0.0) -> handoff accepted
    good_pos = wp[:2].unsqueeze(0).clone()
    rm._update_graph_mode(good_pos)
    assert bool(rm.just_exited[0].item()) is True
    assert int(rm.junction_completions[0].item()) == 1

    # 3. Verify pre_turn_lead = 65 for Right turns (branch_id == 2) and go_signal <= 0.5 vs 45 for Left/Straight
    rm.set_route_state(edge_ids=0, mission_tokens=-1.0)
    route_left = int(rm.get_active_route_ids()[0].item())
    edge_end_left = int(graph.route_edge_end_idx[route_left].item())
    probe_idx_left = (
        edge_end_left - 50
    )  # strictly between edge_end - 65 and edge_end - 45
    pos_probe_left = graph.route_waypoints[route_left, probe_idx_left, :2].unsqueeze(0)
    tm.last_indices = torch.tensor([probe_idx_left], dtype=torch.long)
    tm.last_route_ids = torch.tensor([route_left], dtype=torch.long)

    # Left turn with go_signal = 1.0 at edge_end - 50 -> outside 45-WP window -> turn_token == 0.0
    rm._update_graph_mode(pos_probe_left, go_signal=torch.tensor([1.0]))
    assert math.isclose(float(rm.turn_tokens[0, 0].item()), 0.0, abs_tol=1e-6)

    # Left turn with go_signal = 0.0 (red hold) at edge_end - 50 -> inside 65-WP window -> turn_token == -1.0
    rm._update_graph_mode(pos_probe_left, go_signal=torch.tensor([0.0]))
    assert math.isclose(float(rm.turn_tokens[0, 0].item()), -1.0, abs_tol=1e-6)

    # Right turn (branch_id == 2) with go_signal = 1.0 at edge_end - 50 -> inside 65-WP window -> turn_token == +1.0
    rm.set_route_state(edge_ids=0, mission_tokens=1.0)
    route_right = int(rm.get_active_route_ids()[0].item())
    edge_end_right = int(graph.route_edge_end_idx[route_right].item())
    probe_idx_right = edge_end_right - 50
    pos_probe_right = graph.route_waypoints[route_right, probe_idx_right, :2].unsqueeze(
        0
    )
    tm.last_indices = torch.tensor([probe_idx_right], dtype=torch.long)
    tm.last_route_ids = torch.tensor([route_right], dtype=torch.long)
    rm._update_graph_mode(pos_probe_right, go_signal=torch.tensor([1.0]))
    assert math.isclose(float(rm.turn_tokens[0, 0].item()), 1.0, abs_tol=1e-6)


# =============================================================================
# 5. Red-Light (`go_signal == 0.0`) Reward Budget & Post-Dwell Stationary Timer
# =============================================================================


def test_red_light_reward_budget_and_post_dwell_stationary_timer():
    """Verify full stop at go_signal=0 beats running the red light and stationary_pen_timer resets post-dwell."""
    # Env 0: Full stop at red light (v = 0.0, raw_drive = -1.0, steer = 0.0)
    # Env 1: Running red light (v = 0.50 m/s, raw_drive = +0.2, steer = 0.0)
    env = _DummyEnv(num_envs=2, device="cpu")
    env.scene["robot"].data.root_lin_vel_b[0, 0] = 0.0
    env.scene["robot"].data.root_lin_vel_b[1, 0] = 0.50
    env.action_manager.action = torch.tensor(
        [[0.0, -1.0], [0.0, 0.2]], dtype=torch.float32
    )
    env.extras.update(
        {
            "_road_state_cache_valid": True,
            "local_pos": torch.tensor(
                [[-16.20, -5.50, 0.12], [-16.20, -5.50, 0.12]], dtype=torch.float32
            ),
            "lat_err": torch.zeros(2, dtype=torch.float32),
            "head_err": torch.zeros(2, dtype=torch.float32),
            "kappa": torch.zeros(2, dtype=torch.float32),
            "lookahead_kappa": torch.zeros(2, dtype=torch.float32),
            "dist_y": torch.full((2,), 0.20, dtype=torch.float32),
            "dist_w": torch.full((2,), 0.20, dtype=torch.float32),
            "dist_g": torch.full((2,), 0.30, dtype=torch.float32),
            "turn_token": torch.zeros(2, dtype=torch.float32),
            "branch_token": torch.zeros(2, dtype=torch.float32),
            "go_signal": torch.zeros(2, dtype=torch.float32),
            "track_dir": torch.ones(2, dtype=torch.float32),
        }
    )

    tm = get_track_manager(device="cpu")
    tm.last_indices = torch.tensor([100, 100], dtype=torch.long)
    # Initialize waypoint_progress_reward state, then advance Env 1 by +5 WPs during red light
    mdp_rew.waypoint_progress_reward(env)
    tm.last_indices = torch.tensor([100, 105], dtype=torch.long)
    wp_rew = mdp_rew.waypoint_progress_reward(env)
    assert torch.equal(wp_rew, torch.zeros(2)), (
        "waypoint_progress_reward must return 0.0 when go_signal == 0.0!"
    )

    total_weighted = (
        50.0 * torch.tanh(wp_rew)
        + 100.0 * mdp_rew.intersection_expert_reward(env)
        + 120.0 * mdp_rew.lane_centering_reward(env)
        + 225.0 * mdp_rew.lateral_error_reward(env)
        + 80.0 * mdp_rew.stationary_penalty(env)
        + 80.0 * mdp_rew.heading_alignment_reward(env)
        + 60.0 * mdp_rew.boundary_penalty(env)
        + 180.0 * mdp_rew.curvature_speed_reward(env)
        + 40.0 * mdp_rew.straightaway_zero_steer_penalty(env)
    )
    stop_reward = float(total_weighted[0].item())
    run_red_reward = float(total_weighted[1].item())
    assert stop_reward > 400.0
    assert run_red_reward < 0.0
    assert stop_reward > run_red_reward

    # Verify post-dwell stationary_penalty timer:
    # Hold at go_signal=0.0 through step 39, then release go_signal=1.0 on step 40 (episode_length_buf == 60, multiple of 10!)
    env_stat = _DummyEnv(num_envs=1, device="cpu")
    env_stat.extras.update(
        {
            "_road_state_cache_valid": True,
            "local_pos": torch.tensor([[-16.20, -5.50, 0.12]], dtype=torch.float32),
            "dist_g": torch.tensor([0.30], dtype=torch.float32),
            "cumulative_wp_index": torch.tensor([250.0], dtype=torch.float32),
            "go_signal": torch.tensor([0.0], dtype=torch.float32),
        }
    )
    for s in range(40):
        env_stat.episode_length_buf[:] = 20 + s
        pen = mdp_rew.stationary_penalty(env_stat)
        assert float(pen[0].item()) == 0.0

    # Flip go_signal = 1.0 at s=40 (episode_length_buf == 60, multiple of 10).
    # Steps 40..48 (9 green steps, timer = 1..9) must NOT fire a false -5.0 penalty!
    env_stat.extras["go_signal"] = torch.tensor([1.0], dtype=torch.float32)
    for s in range(40, 49):
        env_stat.episode_length_buf[:] = 20 + s
        pen = mdp_rew.stationary_penalty(env_stat)
        assert float(pen[0].item()) == 0.0, (
            f"False stationary_penalty fired at step {s} (episode_length_buf={20 + s}) immediately after red-light dwell!"
        )

    # On step 49 (10th green step without progress, timer == 10), stationary_penalty fires -5.0
    env_stat.episode_length_buf[:] = 69
    pen_10 = mdp_rew.stationary_penalty(env_stat)
    assert float(pen_10[0].item()) == -5.0


# =============================================================================
# 6. `ARCProCritic` Right-Turn Mirror Canonicalization & Variance Sanitization
# =============================================================================


def test_critic_right_turn_mirror_canonicalization_and_collapsed_variance_healing():
    """Verify V(Right) == V(Left) under TELEMETRY_MIRROR_SIGNS and zero value shock on collapsed go_signal var."""
    obs_space = gym.spaces.Box(
        low=-np.inf,
        high=np.inf,
        shape=(VISUAL_FEATURE_DIM + TELEMETRY_DIM,),
        dtype=np.float32,
    )
    act_space = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,), dtype=np.float32)
    critic = ARCProCritic(obs_space, act_space, device="cpu")
    critic.eval()

    # 1. Exact Left vs Right mirror symmetry: |V(Right) - V(Left)| < 1e-6
    torch.manual_seed(42)
    batch_size = 16
    state_left = torch.zeros(
        (batch_size, VISUAL_FEATURE_DIM + TELEMETRY_DIM), dtype=torch.float32
    )
    tel_left = torch.randn((batch_size, TELEMETRY_DIM), dtype=torch.float32)
    tel_left[:, 0] = -1.0  # Left turn_token
    tel_left[:, 1] = 1.0  # go_signal
    tel_left[:, 11] = torch.linspace(5.0, 120.0, batch_size)
    state_left[:, VISUAL_FEATURE_DIM:] = tel_left

    mirror_signs = torch.tensor(TELEMETRY_MIRROR_SIGNS, dtype=torch.float32)
    state_right = state_left.clone()
    state_right[:, VISUAL_FEATURE_DIM:] = tel_left * mirror_signs.unsqueeze(0)
    assert torch.all(state_right[:, VISUAL_FEATURE_DIM] == 1.0)

    # Update running stats with asymmetric Left data, then compare V(Left) and V(Right)
    critic.update_telemetry_stats(state_left)
    v_left, _ = critic.compute({"states": state_left})
    v_right, _ = critic.compute({"states": state_right})
    max_diff = float(torch.max(torch.abs(v_right - v_left)).item())
    assert max_diff < 1e-6, f"Expected |V(Right) - V(Left)| < 1e-6, got {max_diff}"

    # 2. Collapsed obs_running_var[1] = 1e-4 sanitization on load_state_dict
    sd = {k: v.clone() for k, v in critic.state_dict().items()}
    sd["obs_running_mean"][1] = 1.0
    sd["obs_running_var"][1] = (
        1e-4  # Collapsed variance from constant go_signal=1.0 training
    )
    sd["critic_head.0.weight"][:, 1] = torch.randn(256, dtype=torch.float32) * 3.0

    critic_loaded = ARCProCritic(obs_space, act_space, device="cpu")
    critic_loaded.load_state_dict(sd)
    critic_loaded.eval()

    assert math.isclose(
        float(critic_loaded.obs_running_var[1].item()), 1.0, rel_tol=1e-6
    )
    assert torch.allclose(
        critic_loaded.critic_head[0].weight[:, 1],
        torch.zeros_like(critic_loaded.critic_head[0].weight[:, 1]),
    )

    state_go = state_left.clone()
    state_go[:, VISUAL_FEATURE_DIM + 1] = 1.0
    state_stop = state_left.clone()
    state_stop[:, VISUAL_FEATURE_DIM + 1] = 0.0

    v_go, _ = critic_loaded.compute({"states": state_go})
    v_stop, _ = critic_loaded.compute({"states": state_stop})
    shock = float(torch.max(torch.abs(v_go - v_stop)).item())
    assert shock < 1e-6, f"Expected 0.0 value shock on go_signal flip, got {shock}"


def test_stochastic_stop_schedule_and_direct_red_light_brake_shaping():
    """Verify 75% stochastic red stop / 25% green wave one-shot latch, [40, 150] dwell range, and direct curvature_speed_reward brake shaping."""
    # 1. Default runtime GoSignalManager (no explicit dwell_steps) uses stop_prob=0.75 and dwell_range=(40, 150)
    torch.manual_seed(123)
    mgr = GoSignalManager(num_envs=64, device="cpu", enabled=True)
    assert math.isclose(mgr.stop_prob, 0.75, rel_tol=1e-5)
    assert mgr.dwell_min == 40
    assert mgr.dwell_max == 150

    batch_imgs = _synthesize_stop_bar_frame(
        row=121, width_px=60, thickness_px=3, batch_size=64
    )
    active = torch.ones(64, dtype=torch.bool)

    sig_t0 = mgr.update(batch_imgs, active_mask=active)
    red_mask_t0 = sig_t0 == 0.0
    green_mask_t0 = sig_t0 == 1.0
    n_red = int(red_mask_t0.sum().item())
    assert 30 <= n_red <= 60, f"Expected ~75% (48/64) red stops, got {n_red}/64"

    # Every env (both 75% red stop AND 25% green wave pass-through) must latch _stopped_in_zone on t0
    # so green-wave envs do NOT re-roll the stop dice on t1 while still approaching the same bar!
    assert bool(mgr._stopped_in_zone.all().item()) is True
    sig_t1 = mgr.update(batch_imgs, active_mask=active)
    assert torch.equal(sig_t1 == 1.0, green_mask_t0), (
        "Green-wave pass-through envs must stay green (1.0) on subsequent frames of the same approach!"
    )

    # Sampled target_dwell_steps for triggered envs must lie in [40, 150] with non-zero spread
    sampled_dwells = mgr.target_dwell_steps[red_mask_t0]
    assert int(sampled_dwells.min().item()) >= 40
    assert int(sampled_dwells.max().item()) <= 150
    assert int(sampled_dwells.max().item()) > int(sampled_dwells.min().item())

    # 2. Direct red-light raw_drive brake shaping in curvature_speed_reward when physical speed == 0.0
    # (as enforced by the hard safety gate in actions.py):
    # Env 0 commands brake (raw_drive = -1.0); Env 1 commands throttle (raw_drive = +0.5) while held at v=0.0
    env = _DummyEnv(num_envs=2, device="cpu")
    env.scene["robot"].data.root_lin_vel_b[:, 0] = 0.0
    env.action_manager.action = torch.tensor(
        [[0.0, -1.0], [0.0, 0.5]], dtype=torch.float32
    )
    env.extras.update(
        {
            "_road_state_cache_valid": True,
            "local_pos": torch.tensor(
                [[-16.20, -5.50, 0.12], [-16.20, -5.50, 0.12]], dtype=torch.float32
            ),
            "lat_err": torch.zeros(2, dtype=torch.float32),
            "head_err": torch.zeros(2, dtype=torch.float32),
            "kappa": torch.zeros(2, dtype=torch.float32),
            "lookahead_kappa": torch.zeros(2, dtype=torch.float32),
            "dist_y": torch.full((2,), 0.20, dtype=torch.float32),
            "dist_w": torch.full((2,), 0.20, dtype=torch.float32),
            "dist_g": torch.full((2,), 0.30, dtype=torch.float32),
            "go_signal": torch.zeros(2, dtype=torch.float32),
        }
    )
    r_spd = mdp_rew.curvature_speed_reward(env)
    assert math.isclose(float(r_spd[0].item()), 1.0, rel_tol=1e-5)
    assert float(r_spd[1].item()) < 0.0, (
        f"Expected negative curvature_speed_reward when commanding raw_drive=+0.5 at red light, got {r_spd[1].item()}"
    )


def test_episode_timeout_wired_as_time_out_termination_without_crash_penalty():
    """Verify TerminationCfg wires episode_timeout with time_out=True and zero termination_penalty."""
    from arcpro_env_cfg import TerminationCfg

    assert hasattr(TerminationCfg, "time_out"), (
        "TerminationCfg must define a time_out=True DoneTerm so ARCPRO_EPISODE_LENGTH_S truncates episodes!"
    )
    assert TerminationCfg.time_out.func is mdp_term.episode_timeout
    assert TerminationCfg.time_out.time_out is True

    env = _DummyEnv(num_envs=3, device="cpu")
    env.max_episode_length = 9000
    env.episode_length_buf = torch.tensor([8999, 9000, 9500], dtype=torch.long)
    env.reset_terminated = torch.tensor([False, False, False], dtype=torch.bool)
    env.reset_time_outs = mdp_term.episode_timeout(env)

    assert env.reset_time_outs.tolist() == [False, True, True]
    pen = mdp_rew.termination_penalty(env)
    assert torch.all(pen == 0.0), (
        f"time_out truncation must NOT incur termination_penalty, got {pen.tolist()}"
    )
