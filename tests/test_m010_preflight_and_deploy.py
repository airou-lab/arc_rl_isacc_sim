"""Pure-CPU Contract Suite for M010 Pre-Flight Tooling & Jetson Deployment:
  - Indoor NuRec SH-3 auto-detect, RANSAC --mode auto_level & flat Z=0 collision USD proxy
  - 10m depth-clipped Cosmos HDF5-to-MP4 exporter (zero modulo-256 zebra stripes)
  - Offline equivariant Cosmos visual distillation trainer
  - End-to-end ONNX deploy wrapper parity & ROS 2 AckermannDriveStamped safety controller
  - M010 indoor sim-to-real CPU checkpoint auditor
"""

from __future__ import annotations

import ast
import json
import math
import os
import sys
from types import SimpleNamespace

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

import cosmos_hdf5_to_mp4 as h2m
import cosmos_visual_distill as cvd
import export_actor_onnx as eao
import m010_indoor_probe as mip
import mdp.nurec_indoor as ni_alias
import nurec_track_builder as ntb
from arcpro_perception_bridge import (
    ARCProPolicyController,
    AckermannControlConfig,
    CallablePolicyBackend,
    RangeScan32Frame,
    actions_to_ackermann,
    build_ackermann_drive_stamped_dict,
    build_onboard_telemetry,
    decode_ros_depth_image,
    decode_ros_image_rgb,
    prepare_rgb_nchw_01,
)
from arcproLab.agents.skrl_models import ARCProActor, TELEMETRY_DIM, synthesize_road_image
from arcproLab.arcpro_env_cfg import resolve_track_usd_path as resolve_single_track
from arcproLab.arcpro_marl_env_cfg import resolve_track_usd_path as resolve_marl_track
from arcproLab.mdp.indoor_sim2real_dr import IndoorSim2RealConfig, apply_indoor_visual_dr
from arcproLab.mdp.nurec_indoor import (
    compute_auto_level_alignment,
    detect_sh_degree,
    resolve_sh_degree,
    rotation_aligning_vectors,
)
from arcproLab.mdp.nurec_utils import load_alignment

pytestmark = pytest.mark.cpu


def _assert_no_forbidden_imports(py_path: str, forbidden: tuple[str, ...]) -> str:
    with open(py_path, encoding="utf-8") as fp:
        src = fp.read()
    tree = ast.parse(src, filename=py_path)
    for stmt in tree.body:
        if isinstance(stmt, ast.Import):
            for alias in stmt.names:
                assert not alias.name.startswith(forbidden), f"Forbidden import {alias.name} in {py_path}"
        elif isinstance(stmt, ast.ImportFrom) and stmt.module:
            assert not stmt.module.startswith(forbidden), f"Forbidden import {stmt.module} in {py_path}"
    return src


def _write_tilted_indoor_ply(path: str, tilt_deg: float = 35.0, flip_upside_down: bool = True) -> None:
    rng = np.random.default_rng(12)
    # 600 floor points on Z=0 plus 200 wall/ceiling points strictly above Z in [0.5, 2.5]
    floor = np.column_stack([rng.uniform(-4.0, 4.0, 600), rng.uniform(-3.0, 3.0, 600), rng.normal(0.0, 0.002, 600)])
    walls = np.column_stack([rng.uniform(-4.0, 4.0, 200), rng.uniform(-3.0, 3.0, 200), rng.uniform(0.5, 2.5, 200)])
    pts_world = np.vstack([floor, walls])
    th = math.radians(tilt_deg)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, math.cos(th), -math.sin(th)], [0.0, math.sin(th), math.cos(th)]])
    if flip_upside_down:
        rx = np.diag([1.0, -1.0, -1.0]) @ rx
    pts_scan = (pts_world @ rx.T + np.array([2.5, -1.5, 3.2])).astype(np.float32)

    n = pts_scan.shape[0]
    f_dc = np.zeros((n, 3), dtype=np.float32)
    f_rest = rng.uniform(-0.15, 0.15, size=(n, 45)).astype(np.float32)  # Active SH-3 specular terms
    opacity = np.full((n, 1), 3.0, dtype=np.float32)
    scale = np.full((n, 3), -3.5, dtype=np.float32)
    rot = np.tile(np.array([[1.0, 0.0, 0.0, 0.0]], dtype=np.float32), (n, 1))
    props = ["x", "y", "z", "f_dc_0", "f_dc_1", "f_dc_2", *[f"f_rest_{i}" for i in range(45)], "opacity", "scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3"]
    header = ["ply", "format binary_little_endian 1.0", f"element vertex {n}", *[f"property float {p}" for p in props], "end_header"]
    mat = np.concatenate([pts_scan, f_dc, f_rest, opacity, scale, rot], axis=1).astype("<f4")
    with open(path, "wb") as fp:
        fp.write(("\n".join(header) + "\n").encode("ascii"))
        fp.write(mat.tobytes())


def test_m010_module_import_hygiene_and_loc_budgets():
    """Verify zero sim/optional-runtime top-level imports and flat LOC budgets."""
    forbidden = ("isaaclab", "omni", "pxr", "carb", "msgpack", "h5py", "onnx", "onnxruntime", "rclpy")
    targets = (
        (os.path.join(ARCPRO_LAB_DIR, "mdp", "nurec_indoor.py"), 280),
        (os.path.join(SCRIPTS_DIR, "nurec_track_builder.py"), 350),
        (os.path.join(SCRIPTS_DIR, "cosmos_hdf5_to_mp4.py"), 260),
        (os.path.join(SCRIPTS_DIR, "cosmos_visual_distill.py"), 420),
        (os.path.join(SCRIPTS_DIR, "export_actor_onnx.py"), 380),
        (os.path.join(SCRIPTS_DIR, "m010_indoor_probe.py"), 270),
        (os.path.join(ROOT_DIR, "arcpro_perception_bridge", "policy_controller.py"), 330),
        (os.path.join(ROOT_DIR, "arcpro_perception_bridge", "ros2_policy_node.py"), 240),
    )
    for path, cap in targets:
        src = _assert_no_forbidden_imports(path, forbidden)
        assert len(src.splitlines()) < cap, f"{os.path.basename(path)} exceeded {cap} LOC: {len(src.splitlines())}"
    assert ni_alias.detect_sh_degree is detect_sh_degree


def test_nurec_sh3_autodetect_auto_level_and_flat_indoor_collision(tmp_path, monkeypatch):
    """Verify SH-3 auto-detect, upside-down RANSAC auto_level onto Z=0, and flat indoor USD override."""
    # 1. SH degree auto-detection across degrees 0..3
    assert detect_sh_degree(None) == 0
    assert detect_sh_degree(np.zeros((8, 45), dtype=np.float32)) == 0
    s1 = np.zeros((8, 45), dtype=np.float32)
    s1[:, 2] = 0.05
    assert detect_sh_degree(s1) == 1
    s2 = np.zeros((8, 45), dtype=np.float32)
    s2[:, 14] = -0.02
    assert detect_sh_degree(s2) == 2
    s3 = np.zeros((8, 45), dtype=np.float32)
    s3[:, 40] = 0.08
    assert detect_sh_degree(s3) == 3
    assert resolve_sh_degree(s3, -1) == 3 and resolve_sh_degree(s3, 0) == 0

    # 2. Proper SO(3) rotation including antiparallel 180-deg flip
    r_flip = rotation_aligning_vectors(np.array([0.0, 0.0, -1.0]), np.array([0.0, 0.0, 1.0]))
    assert np.linalg.det(r_flip) == pytest.approx(1.0, abs=1e-6)
    assert np.allclose(r_flip @ np.array([0.0, 0.0, -1.0]), np.array([0.0, 0.0, 1.0]), atol=1e-6)

    # 3. Upside-down tilted room PLY -> auto_level lands floor at Z=0 with walls at Z>0
    ply_path = str(tmp_path / "tilted_room.ply")
    _write_tilted_indoor_ply(ply_path, tilt_deg=35.0, flip_upside_down=True)
    align_json = str(tmp_path / "room_align.json")
    assert ntb.main(["--mode", "auto_level", "--ply_path", ply_path, "--output", align_json]) == 0
    align = load_alignment(align_json)
    assert align.rmse_m < 0.01 and align.landmarks == ("AUTO_LEVEL_GROUND",)

    g_raw = ntb.read_ply_gaussians(ply_path)
    g_lvl = ntb.apply_alignment_to_gaussians(g_raw, align)
    z_floor = g_lvl["positions"][:600, 2]
    z_walls = g_lvl["positions"][600:, 2]
    assert abs(float(np.median(z_floor))) < 0.01
    assert float(np.std(z_floor)) < 0.01
    assert float(np.percentile(z_walls, 10)) > 0.40  # Room structure strictly above floor!

    # 4. ply_to_usdz automatically forwards n_active_features=3 for SH-3 PLY
    captured: dict[str, int] = {}

    def _spy_write(out_p, pos, rot, scl, den, alb, spec=None, **kw):
        captured["n_active_features"] = int(kw.get("n_active_features", -99))
        return ntb.write_nurec_usdz_orig(out_p, pos, rot, scl, den, alb, spec, packer=lambda o: b"{}", **kw)

    monkeypatch.setattr(ntb, "write_nurec_usdz_orig", ntb.write_nurec_usdz, raising=False)
    monkeypatch.setattr(ntb, "write_nurec_usdz", _spy_write)
    assert ntb.main(["--mode", "ply_to_usdz", "--ply_path", ply_path, "--output", str(tmp_path / "room.usdz")]) == 0
    assert captured["n_active_features"] == 3

    # 5. Flat Z=0 indoor collision USD proxy & env var override (zero-regression when unset)
    flat_usd = os.path.join(ROOT_DIR, "openStreetUSD", "track_collision_flat_indoor.usda")
    assert os.path.isfile(flat_usd)
    with open(flat_usd, encoding="utf-8") as fp:
        txt = fp.read()
    for tok in ('defaultPrim = "Track"', 'upAxis = "Z"', "PhysicsCollisionAPI", 'purpose = "guide"', 'visibility = "invisible"', "(-60, -60, 0)"):
        assert tok in txt
    monkeypatch.delenv("ARCPRO_TRACK_COLLISION_USD", raising=False)
    assert resolve_single_track("usd", "").endswith("track_1x_wrapper.usda")
    assert resolve_marl_track("nurec", "/tmp/a.usdz").endswith("track_collision_only_1x.usda")
    monkeypatch.setenv("ARCPRO_TRACK_COLLISION_USD", "flat_indoor")
    assert resolve_single_track("nurec", "/tmp/a.usdz").endswith("track_collision_flat_indoor.usda")
    assert resolve_marl_track("nurec", "/tmp/a.usdz").endswith("track_collision_flat_indoor.usda")


def test_cosmos_10m_clipped_depth_exporter_zero_wraparound(tmp_path):
    """Verify 10m clipped depth encoding is strictly monotonic with zero modulo-256 zebra stripes."""
    ramp = np.array([[0.05, 0.5, 1.5, 2.0, 3.5, 5.0, 9.9, 10.0, 15.0, np.inf, np.nan]], dtype=np.float32)
    for mode in ("linear", "log"):
        u8 = h2m.encode_depth_frame_u8(ramp, min_depth=0.05, max_depth=10.0, mode=mode)
        assert u8.dtype == np.uint8 and u8.shape == (1, 11)
        assert int(u8[0, 0]) == 255
        assert int(u8[0, 7]) == 0 and int(u8[0, 8]) == 0 and int(u8[0, 9]) == 0 and int(u8[0, 10]) == 0
        # Monotonically non-increasing with distance (no modulo-256 wrap jumps at 1.5m/3.0m!)
        diffs = np.diff(u8[0].astype(np.int32))
        assert np.all(diffs <= 0), f"Non-monotonic wraparound detected in mode={mode}: {u8[0].tolist()}"
        assert int(u8[0, 3]) > 0  # 2.0m must stay visible (stock 1.5m wrapped negative!)

    # Mock HDF5 export with injectable VideoWriter verifying manifest & shapes
    written: list[tuple[str, list[np.ndarray]]] = []

    class _MockWriter:
        def __init__(self, path: str, fps: int, wh: tuple[int, int], is_color: bool) -> None:
            self.path, self.wh, self.is_color, self.frames = path, wh, is_color, []

        def write(self, f: np.ndarray) -> None:
            self.frames.append(f.copy())

        def release(self) -> None:
            written.append((self.path, self.frames))

    mock_obs = {
        "front_cam": np.full((3, 16, 16, 3), 120, dtype=np.uint8),
        "front_cam_depth": np.linspace(0.1, 12.0, 3 * 16 * 16, dtype=np.float32).reshape(3, 16, 16, 1),
        "front_cam_normals": np.full((3, 16, 16, 3), 0.5, dtype=np.float32),
        "telemetry": np.zeros((3, 12), dtype=np.float32),
    }

    class _MockH5:
        def __enter__(self):
            return {"data": {"demo_0": {"obs": mock_obs}}}

        def __exit__(self, *a):
            return False

    out_dir = str(tmp_path / "mp4s")
    manifest = h2m.export_hdf5_to_mp4(
        "dummy.hdf5", out_dir, max_depth=10.0,
        h5py_mod=SimpleNamespace(File=lambda p, m="r": _MockH5()),
        video_writer_factory=lambda p, fps, wh, c: _MockWriter(p, fps, wh, c),
    )
    assert len(manifest["videos"]) == 3  # skips telemetry automatically
    assert os.path.isfile(manifest["manifest_path"])
    dep_rec = next(v for v in manifest["videos"] if v["key"] == "front_cam_depth")
    assert dep_rec["depth_max_clip_m"] == 10.0 and dep_rec["u8_min"] == 0 and dep_rec["u8_max"] <= 255


def test_cosmos_offline_visual_distillation_closes_domain_gap_and_keeps_equivariance(tmp_path):
    """Verify Cosmos visual distillation reduces keypoint/action gap while freezing policy_head."""
    torch.manual_seed(7)
    obs_sp = gym.spaces.Box(low=-np.inf, high=np.inf, shape=(25088 + TELEMETRY_DIM + 32,), dtype=np.float32)
    act_sp = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,), dtype=np.float32)
    teacher = ARCProActor(obs_sp, act_sp, device="cpu", equivariant=True, vision_mode="rgb", depth_bins=32)
    # Give non-trivial output layer weights so action MSE reacts clearly to keypoints
    with torch.no_grad():
        teacher.policy_head[-1].weight.normal_(0.0, 0.35)
    t_ckpt = str(tmp_path / "teacher.pt")
    torch.save({"policy": teacher.state_dict()}, t_ckpt)

    clean = mip.build_bright_usd_sky_road_batch(num_frames=6)
    aug = apply_indoor_visual_dr(
        clean, enabled=True,
        cfg=IndoorSim2RealConfig(ceiling_prob=1.0, carpet_prob=1.0, fov_crop_prob=0.0),
        generator=torch.Generator().manual_seed(55),
    )
    tel = torch.zeros((6, TELEMETRY_DIM), dtype=torch.float32)
    tel[:, 1] = 1.0
    tel[:, 3] = 0.50
    dep = torch.zeros((6, 32), dtype=torch.float32)

    out_ckpt = str(tmp_path / "distilled.pt")
    metrics = cvd.distill_actor_from_tensors(
        t_ckpt, aug, clean, tel, dep,
        cvd.DistillConfig(epochs=8, batch_size=6, lr=1e-2, freeze_policy_head=True, seed=7),
        output_ckpt_path=out_ckpt, device="cpu",
    )
    assert os.path.isfile(out_ckpt)
    assert metrics["post_kp_mse"] < metrics["pre_kp_mse"]
    assert metrics["post_action_mse"] < metrics["pre_action_mse"]
    assert metrics["mirror_equiv_err"] < 1e-5

    # Verify policy_head stayed frozen (zero forgetting) & slots 7/10 zeroed
    saved = torch.load(out_ckpt, map_location="cpu", weights_only=False)["policy"]
    assert torch.equal(saved["policy_head.2.weight"], teacher.state_dict()["policy_head.2.weight"])
    assert float(saved["policy_head.0.weight"][:, 64 + 7].norm().item()) == 0.0
    assert float(saved["policy_head.0.weight"][:, 64 + 10].norm().item()) == 0.0

    # Verify load_paired_distill_dataset slices HDF5 front_cam_depth cleanly through DepthCorridorSlicer
    import cv2

    mp4_p = str(tmp_path / "aug.mp4")
    vw = cv2.VideoWriter(mp4_p, cv2.VideoWriter_fourcc(*"mp4v"), 10.0, (224, 224))
    for _ in range(3):
        vw.write(np.full((224, 224, 3), 100, dtype=np.uint8))
    vw.release()
    mock_obs = {
        "front_cam": np.full((3, 224, 224, 3), 120, dtype=np.uint8),
        "front_cam_depth": np.full((3, 224, 224, 1), 4.0, dtype=np.float32),
        "telemetry": np.zeros((3, 3, 12), dtype=np.float32),
    }

    class _MockH5:
        def __enter__(self):
            return {"data/demo_0/obs": mock_obs}

        def __exit__(self, *a):
            return False

    ds = cvd.load_paired_distill_dataset(
        mp4_p, source_hdf5_path="mock.hdf5", demo_index=0, agent_index=0, depth_bins=32,
        h5py_mod=SimpleNamespace(File=lambda p, m="r": _MockH5()),
    )
    assert ds["aug_rgb"].shape == (3, 3, 224, 224)
    assert ds["clean_rgb"].shape == (3, 3, 224, 224)
    assert ds["telemetry"].shape == (3, 12)
    assert ds["depth_bins"].shape == (3, 32) and torch.isfinite(ds["depth_bins"]).all()


def test_jetson_deploy_parity_ros2_controller_watchdogs_and_indoor_probe(tmp_path):
    """Verify ONNX deploy wrapper parity/masking, Ackermann watchdogs/E-stop, ROS decoders & indoor probe."""
    torch.manual_seed(19)
    obs_sp = gym.spaces.Box(low=-np.inf, high=np.inf, shape=(25088 + TELEMETRY_DIM + 32,), dtype=np.float32)
    act_sp = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,), dtype=np.float32)
    actor = ARCProActor(obs_sp, act_sp, device="cpu", equivariant=True, vision_mode="rgb", depth_bins=32)
    with torch.no_grad():
        actor.policy_head[-1].weight.normal_(0.0, 0.25)
        actor.policy_head[0].weight[:, 64 + 7].zero_()
        actor.policy_head[0].weight[:, 64 + 10].zero_()
    ckpt = str(tmp_path / "actor_indoor.pt")
    torch.save({"policy": actor.state_dict()}, ckpt)

    # 1. Deploy module parity, mirror equivariance & zero masked-slot leak
    for vmode in ("rgb", "yuv"):
        deploy, ref, dbins = eao.build_deploy_module_from_checkpoint(ckpt, vision_mode=vmode, mask_map_telemetry=True)
        assert dbins == 32
        parity = eao.verify_deploy_parity(deploy, ref, vision_mode=vmode, mask_map_telemetry=True)
        assert parity["pytorch_parity_err"] < 1e-5
        assert parity["mirror_equiv_err"] < 1e-5
        assert parity["masked_slot_leak"] == 0.0
    trt_cmd = eao.build_trtexec_command("/tmp/actor.onnx", fp16=True)
    assert trt_cmd[0] == "trtexec" and "--fp16" in trt_cmd

    # 2. Ackermann kinematics, slew limiter & hard safety gates
    cfg = AckermannControlConfig(max_steering_angle_rad=0.68, max_speed_mps=1.50, steer_rate_limit_rad_s=5.0, control_dt_s=0.02)
    c_full = actions_to_ackermann(1.0, 1.0, cfg)
    assert c_full.steering_angle == pytest.approx(0.68) and c_full.speed == pytest.approx(1.50) and not c_full.safe_stopped
    c_brake = actions_to_ackermann(0.0, -1.0, cfg)
    assert c_brake.speed == pytest.approx(0.0)
    c_slew = actions_to_ackermann(1.0, 0.0, cfg, prev_steer_rad=0.0)
    assert c_slew.steering_angle == pytest.approx(0.10, abs=1e-6)  # 5.0 rad/s * 0.02 s
    assert actions_to_ackermann(0.2, 0.8, cfg, e_stop=True).safe_stopped is True
    assert actions_to_ackermann(0.2, 0.8, cfg, go_signal=0.0).speed == 0.0
    assert actions_to_ackermann(float("nan"), 0.5, cfg).stop_reason == "non_finite_action"

    # 3. Onboard telemetry masking & RGB prep
    tel = build_onboard_telemetry(turn_token=-1.0, go_signal=1.0, speed_mps=0.6, yaw_rate_rad_s=0.2, lat_vel_b=0.9, lookahead_kappa=1.5, mask_map_telemetry=True)
    for idx in (5, 6, 7, 8, 9, 10, 11):
        assert tel[0, idx] == 0.0
    rgb_t = prepare_rgb_nchw_01(np.full((480, 640, 3), 255, dtype=np.uint8))
    assert rgb_t.shape == (1, 3, 224, 224) and float(rgb_t.min()) == pytest.approx(1.0)

    # 4. Stateful ARCProPolicyController watchdogs (camera, depth, odom, E-stop)
    ctrl = ARCProPolicyController(CallablePolicyBackend(lambda r, t, d: (0.5, 0.5)), cfg=cfg)
    assert ctrl.step(now_sec=1.0).stop_reason == "camera_stale"
    ctrl.update_rgb(np.zeros((224, 224, 3), dtype=np.uint8), stamp_sec=1.0)
    assert ctrl.step(now_sec=1.02).stop_reason == "odom_stale"
    ctrl.update_odom(0.5, 0.0, stamp_sec=1.01)
    assert ctrl.step(now_sec=1.02).stop_reason == "depth_stale"
    scan = RangeScan32Frame(1.01, "camera_link", 0, np.full(32, 3.0, dtype=np.float32), np.zeros(32, dtype=np.float32), np.ones(32, dtype=bool))
    ctrl.update_range_scan(scan)
    ok_cmd = ctrl.step(now_sec=1.03)
    assert not ok_cmd.safe_stopped and ok_cmd.speed == pytest.approx(1.50)
    # Depth goes stale (> 100ms) -> immediate safe stop
    assert ctrl.step(now_sec=1.15).stop_reason == "depth_stale"

    # 5. ROS 2 message serializers/decoders without rclpy
    stamped = build_ackermann_drive_stamped_dict(ok_cmd, stamp_sec=12.5)
    assert stamped["header"]["stamp"] == {"sec": 12, "nanosec": 500000000} and stamped["drive"]["speed"] == pytest.approx(1.50)
    bgr_msg = SimpleNamespace(height=2, width=2, encoding="bgr8", data=bytes([10, 20, 30] * 4))
    rgb_dec = decode_ros_image_rgb(bgr_msg)
    assert rgb_dec.shape == (2, 2, 3) and rgb_dec[0, 0].tolist() == [30, 20, 10]
    dep_msg = SimpleNamespace(height=2, width=2, encoding="16UC1", data=np.array([[1000, 2000], [500, 0]], dtype=np.uint16).tobytes())
    assert decode_ros_depth_image(dep_msg).dtype == np.uint16

    # 6. M010 indoor probe runs cleanly on synthetic temp checkpoint
    rep = mip.evaluate_indoor_checkpoint(ckpt, num_frames=4)
    assert rep["slot_7_l2"] == 0.0 and rep["slot_10_l2"] == 0.0 and rep["mirror_equiv_err"] < 1e-5
    assert math.isfinite(rep["ceil_mean_throt"]) and math.isfinite(rep["indoor_max_dk"])


def test_high_fidelity_month_scale_training_preset(monkeypatch):
    """Verify training_presets.py hygiene, zero-regression OFF defaults, and --high_fidelity overrides."""
    import train_marl
    from arcproLab.mdp import training_presets as tp

    tp_path = os.path.join(ARCPRO_LAB_DIR, "mdp", "training_presets.py")
    src = _assert_no_forbidden_imports(tp_path, ("isaaclab", "omni", "pxr", "carb"))
    assert len(src.splitlines()) < 140
    with open(os.path.join(SCRIPTS_DIR, "train_marl.py"), encoding="utf-8") as fp:
        assert len(fp.read().splitlines()) < 360

    monkeypatch.delenv("ARCPRO_HIGH_FIDELITY", raising=False)
    monkeypatch.delenv("ARCPRO_INDOOR_MIMIC_ENV", raising=False)
    assert tp.is_high_fidelity_enabled() is False
    assert tp.get_physx_solver_iterations() == (16, 4)

    p = train_marl.build_arg_parser(include_app_launcher=False)
    ns_off = p.parse_args(["--num_agents", "3", "--marl_stage", "3"])
    assert ns_off.high_fidelity is False
    assert tp.apply_high_fidelity_env(ns_off) is False
    assert os.environ.get("ARCPRO_INDOOR_MIMIC_ENV") is None
    cfg_off = {"rollouts": 64, "learning_epochs": 8, "mini_batches": 16, "kl_threshold": 0.016, "kl_anchor_coef": 0.0, "learning_rate": 3e-4}
    assert tp.apply_high_fidelity_ppo_cfg(cfg_off, ns_off) == 64

    ns_on = p.parse_args(["--num_agents", "3", "--marl_stage", "3", "--high_fidelity"])
    assert tp.apply_high_fidelity_env(ns_on) is True
    assert tp.is_high_fidelity_enabled() is True
    assert os.environ.get("ARCPRO_INDOOR_MIMIC_ENV") == "1"
    assert tp.get_physx_solver_iterations() == (24, 8)
    assert ns_on.indoor_sim2real is True
    assert ns_on.learning_rate == pytest.approx(1e-4)
    assert ns_on.kl_coef == pytest.approx(0.015)
    assert ns_on.total_timesteps == 8_000_000

    cfg_on = dict(cfg_off)
    assert tp.apply_high_fidelity_ppo_cfg(cfg_on, ns_on) == 128
    assert cfg_on["learning_epochs"] == 10 and cfg_on["mini_batches"] == 32
    assert cfg_on["kl_threshold"] == pytest.approx(0.012) and cfg_on["kl_anchor_coef"] == pytest.approx(0.015)

    store: dict[str, object] = {}
    tp.configure_rtx_high_fidelity_settings(SimpleNamespace(set=lambda k, v: store.__setitem__(k, v)))
    assert store["/rtx/directLighting/sampledLighting/samplesPerPixel"] == 8
    assert store["/rtx-transient/dlssg/enabled"] is False

