"""Pure-CPU unit and contract tests for record_marl_demo.py and play_marl.py safety fixes."""

from __future__ import annotations

import ast
import math
import os
import sys

import numpy as np
import pytest

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
ARCPRO_LAB_DIR = os.path.join(ROOT_DIR, "arcproLab")
SCRIPTS_DIR = os.path.join(ARCPRO_LAB_DIR, "scripts")
for _p in (ROOT_DIR, ARCPRO_LAB_DIR, SCRIPTS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import play_marl  # noqa: E402
import record_marl_demo as rec  # noqa: E402

pytestmark = pytest.mark.cpu


def test_loc_budgets_pure_cpu_imports_and_play_marl_safety_fixes():
    """Verify LOC limits, zero sim imports on CPU, eval hygiene, and play_marl safety fixes."""
    forbidden = [m for m in sys.modules if m.startswith(("isaaclab", "omni", "pxr"))]
    assert not forbidden, f"Sim modules leaked on CPU import: {forbidden}"

    for fname, limit in (("play_marl.py", 260), ("record_marl_demo.py", 450)):
        fpath = os.path.join(SCRIPTS_DIR, fname)
        src = open(fpath, "r", encoding="utf-8").read()
        n_lines = len(src.splitlines())
        assert n_lines < limit, f"{fname} exceeded {limit} LOC budget: {n_lines}"
        tree = ast.parse(src, filename=fpath)
        for stmt in tree.body:
            if isinstance(stmt, ast.Import):
                assert all(not a.name.startswith(("isaaclab", "omni", "pxr")) for a in stmt.names)
            elif isinstance(stmt, ast.ImportFrom) and stmt.module:
                assert not stmt.module.startswith(("isaaclab", "omni", "pxr"))
        calls = [
            n for n in ast.walk(tree)
            if isinstance(n, ast.Call)
            and ((isinstance(n.func, ast.Name) and n.func.id == "SKRLMARLFlattenWrapper")
                 or (isinstance(n.func, ast.Attribute) and n.func.attr == "SKRLMARLFlattenWrapper"))
        ]
        assert calls, f"Missing SKRLMARLFlattenWrapper call in {fname}"
        for call in calls:
            kw = {k.arg: k.value for k in call.keywords if k.arg is not None}
            assert isinstance(kw.get("training"), ast.Constant) and kw["training"].value is False
            assert isinstance(kw.get("augment"), ast.Constant) and kw["augment"].value is False

    # Verify play_marl.py safety fixes & preserved parser defaults
    pm_src = open(os.path.join(SCRIPTS_DIR, "play_marl.py"), "r", encoding="utf-8").read()
    assert "args_cli.enable_cameras = True" in pm_src
    assert "+ 0.05" in pm_src
    assert "finally:" in pm_src and "env.close()" in pm_src.split("finally:", 1)[1]

    p_def = play_marl.build_arg_parser().parse_args([])
    assert p_def.num_envs == 1 and p_def.num_agents == 3 and p_def.marl_stage == 2
    assert p_def.unarbitrated is False and p_def.camera_mode == "chase" and p_def.follow_agent == 0


def test_recorder_parser_defaults_and_no_video_flag_collision():
    """Verify CLI parser defaults and guarantee --video is NOT defined (AppLauncher trap)."""
    parser = rec.build_arg_parser(include_app_launcher=False)
    assert "--video" not in parser._option_string_actions
    with pytest.raises(SystemExit):
        parser.parse_args(["--video"])

    args = parser.parse_args([])
    assert args.output == "presentation/arcpro_marl_showcase.mp4"
    assert args.checkpoint is None
    assert args.clips == "montage"
    assert args.width == 1280 and args.height == 720 and args.fps == 30
    assert args.save_clips_dir is None
    assert args.headed is False

    ovr = parser.parse_args([
        "--output", "/tmp/demo.mp4", "--checkpoint", "/tmp/a.pt",
        "--clips", "convoy_pip,hill_3d", "--width", "640", "--height", "360",
        "--fps", "24", "--save_clips_dir", "/tmp/clips", "--headed",
    ])
    assert ovr.output == "/tmp/demo.mp4" and ovr.checkpoint == "/tmp/a.pt"
    assert ovr.clips == "convoy_pip,hill_3d" and (ovr.width, ovr.height, ovr.fps) == (640, 360, 24)
    assert ovr.save_clips_dir == "/tmp/clips" and ovr.headed is True


def test_clip_duration_speedup_math_and_track_graph_spawns():
    """Verify speedup formula, ~24.0-26.5s montage duration, and valid 3-loop graph stations."""
    from mdp.track_graph import load_three_loop_graph

    assert rec.clip_speedup(4, 30) == pytest.approx(2.4)
    assert rec.clip_speedup(5, 30) == pytest.approx(3.0)
    assert rec.clip_speedup(6, 30) == pytest.approx(3.6)
    assert rec.clip_speedup(7, 30) == pytest.approx(4.2)

    montage = rec.resolve_clip_specs("montage")
    assert [c.name for c in montage] == ["convoy_pip", "v2i_four_way", "visual_yield", "platoon_queue", "hill_3d"]
    assert [c.unarbitrated for c in montage] == [False, False, True, False, False]

    net_dur = rec.estimate_montage_duration_s(montage, fps=30, crossfade_frames=rec.CROSSFADE_FRAMES)
    raw_dur = sum(rec.clip_duration_s(c, fps=30) for c in montage)
    assert 24.0 <= net_dur <= 26.5, f"Expected montage net duration in [24.0, 26.5]s, got {net_dur:.2f}s"
    assert 24.0 <= raw_dur <= 26.5, f"Expected montage raw duration in [24.0, 26.5]s, got {raw_dur:.2f}s"

    full_lap = rec.resolve_clip_specs("full_lap")
    assert len(full_lap) == 1 and rec.clip_duration_s(full_lap[0], fps=30) == pytest.approx(25.0)
    assert [c.name for c in rec.resolve_clip_specs("convoy_pip, hill_3d")] == ["convoy_pip", "hill_3d"]
    with pytest.raises(ValueError):
        rec.resolve_clip_specs("nonexistent_clip")

    # Verify all clip stations fall strictly inside valid edge bounds on the 3-loop track graph
    graph = load_three_loop_graph(device="cpu")
    for spec in (*montage, full_lap[0]):
        for stag in (0.0, 0.3):
            s_vals = rec._resolve_clip_s(graph, spec, stagger_m=stag)
            assert len(s_vals) == 3
            for eid, sv in zip(spec.edges, s_vals):
                end_m = float(graph.route_edge_end_idx[eid * 3 + 1].item()) * float(graph.ds)
                assert 0.8 <= sv <= end_m - 1.2
    # Retry stagger on platoon_queue (descending s) must increase inter-car spacing
    s0 = rec._resolve_clip_s(graph, rec.CLIP_CATALOG["platoon_queue"], stagger_m=0.0)
    s1 = rec._resolve_clip_s(graph, rec.CLIP_CATALOG["platoon_queue"], stagger_m=0.3)
    assert (s1[0] - s1[2]) > (s0[0] - s0[2])


def test_smooth_camera_pose_convergence_and_gimbal_safe_offset():
    """Verify exponential convergence and >=0.05m XY offset preventing vertical gimbal lock."""
    eye0, tgt0 = rec.smooth_camera_pose(None, None, [0.0, 0.0, 2.0], [2.0, 0.0, 0.3])
    assert eye0 == pytest.approx([0.0, 0.0, 2.0]) and tgt0 == pytest.approx([2.0, 0.0, 0.3])

    goal_eye, goal_tgt = [10.0, -4.0, 3.5], [14.0, -2.0, 0.5]
    eye, tgt = eye0, tgt0
    prev_dist = math.dist(eye, goal_eye)
    for _ in range(60):
        eye, tgt = rec.smooth_camera_pose(eye, tgt, goal_eye, goal_tgt, alpha=0.18)
        cur_dist = math.dist(eye, goal_eye)
        assert cur_dist <= prev_dist + 1e-9
        prev_dist = cur_dist
    assert math.dist(eye, goal_eye) < 1e-3 and math.dist(tgt, goal_tgt) < 1e-3

    # Pure vertical look-down must receive a >=0.05m XY offset to avoid gimbal-lock fallback
    g_eye, g_tgt = rec.smooth_camera_pose(None, None, [5.0, -3.0, 12.0], [5.0, -3.0, 0.0])
    assert math.hypot(g_eye[0] - g_tgt[0], g_eye[1] - g_tgt[1]) >= 0.05 - 1e-9

    # Verify tracking camera modes
    se, st = rec.compute_tracking_camera([0, 0, 0], [1, 0, 0, 0], "static_drone", (-11.2, -11.4, 6.2), (-15.97, -6.88, 0.2))
    assert se == pytest.approx([-11.2, -11.4, 6.2]) and st == pytest.approx([-15.97, -6.88, 0.2])
    he, ht = rec.compute_tracking_camera([13.5, 10.0, 1.0], [0.7071, 0.0, 0.0, -0.7071], "hill_side")
    assert he[2] > 2.0 and ht[1] < 10.0


def test_composite_showcase_frame_and_crossfade_and_ffmpeg_pipe(tmp_path):
    """Verify compositor output contract, HUD/PiP/depth rendering, 8-frame crossfade, and real ffmpeg encode."""
    main_rgb = np.zeros((720, 1280, 3), dtype=np.uint8)
    pip_rgb = np.full((224, 224, 3), (60, 90, 130), dtype=np.uint8)
    hud = [
        {"speed": 0.72, "go": True, "status": "GO"},
        {"speed": 0.02, "go": False, "status": "STOP"},
        {"speed": 0.55, "go": True, "status": "GO"},
    ]
    clear_bins = np.zeros(32, dtype=np.float32)
    near_bins = np.linspace(0.0, 1.0, 32, dtype=np.float32)

    out_v2i = rec.composite_showcase_frame(
        main_rgb, pip_rgb, clear_bins,
        "2/5  Coordinated 4-Way Intersection (V2I)",
        "Unshielded neural braking at stop bars & turn-taking",
        "3.6x", hud, "V2I Active",
    )
    out_vis = rec.composite_showcase_frame(
        main_rgb, pip_rgb, near_bins,
        "3/5  Vision-Only Yielding (No Comms)",
        "Zero V2I signals — robots yield purely from onboard camera + depth",
        "3.0x", hud, "Vision Only",
    )

    for frame in (out_v2i, out_vis):
        assert frame.shape == (720, 1280, 3) and frame.dtype == np.uint8 and frame.flags["C_CONTIGUOUS"]
        # Top-left title banner, top-right HUD, and bottom-right PiP+depth regions must all be non-zero
        assert int(frame[16:84, 18:450].sum()) > 0
        assert int(frame[16:150, 1020:1265].sum()) > 0
        assert int(frame[380:705, 995:1265].sum()) > 0

    # High proximity bins must visibly alter the bottom-right depth strip (more red energy than clear road)
    strip_v2i = out_v2i[620:675, 1010:1255]
    strip_vis = out_vis[620:675, 1010:1255]
    assert float(strip_vis[:, :, 0].mean()) > float(strip_v2i[:, :, 0].mean()) + 5.0

    # Verify 8-frame crossfade math & _CrossfadeWriter frame count
    clip_a = [np.zeros((64, 64, 3), dtype=np.uint8) for _ in range(16)]
    clip_b = [np.full((64, 64, 3), 255, dtype=np.uint8) for _ in range(16)]
    blended = rec.blend_crossfade_frames(clip_a[-8:], clip_b[:8], crossfade_frames=8)
    assert len(blended) == 8
    means = [float(f.mean()) for f in blended]
    assert means == sorted(means) and means[0] > 15.0 and means[-1] < 240.0

    mp4_path = str(tmp_path / "smoke.mp4")
    pipe = rec._FFmpegPipe(mp4_path, 64, 64, 30)
    try:
        cw = rec._CrossfadeWriter(pipe, cf=8)
        cw.add_clip(clip_a)
        cw.add_clip(clip_b)
        cw.flush()
    finally:
        pipe.close()
    assert pipe.frames_written == 16 + 16 - 8
    assert os.path.isfile(mp4_path) and os.path.getsize(mp4_path) > 500
