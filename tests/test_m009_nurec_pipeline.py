"""Pure-CPU Contract Suite for Milestone M009 (NuRec 3DGS Track Port, Alignment & KL-Anchored PPO)."""

from __future__ import annotations

import ast
import copy
import json
import math
import os
import struct
import sys
from types import SimpleNamespace

import numpy as np
import pytest
import torch

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARCPRO_LAB_DIR = os.path.join(ROOT_DIR, "arcproLab")
SCRIPTS_DIR = os.path.join(ARCPRO_LAB_DIR, "scripts")
for _p in (ROOT_DIR, ARCPRO_LAB_DIR, SCRIPTS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import mdp.nurec_utils as nurec_alias
import nurec_track_builder as ntb
import play_marl
import train_marl
from arcproLab.agents.skrl_models import ARCProActor, ARCProCritic
from arcproLab.agents.telemetry_ppo import (
    PPO_DEFAULT_CONFIG,
    TelemetryPPO,
    compute_gaussian_kl_anchor_loss,
)
from arcproLab.arcpro_env_cfg import ARCProEnvCfg
from arcproLab.arcpro_marl_env_cfg import ARCProMARLEnvCfg, build_marl_track_spawns
from arcproLab.mdp.nurec_utils import (
    NuRecAlignment,
    build_3dgut_nurec_template,
    configure_rtx_nurec_settings,
    fit_rigid_alignment_3d,
    load_alignment,
    read_ply_gaussians,
    rgb_to_sh_dc,
    save_alignment,
    sh_dc_to_rgb,
    validate_nurec_usdz,
    write_nurec_usdz,
)
from skrl.memories.torch import RandomMemory

pytestmark = pytest.mark.cpu


def _assert_no_sim_imports(py_path: str, forbidden: tuple[str, ...]) -> str:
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


def _write_test_ply(path: str, n: int = 6, *, binary: bool = True, with_rest: bool = True) -> dict[str, np.ndarray]:
    rng = np.random.default_rng(7)
    pos = rng.uniform(-5.0, 5.0, size=(n, 3)).astype(np.float32)
    f_dc = rng.uniform(-1.0, 1.0, size=(n, 3)).astype(np.float32)
    f_rest = rng.uniform(-0.1, 0.1, size=(n, 45)).astype(np.float32) if with_rest else None
    opacity = rng.uniform(-2.0, 4.0, size=(n, 1)).astype(np.float32)
    scale = rng.uniform(-4.0, -1.0, size=(n, 3)).astype(np.float32)
    rot = np.tile(np.array([[1.0, 0.0, 0.0, 0.0]], dtype=np.float32), (n, 1))
    prop_names = ["x", "y", "z", "f_dc_0", "f_dc_1", "f_dc_2"]
    if with_rest:
        prop_names.extend([f"f_rest_{i}" for i in range(45)])
    prop_names.extend(["opacity", "scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3"])
    header = [
        "ply",
        f"format {'binary_little_endian' if binary else 'ascii'} 1.0",
        f"element vertex {n}",
        *[f"property float {p}" for p in prop_names],
        "element face 0",
        "property list uchar int vertex_indices",
        "end_header",
    ]
    cols = [pos, f_dc] + ([f_rest] if with_rest else []) + [opacity, scale, rot]
    mat = np.concatenate(cols, axis=1).astype("<f4")
    with open(path, "wb") as fp:
        fp.write(("\n".join(header) + "\n").encode("ascii"))
        if binary:
            fp.write(mat.tobytes())
        else:
            for row in mat:
                fp.write((" ".join(f"{float(v):.6f}" for v in row) + "\n").encode("ascii"))
    return {"positions": pos, "f_dc": f_dc, "f_rest": f_rest, "opacity": opacity, "scale": scale, "rot": rot}


def test_phase01_nurec_utils_hygiene_alignment_ply_and_usdz(tmp_path):
    """Verify nurec_utils LOC/import hygiene, SH round-trip, Umeyama 7-DoF recovery, PLY & aligned USDZ."""
    nu_path = os.path.join(ARCPRO_LAB_DIR, "mdp", "nurec_utils.py")
    src = _assert_no_sim_imports(nu_path, ("isaaclab", "omni", "pxr", "carb", "msgpack"))
    assert len(src.splitlines()) < 450, f"nurec_utils.py exceeded 450 LOC: {len(src.splitlines())}"
    assert nurec_alias.write_nurec_usdz is write_nurec_usdz

    # SH DC round-trip
    rgb = np.array([[0.0, 0.5, 1.0], [0.95, 0.78, 0.10]], dtype=np.float32)
    assert np.allclose(sh_dc_to_rgb(rgb_to_sh_dc(rgb)), rgb, atol=1e-6)

    # Umeyama 7-DoF recovery (arbitrary rotation + scale + translation)
    theta = math.radians(37.5)
    rz = np.array([[math.cos(theta), -math.sin(theta), 0.0], [math.sin(theta), math.cos(theta), 0.0], [0.0, 0.0, 1.0]])
    s_true, t_true = 1.85, np.array([-12.4, 3.7, 0.45])
    src_pts = np.array([[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [0.0, 3.0, 0.5], [2.5, -1.5, 1.2]], dtype=np.float64)
    dst_pts = s_true * (src_pts @ rz.T) + t_true
    align = fit_rigid_alignment_3d(src_pts, dst_pts, allow_scale=True, landmarks=("A", "B", "C", "D"))
    assert align.rmse_m < 1e-6
    assert align.scale[0] == pytest.approx(s_true, abs=1e-6)
    assert np.allclose(align.pos, t_true, atol=1e-6)
    align_path = save_alignment(align, str(tmp_path / "align.json"))
    loaded = load_alignment(align_path)
    assert loaded.pos == pytest.approx(align.pos) and loaded.rot_wxyz == pytest.approx(align.rot_wxyz)

    # Binary + ASCII PLY parsing & f_rest transpose (3, 15) -> (15, 3)
    bin_ply = str(tmp_path / "bin.ply")
    asc_ply = str(tmp_path / "asc.ply")
    ref = _write_test_ply(bin_ply, n=5, binary=True, with_rest=True)
    _write_test_ply(asc_ply, n=5, binary=False, with_rest=False)
    g_bin = read_ply_gaussians(bin_ply)
    g_asc = read_ply_gaussians(asc_ply)
    assert np.allclose(g_bin["positions"], ref["positions"], atol=1e-5)
    expected_spec = ref["f_rest"].reshape(5, 3, 15).transpose(0, 2, 1).reshape(5, 45)
    assert np.allclose(g_bin["features_specular"], expected_spec, atol=1e-5)
    assert g_asc["features_specular"].shape == (5, 45) and float(np.abs(g_asc["features_specular"]).max()) == 0.0

    # Template + 64-byte aligned USDZ serialization using injectable JSON packer (pure-CPU)
    tpl = build_3dgut_nurec_template(
        g_bin["positions"], g_bin["rotations"], g_bin["scales"], g_bin["densities"], g_bin["features_albedo"]
    )
    assert tpl["nre_data"]["version"] == "0.2.576"
    assert tpl["nre_data"]["config"]["renderer"]["name"] == "3dgut-nrend"
    usdz_path = str(tmp_path / "mini.usdz")
    write_nurec_usdz(
        usdz_path, g_bin["positions"], g_bin["rotations"], g_bin["scales"], g_bin["densities"],
        g_bin["features_albedo"], packer=lambda obj: json.dumps(obj, default=lambda b: len(b)).encode("utf-8"),
    )
    meta = validate_nurec_usdz(usdz_path)
    assert meta["valid"] is True and meta["entries"] == ["default.usda", "gauss.nurec", "gauss.usda"]

    # Pre-Hydra RTX settings helper with mock carb.settings
    store: dict[str, object] = {}
    applied = configure_rtx_nurec_settings(SimpleNamespace(set=lambda k, v: store.__setitem__(k, v)))
    assert store["/rtx-transient/dlssg/enabled"] is False
    assert store["/rtx/post/registeredCompositing/invertToneMap"] is True
    assert set(applied.keys()) == set(store.keys())


def test_phase01b_track_builder_synthesis_alignment_and_video_pipeline(tmp_path):
    """Verify nurec_track_builder LOC/import hygiene, 3-loop Gaussian synthesis, alignment bake & dry-run."""
    tb_path = os.path.join(SCRIPTS_DIR, "nurec_track_builder.py")
    src = _assert_no_sim_imports(tb_path, ("isaaclab", "omni", "pxr", "carb", "msgpack"))
    assert len(src.splitlines()) < 350, f"nurec_track_builder.py exceeded 350 LOC: {len(src.splitlines())}"

    g = ntb.synthesize_arcpro_track_gaussians(os.path.join(ARCPRO_LAB_DIR, "mdp", "track_boundaries_1x.npz"))
    assert g["counts"]["total"] == g["positions"].shape[0]
    assert 30_000 <= g["counts"]["total"] <= 150_000
    for k in ("asphalt_lanes", "asphalt_junctions", "shoulders", "yellow", "white", "gate"):
        assert g["counts"][k] > 0, f"Missing synthesized class {k}"
    # Must preserve full 2.50m OUTER 3D hill elevation
    assert float(g["positions"][:, 2].max()) >= 2.48
    assert float(g["positions"][:, 2].min()) <= 0.01
    for k in ("positions", "rotations", "scales", "densities", "features_albedo", "features_specular"):
        assert np.all(np.isfinite(g[k])), f"Non-finite values in {k}"

    pr_path = os.path.join(ARCPRO_LAB_DIR, "mdp", "nurec_photoreal.py")
    pr_src = _assert_no_sim_imports(pr_path, ("isaaclab", "omni", "pxr", "carb", "msgpack"))
    assert len(pr_src.splitlines()) < 300
    g_ph = ntb.synthesize_arcpro_track_gaussians(os.path.join(ARCPRO_LAB_DIR, "mdp", "track_boundaries_1x.npz"), style="photoreal")
    for cls in ("asphalt_lanes", "curbs", "grass_meadow", "berms", "trees", "markings"):
        assert g_ph["counts"][cls] > 0, f"Missing photoreal class {cls}"
    assert float(g_ph["positions"][:, 0].max() - g_ph["positions"][:, 0].min()) < 60.0
    assert float(g_ph["positions"][:, 1].max() - g_ph["positions"][:, 1].min()) < 60.0
    for k in ("positions", "rotations", "scales", "densities", "features_albedo", "features_specular"):
        assert np.all(np.isfinite(g_ph[k])), f"Non-finite photoreal values in {k}"

    # Verify alignment baking preserves exact similarity math
    align = NuRecAlignment(pos=(1.5, -2.0, 0.25), rot_wxyz=(1.0, 0.0, 0.0, 0.0), scale=(2.0, 2.0, 2.0))
    sub = {k: v[:10].copy() if isinstance(v, np.ndarray) else v for k, v in g.items()}
    baked = ntb.apply_alignment_to_gaussians(sub, align)
    assert np.allclose(baked["positions"], sub["positions"] * 2.0 + np.array([1.5, -2.0, 0.25]), atol=1e-5)
    assert np.allclose(baked["scales"], sub["scales"] + math.log(2.0), atol=1e-5)

    # Verify fit_alignment CLI mode + video_pipeline dry_run commands
    lm_src = str(tmp_path / "src_lm.json")
    with open(lm_src, "w", encoding="utf-8") as fp:
        json.dump({k: [v[0] + 1.0, v[1] - 0.5, v[2]] for k, v in list(ntb.ARCPro_LANDMARK_PRESETS.items())[:4]}, fp)
    out_align = str(tmp_path / "out_align.json")
    rc = ntb.main(["--mode", "fit_alignment", "--src_landmarks", lm_src, "--output", out_align, "--no-allow_scale"])
    assert rc == 0
    fitted = load_alignment(out_align)
    assert fitted.rmse_m < 1e-5 and np.allclose(fitted.pos, (-1.0, 0.5, 0.0), atol=1e-5)

    cmds = ntb.build_video_pipeline_commands("/tmp/track.mp4", str(tmp_path / "work"), str(tmp_path / "out.usdz"))
    assert len(cmds) == 4 and cmds[0][0] == "ffmpeg" and "colmap" in cmds[1][0] and "docker" in cmds[2][0]
    assert ntb.main(["--mode", "video_pipeline", "--video_path", "/tmp/track.mp4", "--work_dir", str(tmp_path / "w"), "--dry_run"]) == 0


def test_phase02_aligned_scene_mounting_and_cli_wiring(monkeypatch, tmp_path):
    """Verify ARCPRO_NUREC_ALIGN_JSON mounting on single/MARL cfgs, play_marl/train_marl CLI & LOC caps."""
    for fname, cap in (("play_marl.py", 260), ("train_marl.py", 360)):
        src = _assert_no_sim_imports(os.path.join(SCRIPTS_DIR, fname), ("isaaclab", "omni", "pxr", "carb", "msgpack"))
        assert len(src.splitlines()) < cap, f"{fname} exceeded {cap} LOC: {len(src.splitlines())}"
    with open(os.path.join(ARCPRO_LAB_DIR, "arcpro_marl_env.py"), encoding="utf-8") as fp:
        assert len(fp.read().splitlines()) < 450

    align = NuRecAlignment(pos=(0.25, -0.5, 0.02), rot_wxyz=(0.92388, 0.0, 0.0, 0.38268), scale=(1.05, 1.05, 1.05))
    align_path = save_alignment(align, str(tmp_path / "track_align.json"))
    monkeypatch.setenv("ARCPRO_TRACK_BACKEND", "nurec")
    monkeypatch.setenv("ARCPRO_TRACK_VISUAL_USD", "/tmp/ported_track.usdz")
    monkeypatch.setenv("ARCPRO_NUREC_ALIGN_JSON", align_path)

    scfg = ARCProEnvCfg()
    assert scfg.scene.visual_track.spawn.usd_path == "/tmp/ported_track.usdz"
    assert scfg.scene.visual_track.spawn.scale == pytest.approx(align.scale)
    assert scfg.scene.visual_track.init_state.pos == pytest.approx(align.pos)
    assert scfg.scene.visual_track.init_state.rot == pytest.approx(align.rot_wxyz)

    mcfg = ARCProMARLEnvCfg()
    spawns = build_marl_track_spawns(mcfg, "/World/envs/env_.*")
    assert len(spawns) == 2
    assert spawns[1][1].scale == pytest.approx(align.scale)
    assert spawns[1][2]["translation"] == pytest.approx(align.pos)
    assert spawns[1][2]["orientation"] == pytest.approx(align.rot_wxyz)

    p_args = play_marl.build_arg_parser(include_app_launcher=False).parse_args(
        ["--track_backend", "nurec", "--track_visual_usd", "/tmp/a.usdz", "--nurec_align_json", align_path]
    )
    assert p_args.track_backend == "nurec" and p_args.track_visual_usd == "/tmp/a.usdz" and p_args.nurec_align_json == align_path
    t_args = train_marl.build_arg_parser(include_app_launcher=False).parse_args(
        ["--track_backend", "nurec", "--kl_coef", "0.05", "--kl_anchor_ckpt", "/tmp/ref.pt"]
    )
    assert t_args.track_backend == "nurec" and t_args.kl_coef == pytest.approx(0.05) and t_args.kl_anchor_ckpt == "/tmp/ref.pt"


def test_phase03_kl_anchor_loss_zero_overhead_and_ppo_update(tmp_path):
    """Verify analytic Gaussian KL math, zero-overhead kl_coef=0 default, frozen anchor & gradient flow."""
    assert PPO_DEFAULT_CONFIG["kl_anchor_coef"] == 0.0

    # Analytic KL against torch.distributions.kl_divergence
    mu = torch.tensor([[0.15, -0.30], [-0.40, 0.20]], requires_grad=True)
    ls = torch.tensor([-0.6, -0.4], requires_grad=True)
    ref_mu = torch.tensor([[0.0, 0.10], [-0.10, -0.05]], requires_grad=True)
    ref_ls = torch.tensor([-0.5, -0.5], requires_grad=True)
    kl = compute_gaussian_kl_anchor_loss(mu, ls, ref_mu, ref_ls)
    dist_p = torch.distributions.Normal(mu, torch.exp(ls))
    dist_q = torch.distributions.Normal(ref_mu.detach(), torch.exp(ref_ls.detach()))
    kl_ref = torch.distributions.kl_divergence(dist_p, dist_q).sum(dim=-1).mean()
    assert float(kl.item()) == pytest.approx(float(kl_ref.item()), abs=1e-6)
    assert float(compute_gaussian_kl_anchor_loss(ref_mu.detach(), ref_ls.detach(), ref_mu, ref_ls).item()) == pytest.approx(0.0, abs=1e-7)
    kl.backward()
    assert mu.grad is not None and float(mu.grad.abs().sum().item()) > 0.0
    assert ref_mu.grad is None and ref_ls.grad is None

    # End-to-end TelemetryPPO _update(): kl_anchor_coef=0.0 vs >0.0
    obs_dim, state_dim, act_dim, b_sz, roll = 25132, 24, 2, 4, 4
    obs_sp, st_sp, act_sp = (obs_dim,), (state_dim,), (act_dim,)
    torch.manual_seed(101)
    pol_base = ARCProActor(obs_sp, act_sp, "cpu", equivariant=True, vision_mode="rgb")
    val_base = ARCProCritic(st_sp, act_sp, "cpu")
    anchor_ckpt = str(tmp_path / "anchor.pt")
    torch.save({"policy": pol_base.state_dict()}, anchor_ckpt)

    def _run_update(kl_coef: float, perturb_anchor: bool = False) -> tuple[TelemetryPPO, dict[str, torch.Tensor]]:
        torch.manual_seed(202)
        np.random.seed(202)
        pol, val = copy.deepcopy(pol_base), copy.deepcopy(val_base)
        mem = RandomMemory(memory_size=roll, num_envs=b_sz, device="cpu")
        cfg = copy.deepcopy(PPO_DEFAULT_CONFIG)
        cfg.update({"rollouts": roll, "learning_epochs": 1, "mini_batches": 1, "kl_anchor_coef": kl_coef})
        agent = TelemetryPPO(
            models={"policy": pol, "value": val}, memory=mem, cfg=cfg,
            observation_space=obs_sp, action_space=act_sp, device="cpu", num_envs=b_sz,
        )
        agent.init()
        if kl_coef > 0.0:
            ns = train_marl.build_arg_parser(include_app_launcher=False).parse_args(
                ["--kl_coef", str(kl_coef), "--kl_anchor_ckpt", anchor_ckpt]
            )
            train_marl._setup_kl_anchor_policy(agent, ns, "cpu")
            if perturb_anchor and agent.kl_anchor_policy is not None:
                with torch.no_grad():
                    for p in agent.kl_anchor_policy.parameters():
                        p.add_(0.15)
        states = torch.randn((b_sz, obs_dim)) * 0.05
        c_states = torch.randn((b_sz, state_dim)) * 0.1
        for t in range(roll):
            acts, _, _ = agent.act(states, timestep=t, timesteps=roll)
            agent.record_transition(
                states=states, actions=acts, rewards=torch.ones((b_sz, 1)), next_states=states,
                terminated=torch.zeros((b_sz, 1), dtype=torch.bool), truncated=torch.zeros((b_sz, 1), dtype=torch.bool),
                infos={"critic_states": c_states, "next_critic_states": c_states}, timestep=t, timesteps=roll,
            )
        agent._update(timestep=roll - 1, timesteps=roll)
        return agent, {k: v.detach().clone() for k, v in agent.policy.state_dict().items()}

    ag_off, w_off = _run_update(0.0)
    assert "Loss / KL anchor" not in ag_off.tracking_data
    ag_on, w_on = _run_update(0.25, perturb_anchor=True)
    assert "Loss / KL anchor" in ag_on.tracking_data and ag_on.tracking_data["Loss / KL anchor"][-1] > 0.0
    assert ag_on.kl_anchor_policy is not None
    assert all(not p.requires_grad for p in ag_on.kl_anchor_policy.parameters())
    assert any(not torch.equal(w_off[k], w_on[k]) for k in w_off)
