"""Pure-CPU contract tests for M008 MARL scripts, launcher integration, and 16x3 auditor."""

from __future__ import annotations

import ast
import os
import shutil
import stat
import subprocess
import sys

import pytest

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
ARCPRO_LAB_DIR = os.path.join(ROOT_DIR, "arcproLab")
SCRIPTS_DIR = os.path.join(ARCPRO_LAB_DIR, "scripts")
for _p in (ROOT_DIR, ARCPRO_LAB_DIR, SCRIPTS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import m008_marl_auditor as m008_aud  # noqa: E402
import play_marl  # noqa: E402
import train_marl  # noqa: E402

pytestmark = pytest.mark.cpu


def test_m008_scripts_pure_cpu_imports_loc_budgets_and_eval_wrappers():
    """Verify scripts import cleanly without Isaac Sim, stay under LOC limits, and disable aug in eval."""
    forbidden = [m for m in sys.modules if m.startswith(("isaaclab", "omni", "pxr"))]
    assert not forbidden, f"Sim modules leaked on CPU import: {forbidden}"

    budgets = {
        "train_marl.py": 360,
        "play_marl.py": 260,
        "m008_marl_auditor.py": 440,
    }
    for fname, limit in budgets.items():
        fpath = os.path.join(SCRIPTS_DIR, fname)
        with open(fpath, "r", encoding="utf-8") as fp:
            src = fp.read()
        n_lines = len(src.splitlines())
        assert n_lines < limit, f"{fname} exceeded {limit} LOC budget: {n_lines}"

        tree = ast.parse(src, filename=fpath)
        # Top-level module statements must not import isaaclab/omni/pxr
        for stmt in tree.body:
            if isinstance(stmt, ast.Import):
                for alias in stmt.names:
                    assert not alias.name.startswith(("isaaclab", "omni", "pxr"))
            elif isinstance(stmt, ast.ImportFrom) and stmt.module:
                assert not stmt.module.startswith(("isaaclab", "omni", "pxr"))

        if fname in ("play_marl.py", "m008_marl_auditor.py"):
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
        if fname == "m008_marl_auditor.py":
            main_fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "main")
            finally_blocks = [n.finalbody for n in ast.walk(main_fn) if isinstance(n, ast.Try) and n.finalbody]
            assert any(
                isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute) and c.func.attr == "close"
                and isinstance(c.func.value, ast.Name) and c.func.value.id == "env"
                for fb in finally_blocks for stmt in fb for c in ast.walk(stmt)
            ), "m008_marl_auditor.main must call env.close() inside finally:"

    marl_env_path = os.path.join(ARCPRO_LAB_DIR, "arcpro_marl_env.py")
    marl_env_src = open(marl_env_path, "r", encoding="utf-8").read()
    assert len(marl_env_src.splitlines()) < 450, f"arcpro_marl_env.py exceeded 450 LOC budget: {len(marl_env_src.splitlines())}"
    assert "jct_conflict_cam_vis=" in marl_env_src and "d_gap_lead=" in marl_env_src


def test_pass1_v2i_record_evaluator_4way_and_platoon():
    good_4way = {
        "kind": "four_way", "inter_car_collision": False, "crashed": False,
        "gridlock_timeout": False, "settled_max_spd": 0.02, "overrun_wp": 4, "completed": True,
    }
    ok, reasons = m008_aud.evaluate_marl_v2i_record(good_4way)
    assert ok and reasons == []

    good_platoon = {
        "kind": "platoon", "inter_car_collision": False, "crashed": False,
        "gridlock_timeout": False, "settled_max_spd": 0.0, "overrun_wp": 0, "progress_m": 10.5,
    }
    ok_p, reasons_p = m008_aud.evaluate_marl_v2i_record(good_platoon)
    assert ok_p and reasons_p == []

    bad = dict(good_4way, inter_car_collision=True, gridlock_timeout=True, settled_max_spd=0.09, overrun_wp=15, completed=False)
    ok_b, reasons_b = m008_aud.evaluate_marl_v2i_record(bad)
    assert not ok_b
    assert "inter_car_collision" in reasons_b
    assert "gridlock_timeout" in reasons_b
    assert "incomplete_junction" in reasons_b
    assert any(r.startswith("unshielded_creep") for r in reasons_b)
    assert any(r.startswith("overrun") for r in reasons_b)

    ok_low_prog, reasons_low = m008_aud.evaluate_marl_v2i_record(dict(good_platoon, progress_m=5.0))
    assert not ok_low_prog and any(r.startswith("low_progress") for r in reasons_low)


def test_pass2_visual_yield_record_evaluator():
    good_yield = {
        "inter_car_collision": False, "crashed": False, "gridlock_timeout": False,
        "completed": True, "was_yielding_agent": True, "saw_visible_conflict": True,
        "min_spd_while_yielding": 0.08,
    }
    ok, reasons = m008_aud.evaluate_marl_visual_yield_record(good_yield)
    assert ok and reasons == []

    good_prio = dict(good_yield, was_yielding_agent=False, min_spd_while_yielding=0.55)
    ok_p, reasons_p = m008_aud.evaluate_marl_visual_yield_record(good_prio)
    assert ok_p and reasons_p == []

    bad_no_yield = dict(good_yield, min_spd_while_yielding=0.35)
    ok_b, reasons_b = m008_aud.evaluate_marl_visual_yield_record(bad_no_yield)
    assert not ok_b and any(r.startswith("no_visual_yield") for r in reasons_b)

    bad_gridlock = dict(good_yield, gridlock_timeout=True, completed=False)
    ok_g, reasons_g = m008_aud.evaluate_marl_visual_yield_record(bad_gridlock)
    assert not ok_g and "gridlock_timeout" in reasons_g and "incomplete_junction" in reasons_g


def test_pass3_overtake_and_outer_hill_record_evaluator():
    good_overtake = {
        "kind": "overtake", "inter_car_collision": False, "crashed": False,
        "overtake_completed": True, "returned_to_rhd": True, "linger_steps": 12, "oncoming_wait_ok": True,
    }
    ok_o, reasons_o = m008_aud.evaluate_marl_overtake_hill_record(good_overtake)
    assert ok_o and reasons_o == []

    bad_linger_onc = dict(good_overtake, linger_steps=32, oncoming_wait_ok=False)
    ok_bl, reasons_bl = m008_aud.evaluate_marl_overtake_hill_record(bad_linger_onc)
    assert not ok_bl
    assert any(r.startswith("left_lane_linger") for r in reasons_bl)
    assert "oncoming_wait_violation" in reasons_bl

    bad_rhd = dict(good_overtake, overtake_completed=False, returned_to_rhd=False)
    ok_br, reasons_br = m008_aud.evaluate_marl_overtake_hill_record(bad_rhd)
    assert not ok_br and "overtake_incomplete" in reasons_br and "did_not_return_to_rhd" in reasons_br

    good_hill = {
        "kind": "outer_hill", "inter_car_collision": False, "crashed": False,
        "progress_m": 18.4, "max_z_m": 2.48, "false_stop_steps": 5,
    }
    ok_h, reasons_h = m008_aud.evaluate_marl_overtake_hill_record(good_hill)
    assert ok_h and reasons_h == []

    bad_hill = dict(good_hill, progress_m=9.0, max_z_m=1.80, false_stop_steps=180)
    ok_bh, reasons_bh = m008_aud.evaluate_marl_overtake_hill_record(bad_hill)
    assert not ok_bh
    assert any(r.startswith("hill_progress") for r in reasons_bh)
    assert any(r.startswith("max_z") for r in reasons_bh)
    assert any(r.startswith("false_ramp_stop") for r in reasons_bh)


def test_summarize_m008_audit_enforces_obb_gridlock_vram_and_drift_gates():
    passes = {
        "pass1_v2i_server": {"pass_rate": 1.0, "inter_car_collisions": 0, "gridlock_timeouts": 0},
        "pass2_visual_yield": {"pass_rate": 1.0, "inter_car_collisions": 0, "gridlock_timeouts": 0},
        "pass3_overtake_and_hill": {"pass_rate": 1.0, "inter_car_collisions": 0, "gridlock_timeouts": 0},
    }
    ok = m008_aud.summarize_m008_audit(passes, peak_vram_mb=7200.0, vram_drift_mb=8.5)
    assert ok["overall_passed"] is True
    assert ok["vram_ok"] is True
    assert ok["total_inter_car_collisions"] == 0
    assert ok["total_gridlock_timeouts"] == 0
    assert ok["composite_score"] == 1.0
    for key in (
        "overall_passed", "total_inter_car_collisions", "total_gridlock_timeouts",
        "peak_vram_mb", "vram_drift_mb", "vram_ok",
        "pass1_rate", "pass2_rate", "pass3_rate", "composite_score",
    ):
        assert key in ok

    # OBB fail
    p_obb = dict(passes, pass1_v2i_server={"pass_rate": 0.98, "inter_car_collisions": 1, "gridlock_timeouts": 0})
    assert m008_aud.summarize_m008_audit(p_obb, peak_vram_mb=7200.0, vram_drift_mb=4.0)["overall_passed"] is False

    # Gridlock fail
    p_grid = dict(passes, pass2_visual_yield={"pass_rate": 0.98, "inter_car_collisions": 0, "gridlock_timeouts": 1})
    s_grid = m008_aud.summarize_m008_audit(p_grid, peak_vram_mb=7200.0, vram_drift_mb=4.0)
    assert s_grid["overall_passed"] is False and s_grid["total_gridlock_timeouts"] == 1

    # VRAM > 10.5 GB fail
    s_vram = m008_aud.summarize_m008_audit(passes, peak_vram_mb=10501.0, vram_drift_mb=4.0)
    assert s_vram["overall_passed"] is False and s_vram["vram_ok"] is False

    # VRAM drift >= 25 MB fail
    s_drift_eq = m008_aud.summarize_m008_audit(passes, peak_vram_mb=7200.0, vram_drift_mb=25.0)
    assert s_drift_eq["overall_passed"] is False and s_drift_eq["vram_ok"] is False
    s_drift_hi = m008_aud.summarize_m008_audit(passes, peak_vram_mb=7200.0, vram_drift_mb=32.0)
    assert s_drift_hi["overall_passed"] is False and s_drift_hi["vram_ok"] is False


def test_train_play_and_auditor_arg_parsers_cpu():
    tp = train_marl.build_arg_parser()
    t_def = tp.parse_args([])
    assert t_def.num_agents == 2
    assert t_def.num_envs == 24
    assert t_def.marl_stage == 1
    assert t_def.unarbitrated_prob == pytest.approx(0.0)
    assert t_def.enable_depth is True
    assert t_def.total_timesteps == 5000000
    assert t_def.vision_mode == "rgb"
    assert t_def.log_suffix == "m008_marl"

    t_s2 = tp.parse_args(["--num_agents", "3", "--marl_stage", "2"])
    assert t_s2.num_envs == 16
    assert t_s2.unarbitrated_prob == pytest.approx(0.5)

    t_ovr = tp.parse_args([
        "--num_agents", "3", "--num_envs", "12", "--marl_stage", "3",
        "--unarbitrated_prob", "0.25", "--no-enable-depth",
        "--warm_start_policy", "/tmp/m007.pt", "--reset_log_std", "-0.3",
        "--vision_mode", "yuv", "--log_suffix", "stage3_exp",
    ])
    assert t_ovr.num_envs == 12
    assert t_ovr.unarbitrated_prob == pytest.approx(0.25)
    assert t_ovr.enable_depth is False
    assert t_ovr.warm_start_policy == "/tmp/m007.pt"
    assert t_ovr.reset_log_std == pytest.approx(-0.3)
    assert t_ovr.vision_mode == "yuv"
    assert t_ovr.log_suffix == "stage3_exp"
    assert "ppo_skrl_" in train_marl.build_marl_log_dir("m008_marl")
    assert "_m008_marl" in train_marl.build_marl_log_dir("m008_marl")

    pp = play_marl.build_arg_parser()
    p_def = pp.parse_args([])
    assert p_def.num_envs == 1
    assert p_def.num_agents == 3
    assert p_def.marl_stage == 2
    assert p_def.unarbitrated is False
    assert p_def.camera_mode == "chase"
    assert p_def.follow_agent == 0
    assert p_def.max_steps is None

    p_ovr = pp.parse_args([
        "--checkpoint", "/tmp/agent.pt", "--num_envs", "2", "--num_agents", "2",
        "--marl_stage", "3", "--unarbitrated", "--camera_mode", "top_down",
        "--follow_agent", "1", "--max_steps", "300",
    ])
    assert p_ovr.checkpoint == "/tmp/agent.pt"
    assert p_ovr.num_envs == 2 and p_ovr.num_agents == 2 and p_ovr.marl_stage == 3
    assert p_ovr.unarbitrated is True and p_ovr.camera_mode == "top_down"
    assert p_ovr.follow_agent == 1 and p_ovr.max_steps == 300

    ap = m008_aud.build_arg_parser()
    a_def = ap.parse_args(["--checkpoint", "/tmp/a.pt"])
    assert a_def.checkpoint == ["/tmp/a.pt"]
    assert a_def.pass1_steps == 1500 and a_def.pass2_steps == 1500 and a_def.pass3_steps == 1500


def test_start_tmux_training_syntax_and_marl_vs_single_agent_routing(tmp_path):
    script_src = os.path.join(ROOT_DIR, "start_tmux_training.sh")
    syn = subprocess.run(["bash", "-n", script_src], capture_output=True, text=True)
    assert syn.returncode == 0, f"Syntax check failed: {syn.stderr}"

    # Run script in isolated tmp_path with mocked tmux/pkill/git so live sessions & logs are untouched
    mock_bin = tmp_path / "bin"
    mock_bin.mkdir()
    tmux_log = tmp_path / "tmux_calls.log"
    tmux_stub = mock_bin / "tmux"
    tmux_stub.write_text(f"#!/bin/bash\necho \"$*\" >> {tmux_log}\nexit 0\n", encoding="utf-8")
    tmux_stub.chmod(tmux_stub.stat().st_mode | stat.S_IXUSR)
    for tool_name, out_line in (("pkill", ""), ("git", "test/marl-branch\n")):
        st = mock_bin / tool_name
        st.write_text(f"#!/bin/bash\n{f'printf {out_line!r}' if out_line else ''}\nexit 0\n", encoding="utf-8")
        st.chmod(st.stat().st_mode | stat.S_IXUSR)

    local_script = tmp_path / "start_tmux_training.sh"
    shutil.copy2(script_src, local_script)
    (tmp_path / "logs").mkdir()
    env = {k: v for k, v in os.environ.items() if not k.startswith("ARCPRO_") and k != "TMUX"}
    env["PATH"] = f"{mock_bin}:{env.get('PATH', '')}"

    def _run_launcher(args: list[str]) -> str:
        if tmux_log.exists():
            tmux_log.unlink()
        res = subprocess.run(["bash", str(local_script), *args], cwd=tmp_path, env=env, capture_output=True, text=True)
        assert res.returncode == 0, f"Launcher failed for {args}: {res.stderr}\n{res.stdout}"
        return tmux_log.read_text(encoding="utf-8")

    # 1. Single-agent default preservation
    out_sa = _run_launcher([])
    assert "arcproLab/scripts/train_skrl.py --num_envs 48 --headless --enable_cameras --total_timesteps 5000000 --vision_mode rgb" in out_sa
    assert "--log-dir logs/ppo_skrl_test_marl-branch " in out_sa
    assert "ARCPRO_MARL" not in out_sa

    # 2. Single-agent M007 traffic mode preservation
    out_m7 = _run_launcher(["--enable_depth", "--traffic_stage", "3"])
    assert "arcproLab/scripts/train_skrl.py --num_envs 48" in out_m7
    assert "--enable_depth --traffic_stage 3" in out_m7
    assert "--log-dir logs/ppo_skrl_test_marl-branch_m007_traffic " in out_m7

    # 3. MARL Stage 1 (N=2 -> NUM_ENVS=24, unarbitrated_prob=0.0)
    out_m1 = _run_launcher(["--marl"])
    assert "arcproLab/scripts/train_marl.py --num_envs 24" in out_m1
    assert "--log_suffix m008_marl --num_agents 2 --marl_stage 1 --unarbitrated_prob 0.0 --enable_depth" in out_m1
    assert "export ARCPRO_MARL_NUM_AGENTS=2; export ARCPRO_MARL_STAGE=1; export ARCPRO_UNARBITRATED_PROB=0.0;" in out_m1
    assert "--log-dir logs/ppo_skrl_test_marl-branch_m008_marl " in out_m1

    # 4. MARL Stage 2 (N=3 -> NUM_ENVS=16, unarbitrated_prob=0.5) + warm-start
    out_m2 = _run_launcher(["--marl", "--num_agents", "3", "--marl_stage", "2", "--warm_start", "/tmp/m007.pt"])
    assert "arcproLab/scripts/train_marl.py --num_envs 16" in out_m2
    assert "--num_agents 3 --marl_stage 2 --unarbitrated_prob 0.5 --enable_depth --warm_start_policy /tmp/m007.pt" in out_m2
    assert "ARCPRO_MARL_NUM_AGENTS=3 ARCPRO_MARL_STAGE=2 ARCPRO_UNARBITRATED_PROB=0.5" in out_m2
    assert "--traffic_stage" not in out_m2

    # 5. MARL Stage 3 explicit unarbitrated_prob override
    out_m3 = _run_launcher(["--marl", "--num_agents", "3", "--marl_stage", "3", "--unarbitrated_prob", "0.25"])
    assert "arcproLab/scripts/train_marl.py --num_envs 16" in out_m3
    assert "--num_agents 3 --marl_stage 3 --unarbitrated_prob 0.25" in out_m3


def test_train_marl_warmstart_18d_to_24d_and_resume_adam_reset(tmp_path):
    """Verify train_marl._apply_checkpoint_and_resets loads 108D Actor, zero-pads 18D->24D Critic, and resets log_std."""
    import gymnasium as gym
    import torch
    from agents.skrl_models import ARCProActor, ARCProCritic
    from agents.telemetry_ppo import PPO_DEFAULT_CONFIG, TelemetryPPO
    from skrl.memories.torch import RandomMemory

    torch.manual_seed(7)
    obs_108 = gym.spaces.Box(-float("inf"), float("inf"), shape=(25132,))
    act_2 = gym.spaces.Box(-1.0, 1.0, shape=(2,))
    state_18 = gym.spaces.Box(-float("inf"), float("inf"), shape=(18,))
    state_24 = gym.spaces.Box(-float("inf"), float("inf"), shape=(24,))

    src_actor = ARCProActor(obs_108, act_2, device="cpu", equivariant=True)
    src_critic = ARCProCritic(state_18, act_2, device="cpu")
    with torch.no_grad():
        src_actor.log_std_parameter.fill_(-1.4)
        src_critic.critic_head[0].weight.normal_(0.0, 0.2)
    m007_ckpt = tmp_path / "m007_agent.pt"
    torch.save({"policy": src_actor.state_dict(), "value": src_critic.state_dict()}, m007_ckpt)

    dst_actor = ARCProActor(obs_108, act_2, device="cpu", equivariant=True)
    dst_critic = ARCProCritic(state_24, act_2, device="cpu")
    cfg = dict(PPO_DEFAULT_CONFIG, rollouts=2, mini_batches=2, value_preprocessor=False)
    cfg["experiment"] = dict(PPO_DEFAULT_CONFIG["experiment"], write_interval=0, checkpoint_interval=0)
    agent = TelemetryPPO(
        models={"policy": dst_actor, "value": dst_critic},
        memory=RandomMemory(memory_size=2, num_envs=4, device="cpu"),
        cfg=cfg,
        observation_space=obs_108,
        action_space=act_2,
        state_space=state_24,
        device="cpu",
        num_envs=4,
    )

    ws_args = train_marl.build_arg_parser().parse_args(["--warm_start_policy", str(m007_ckpt)])
    train_marl._apply_checkpoint_and_resets(agent, ws_args, lr=3e-4, device="cpu")
    assert torch.allclose(agent.policy.log_std_parameter, torch.full((2,), -0.5))
    assert float(agent.value.critic_head[0].weight[:, 18:24].abs().max().item()) == 0.0

    x18 = torch.randn((4, 18))
    x24 = torch.cat([x18, torch.randn((4, 6))], dim=-1)
    with torch.no_grad():
        v18 = src_critic.compute({"states": x18})[0]
        v24 = agent.value.compute({"states": x24})[0]
    assert (v24 - v18).abs().max().item() < 1e-6

    # Verify --resume + --reset_log_std clears Adam exp_avg/exp_avg_sq on log_std_parameter
    loss = agent.policy.log_std_parameter.pow(2).sum()
    loss.backward()
    agent.policy_optimizer.step()
    assert agent.policy_optimizer.state[agent.policy.log_std_parameter]["exp_avg"].abs().sum().item() > 0.0
    resume_ckpt = tmp_path / "marl_resume.pt"
    torch.save({name: mod.state_dict() for name, mod in agent.checkpoint_modules.items()}, resume_ckpt)

    res_args = train_marl.build_arg_parser().parse_args(["--resume", str(resume_ckpt), "--reset_log_std", "-0.25", "--reset_pass_weights"])
    train_marl._apply_checkpoint_and_resets(agent, res_args, lr=3e-4, device="cpu")
    assert torch.allclose(agent.policy.log_std_parameter, torch.full((2,), -0.25))
    p_state = agent.policy_optimizer.state[agent.policy.log_std_parameter]
    assert p_state["exp_avg"].abs().sum().item() == 0.0
    assert p_state["exp_avg_sq"].abs().sum().item() == 0.0
    assert float(agent.policy.policy_head[0].weight[:, 66].abs().max().item()) == 0.0
    assert float(agent.value.critic_head[0].weight[:, 2].abs().max().item()) == 0.0


def test_m008_auditor_state_reads_stage_reset_hill_stations_and_stalled_holding():
    """Verify MARL auditor reads agent_junction_completions, resets marl_stage, targets 2.5m hill crest, and env exempts stalled cars."""
    from types import SimpleNamespace

    import torch
    from mdp.track_graph import load_three_loop_graph

    # 1. _read_fleet_state must prefer rm.agent_junction_completions over legacy 1D zero rm.junction_completions
    rm = SimpleNamespace(
        junction_completions=torch.zeros((2,), dtype=torch.long),
        agent_junction_completions=torch.tensor([[1, 2, 0], [0, 1, 3]], dtype=torch.long),
    )
    raw_env = SimpleNamespace(
        road_manager=rm,
        track_manager=SimpleNamespace(last_indices=torch.arange(6, dtype=torch.long)),
        overtake_sm=SimpleNamespace(linger_steps=torch.zeros((2, 3), dtype=torch.long)),
        cfg=SimpleNamespace(marl_stage=2),
        extras={
            "speed": torch.full((2, 3), 0.5),
            "go_signal": torch.ones((2, 3)),
            "overtake_completed": torch.tensor([[False, True, False], [False, False, False]]),
        },
        scene={},
    )
    st = m008_aud._read_fleet_state(raw_env, E=2, N=3)
    assert st["jc"] == [[1, 2, 0], [0, 1, 3]]
    assert st["sm_done"] == [[False, True, False], [False, False, False]]

    # 2. _set_marl_stage resets stage 3 -> 2 cleanly for multi-checkpoint runs
    m008_aud._set_marl_stage(raw_env, 3)
    assert raw_env.cfg.marl_stage == 3 and os.environ["ARCPRO_MARL_STAGE"] == "3"
    m008_aud._set_marl_stage(raw_env, 2)
    assert raw_env.cfg.marl_stage == 2 and os.environ["ARCPRO_MARL_STAGE"] == "2"

    # 3. Pass 3 OUTER hill stations must traverse the actual Z >= 2.20m crest within 15m of driving
    graph = load_three_loop_graph(device="cpu")
    ds = float(graph.ds)
    for eid, stations in ((6, m008_aud.OUTER_CW_HILL_STATIONS_M), (7, m008_aud.OUTER_CCW_HILL_STATIONS_M)):
        rid = eid * 3 + 1
        end_i = int(graph.route_edge_end_idx[rid].item())
        for stn in stations:
            lo = int(stn / ds)
            hi = min(end_i, int((stn + 15.0) / ds))
            assert float(graph.route_z[rid, lo:hi].max().item()) >= 2.20, f"edge={eid} stn={stn} misses 2.20m crest"

    # 4. ARCProDirectMARLEnv._get_dones must include self.stalled_agent_mask in holding_legally
    env_src = open(os.path.join(ARCPRO_LAB_DIR, "arcpro_marl_env.py"), "r", encoding="utf-8").read()
    assert "self.stalled_agent_mask" in env_src and "| self.stalled_agent_mask" in env_src

    # 5. play_marl CLI accepts --camera_mode overview and --spawn_mode spread
    p_ov = play_marl.build_arg_parser().parse_args(["--camera_mode", "overview", "--spawn_mode", "spread"])
    assert p_ov.camera_mode == "overview" and p_ov.spawn_mode == "spread"

    # 6. _rollout_pass: 450-step legal red hold -> green release must NOT trip gridlock, while 405-step green stall MUST
    class _FakeEnv:
        def __init__(self, raw):
            self._raw, self._t = raw, 0

        def step(self, _act):
            self._t += 1
            # Agent 0: 450 steps stopped on red, then 5 steps stopped on green (accel), then moving
            # Agent 1: stopped on green the entire time (should gridlock at step 400)
            go0 = 0.0 if self._t <= 450 else 1.0
            spd0 = 0.0 if self._t <= 455 else 0.4
            self._raw.extras["go_signal"] = torch.tensor([[go0, 1.0]])
            self._raw.extras["speed"] = torch.tensor([[spd0, 0.0]])
            return torch.zeros((2, 4)), torch.zeros((2, 1)), torch.zeros((2, 1), dtype=torch.bool), torch.zeros((2, 1), dtype=torch.bool), {}

    raw_g = SimpleNamespace(num_envs=1, possible_agents=["agent_0", "agent_1"], extras={"go_signal": torch.ones((1, 2)), "speed": torch.zeros((1, 2))}, scene={})
    fake_agent = SimpleNamespace(act=lambda obs, timestep=0, timesteps=0: (torch.zeros((2, 2)), None, {"mean_actions": torch.zeros((2, 2))}))
    _, _, gl = m008_aud._rollout_pass(_FakeEnv(raw_g), raw_g, fake_agent, torch.zeros((2, 4)), 460, lambda *_: False)
    assert gl == [[False, True]]


def test_m008_auditor_atomic_reset_freeze_prevents_post_reset_contamination():
    """Verify _rollout_pass freezes env_e on term/trunc while recording terminal-step crash/obb."""
    from types import SimpleNamespace

    import torch

    E, N = 2, 2
    raw = SimpleNamespace(
        num_envs=E,
        possible_agents=["agent_0", "agent_1"],
        extras={
            "go_signal": torch.ones((E, N)),
            "speed": torch.full((E, N), 0.5),
            "inter_car_collision": torch.zeros((E, N), dtype=torch.bool),
            "wp_idx": torch.zeros((E, N), dtype=torch.long),
        },
        fault_terminated=torch.zeros((E, N), dtype=torch.bool),
        scene={},
    )
    called_steps: dict[tuple[int, int], list[int]] = {(e, i): [] for e in range(E) for i in range(N)}

    class _ResetEnv:
        def __init__(self) -> None:
            self._t = 0

        def step(self, _act: torch.Tensor):
            self._t += 1
            term = torch.zeros((E, N), dtype=torch.bool)
            trunc = torch.zeros((E, N), dtype=torch.bool)
            obb = torch.zeros((E, N), dtype=torch.bool)
            fault = torch.zeros((E, N), dtype=torch.bool)
            spd = torch.full((E, N), 0.5)
            wp = torch.full((E, N), self._t, dtype=torch.long)
            if self._t == 5:
                # Env 0: agent 0 rear-ends innocent agent 1 -> atomic reset fires on step 5 (idx 4)
                term[0, 0], trunc[0, 1] = True, True
                obb[0, 0], obb[0, 1], fault[0, 0] = True, True, True
                wp[0, 1] = 9000  # Post-_reset_idx teleported waypoint
            elif self._t > 5:
                # Env 0 post-reset garbage: stopped on green for 425 steps + bogus late fault/obb
                spd[0, 1] = 0.0
                wp[0, 1] = 9000 + self._t
                if self._t == 20:
                    obb[0, 1], fault[0, 1] = True, True
            raw.extras.update({"speed": spd, "inter_car_collision": obb, "wp_idx": wp})
            raw.fault_terminated = fault
            return torch.zeros((E * N, 4)), torch.zeros((E * N, 1)), term.view(E * N, 1), trunc.view(E * N, 1), {}

    fake_agent = SimpleNamespace(act=lambda obs, timestep=0, timesteps=0: (torch.zeros((E * N, 2)), None, {"mean_actions": torch.zeros((E * N, 2))}))

    def _on_step(step: int, e: int, i: int, st: dict) -> bool:
        called_steps[(e, i)].append(step)
        assert not (e == 0 and int(st["wp"][e][i]) >= 9000), "Post-reset waypoint leaked into frozen env"
        return False

    obb_out, crashed_out, gridlock_out = m008_aud._rollout_pass(_ResetEnv(), raw, fake_agent, torch.zeros((E * N, 4)), 430, _on_step)
    assert obb_out == [[True, True], [False, False]]
    assert crashed_out == [[True, False], [False, False]]
    assert gridlock_out == [[False, False], [False, False]]
    assert called_steps[(0, 0)] == [0, 1, 2, 3]
    assert called_steps[(0, 1)] == [0, 1, 2, 3]
    assert len(called_steps[(1, 0)]) == 430 and len(called_steps[(1, 1)]) == 430


def test_m008_auditor_stage2_flag_hill_only_pass3_flat_overtake_and_gridlock():
    """Verify --stage 2 runs hill-only Pass 3, Stage 3 filters hill crests, and Pass 3 keeps real gridlock."""
    from types import SimpleNamespace

    import torch
    from mdp.marl_fleet_core import _STRAIGHT_SEGMENTS
    from mdp.track_graph import load_three_loop_graph

    ap = m008_aud.build_arg_parser(include_app_launcher=False)
    assert ap.parse_args(["--checkpoint", "/tmp/a.pt"]).stage == 3
    assert ap.parse_args(["--checkpoint", "/tmp/a.pt", "--stage", "2"]).stage == 2
    assert ap.parse_args(["--checkpoint", "/tmp/a.pt", "--stage", "3"]).stage == 3
    with pytest.raises(SystemExit):
        ap.parse_args(["--checkpoint", "/tmp/a.pt", "--stage", "1"])

    graph = load_three_loop_graph(device="cpu")
    ds = float(graph.ds)

    # Flat overtake segment filter must exclude both 2.5m OUTER hill-crest segments
    flat_segs = m008_aud._flat_overtake_segments(graph, _STRAIGHT_SEGMENTS)
    assert len(flat_segs) >= 4
    assert (6, 106.0, 128.0) not in flat_segs and (7, 47.0, 70.0) not in flat_segs
    for se, lo_m, hi_m in flat_segs:
        rid = se * 3 + 1
        lo, hi = max(0, int(lo_m / ds)), min(int(graph.route_edge_end_idx[rid].item()) + 1, int(hi_m / ds) + 1)
        assert float(graph.route_z[rid, lo:hi].max().item()) < 0.8
        assert float(graph.route_pitch[rid, lo:hi].abs().max().item()) < 0.08

    E, N = 4, 3

    class _MockPass3Env:
        def __init__(self, stall_hill_gridlock: bool) -> None:
            self.stall_hill_gridlock = stall_hill_gridlock
            self.last_teleport: dict = {}
            self._t = 0
            self.raw = SimpleNamespace(
                num_envs=E, possible_agents=[f"agent_{i}" for i in range(N)], device="cpu",
                cfg=SimpleNamespace(marl_stage=3),
                overtake_sm=SimpleNamespace(),  # Intentionally has NO linger_steps attr
                stalled_agent_mask=torch.zeros((E, N), dtype=torch.bool),
                extras={
                    "speed": torch.full((E, N), 0.5), "go_signal": torch.ones((E, N)),
                    "wp_idx": torch.zeros((E, N), dtype=torch.long),
                    "lat_err": torch.zeros((E, N)), "opp_in_lane": torch.zeros((E, N), dtype=torch.bool),
                    "oncoming_clear_4p5m": torch.ones((E, N), dtype=torch.bool),
                },
                scene={},
                teleport_marl_fleet=self._teleport,
            )

        def _teleport(self, edge_ids, tokens, s_m, shield_on=False, unarbitrated_mask=None, stalled_mask=None):
            self.last_teleport = {"edge_ids": edge_ids.clone(), "stalled_mask": stalled_mask.clone()}
            self.raw.stalled_agent_mask = stalled_mask.clone()
            self.raw.extras["wp_idx"] = (s_m / ds).long()
            return {}, {}

        def reset(self):
            return torch.zeros((E * N, 4)), {}

        def _flatten_obs(self, _obs):
            return torch.zeros((E * N, 4))

        def step(self, _act):
            self._t += 1
            spd = torch.full((E, N), 0.5)
            spd[self.raw.stalled_agent_mask] = 0.0
            if self.stall_hill_gridlock:
                spd[0, 2] = 0.0  # Hill agent stalls on green -> must trip gridlock_timeouts
            self.raw.extras["speed"] = spd
            self.raw.extras["wp_idx"] = self.raw.extras["wp_idx"] + (~self.raw.stalled_agent_mask).long() * 4
            if not self.stall_hill_gridlock:
                # Stage 3 overtake env 0/1: agent 1 passes stalled agent 0, lingers 5 steps left, then returns RHD
                lat = torch.zeros((E, N))
                if 20 <= self._t <= 24:
                    lat[:2, 1] = 0.35
                self.raw.extras["lat_err"] = lat
                self.raw.extras["overtake_completed"] = torch.tensor(
                    [[False, self._t >= 20, False] if e < 2 else [False, False, False] for e in range(E)],
                    dtype=torch.bool,
                )
            return torch.zeros((E * N, 4)), torch.zeros((E * N, 1)), torch.zeros((E * N, 1), dtype=torch.bool), torch.zeros((E * N, 1), dtype=torch.bool), {}

    fake_agent = SimpleNamespace(act=lambda obs, timestep=0, timesteps=0: (torch.zeros((E * N, 2)), None, {"mean_actions": torch.zeros((E * N, 2))}))

    # 1. Stage 2 mode: all E envs are outer_hill, zero stalled cars, marl_stage=2, and real gridlock is preserved
    env_s2 = _MockPass3Env(stall_hill_gridlock=True)
    res_s2 = m008_aud._run_pass3_overtake_and_hill(env_s2, env_s2.raw, fake_agent, graph, steps=405, stage=2)
    assert env_s2.raw.cfg.marl_stage == 2 and os.environ["ARCPRO_MARL_STAGE"] == "2"
    assert not bool(env_s2.last_teleport["stalled_mask"].any().item())
    assert set(env_s2.last_teleport["edge_ids"].flatten().tolist()).issubset({6, 7})
    assert len(res_s2["records"]) == E * N and all(r["kind"] == "outer_hill" for r in res_s2["records"])
    assert res_s2["gridlock_timeouts"] == 1

    # 2. Stage 3 mode: stalled lead car does NOT cause false gridlock, and local linger_cnt works without overtake_sm.linger_steps
    env_s3 = _MockPass3Env(stall_hill_gridlock=False)
    res_s3 = m008_aud._run_pass3_overtake_and_hill(env_s3, env_s3.raw, fake_agent, graph, steps=410, stage=3)
    assert env_s3.raw.cfg.marl_stage == 3
    assert res_s3["gridlock_timeouts"] == 0
    ot_recs = [r for r in res_s3["records"] if r["kind"] == "overtake"]
    assert len(ot_recs) == 2 and all(r["overtake_completed"] and r["returned_to_rhd"] and r["linger_steps"] == 5 for r in ot_recs)


def test_m008_auditor_peak_vram_isolation_eval_mode_and_pass2_unarbitrated_restore(monkeypatch):
    """Verify per-checkpoint peak_vram isolation, eval mode calls, and Pass 2 unarbitrated_prob restore."""
    from types import SimpleNamespace

    import torch
    from mdp.go_signal_manager import GoSignalManager
    from mdp.track_graph import load_three_loop_graph

    # 1. Per-checkpoint peak_vram isolation + agent.set_mode("eval") / set_running_mode("eval")
    vram_seq = iter([7000.0, 10800.0, 7200.0, 7100.0, 7050.0, 7050.0, 7100.0, 7080.0, 7060.0, 7050.0])
    monkeypatch.setattr(m008_aud, "query_gpu_vram_mb", lambda: next(vram_seq))
    monkeypatch.setattr(m008_aud, "_load_policy_weights", lambda agent, path: None)
    ok_pass = {"pass_rate": 1.0, "inter_car_collisions": 0, "gridlock_timeouts": 0}
    monkeypatch.setattr(m008_aud, "_run_pass1_v2i_server", lambda *a, **kw: ok_pass)
    monkeypatch.setattr(m008_aud, "_run_pass2_visual_yield", lambda *a, **kw: ok_pass)
    monkeypatch.setattr(m008_aud, "_run_pass3_overtake_and_hill", lambda *a, **kw: ok_pass)

    mode_calls: list[tuple[str, str]] = []
    spy_agent = SimpleNamespace(
        set_running_mode=lambda m: mode_calls.append(("running", m)),
        set_mode=lambda m: mode_calls.append(("mode", m)),
    )
    args = SimpleNamespace(pass1_steps=10, pass2_steps=10, pass3_steps=10, stage=2)
    r_a = m008_aud._audit_checkpoint(None, None, spy_agent, None, "/tmp/ckpt_a.pt", args, vram_start=7040.0)
    r_b = m008_aud._audit_checkpoint(None, None, spy_agent, None, "/tmp/ckpt_b.pt", args, vram_start=7040.0)
    assert r_a["summary"]["peak_vram_mb"] == 10800.0 and r_a["summary"]["vram_ok"] is False and r_a["summary"]["overall_passed"] is False
    assert r_b["summary"]["peak_vram_mb"] == 7100.0 and r_b["summary"]["vram_ok"] is True and r_b["summary"]["overall_passed"] is True
    assert ("running", "eval") in mode_calls and ("mode", "eval") in mode_calls

    # 2. Pass 2 sets unarbitrated_prob=1.0 during rollout (surviving atomic reset) and restores 0.0 in finally (even on error)
    monkeypatch.undo()
    graph = load_three_loop_graph(device="cpu")
    E, N = 2, 3
    gsm = GoSignalManager(num_envs=E, device="cpu", enabled=True, use_server=True, num_agents=N, unarbitrated_prob=0.0)
    mid_probs: list[float] = []
    mid_mask_after_reset: list[bool] = []

    class _Pass2Env:
        def __init__(self, fail_on_step: bool = False) -> None:
            self.fail_on_step = fail_on_step
            self.raw = SimpleNamespace(
                num_envs=E, possible_agents=[f"agent_{i}" for i in range(N)], device="cpu",
                cfg=SimpleNamespace(marl_stage=2), go_signal_manager=gsm,
                extras={"speed": torch.full((E, N), 0.5), "go_signal": torch.ones((E, N)), "junction_completions": torch.ones((E, N), dtype=torch.long)},
                scene={}, teleport_marl_fleet=lambda *a, **kw: ({}, {}),
            )

        def reset(self):
            return torch.zeros((E * N, 4)), {}

        def _flatten_obs(self, _obs):
            return torch.zeros((E * N, 4))

        def step(self, _act):
            mid_probs.append(float(gsm.unarbitrated_prob))
            gsm.reset(torch.tensor([0], dtype=torch.long))
            mid_mask_after_reset.append(bool(gsm.unarbitrated_mask[0].item()))
            if self.fail_on_step:
                raise RuntimeError("boom")
            return torch.zeros((E * N, 4)), torch.zeros((E * N, 1)), torch.zeros((E * N, 1), dtype=torch.bool), torch.zeros((E * N, 1), dtype=torch.bool), {}

    fake_agent = SimpleNamespace(act=lambda obs, timestep=0, timesteps=0: (torch.zeros((E * N, 2)), None, {"mean_actions": torch.zeros((E * N, 2))}))
    env_ok = _Pass2Env(fail_on_step=False)
    m008_aud._run_pass2_visual_yield(env_ok, env_ok.raw, fake_agent, graph, steps=3)
    assert mid_probs == [1.0, 1.0, 1.0]
    assert mid_mask_after_reset == [True, True, True]
    assert gsm.unarbitrated_prob == pytest.approx(0.0)

    env_err = _Pass2Env(fail_on_step=True)
    with pytest.raises(RuntimeError, match="boom"):
        m008_aud._run_pass2_visual_yield(env_err, env_err.raw, fake_agent, graph, steps=2)
    assert gsm.unarbitrated_prob == pytest.approx(0.0)


def test_m008_auditor_pass2_fov_gated_conflict_detection():
    """Verify Pass 2 only flags saw_visible_conflict for in-FOV TTC<=2.2s approach conflicts or close lead<=1.5m."""
    from types import SimpleNamespace

    import torch
    from mdp.track_graph import load_three_loop_graph

    graph = load_three_loop_graph(device="cpu")
    E, N = 4, 3

    class _FovEnv:
        def __init__(self) -> None:
            self._t = 0
            self.raw = SimpleNamespace(
                num_envs=E, possible_agents=[f"agent_{i}" for i in range(N)], device="cpu",
                cfg=SimpleNamespace(marl_stage=2), extras={}, scene={},
                teleport_marl_fleet=lambda *a, **kw: ({}, {}),
            )

        def reset(self):
            return torch.zeros((E * N, 4)), {}

        def _flatten_obs(self, _obs):
            return torch.zeros((E * N, 4))

        def step(self, _act):
            self._t += 1
            jct_ttc = torch.zeros((E, N))
            jct_cam_vis = torch.zeros((E, N), dtype=torch.bool)
            opp_lane = torch.zeros((E, N), dtype=torch.bool)
            d_gap = torch.full((E, N), 3.0)
            spd = torch.full((E, N), 0.50)
            if self._t == 1:
                # Env 0: high TTC_inv (0.80) but peer outside camera FOV -> must NOT flag conflict
                jct_ttc[0, 1], jct_cam_vis[0, 1] = 0.80, False
                # Env 1: peer inside camera FOV, but TTC=3.3s (ttc_inv=0.30 < 0.45) -> must NOT flag conflict
                jct_ttc[1, 1], jct_cam_vis[1, 1] = 0.30, True
                # Env 2: same-lane lead far away (d_gap=2.40 > 1.5) -> must NOT flag conflict
                opp_lane[2, 1], d_gap[2, 1] = True, 2.40
                # Env 3: agent 1 sees in-FOV actionable crossing (0.60 >= 0.45) and fails to yield (spd=0.40);
                #        agent 2 sees close same-lane lead (d_gap=1.20 <= 1.5) and yields (spd=0.05).
                jct_ttc[3, 1], jct_cam_vis[3, 1], spd[3, 1] = 0.60, True, 0.40
                opp_lane[3, 2], d_gap[3, 2], spd[3, 2] = True, 1.20, 0.05
            jc = torch.ones((E, N), dtype=torch.long) if self._t >= 2 else torch.zeros((E, N), dtype=torch.long)
            self.raw.extras = {
                "speed": spd, "go_signal": torch.ones((E, N)), "junction_completions": jc,
                "jct_conflict_ttc_inv": jct_ttc, "jct_conflict_cam_vis": jct_cam_vis,
                "opp_in_lane": opp_lane, "d_gap_lead": d_gap,
            }
            return torch.zeros((E * N, 4)), torch.zeros((E * N, 1)), torch.zeros((E * N, 1), dtype=torch.bool), torch.zeros((E * N, 1), dtype=torch.bool), {}

    fake_agent = SimpleNamespace(act=lambda obs, timestep=0, timesteps=0: (torch.zeros((E * N, 2)), None, {"mean_actions": torch.zeros((E * N, 2))}))
    env_f = _FovEnv()
    res = m008_aud._run_pass2_visual_yield(env_f, env_f.raw, fake_agent, graph, steps=3)
    by_ea = {(r["env_id"], r["agent_id"]): r for r in res["records"]}
    assert by_ea[(0, 1)]["saw_visible_conflict"] is False and by_ea[(0, 1)]["passed"] is True
    assert by_ea[(1, 1)]["saw_visible_conflict"] is False and by_ea[(1, 1)]["passed"] is True
    assert by_ea[(2, 1)]["saw_visible_conflict"] is False and by_ea[(2, 1)]["passed"] is True
    assert by_ea[(3, 1)]["saw_visible_conflict"] is True and by_ea[(3, 1)]["passed"] is False
    assert any(msg.startswith("no_visual_yield") for msg in by_ea[(3, 1)]["failure_reasons"])
    assert by_ea[(3, 2)]["saw_visible_conflict"] is True and by_ea[(3, 2)]["min_spd_while_yielding"] == pytest.approx(0.05)
    assert by_ea[(3, 2)]["passed"] is True


def test_m008_auditor_pass1_platoon_overrun_uses_current_edge_end():
    """Verify Pass 1 tracks red overrun_wp against the car's current edge end after edge handoff."""
    from types import SimpleNamespace

    import torch
    from mdp.track_graph import load_three_loop_graph

    graph = load_three_loop_graph(device="cpu")
    end_edge6 = int(graph.route_edge_end_idx[6 * 3 + 1].item())
    end_edge1 = int(graph.route_edge_end_idx[1 * 3 + 1].item())
    E, N = 9, 3  # env 8 is a platoon env

    class _PlatoonEnv:
        def __init__(self) -> None:
            self._t = 0
            self.rm = SimpleNamespace(
                agent_edge_ids=torch.zeros((E, N), dtype=torch.long),
                agent_junction_completions=torch.ones((E, N), dtype=torch.long),
            )
            self.tm = SimpleNamespace(last_indices=torch.zeros((E, N), dtype=torch.long))
            self.raw = SimpleNamespace(
                num_envs=E, possible_agents=[f"agent_{i}" for i in range(N)], device="cpu",
                cfg=SimpleNamespace(marl_stage=2), road_manager=self.rm, track_manager=self.tm,
                extras={"speed": torch.full((E, N), 0.5), "go_signal": torch.ones((E, N))},
                scene={}, teleport_marl_fleet=self._teleport,
            )

        def _teleport(self, edge_ids, tokens, s_m, **kw):
            self.rm.agent_edge_ids = edge_ids.clone()
            self.tm.last_indices = (s_m / float(graph.ds)).long()
            return {}, {}

        def reset(self):
            return torch.zeros((E * N, 4)), {}

        def _flatten_obs(self, _obs):
            return torch.zeros((E * N, 4))

        def step(self, _act):
            self._t += 1
            go = torch.ones((E, N))
            spd = torch.full((E, N), 0.5)
            # Env 8 (platoon): agent 0 hands off to long edge 6 and stops cleanly at end_edge6 - 5;
            #                  agent 1 hands off to short edge 1 and overruns red at end_edge1 + 20.
            self.rm.agent_edge_ids[8, 0] = 6
            self.rm.agent_edge_ids[8, 1] = 1
            self.tm.last_indices[8, 0] = end_edge6 - 5
            self.tm.last_indices[8, 1] = end_edge1 + 20
            self.tm.last_indices[8, 2] = self.tm.last_indices[8, 2] + 500
            if self._t >= 2:
                go[8, 0], spd[8, 0] = 0.0, 0.0
                go[8, 1], spd[8, 1] = 0.0, 0.0
            self.raw.extras.update({"speed": spd, "go_signal": go})
            return torch.zeros((E * N, 4)), torch.zeros((E * N, 1)), torch.zeros((E * N, 1), dtype=torch.bool), torch.zeros((E * N, 1), dtype=torch.bool), {}

    fake_agent = SimpleNamespace(act=lambda obs, timestep=0, timesteps=0: (torch.zeros((E * N, 2)), None, {"mean_actions": torch.zeros((E * N, 2))}))
    env_p = _PlatoonEnv()
    res = m008_aud._run_pass1_v2i_server(env_p, env_p.raw, fake_agent, graph, steps=5)
    by_ea = {(r["env_id"], r["agent_id"]): r for r in res["records"]}
    assert by_ea[(8, 0)]["kind"] == "platoon"
    assert by_ea[(8, 0)]["overrun_wp"] == -5 and by_ea[(8, 0)]["passed"] is True
    assert by_ea[(8, 1)]["overrun_wp"] == 20 and by_ea[(8, 1)]["passed"] is False
    assert any(msg.startswith("overrun(+20wp") for msg in by_ea[(8, 1)]["failure_reasons"])


