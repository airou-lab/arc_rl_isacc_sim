#!/usr/bin/env python3
"""Interactive / Headless MARL Playback Script for ARCPro M008 (`ARCProDirectMARLEnv`)."""

from __future__ import annotations

import argparse
import os
import sys
import traceback
from typing import Any, Sequence

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ARCPRO_LAB_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
ROOT_DIR = os.path.abspath(os.path.join(ARCPRO_LAB_DIR, ".."))


def _ensure_paths() -> None:
    for path in (ROOT_DIR, ARCPRO_LAB_DIR):
        if path not in sys.path:
            sys.path.insert(0, path)


def _import_nurec() -> tuple[Any, Any, Any]:
    _ensure_paths()
    try:
        from mdp.nurec_utils import add_nurec_cli_args, apply_nurec_cli_env, configure_rtx_nurec_settings
    except ImportError:
        from arcproLab.mdp.nurec_utils import add_nurec_cli_args, apply_nurec_cli_env, configure_rtx_nurec_settings
    return add_nurec_cli_args, apply_nurec_cli_env, configure_rtx_nurec_settings


def build_arg_parser(include_app_launcher: bool = True) -> argparse.ArgumentParser:
    """Build pure-CPU CLI parser for M008 MARL playback (no Isaac Sim required)."""
    parser = argparse.ArgumentParser(description="Play shared-policy M008 MARL checkpoint.")
    parser.add_argument("--checkpoint", type=str, default=None, help="Path to checkpoint .pt (auto-detects latest if omitted).")
    parser.add_argument("--num_envs", "--num-envs", dest="num_envs", type=int, default=1, help="Parallel environments (default: 1).")
    parser.add_argument("--num_agents", "--num-agents", dest="num_agents", type=int, default=3, choices=[2, 3], help="Agents per env.")
    parser.add_argument("--marl_stage", "--marl-stage", dest="marl_stage", type=int, default=2, choices=[1, 2, 3], help="M008 stage (1..3).")
    parser.add_argument("--unarbitrated", action="store_true", default=False, help="Enable Pure-Camera unarbitrated mode (go_signal=1.0).")
    parser.add_argument("--camera_mode", "--camera-mode", dest="camera_mode", type=str, choices=["chase", "top_down", "overview", "static"], default="chase")
    parser.add_argument("--spawn_mode", "--spawn-mode", dest="spawn_mode", type=str, choices=["default", "spread"], default="default", help="MARL spawn layout.")
    parser.add_argument("--follow_agent", "--follow-agent", dest="follow_agent", type=int, default=0, help="Agent slot index to follow.")
    parser.add_argument("--max_steps", "--max-steps", dest="max_steps", type=int, default=None, help="Optional step limit.")
    parser.add_argument("--vision_mode", "--vision-mode", dest="vision_mode", type=str, default="rgb", choices=["rgb", "yuv"])
    parser.add_argument("--enable_depth", "--enable-depth", dest="enable_depth", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--indoor_mimic_env", "--indoor-mimic-env", dest="indoor_mimic_env", action="store_true", default=False, help="Enable 3D indoor mimic hall.")
    add_nurec_cli_args = _import_nurec()[0]
    add_nurec_cli_args(parser)
    if include_app_launcher:
        try:
            from isaaclab.app import AppLauncher
            AppLauncher.add_app_launcher_args(parser)
        except ImportError:
            parser.add_argument("--headless", action="store_true", default=False)
            parser.add_argument("--enable_cameras", action="store_true", default=False)
            parser.add_argument("--device", type=str, default="cuda:0")
    return parser


def _resolve_checkpoint(checkpoint_arg: str | None) -> str | None:
    search_dirs = [os.path.join(ROOT_DIR, "logs"), os.path.join(ROOT_DIR, "archive", "landmark_checkpoints")]
    if checkpoint_arg is None or checkpoint_arg.strip().lower() in ("latest", "default"):
        cands = [os.path.join(r, f) for sd in search_dirs if os.path.isdir(sd) for r, _, fs in os.walk(sd) if "corrupted" not in r for f in fs if f.endswith(".pt")]
        pool = [p for p in cands if "m008_marl" in p] or cands
        return max(pool, key=os.path.getmtime) if pool else None
    if os.path.exists(checkpoint_arg):
        return checkpoint_arg
    q, tgt = checkpoint_arg.strip(), os.path.basename(checkpoint_arg.strip())
    cq = q.replace(".pt", "")
    matches = [os.path.join(r, f) for sd in search_dirs if os.path.isdir(sd) for r, _, fs in os.walk(sd) for f in fs if f.endswith(".pt") and (f == tgt or cq in f or tgt in f)]
    return max(matches, key=os.path.getmtime) if matches else checkpoint_arg


def _update_tracking_camera(raw_env: Any, mode: str, follow_agent: int, *, init: bool = False) -> None:
    if mode == "static" or (mode == "overview" and not init):
        return
    try:
        if mode == "overview":
            raw_env.sim.set_camera_view(eye=[-8.125, 2.34, 76.0], target=[-8.125, 2.44, 0.5])
            return
        robot = raw_env.scene[f"robot_{follow_agent}"]
        pos, quat = robot.data.root_pos_w[0].cpu().numpy(), robot.data.root_quat_w[0].cpu().numpy()
        if mode == "top_down":
            eye = [float(pos[0]), float(pos[1]) + 0.05, float(pos[2]) + 4.5]
            target = [float(pos[0]), float(pos[1]), float(pos[2])]
        else:
            w, x, y, z = float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
            fx, fy = 1.0 - 2.0 * (y**2 + z**2), 2.0 * (x * y + w * z)
            norm = (fx**2 + fy**2) ** 0.5
            fx, fy = (fx / norm, fy / norm) if norm > 1e-3 else (1.0, 0.0)
            eye = [float(pos[0]) - 2.0 * fx, float(pos[1]) - 2.0 * fy, float(pos[2]) + 1.0]
            target = [float(pos[0]) + 1.2 * fx, float(pos[1]) + 1.2 * fy, float(pos[2]) + 0.3]
        raw_env.sim.set_camera_view(eye=eye, target=target)
    except Exception:
        pass


def _apply_spread_spawns(raw_env: Any, env: Any, num_envs: int, num_agents: int) -> Any:
    import random
    from mdp.track_graph import EDGE_NAMES

    graph, ds = raw_env.graph, float(raw_env.graph.ds)
    corridors = ((0, 1), (2, 3), (4, 5), (6, 7))
    edges, toks, s_vals = [], [], []
    for _ in range(num_envs):
        e_row, t_row, s_row = [], [], []
        for pair in random.sample(corridors, num_agents):
            ed = random.choice(pair)
            rid = ed * 3 + 1
            end_i = int(graph.route_edge_end_idx[rid].item())
            lo_i, hi_i = int(2.0 / ds), max(int(2.0 / ds) + 1, end_i - int(2.5 / ds))
            valid = (graph.route_curvatures[rid, lo_i:hi_i].abs() < 0.35).nonzero(as_tuple=False).view(-1)
            idx = lo_i + int(valid[random.randrange(len(valid))].item()) if valid.numel() > 0 else max(lo_i, end_i - int(3.0 / ds))
            e_row.append(ed)
            t_row.append(random.choice((-1.0, 0.0, 1.0)))
            s_row.append(float(idx) * ds)
        edges.append(e_row)
        toks.append(t_row)
        s_vals.append(s_row)
    summary = ", ".join(f"agent_{i}={EDGE_NAMES[edges[0][i]]}@{s_vals[0][i]:.1f}m" for i in range(num_agents))
    print(f"[MARLPlay] Spread spawn: {summary}", flush=True)
    raw_obs, _ = raw_env.teleport_marl_fleet(edges, toks, s_vals)
    return env._flatten_obs(raw_obs)


def _extract_env0_agent_list(val: Any, num_agents: int, default: Any) -> list[Any]:
    import torch

    if isinstance(val, torch.Tensor):
        t = val.detach().cpu()
        if t.ndim >= 2:
            return t[0, :num_agents].tolist()
        if t.ndim == 1 and t.numel() >= num_agents:
            return t[:num_agents].tolist()
    return [default] * num_agents


def _format_marl_telemetry(raw_env: Any, num_agents: int) -> tuple[str, list[bool], list[bool], list[int]]:
    extras = getattr(raw_env, "extras", {}) or {}
    if "speed" in extras:
        speeds = [round(float(v), 2) for v in _extract_env0_agent_list(extras["speed"], num_agents, 0.0)]
    else:
        speeds = []
        for i in range(num_agents):
            try:
                speeds.append(round(float(raw_env.scene[f"robot_{i}"].data.root_lin_vel_b[0, 0].abs().item()), 2))
            except Exception:
                speeds.append(0.0)
    obb = [bool(v) for v in _extract_env0_agent_list(extras.get("inter_car_collision"), num_agents, False)]
    fault = [bool(v) for v in _extract_env0_agent_list(getattr(raw_env, "fault_terminated", extras.get("fault_terminated")), num_agents, False)]
    pass_phase = [int(v) for v in _extract_env0_agent_list(getattr(getattr(raw_env, "overtake_sm", None), "phase", extras.get("pass_phase")), num_agents, 0)]
    return str(speeds), obb, fault, pass_phase


def _load_ckpt(agent: Any, ckpt_path: str | None, device: str) -> None:
    import torch

    if ckpt_path and os.path.isfile(ckpt_path):
        print(f"[MARLPlay] Loading checkpoint: {ckpt_path}")
        ckpt_data = torch.load(ckpt_path, map_location=device, weights_only=False)
        if isinstance(ckpt_data, dict):
            sub = ckpt_data.get("models") if isinstance(ckpt_data.get("models"), dict) else {}
            agent.policy.load_state_dict(ckpt_data.get("policy", sub.get("policy", ckpt_data)), strict=False)
            val_sd = ckpt_data.get("value", sub.get("value"))
            if val_sd is not None:
                agent.value.load_state_dict(val_sd, strict=False)
        else:
            agent.policy.load_state_dict(ckpt_data, strict=False)
    else:
        print("[MARLPlay] No checkpoint found; running random policy weights.")
    agent.set_mode("eval")


def main(argv: Sequence[str] | None = None) -> int:
    _ensure_paths()
    args_cli = build_arg_parser().parse_args(argv)
    for k, v in (
        ("ARCPRO_THREE_LOOP_GRAPH", "1"), ("ARCPRO_RANDOMIZE_TURN_TOKENS", "1"),
        ("ARCPRO_ENABLE_GO_SIGNAL", "1"), ("ARCPRO_INTERSECTION_SERVER", "0" if args_cli.unarbitrated else "1"),
        ("ARCPRO_ENABLE_DEPTH", "1" if args_cli.enable_depth else "0"), ("ARCPRO_MARL_NUM_AGENTS", str(args_cli.num_agents)),
        ("ARCPRO_MARL_STAGE", str(args_cli.marl_stage)), ("ARCPRO_UNARBITRATED_PROB", "1.0" if args_cli.unarbitrated else "0.0"),
    ):
        os.environ[k] = v
    if args_cli.indoor_mimic_env:
        os.environ["ARCPRO_INDOOR_MIMIC_ENV"] = "1"
    _, apply_nurec_cli_env, configure_rtx_nurec_settings = _import_nurec()
    nurec_active = apply_nurec_cli_env(args_cli, ROOT_DIR)
    from isaaclab.app import AppLauncher
    args_cli.enable_cameras = True
    simulation_app, env = AppLauncher(args_cli).app, None
    try:
        if nurec_active:
            configure_rtx_nurec_settings()
        import torch
        from agents.skrl_marl_wrapper import SKRLMARLFlattenWrapper
        from agents.skrl_models import ARCProActor, ARCProCritic
        from arcproLab.arcpro_marl_env import ARCProDirectMARLEnv
        from arcproLab.arcpro_marl_env_cfg import ARCProMARLEnvCfg
        from skrl.agents.torch.ppo import PPO, PPO_DEFAULT_CONFIG
        device = getattr(args_cli, "device", None) or "cuda:0"
        follow_idx = max(0, min(int(args_cli.follow_agent), int(args_cli.num_agents) - 1))
        env_cfg = ARCProMARLEnvCfg()
        env_cfg.scene.num_envs, env_cfg.num_agents, env_cfg.marl_stage = int(args_cli.num_envs), int(args_cli.num_agents), int(args_cli.marl_stage)
        env_cfg.enable_cameras, env_cfg.enable_depth = True, bool(args_cli.enable_depth)
        env_cfg.use_server, env_cfg.enable_go_signal_gate = not bool(args_cli.unarbitrated), not bool(args_cli.unarbitrated)
        env_cfg.unarbitrated_prob = 1.0 if args_cli.unarbitrated else 0.0
        env_cfg.__post_init__()
        raw_env = ARCProDirectMARLEnv(cfg=env_cfg, render_mode=None if getattr(args_cli, "headless", False) else "human")
        env = SKRLMARLFlattenWrapper(raw_env, vision_mode=args_cli.vision_mode, training=False, augment=False, equivariant=True, enable_depth=bool(args_cli.enable_depth))
        models = {
            "policy": ARCProActor(env.observation_space, env.action_space, device, equivariant=True, vision_mode=args_cli.vision_mode),
            "value": ARCProCritic(env.state_space, env.action_space, device),
        }
        agent_cfg = PPO_DEFAULT_CONFIG.copy()
        agent_cfg["experiment"] = dict(agent_cfg.get("experiment", {}), write_interval=0, checkpoint_interval=0)
        agent = PPO(models=models, memory=None, cfg=agent_cfg, observation_space=env.observation_space, action_space=env.action_space, device=device)
        _load_ckpt(agent, _resolve_checkpoint(args_cli.checkpoint), device)
        obs, _ = env.reset()
        if args_cli.spawn_mode == "spread":
            obs = _apply_spread_spawns(raw_env, env, int(args_cli.num_envs), int(args_cli.num_agents))
        _update_tracking_camera(raw_env, args_cli.camera_mode, follow_idx, init=True)
        step_count, total_steps = 0, 0
        while simulation_app.is_running():
            with torch.no_grad():
                res = agent.act(obs, timestep=total_steps, timesteps=args_cli.max_steps or 0)
                outputs = res[2] if isinstance(res, (tuple, list)) and len(res) >= 3 else {}
                action = outputs.get("mean_actions") if isinstance(outputs, dict) else None
                action = (action if action is not None else agent.policy.compute({"states": obs})[0]).clone()
            obs, rewards, terminated, truncated, _ = env.step(action)
            step_count, total_steps = step_count + 1, total_steps + 1
            _update_tracking_camera(raw_env, args_cli.camera_mode, follow_idx)
            done_env0 = bool((terminated[: args_cli.num_agents] | truncated[: args_cli.num_agents]).any().item())
            if step_count % 10 == 0 or done_env0:
                spds, obb, fault, pass_phase = _format_marl_telemetry(raw_env, args_cli.num_agents)
                print(
                    f"Step {step_count:>5} | Spds: {spds} | inter_car_collision={obb} | "
                    f"fault_terminated={fault} | pass_phase={pass_phase} | Rew={float(rewards[: args_cli.num_agents].mean().item()):>6.2f}"
                )
            if done_env0:
                step_count = 0
                if args_cli.spawn_mode == "spread":
                    obs = _apply_spread_spawns(raw_env, env, int(args_cli.num_envs), int(args_cli.num_agents))
                _update_tracking_camera(raw_env, args_cli.camera_mode, follow_idx)
            if args_cli.max_steps is not None and total_steps >= int(args_cli.max_steps):
                break
        return 0
    except Exception:
        traceback.print_exc()
        return 1
    finally:
        if env is not None:
            env.close()
        simulation_app.close()


if __name__ == "__main__":
    sys.exit(main())
