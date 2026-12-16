#!/usr/bin/env python3
"""Train shared-policy equivariant CTDE MAPPO (`TelemetryPPO`) for ARCPro M008 MARL."""

from __future__ import annotations

import argparse
import copy
import os
import re
import subprocess
import sys
import warnings
from datetime import datetime
from typing import Any, Sequence

os.environ.setdefault("PYTORCH_CUDA_ALLOC_CONF", "expandable_segments:True")

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ARCPRO_LAB_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
ROOT_DIR = os.path.abspath(os.path.join(ARCPRO_LAB_DIR, ".."))


def _ensure_paths() -> None:
    for path in (ROOT_DIR, ARCPRO_LAB_DIR):
        if path not in sys.path:
            sys.path.insert(0, path)


def _load_nurec_utils() -> Any:
    _ensure_paths()
    try:
        from mdp import nurec_utils
    except ImportError:
        from arcproLab.mdp import nurec_utils
    return nurec_utils


def _load_training_presets() -> Any:
    _ensure_paths()
    try:
        from mdp import training_presets
    except ImportError:
        from arcproLab.mdp import training_presets
    return training_presets


def resolve_marl_cli_args(args: argparse.Namespace) -> argparse.Namespace:
    """Resolve stage-aware defaults for `num_envs` (`48 // N`) and `unarbitrated_prob`."""
    num_agents = int(getattr(args, "num_agents", 2))
    marl_stage = int(getattr(args, "marl_stage", 1))
    if getattr(args, "num_envs", None) is None:
        args.num_envs = max(1, 48 // num_agents)
    if getattr(args, "unarbitrated_prob", None) is None:
        args.unarbitrated_prob = 0.0 if marl_stage == 1 else 0.5
    args.unarbitrated_prob = max(0.0, min(1.0, float(args.unarbitrated_prob)))
    return args


class _MARLArgumentParser(argparse.ArgumentParser):
    """ArgumentParser subclass resolving stage-dependent MARL defaults cleanly on CPU."""

    def parse_known_args(
        self, args: Sequence[str] | None = None, namespace: argparse.Namespace | None = None
    ) -> tuple[argparse.Namespace, list[str]]:
        parsed, remainder = super().parse_known_args(args=args, namespace=namespace)
        return resolve_marl_cli_args(parsed), remainder


def build_arg_parser(include_app_launcher: bool = True) -> argparse.ArgumentParser:
    """Build pure-CPU CLI parser for M008 MARL training (no Isaac Sim required)."""
    parser = _MARLArgumentParser(description="Train CTDE TelemetryPPO on ARCProDirectMARLEnv (M008).")
    parser.add_argument("--num_envs", "--num-envs", dest="num_envs", type=int, default=None, help="Envs (default 48 // N).")
    parser.add_argument("--num_agents", "--num-agents", dest="num_agents", type=int, default=2, choices=[2, 3], help="Ego agents per env.")
    parser.add_argument("--marl_stage", "--marl-stage", dest="marl_stage", type=int, default=1, choices=[1, 2, 3], help="MARL stage (1..3).")
    parser.add_argument("--unarbitrated_prob", "--unarbitrated-prob", dest="unarbitrated_prob", type=float, default=None, help="Pure-Camera prob.")
    parser.add_argument("--enable_depth", "--enable-depth", dest="enable_depth", action=argparse.BooleanOptionalAction, default=True, help="32-bin depth.")
    parser.add_argument("--disable_depth", dest="enable_depth", action="store_false", help=argparse.SUPPRESS)
    parser.add_argument("--seed", type=int, default=42, help="Environment RNG seed.")
    parser.add_argument("--total_timesteps", type=int, default=5000000, help="Total training timesteps.")
    parser.add_argument("--warm_start_policy", "--warm_start", "--warm-start", dest="warm_start_policy", type=str, default="", help="Warm-start ckpt.")
    parser.add_argument("--warm_start_critic", "--warm-start-critic", dest="warm_start_critic", action=argparse.BooleanOptionalAction, default=True, help="Zero-pad Critic.")
    parser.add_argument("--resume", type=str, default="", help="Full checkpoint resume path.")
    parser.add_argument("--fresh", action="store_true", default=False, help="Start fresh (ignore --resume).")
    parser.add_argument("--initial_step", type=int, default=None, help="Initial step offset.")
    parser.add_argument("--reset_log_std", "--reset-log-std", dest="reset_log_std", type=float, default=None, help="Reset log_std_parameter.")
    parser.add_argument("--reset_depth_weights", "--reset-depth-weights", dest="reset_depth_weights", action="store_true", default=False)
    parser.add_argument("--reset_pass_weights", "--reset-pass-weights", dest="reset_pass_weights", action="store_true", default=False)
    parser.add_argument("--vision_mode", "--vision-mode", dest="vision_mode", type=str, default="rgb", choices=["rgb", "yuv"])
    parser.add_argument("--log_suffix", "--log-suffix", dest="log_suffix", type=str, default="m008_marl", help="Branch log folder suffix.")
    parser.add_argument("--kl_anchor_ckpt", "--kl-anchor-ckpt", dest="kl_anchor_ckpt", type=str, default="", help="Frozen KL anchor policy ckpt for 3DGS fine-tuning.")
    parser.add_argument("--kl_coef", "--kl-coef", dest="kl_coef", type=float, default=0.0, help="KL anchor regularization coefficient (0.0 disables).")
    parser.add_argument("--learning_rate", "--lr", dest="learning_rate", type=float, default=3e-4, help="Actor/Critic Adam learning rate.")
    parser.add_argument("--checkpoint_interval", "--ckpt-interval", dest="checkpoint_interval", type=int, default=25000, help="Checkpoint save interval in env steps.")
    _load_nurec_utils().add_nurec_cli_args(parser)
    _load_training_presets().add_high_fidelity_cli_arg(parser)
    try:
        from mdp.indoor_sim2real_dr import add_indoor_sim2real_cli_args
    except ImportError:
        from arcproLab.mdp.indoor_sim2real_dr import add_indoor_sim2real_cli_args
    add_indoor_sim2real_cli_args(parser)
    if include_app_launcher:
        try:
            from isaaclab.app import AppLauncher

            AppLauncher.add_app_launcher_args(parser)
        except ImportError:
            parser.add_argument("--headless", action="store_true", default=False)
            parser.add_argument("--enable_cameras", action="store_true", default=False)
            parser.add_argument("--device", type=str, default="cuda:0")
    return parser


def build_marl_log_dir(log_suffix: str = "m008_marl", base_dir: str = "logs") -> str:
    """Resolve isolated `logs/ppo_skrl_<branch>_<log_suffix>/<timestamp>/` directory."""
    try:
        branch_name = subprocess.check_output(["git", "rev-parse", "--abbrev-ref", "HEAD"], cwd=ROOT_DIR, stderr=subprocess.DEVNULL).decode().strip()
        branch_slug = re.sub(r"[^a-zA-Z0-9_\-]", "_", branch_name) or "main"
    except Exception:
        branch_slug = "main"
    suffix = re.sub(r"[^a-zA-Z0-9_\-]", "_", (log_suffix or "").strip())
    folder = f"ppo_skrl_{branch_slug}_{suffix}" if suffix else f"ppo_skrl_{branch_slug}"
    return os.path.join(base_dir, folder, datetime.now().strftime("%Y%m%d-%H%M%S"))


def _zero_optimizer_param_moments(agent: Any, param: Any, col_slice: slice | None = None) -> None:
    import torch

    for opt_name in ("policy_optimizer", "value_optimizer", "optimizer"):
        opt = getattr(agent, opt_name, None)
        if opt is not None and hasattr(opt, "state") and param in opt.state:
            for key in ("exp_avg", "exp_avg_sq", "max_exp_avg_sq"):
                tensor = opt.state[param].get(key)
                if isinstance(tensor, torch.Tensor):
                    if col_slice is None:
                        tensor.zero_()
                    elif tensor.ndim == 2 and tensor.shape[1] >= col_slice.stop:
                        tensor[:, col_slice].zero_()


def _apply_checkpoint_and_resets(agent: Any, args_cli: argparse.Namespace, lr: float, device: str) -> None:
    import torch

    is_fresh = bool(args_cli.fresh) or not bool(args_cli.resume)
    if args_cli.warm_start_policy:
        print(f"[MARLTrain] Warm-starting from: {args_cli.warm_start_policy}", flush=True)
        ckpt = torch.load(args_cli.warm_start_policy, map_location=device, weights_only=False)
        models_sub = ckpt.get("models") if isinstance(ckpt, dict) and isinstance(ckpt.get("models"), dict) else {}
        policy_sd = ckpt.get("policy", models_sub.get("policy", ckpt)) if isinstance(ckpt, dict) else ckpt
        value_sd = ckpt.get("value", models_sub.get("value")) if isinstance(ckpt, dict) else None
        missing, unexpected = agent.policy.load_state_dict(policy_sd, strict=False)
        if args_cli.warm_start_critic and value_sd is not None:
            v_miss, v_unexp = agent.value.load_state_dict(value_sd, strict=False)
            print(f"[MARLTrain] Critic warm-start loaded (dim={agent.value.telemetry_dim}, missing={len(v_miss)}, unexpected={len(v_unexp)}).", flush=True)
        reset_val = float(args_cli.reset_log_std) if args_cli.reset_log_std is not None else -0.5
        if hasattr(agent.policy, "log_std_parameter"):
            with torch.no_grad():
                agent.policy.log_std_parameter.data.fill_(reset_val)
        print(f"[MARLTrain] Policy warm-start loaded (missing={len(missing)}, unexpected={len(unexpected)}, log_std={reset_val:.2f}).", flush=True)
    elif not is_fresh and args_cli.resume:
        print(f"[MARLTrain] Resuming checkpoint: {args_cli.resume}", flush=True)
        agent.load(args_cli.resume)
        if args_cli.reset_log_std is not None and hasattr(agent.policy, "log_std_parameter"):
            with torch.no_grad():
                agent.policy.log_std_parameter.data.fill_(float(args_cli.reset_log_std))
                _zero_optimizer_param_moments(agent, agent.policy.log_std_parameter)
        for opt_name in ("policy_optimizer", "value_optimizer", "optimizer"):
            opt = getattr(agent, opt_name, None)
            if opt is not None:
                for pg in opt.param_groups:
                    pg["lr"] = lr
    else:
        print("[MARLTrain] Starting fresh MARL CTDE training.", flush=True)

    if args_cli.reset_depth_weights and getattr(agent.policy, "depth_bins", 0) > 0:
        base_in = int(agent.policy.num_keypoints) * 2 + int(agent.policy.num_telemetry)
        d_bins = int(agent.policy.depth_bins)
        first_linear = agent.policy.policy_head[0]
        if hasattr(first_linear, "weight") and first_linear.weight.ndim == 2 and first_linear.weight.shape[1] >= base_in + d_bins:
            with torch.no_grad():
                first_linear.weight.data[:, base_in : base_in + d_bins].zero_()
                _zero_optimizer_param_moments(agent, first_linear.weight, slice(base_in, base_in + d_bins))

    if getattr(args_cli, "reset_pass_weights", False):
        pass_col = int(agent.policy.num_keypoints) * 2 + 2
        p_lin = agent.policy.policy_head[0]
        if hasattr(p_lin, "weight") and p_lin.weight.ndim == 2 and p_lin.weight.shape[1] > pass_col:
            with torch.no_grad():
                p_lin.weight.data[:, pass_col : pass_col + 1].zero_()
                _zero_optimizer_param_moments(agent, p_lin.weight, slice(pass_col, pass_col + 1))
        v_lin = getattr(agent.value, "critic_head", [None])[0]
        if hasattr(v_lin, "weight") and v_lin.weight.ndim == 2 and v_lin.weight.shape[1] > 2:
            with torch.no_grad():
                v_lin.weight.data[:, 2:3].zero_()
                _zero_optimizer_param_moments(agent, v_lin.weight, slice(2, 3))

    if os.environ.get("ARCPRO_MASK_MAP_TELEMETRY", "").strip().lower() in ("1", "true", "yes", "on"):
        kp_dim = int(agent.policy.num_keypoints) * 2
        p_lin = agent.policy.policy_head[0]
        if hasattr(p_lin, "weight") and p_lin.weight.ndim == 2:
            with torch.no_grad():
                for slot in (7, 10):
                    col = kp_dim + slot
                    if p_lin.weight.shape[1] > col:
                        p_lin.weight.data[:, col : col + 1].zero_()
                        _zero_optimizer_param_moments(agent, p_lin.weight, slice(col, col + 1))


def _setup_kl_anchor_policy(agent: Any, args_cli: argparse.Namespace, device: str) -> str | None:
    coef = float(getattr(args_cli, "kl_coef", 0.0))
    if coef <= 0.0:
        return None
    import torch

    anchor_path = str(
        getattr(args_cli, "kl_anchor_ckpt", "")
        or getattr(args_cli, "warm_start_policy", "")
        or getattr(args_cli, "resume", "")
        or ""
    ).strip()
    anchor_policy = copy.deepcopy(agent.policy).to(device)
    loaded_file = bool(anchor_path and os.path.isfile(anchor_path))
    if loaded_file:
        ckpt = torch.load(anchor_path, map_location=device, weights_only=False)
        models_sub = ckpt.get("models") if isinstance(ckpt, dict) and isinstance(ckpt.get("models"), dict) else {}
        policy_sd = ckpt.get("policy", models_sub.get("policy", ckpt)) if isinstance(ckpt, dict) else ckpt
        anchor_policy.load_state_dict(policy_sd, strict=False)
    agent.set_kl_anchor_policy(anchor_policy, coef=coef)
    print(f"[MARLTrain] KL anchor enabled (coef={coef:.4g}, source={anchor_path if loaded_file else 'policy_copy'}).", flush=True)
    return anchor_path or "policy_copy"


def _export_marl_env_vars(args_cli: argparse.Namespace) -> None:
    os.environ["ARCPRO_THREE_LOOP_GRAPH"] = "1"
    os.environ["ARCPRO_RANDOMIZE_TURN_TOKENS"] = "1"
    os.environ.setdefault("ARCPRO_ALLOWED_TOKENS", "-1.0,0.0,1.0")
    os.environ["ARCPRO_ENABLE_GO_SIGNAL"] = "1"
    os.environ["ARCPRO_INTERSECTION_SERVER"] = "1"
    os.environ["ARCPRO_ENABLE_DEPTH"] = "1" if args_cli.enable_depth else "0"
    os.environ["ARCPRO_MARL_NUM_AGENTS"] = str(args_cli.num_agents)
    os.environ["ARCPRO_MARL_STAGE"] = str(args_cli.marl_stage)
    os.environ["ARCPRO_UNARBITRATED_PROB"] = str(args_cli.unarbitrated_prob)
    _load_training_presets().apply_high_fidelity_env(args_cli)
    try:
        from mdp.indoor_sim2real_dr import apply_indoor_sim2real_cli_env
    except ImportError:
        from arcproLab.mdp.indoor_sim2real_dr import apply_indoor_sim2real_cli_env
    apply_indoor_sim2real_cli_env(args_cli)


def main(argv: Sequence[str] | None = None) -> int:
    _ensure_paths()
    args_cli = build_arg_parser().parse_args(argv)
    _export_marl_env_vars(args_cli)
    nurec_utils, presets = _load_nurec_utils(), _load_training_presets()
    nurec_active = nurec_utils.apply_nurec_cli_env(args_cli, ROOT_DIR)

    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(args_cli)
    simulation_app = app_launcher.app
    if nurec_active:
        nurec_utils.configure_rtx_nurec_settings()
    if getattr(args_cli, "high_fidelity", False):
        presets.configure_rtx_high_fidelity_settings()
    warnings.filterwarnings("ignore", category=DeprecationWarning)

    try:
        from agents.skrl_marl_wrapper import SKRLMARLFlattenWrapper
        from agents.skrl_models import ARCProActor, ARCProCritic
        from agents.telemetry_ppo import PPO_DEFAULT_CONFIG, TelemetryPPO
        from arcproLab.arcpro_marl_env import ARCProDirectMARLEnv
        from arcproLab.arcpro_marl_env_cfg import ARCProMARLEnvCfg
        from skrl.memories.torch import RandomMemory
        from skrl.resources.preprocessors.torch import RunningStandardScaler
        from skrl.trainers.torch import SequentialTrainer

        device = getattr(args_cli, "device", None) or "cuda:0"
        env_cfg = ARCProMARLEnvCfg()
        env_cfg.scene.num_envs = int(args_cli.num_envs)
        env_cfg.num_agents = int(args_cli.num_agents)
        env_cfg.marl_stage = int(args_cli.marl_stage)
        env_cfg.enable_depth = bool(args_cli.enable_depth)
        env_cfg.use_server = True
        env_cfg.unarbitrated_prob = float(args_cli.unarbitrated_prob)
        env_cfg.enable_go_signal_gate = True
        if getattr(args_cli, "enable_cameras", False):
            env_cfg.enable_cameras = True
        if hasattr(env_cfg, "seed"):
            env_cfg.seed = int(args_cli.seed)
        env_cfg.__post_init__()

        raw_env = ARCProDirectMARLEnv(cfg=env_cfg)
        env = SKRLMARLFlattenWrapper(
            raw_env, vision_mode=args_cli.vision_mode, training=True, equivariant=True, enable_depth=bool(args_cli.enable_depth)
        )
        cfg_ppo = PPO_DEFAULT_CONFIG.copy()
        cfg_ppo["experiment"] = dict(PPO_DEFAULT_CONFIG["experiment"])
        cfg_ppo.update({
            "rollouts": 64, "mini_batches": 16, "learning_rate": float(args_cli.learning_rate), "random_timesteps": 0, "learning_starts": 0,
            "state_preprocessor": None, "value_preprocessor": RunningStandardScaler,
            "value_preprocessor_kwargs": {"size": 1, "device": device}, "clip_predicted_values": True,
            "value_clip": 0.2, "value_loss_scale": 0.5, "mirror_symmetry_weight": 0.5,
            "kl_anchor_coef": float(args_cli.kl_coef), "kl_threshold": 0.016,
            "entropy_loss_scale": 0.005, "time_limit_bootstrap": True, "learning_rate_scheduler": None,
        })
        rollout_sz = presets.apply_high_fidelity_ppo_cfg(cfg_ppo, args_cli)
        cfg_ppo["experiment"]["directory"] = build_marl_log_dir(args_cli.log_suffix)
        cfg_ppo["experiment"]["write_interval"] = 100
        cfg_ppo["experiment"]["checkpoint_interval"] = max(1, int(args_cli.checkpoint_interval))
        memory = RandomMemory(memory_size=rollout_sz, num_envs=env.num_envs, device="cpu")
        state_space = getattr(env, "state_space", env.observation_space)
        models = {
            "policy": ARCProActor(env.observation_space, env.action_space, device, equivariant=True, vision_mode=args_cli.vision_mode),
            "value": ARCProCritic(state_space, env.action_space, device),
        }

        initial_step = args_cli.initial_step
        is_fresh = bool(args_cli.fresh) or not bool(args_cli.resume)
        if initial_step is None and args_cli.resume and not is_fresh:
            m = re.search(r"agent_(\d+)", args_cli.resume)
            initial_step = int(m.group(1)) if m else 0
        elif initial_step is None:
            initial_step = 0

        agent = TelemetryPPO(
            models=models, memory=memory, cfg=cfg_ppo, observation_space=env.observation_space,
            action_space=env.action_space, state_space=state_space, device=device,
            initial_step=initial_step, num_envs=env.num_envs,
        )
        _apply_checkpoint_and_resets(agent, args_cli, cfg_ppo["learning_rate"], device)
        _setup_kl_anchor_policy(agent, args_cli, device)
        print(
            f"[MARLTrain] stage={args_cli.marl_stage}, E={args_cli.num_envs}, N={args_cli.num_agents} "
            f"(B={env.num_envs}), unarb={args_cli.unarbitrated_prob:.2f}, hi_fid={bool(getattr(args_cli, 'high_fidelity', False))}, "
            f"rollouts={rollout_sz}, lr={cfg_ppo['learning_rate']:.1e}, kl={cfg_ppo['kl_anchor_coef']:.3g}, dir={cfg_ppo['experiment']['directory']}",
            flush=True,
        )
        SequentialTrainer(
            cfg={"timesteps": int(args_cli.total_timesteps), "disable_progressbar": True}, env=env, agents=agent
        ).train()
        env.close()
        return 0
    except Exception:
        import traceback

        traceback.print_exc()
        sys.stdout.flush()
        sys.stderr.flush()
        return 1
    finally:
        simulation_app.close()


if __name__ == "__main__":
    sys.exit(main())
