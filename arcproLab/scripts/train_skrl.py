import argparse
import os

os.environ.setdefault("PYTORCH_CUDA_ALLOC_CONF", "expandable_segments:True")

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(
    description="Train SKRL AAC policy for ARCPro Lane Following."
)
parser.add_argument(
    "--num_envs",
    type=int,
    default=20,
    help="Number of parallel simulation environments.",
)
parser.add_argument("--seed", type=int, default=42, help="Seed for the environment.")
parser.add_argument(
    "--total_timesteps", type=int, default=5000000, help="Total timesteps to train."
)
parser.add_argument(
    "--resume", type=str, default="", help="Path to checkpoint to resume from."
)
parser.add_argument(
    "--fresh",
    action="store_true",
    default=False,
    help="Start fresh training (default when --resume is omitted; ignores any --resume path).",
)
parser.add_argument(
    "--warm_start_policy",
    type=str,
    default="",
    help="Optional checkpoint path to load ONLY policy weights while initializing Critic, value_preprocessor, and decoupled optimizers fresh.",
)
parser.add_argument(
    "--vision_mode",
    type=str,
    default="rgb",
    choices=["rgb", "yuv"],
    help="Camera preprocessing mode passed to SKRLFlattenWrapper ('rgb' default or 'yuv' fallback).",
)
parser.add_argument(
    "--initial_step",
    type=int,
    default=None,
    help="Initial step offset for cumulative step tracking.",
)
parser.add_argument(
    "--reset_log_std",
    type=float,
    default=None,
    help="Optional raw value to reset policy.log_std_parameter after loading weights (defaults to -0.5 when --warm_start_policy is set).",
)
parser.add_argument(
    "--log_suffix",
    type=str,
    default="",
    help="Optional suffix appended to branch log folder (e.g., 'm006_3loop') to isolate multi-branch checkpoints.",
)
parser.add_argument(
    "--enable_depth",
    "--enable-depth",
    dest="enable_depth",
    action="store_true",
    default=False,
    help="Enable M007 32-bin forward depth corridor perception (ARCPRO_ENABLE_DEPTH=1).",
)
parser.add_argument(
    "--traffic_stage",
    "--traffic-stage",
    dest="traffic_stage",
    type=int,
    default=None,
    choices=[0, 1, 2, 3],
    help="Enable M007 multi-vehicle kinematic traffic curriculum stage (0=off, 1=static, 2=IDM lead, 3=fleet+cross).",
)
parser.add_argument(
    "--reset_depth_weights",
    "--reset-depth-weights",
    dest="reset_depth_weights",
    action="store_true",
    default=False,
    help="Zero-reinitialize ARCProActor depth-bin input columns (76..107) after loading checkpoint weights.",
)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
if args_cli.enable_depth:
    os.environ["ARCPRO_ENABLE_DEPTH"] = "1"
if args_cli.traffic_stage is not None:
    os.environ["ARCPRO_TRAFFIC_STAGE"] = str(int(args_cli.traffic_stage))

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import re
import subprocess
import sys
import warnings
from datetime import datetime

import torch

warnings.filterwarnings("ignore", category=DeprecationWarning)

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
ARCPRO_LAB_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
if ROOT_DIR not in sys.path:
    sys.path.insert(0, ROOT_DIR)
if ARCPRO_LAB_DIR not in sys.path:
    sys.path.insert(0, ARCPRO_LAB_DIR)

from agents.skrl_models import ARCProActor, ARCProCritic
from agents.skrl_wrappers import SKRLFlattenWrapper, WarmupActionWrapper
from agents.telemetry_ppo import TelemetryPPO
from arcpro_env_cfg import ARCProEnvCfg
from isaaclab.envs import ManagerBasedRLEnv
from skrl.envs.wrappers.torch import IsaacLabWrapper
from skrl.memories.torch import RandomMemory
from skrl.resources.preprocessors.torch import RunningStandardScaler
from skrl.trainers.torch import SequentialTrainer

try:
    from skrl.agents.torch.ppo import PPO_DEFAULT_CONFIG
except ImportError:
    from dataclasses import asdict

    from skrl.agents.torch.ppo import PPO_CFG

    PPO_DEFAULT_CONFIG = asdict(PPO_CFG())


def main():
    # 1. Setup Environment Configuration
    env_cfg = ARCProEnvCfg()
    env_cfg.scene.num_envs = args_cli.num_envs
    if args_cli.enable_cameras:
        env_cfg.enable_cameras = True
    if args_cli.enable_depth:
        env_cfg.enable_depth = True
    if args_cli.traffic_stage is not None:
        env_cfg.traffic_stage = int(args_cli.traffic_stage)
    env_cfg.__post_init__()

    # 2. Create Environment
    env = ManagerBasedRLEnv(cfg=env_cfg)
    env = WarmupActionWrapper(env, warmup_steps=10)

    # 3. Wrap for SKRL
    # The IsaacLabWrapper automatically extracts the "critic" observation group
    # (if it exists) into env.state_space and env.state(), enabling AAC.
    env = IsaacLabWrapper(env)

    # 3.5 Flatten for SKRL RandomMemory limitation
    env = SKRLFlattenWrapper(
        env, vision_mode=args_cli.vision_mode, augment=True, training=True
    )

    # 4. Define Memory: 512 rollouts stored in Host System RAM (device="cpu")
    # Frees 100% of GPU replay buffer VRAM, allowing 20 parallel camera envs with zero OOM risk!
    memory = RandomMemory(memory_size=512, num_envs=env.num_envs, device="cpu")

    # 5. Define Models
    models = {}
    models["policy"] = ARCProActor(env.observation_space, env.action_space, "cuda:0")

    # Use env.state_space for the Critic if available, fallback to observation_space
    state_space = getattr(env, "state_space", env.observation_space)
    models["value"] = ARCProCritic(state_space, env.action_space, "cuda:0")

    # 6. Configure Agent
    cfg_ppo = PPO_DEFAULT_CONFIG.copy()
    cfg_ppo["rollouts"] = 512
    cfg_ppo["mini_batches"] = (
        16  # Mini-batch size = (512 * 20 / 16) = 640 transitions streamed per backprop
    )
    cfg_ppo["learning_rate"] = (
        3e-4  # Optimized learning rate for 21k SpatialSoftmax policy head
    )
    cfg_ppo["random_timesteps"] = 0
    cfg_ppo["learning_starts"] = 0
    cfg_ppo["state_preprocessor"] = None
    cfg_ppo["value_preprocessor"] = RunningStandardScaler
    cfg_ppo["value_preprocessor_kwargs"] = {"size": 1, "device": "cuda:0"}
    cfg_ppo["clip_predicted_values"] = True
    cfg_ppo["value_clip"] = 0.2
    cfg_ppo["value_loss_scale"] = 0.5
    cfg_ppo["mirror_symmetry_weight"] = 0.5
    # Use native PPO KL early stopping and Entropy to prevent policy collapse
    cfg_ppo["kl_threshold"] = (
        0.016  # Relaxed from 0.008 — too tight was causing snap-back collapses
    )
    cfg_ppo["entropy_loss_scale"] = (
        0.005  # Raised from 0.001 for more exploration out of local minima
    )
    cfg_ppo["learning_rate_scheduler"] = None

    # Branch-aware experiment directory to isolate checkpoints by branch
    try:
        branch_name = (
            subprocess.check_output(
                ["git", "rev-parse", "--abbrev-ref", "HEAD"], stderr=subprocess.DEVNULL
            )
            .decode()
            .strip()
        )
        branch_slug = re.sub(r"[^a-zA-Z0-9_\-]", "_", branch_name)
    except Exception:
        branch_slug = "main"

    log_folder = "ppo_skrl" if branch_slug == "main" else f"ppo_skrl_{branch_slug}"
    suffix = re.sub(r"[^a-zA-Z0-9_\-]", "_", args_cli.log_suffix.strip())
    if not suffix and (
        os.environ.get("ARCPRO_RANDOMIZE_TURN_TOKENS", "0").strip()
        in ("1", "true", "True")
        or os.environ.get("ARCPRO_THREE_LOOP_GRAPH", "0").strip()
        in ("1", "true", "True")
    ):
        suffix = "m006_3loop"
    if suffix:
        log_folder = f"{log_folder}_{suffix}"
    log_dir = os.path.join("logs", log_folder, datetime.now().strftime("%Y%m%d-%H%M%S"))
    cfg_ppo["experiment"]["directory"] = log_dir
    cfg_ppo["experiment"]["write_interval"] = 100
    cfg_ppo["experiment"]["checkpoint_interval"] = (
        25000  # Save every 25k timesteps (~2.2 hours; halves max OOM loss & accelerates M006 probes)
    )

    is_fresh = args_cli.fresh or not args_cli.resume
    # Auto-detect initial_step from resume checkpoint if not explicitly provided
    initial_step = args_cli.initial_step
    if initial_step is None and args_cli.resume and not is_fresh:
        match = re.search(r"agent_(\d+)", args_cli.resume)
        if match:
            initial_step = int(match.group(1))
            print(
                f"[Train] Auto-detected initial step offset from checkpoint: {initial_step}"
            )
        else:
            initial_step = 0
    elif initial_step is None:
        initial_step = 0

    agent = TelemetryPPO(
        models=models,
        memory=memory,
        cfg=cfg_ppo,
        observation_space=env.observation_space,
        action_space=env.action_space,
        device="cuda:0",
        initial_step=initial_step,
        num_envs=args_cli.num_envs,
    )

    if args_cli.warm_start_policy:
        print(
            f"[Train] Warm-starting ONLY policy weights from: {args_cli.warm_start_policy} "
            "(Critic, value_preprocessor, and decoupled optimizers initialized fresh)"
        )
        ckpt = torch.load(
            args_cli.warm_start_policy, map_location="cuda:0", weights_only=False
        )
        policy_sd = (
            ckpt["policy"] if isinstance(ckpt, dict) and "policy" in ckpt else ckpt
        )
        missing, unexpected = agent.policy.load_state_dict(policy_sd, strict=False)
        reset_val = (
            float(args_cli.reset_log_std)
            if args_cli.reset_log_std is not None
            else -0.5
        )
        if hasattr(agent.policy, "log_std_parameter"):
            with torch.no_grad():
                agent.policy.log_std_parameter.data.fill_(reset_val)
            eff_std = torch.exp(agent.policy.get_log_std()).detach().cpu().tolist()
            print(
                f"[Train] Unfroze policy.log_std_parameter -> {reset_val:.2f} "
                f"(effective sigma={[round(s, 4) for s in eff_std]})"
            )
        print(
            f"[Train] Policy warm-start loaded (missing={len(missing)}, unexpected={len(unexpected)})."
        )
    elif not is_fresh and args_cli.resume:
        print(f"Resuming from checkpoint: {args_cli.resume}")
        agent.load(args_cli.resume)
        if args_cli.reset_log_std is not None and hasattr(
            agent.policy, "log_std_parameter"
        ):
            log_std_param = agent.policy.log_std_parameter
            with torch.no_grad():
                log_std_param.data.fill_(float(args_cli.reset_log_std))
                for opt_name in ("policy_optimizer", "optimizer"):
                    opt = getattr(agent, opt_name, None)
                    if (
                        opt is not None
                        and hasattr(opt, "state")
                        and log_std_param in opt.state
                    ):
                        p_state = opt.state[log_std_param]
                        for k in ("exp_avg", "exp_avg_sq", "max_exp_avg_sq"):
                            if k in p_state and isinstance(p_state[k], torch.Tensor):
                                p_state[k].zero_()
            eff_std = torch.exp(agent.policy.get_log_std()).detach().cpu().tolist()
            print(
                f"[Train] Explicitly reset policy.log_std_parameter -> {float(args_cli.reset_log_std):.2f} "
                f"(effective sigma={[round(s, 4) for s in eff_std]})"
            )
        # Ensure configured learning rate overrides serialized optimizer state from old checkpoint
        for opt_name in ("policy_optimizer", "value_optimizer", "optimizer"):
            opt = getattr(agent, opt_name, None)
            if opt is not None:
                for param_group in opt.param_groups:
                    param_group["lr"] = cfg_ppo["learning_rate"]
        print(
            f"[Train] Explicitly updated optimizer learning rate to: {cfg_ppo['learning_rate']}"
        )
    else:
        print(
            "[Train] Starting fresh training (policy, critic, value_preprocessor, and decoupled optimizers initialized fresh)."
        )

    if args_cli.reset_depth_weights and getattr(agent.policy, "depth_bins", 0) > 0:
        base_in = int(agent.policy.num_keypoints) * 2 + int(agent.policy.num_telemetry)
        d_bins = int(agent.policy.depth_bins)
        first_linear = agent.policy.policy_head[0]
        if (
            hasattr(first_linear, "weight")
            and first_linear.weight.ndim == 2
            and first_linear.weight.shape[1] >= base_in + d_bins
        ):
            w_param = first_linear.weight
            with torch.no_grad():
                w_param.data[:, base_in : base_in + d_bins].zero_()
                for opt_name in ("policy_optimizer", "optimizer"):
                    opt = getattr(agent, opt_name, None)
                    if (
                        opt is not None
                        and hasattr(opt, "state")
                        and w_param in opt.state
                    ):
                        p_state = opt.state[w_param]
                        for k in ("exp_avg", "exp_avg_sq", "max_exp_avg_sq"):
                            if (
                                k in p_state
                                and isinstance(p_state[k], torch.Tensor)
                                and p_state[k].ndim == 2
                                and p_state[k].shape[1] >= base_in + d_bins
                            ):
                                p_state[k][:, base_in : base_in + d_bins].zero_()
            print(
                f"[Train] Zero-reinitialized ARCProActor depth columns [{base_in}:{base_in + d_bins}] "
                "(and cleared corresponding Adam moments)."
            )

    # 7. Train
    print(f"Starting SKRL AAC training for {args_cli.total_timesteps} steps...")
    trainer_cfg = {"timesteps": args_cli.total_timesteps, "disable_progressbar": True}
    trainer = SequentialTrainer(cfg=trainer_cfg, env=env, agents=agent)
    trainer.train()

    env.close()


if __name__ == "__main__":
    main()
