import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="Play SKRL ARCPro Steering Physics Test")
parser.add_argument(
    "--checkpoint",
    type=str,
    default=None,
    help="Optional path to SKRL checkpoint .pt file",
)
parser.add_argument(
    "--num_envs", type=int, default=1, help="Number of parallel environments"
)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import os  # noqa: E402
import sys  # noqa: E402

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
ARCPRO_LAB_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
for _p in (ROOT_DIR, ARCPRO_LAB_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

print("Importing torch...")
sys.stdout.flush()
import torch  # noqa: E402

print("Importing IsaacLab...")
sys.stdout.flush()
from isaaclab.envs import ManagerBasedRLEnv  # noqa: E402

print("Importing ARCPro modules...")
sys.stdout.flush()
import traceback  # noqa: E402

from mdp.track_topology import SECTOR_DEFS, TELEMETRY_DIM  # noqa: E402, F401
from skrl.envs.wrappers.torch import IsaacLabWrapper  # noqa: E402

from arcproLab.agents.skrl_wrappers import SKRLFlattenWrapper  # noqa: E402
from arcproLab.arcpro_env_cfg import ARCProEnvCfg  # noqa: E402

try:
    print("Configuring environment...")
    sys.stdout.flush()
    env_cfg = ARCProEnvCfg()
    env_cfg.scene.num_envs = args_cli.num_envs
    env_cfg.enable_cameras = args_cli.enable_cameras
    env_cfg.__post_init__()

    print("Instantiating ManagerBasedRLEnv...")
    sys.stdout.flush()
    env = ManagerBasedRLEnv(cfg=env_cfg, render_mode="human")

    print("Wrapping environment...")
    sys.stdout.flush()
    env = IsaacLabWrapper(env)
    env = SKRLFlattenWrapper(env)

    print("Setting up constant action...")
    sys.stdout.flush()

    print("Resetting environment...")
    obs, info = env.reset()

    print("Entering simulation loop...")
    print(
        f"{'Step':>6} | {'Speed(m/s)':>10} | {'Reward':>8} | {'MaxSpd':>8} | {'Done'}"
    )
    print("-" * 55)
    sys.stdout.flush()

    step_count = 0
    max_speed = 0.0
    MAX_STEPS = 500  # auto-stop after 500 steps for a clean physics test

    while simulation_app.is_running() and step_count < MAX_STEPS:
        # Action space is 2-dimensional: [steer, drive]
        # Drive action -1.0 maps to 0.0 rad/s (stopped) during the 10-step settling warmup
        action = torch.zeros((args_cli.num_envs, 2), device=env.device)
        action[:, 0] = 0.0
        action[:, 1] = -1.0

        # Wait 10 steps for the car to settle on the ground before driving
        if step_count > 10:
            action[:, 0] = 0.5  # Steer (0.5 = half left turn)
            action[:, 1] = 0.5  # Drive (three-quarter speed forward)

        obs, reward, terminated, truncated, info = env.step(action)
        step_count += 1

        # Read speed from info["speed_mps"] or slot 3 of the 12-D telemetry block
        if isinstance(info, dict) and "speed_mps" in info:
            speed = float(info["speed_mps"].float().mean().item())
        elif obs.shape[-1] >= 25088 + TELEMETRY_DIM:
            speed = float(obs[0, 25088 + 3].item())
        elif obs.shape[-1] >= TELEMETRY_DIM:
            speed = float(obs[0, -TELEMETRY_DIM + 3].item())
        else:
            speed = float(obs[0, 0].item())

        rew_val = float(reward[0].item())
        done = bool((terminated | truncated)[0].item())
        max_speed = max(max_speed, abs(speed))

        if step_count % 50 == 0 or done:
            print(
                f"{step_count:>6} | {speed:>10.3f} | {rew_val:>8.2f} | {max_speed:>8.3f} | {'YES' if done else 'no'}"
            )
            sys.stdout.flush()

        if done:
            print(f"[RESET] Episode ended at step {step_count} — resetting.")
            obs, info = env.reset()
            step_count = 0
            max_speed = 0.0

    print("=" * 55)
    print(
        f"PHYSICS SUMMARY: max_speed_seen = {max_speed:.3f} m/s over {step_count} steps"
    )
    print("=" * 55)
    sys.stdout.flush()
    env.close()

except Exception:
    print("=" * 50)
    print("ERROR CAUGHT IN PLAY_STEER.PY:")
    traceback.print_exc()
    print("=" * 50)
    sys.stdout.flush()

simulation_app.close()
print("Clean shutdown complete.")
