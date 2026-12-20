"""Pure-CPU High-Fidelity Month-Scale Training Preset Helpers (Milestone M010).

Enables maximum visual, physics, and PPO statistical fidelity for long-horizon
multi-week training runs without drifting away from converged depth-braking and
turn-token behaviors. Zero top-level `isaaclab`, `omni`, `pxr`, or `carb` imports.
"""

from __future__ import annotations

import os
import sys
from typing import Any

HIGH_FIDELITY_RTX_SETTINGS: dict[str, Any] = {
    "/rtx/directLighting/sampledLighting/samplesPerPixel": 8,
    "/rtx/reflections/enabled": True,
    "/rtx/shadows/enabled": True,
    "/rtx/ambientOcclusion/enabled": True,
    "/rtx/post/aa/op": 3,
    "/rtx-transient/dlssg/enabled": False,
}

HIGH_FIDELITY_PHYSX_ITERS: tuple[int, int] = (24, 8)  # (max_position_iters, max_velocity_iters)
DEFAULT_PHYSX_ITERS: tuple[int, int] = (16, 4)

HIGH_FIDELITY_PPO_OVERRIDES: dict[str, Any] = {
    "rollouts": 128,
    "learning_epochs": 10,
    "mini_batches": 32,
    "kl_threshold": 0.012,
    "default_learning_rate": 1e-4,
    "default_kl_coef": 0.015,
    "default_total_timesteps": 8_000_000,
}


def is_high_fidelity_enabled() -> bool:
    """Return True iff `ARCPRO_HIGH_FIDELITY` env var is enabled."""
    return os.environ.get("ARCPRO_HIGH_FIDELITY", "").strip().lower() in ("1", "true", "yes", "on")


def get_physx_solver_iterations() -> tuple[int, int]:
    """Return `(max_position_iteration_count, max_velocity_iteration_count)`."""
    return HIGH_FIDELITY_PHYSX_ITERS if is_high_fidelity_enabled() else DEFAULT_PHYSX_ITERS


def configure_rtx_high_fidelity_settings(carb_settings: Any = None) -> dict[str, Any]:
    """Apply pre-Hydra RTX lighting/shadow/reflection/AA settings for high-fidelity training."""
    settings = carb_settings
    if settings is None:
        try:
            import carb.settings  # type: ignore[import-not-found]

            settings = carb.settings.get_settings()
        except Exception:
            return dict(HIGH_FIDELITY_RTX_SETTINGS)
    for k, v in HIGH_FIDELITY_RTX_SETTINGS.items():
        try:
            settings.set(k, v)
        except Exception:
            pass
    return dict(HIGH_FIDELITY_RTX_SETTINGS)


def add_high_fidelity_cli_arg(parser: Any) -> Any:
    """Attach opt-in `--high_fidelity` month-scale training preset and `--indoor_mimic_env` flags."""
    parser.add_argument(
        "--high_fidelity", "--high-fidelity", dest="high_fidelity", action="store_true", default=False,
        help="Month-scale max-fidelity preset (RTX 8spp/shadows/AA, PhysX 24/8 iters, rollouts=128, lr=1e-4, kl_coef=0.015, indoor DR).",
    )
    parser.add_argument(
        "--indoor_mimic_env", "--indoor-mimic-env", dest="indoor_mimic_env", action="store_true", default=False,
        help="Spawn visual-only 3D indoor mimic hall enclosure + HDRI dome around the USD track.",
    )
    return parser


def apply_high_fidelity_env(args_cli: Any) -> bool:
    """Export `ARCPRO_HIGH_FIDELITY=1` / `ARCPRO_INDOOR_MIMIC_ENV=1` and auto-enable indoor sim2real DR."""
    if not bool(getattr(args_cli, "high_fidelity", False)):
        if bool(getattr(args_cli, "indoor_mimic_env", False)):
            os.environ["ARCPRO_INDOOR_MIMIC_ENV"] = "1"
        return False
    os.environ["ARCPRO_HIGH_FIDELITY"] = "1"
    args_cli.indoor_mimic_env = True
    os.environ["ARCPRO_INDOOR_MIMIC_ENV"] = "1"
    if not bool(getattr(args_cli, "indoor_sim2real", False)):
        args_cli.indoor_sim2real = True
    if float(getattr(args_cli, "learning_rate", 3e-4)) == 3e-4:
        args_cli.learning_rate = float(HIGH_FIDELITY_PPO_OVERRIDES["default_learning_rate"])
    if float(getattr(args_cli, "kl_coef", 0.0)) <= 0.0:
        args_cli.kl_coef = float(HIGH_FIDELITY_PPO_OVERRIDES["default_kl_coef"])
    if int(getattr(args_cli, "total_timesteps", 5_000_000)) == 5_000_000:
        args_cli.total_timesteps = int(HIGH_FIDELITY_PPO_OVERRIDES["default_total_timesteps"])
    return True


def apply_high_fidelity_ppo_cfg(cfg_ppo: dict[str, Any], args_cli: Any) -> int:
    """Apply high-fidelity PPO horizon/minibatch/KL overrides and return rollout memory size."""
    if not bool(getattr(args_cli, "high_fidelity", False)):
        return int(cfg_ppo.get("rollouts", 64))
    cfg_ppo["rollouts"] = int(HIGH_FIDELITY_PPO_OVERRIDES["rollouts"])
    cfg_ppo["learning_epochs"] = int(HIGH_FIDELITY_PPO_OVERRIDES["learning_epochs"])
    cfg_ppo["mini_batches"] = int(HIGH_FIDELITY_PPO_OVERRIDES["mini_batches"])
    cfg_ppo["kl_threshold"] = float(HIGH_FIDELITY_PPO_OVERRIDES["kl_threshold"])
    cfg_ppo["kl_anchor_coef"] = float(getattr(args_cli, "kl_coef", HIGH_FIDELITY_PPO_OVERRIDES["default_kl_coef"]))
    cfg_ppo["learning_rate"] = float(getattr(args_cli, "learning_rate", HIGH_FIDELITY_PPO_OVERRIDES["default_learning_rate"]))
    return int(cfg_ppo["rollouts"])


sys.modules.setdefault("mdp.training_presets", sys.modules[__name__])
sys.modules.setdefault("arcproLab.mdp.training_presets", sys.modules[__name__])
