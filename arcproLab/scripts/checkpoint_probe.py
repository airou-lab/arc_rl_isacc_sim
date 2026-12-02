#!/usr/bin/env python3
"""Real-image CPU policy probe for ARCPro reinforcement learning checkpoints.

Evaluates the full ARCProActor pipeline (ResNet-18 + SpatialSoftmax2d keypoint
frontend + masked 12D telemetry + smooth get_log_std() bijection) on deterministic
synthesized road scenes ("centered_sym", "yellow_L_white_R", "white_L_yellow_R",
"left_turn", "right_turn").
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from typing import Any, Dict

import gymnasium as gym
import torch

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ARCPRO_LAB_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
WORKSPACE_ROOT = os.path.abspath(os.path.join(ARCPRO_LAB_DIR, ".."))
for _p in (WORKSPACE_ROOT, ARCPRO_LAB_DIR, SCRIPT_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from arcproLab.agents.skrl_models import (  # noqa: E402
    ACTION_MIRROR_SIGNS,
    ACTOR_MASKED_TELEMETRY_INDICES,
    TELEMETRY_DIM,
    TELEMETRY_MIRROR_SIGNS,
    ARCProActor,
    ARCProCritic,
    synthesize_road_image,
)

# Shared module-level cache for deterministic synthesized road images on CPU
_ROAD_IMAGE_CACHE: Dict[tuple[str, str], torch.Tensor] = {}


def _get_cached_road_image(scenario: str, vision_mode: str) -> torch.Tensor:
    key = (scenario.lower(), vision_mode.lower())
    if key not in _ROAD_IMAGE_CACHE:
        _ROAD_IMAGE_CACHE[key] = synthesize_road_image(
            batch_size=1,
            scenario=scenario,
            vision_mode=vision_mode,
            device="cpu",
        )
    return _ROAD_IMAGE_CACHE[key]


def build_masked_telemetry(
    turn_token: float = 0.0,
    go_signal: float = 1.0,
    speed: float = 0.50,
    lookahead_kappa: float = 0.0,
    device: str | torch.device = "cpu",
) -> torch.Tensor:
    """Construct a (1, 12) telemetry vector with all ACTOR_MASKED_TELEMETRY_INDICES strictly 0.0."""
    tel = torch.zeros((1, TELEMETRY_DIM), dtype=torch.float32, device=device)
    tel[0, 0] = float(turn_token)
    tel[0, 1] = float(go_signal)
    tel[0, 3] = float(speed)
    tel[0, 10] = float(lookahead_kappa)
    for idx in ACTOR_MASKED_TELEMETRY_INDICES:
        tel[0, idx] = 0.0
    return tel


@torch.no_grad()
def evaluate_checkpoint(
    ckpt_path: str,
    vision_mode: str = "rgb",
    equivariant: bool = False,
    neutral_scenario: str = "yellow_L_white_R",
) -> Dict[str, Any]:
    """Load policy weights onto CPU and evaluate real-image steering bias, turn authority, and mirror symmetry."""
    if not os.path.isfile(ckpt_path):
        raise FileNotFoundError(f"Checkpoint not found: {ckpt_path}")

    try:
        ckpt = torch.load(ckpt_path, map_location="cpu", weights_only=False)
    except TypeError:
        ckpt = torch.load(ckpt_path, map_location="cpu")

    critic_sd = None
    if isinstance(ckpt, dict):
        if "policy" in ckpt:
            sd = ckpt["policy"]
        elif (
            "models" in ckpt
            and isinstance(ckpt["models"], dict)
            and "policy" in ckpt["models"]
        ):
            sd = ckpt["models"]["policy"]
        else:
            sd = ckpt
        if "value" in ckpt and isinstance(ckpt["value"], dict):
            critic_sd = ckpt["value"]
        elif (
            "models" in ckpt
            and isinstance(ckpt["models"], dict)
            and "value" in ckpt["models"]
            and isinstance(ckpt["models"]["value"], dict)
        ):
            critic_sd = ckpt["models"]["value"]
    else:
        sd = ckpt

    ckpt_head_w = sd.get("policy_head.0.weight") if isinstance(sd, dict) else None
    inferred_depth_bins = (
        max(0, int(ckpt_head_w.shape[1]) - (64 + TELEMETRY_DIM))
        if isinstance(ckpt_head_w, torch.Tensor) and ckpt_head_w.ndim == 2
        else 0
    )
    obs_space = gym.spaces.Box(
        low=-float("inf"),
        high=float("inf"),
        shape=(25088 + TELEMETRY_DIM + inferred_depth_bins,),
    )
    act_space = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,))

    actor = ARCProActor(
        observation_space=obs_space,
        action_space=act_space,
        device="cpu",
        equivariant=True,
        vision_mode=vision_mode,
        depth_bins=inferred_depth_bins,
    )
    actor.load_state_dict(sd, strict=False)
    actor.eval()

    # Compute runtime exploration standard deviation via smooth tanh bijection get_log_std()
    log_std = actor.get_log_std()
    std = torch.exp(log_std).cpu().numpy()

    def _eval_actor_scene(
        scenario: str, tel: torch.Tensor, use_equiv_head: bool
    ) -> torch.Tensor:
        img = _get_cached_road_image(scenario, vision_mode)
        tel_masked = actor._mask_actor_telemetry(tel)
        if use_equiv_head:
            actor.equivariant = True
            act = actor.forward_from_image(img, tel_masked)
        else:
            # Extract keypoints from real synthesized road image via G(I), then evaluate raw policy_head
            actor.equivariant = True
            k = actor.G(img)
            raw_logits = actor.raw_policy_logits(k, tel_masked)
            act = torch.tanh(raw_logits)
        return act.squeeze(0)

    tel_neutral = build_masked_telemetry(
        turn_token=0.0, go_signal=1.0, speed=0.50, lookahead_kappa=0.0
    )
    tel_turn = build_masked_telemetry(
        turn_token=-1.0, go_signal=1.0, speed=0.50, lookahead_kappa=0.0
    )
    tel_right_turn = build_masked_telemetry(
        turn_token=1.0, go_signal=1.0, speed=0.50, lookahead_kappa=0.0
    )
    tel_stop = build_masked_telemetry(
        turn_token=0.0, go_signal=0.0, speed=0.50, lookahead_kappa=0.0
    )
    tel_corner = build_masked_telemetry(
        turn_token=-1.0, go_signal=1.0, speed=0.50, lookahead_kappa=0.25
    )
    tel_right_corner = build_masked_telemetry(
        turn_token=1.0, go_signal=1.0, speed=0.50, lookahead_kappa=-0.25
    )

    act_neutral = _eval_actor_scene(neutral_scenario, tel_neutral, equivariant)
    act_sym = _eval_actor_scene("centered_sym", tel_neutral, equivariant)
    act_yw = _eval_actor_scene("yellow_L_white_R", tel_neutral, equivariant)
    act_wy = _eval_actor_scene("white_L_yellow_R", tel_neutral, equivariant)
    act_turn = _eval_actor_scene("left_turn", tel_turn, equivariant)
    act_left_token_straight = _eval_actor_scene(neutral_scenario, tel_turn, equivariant)
    act_right_token = _eval_actor_scene(neutral_scenario, tel_right_turn, equivariant)
    act_stop = _eval_actor_scene(neutral_scenario, tel_stop, equivariant)
    act_corner = _eval_actor_scene("left_turn", tel_corner, equivariant)
    act_right_corner = _eval_actor_scene("right_turn", tel_right_corner, equivariant)

    # Measure exact equivariant mirror error across all 5 road scenarios
    actor.equivariant = True
    tel_signs = torch.tensor(TELEMETRY_MIRROR_SIGNS, dtype=torch.float32)
    act_signs = torch.tensor(ACTION_MIRROR_SIGNS, dtype=torch.float32)
    scenario_pairs = [
        ("centered_sym", tel_neutral),
        ("yellow_L_white_R", tel_neutral),
        ("white_L_yellow_R", tel_neutral),
        ("left_turn", tel_corner),
        ("right_turn", tel_right_corner),
    ]
    max_equiv_err = 0.0
    for scen_name, t_vec in scenario_pairs:
        img = _get_cached_road_image(scen_name, vision_mode)
        img_flip = torch.flip(img, dims=[-1])
        t_mir = t_vec * tel_signs
        mu_orig = actor.forward_from_image(img, t_vec)
        mu_flip = actor.forward_from_image(img_flip, t_mir)
        err = float((mu_flip - act_signs * mu_orig).abs().max().item())
        max_equiv_err = max(max_equiv_err, err)

    bias = float(act_neutral[0].item())
    neutral_throt = float(act_neutral[1].item())
    turn_steer = float(act_turn[0].item())
    delta_steer = turn_steer - bias
    pre_brake = float(act_turn[1].item())
    left_token_steer = float(act_left_token_straight[0].item())
    right_token_steer = float(act_right_token[0].item())
    straight_token_span = left_token_steer - right_token_steer
    stop_steer = float(act_stop[0].item())
    stop_throt = float(act_stop[1].item())
    delta_stop_throt = stop_throt - neutral_throt

    result: Dict[str, Any] = {
        "checkpoint": os.path.basename(ckpt_path),
        "path": os.path.abspath(ckpt_path),
        "vision_mode": vision_mode,
        "equivariant": bool(equivariant),
        "mu_neutral_steer": round(bias, 4),
        "mu_neutral_throt": round(neutral_throt, 4),
        "mu_centered_sym_steer": round(float(act_sym[0].item()), 4),
        "mu_centered_sym_throt": round(float(act_sym[1].item()), 4),
        "mu_yellow_l_white_r_steer": round(float(act_yw[0].item()), 4),
        "mu_yellow_l_white_r_throt": round(float(act_yw[1].item()), 4),
        "mu_white_l_yellow_r_steer": round(float(act_wy[0].item()), 4),
        "mu_white_l_yellow_r_throt": round(float(act_wy[1].item()), 4),
        "mu_turn_steer": round(turn_steer, 4),
        "mu_turn_throt": round(pre_brake, 4),
        "delta_turn_steer": round(delta_steer, 4),
        "mu_right_token_steer": round(right_token_steer, 4),
        "straight_token_span": round(straight_token_span, 4),
        "mu_stop_steer": round(stop_steer, 4),
        "mu_stop_throt": round(stop_throt, 4),
        "delta_stop_throt": round(delta_stop_throt, 4),
        "mu_corner_steer": round(float(act_corner[0].item()), 4),
        "mu_corner_throt": round(float(act_corner[1].item()), 4),
        "mu_right_turn_steer": round(float(act_right_corner[0].item()), 4),
        "mu_right_turn_throt": round(float(act_right_corner[1].item()), 4),
        "sigma_steer": round(float(std[0]), 4),
        "sigma_throt": round(float(std[1]), 4),
        "mirror_equiv_err": round(max_equiv_err, 6),
        "mirror_equivariance_error": round(max_equiv_err, 6),
        "is_neutral": abs(bias) <= 0.02,
        "is_braking_in_turn": pre_brake < -0.30,
        "depth_bins": int(inferred_depth_bins),
    }

    if inferred_depth_bins > 0:
        depth_obs = torch.zeros((1, inferred_depth_bins), dtype=torch.float32)
        c_lo = max(0, inferred_depth_bins // 2 - 3)
        c_hi = min(inferred_depth_bins, inferred_depth_bins // 2 + 3)
        depth_obs[:, c_lo:c_hi] = 0.85  # ~0.35m bumper obstacle straight ahead
        img_neut = _get_cached_road_image(neutral_scenario, vision_mode)
        tel_m = actor._mask_actor_telemetry(tel_neutral)
        actor.equivariant = bool(equivariant)
        act_d_obs = actor.forward_from_image(img_neut, tel_m, depth_bins=depth_obs).squeeze(0)
        d_throt = float(act_d_obs[1].item())
        w_depth = actor.policy_head[0].weight[:, 76 : 76 + inferred_depth_bins]
        result["mu_depth_obs_steer"] = round(float(act_d_obs[0].item()), 4)
        result["mu_depth_obs_throt"] = round(d_throt, 4)
        result["delta_depth_throt"] = round(d_throt - neutral_throt, 4)
        result["depth_weight_l2"] = round(float(w_depth.norm().item()), 4)

    if critic_sd is not None:
        critic_w = (
            critic_sd.get("critic_head.0.weight")
            if isinstance(critic_sd, dict)
            else None
        )
        inferred_critic_dim = (
            int(critic_w.shape[1])
            if isinstance(critic_w, torch.Tensor) and critic_w.ndim == 2
            else TELEMETRY_DIM
        )
        critic_obs_space = gym.spaces.Box(
            low=-float("inf"),
            high=float("inf"),
            shape=(inferred_critic_dim,),
        )
        critic = ARCProCritic(
            observation_space=critic_obs_space,
            action_space=act_space,
            device="cpu",
            telemetry_dim=inferred_critic_dim,
        )
        critic.load_state_dict(critic_sd, strict=False)
        critic.eval()

        def _pad_critic_tel(t12: torch.Tensor) -> torch.Tensor:
            if inferred_critic_dim <= TELEMETRY_DIM:
                return t12
            pad = torch.zeros(
                (t12.shape[0], inferred_critic_dim - TELEMETRY_DIM),
                dtype=t12.dtype,
                device=t12.device,
            )
            # Clear-road defaults for traffic slot 1 (d_gap_lead_norm = 1.0)
            if pad.shape[1] >= 2:
                pad[:, 1] = 1.0
            return torch.cat([t12, pad], dim=-1)

        c_corner = _pad_critic_tel(tel_corner)
        c_neutral = _pad_critic_tel(tel_neutral)
        c_stop = _pad_critic_tel(tel_stop)
        c_signs = critic.telemetry_mirror_signs.to(dtype=c_corner.dtype)
        v_left = float(critic.compute({"states": c_corner})[0].item())
        v_right = float(critic.compute({"states": c_corner * c_signs})[0].item())
        v_go = float(critic.compute({"states": c_neutral})[0].item())
        v_stop = float(critic.compute({"states": c_stop})[0].item())
        result.update(
            {
                "critic_telemetry_dim": int(inferred_critic_dim),
                "critic_v_left": round(v_left, 4),
                "critic_v_right": round(v_right, 4),
                "critic_lr_diff": round(abs(v_left - v_right), 6),
                "critic_v_go": round(v_go, 4),
                "critic_v_stop": round(v_stop, 4),
            }
        )

    return result


def main() -> None:
    parser = argparse.ArgumentParser(
        description="ARCPro Real-Image Checkpoint Weight Probe"
    )
    parser.add_argument("checkpoint", type=str, help="Path to agent_*.pt")
    parser.add_argument("--json", action="store_true", help="Output raw JSON")
    parser.add_argument(
        "--vision-mode",
        type=str,
        default="rgb",
        choices=["rgb", "yuv"],
        help="Camera preprocessing mode ('rgb' default or 'yuv').",
    )
    parser.add_argument(
        "--equivariant",
        dest="equivariant",
        action="store_true",
        default=False,
        help="Evaluate with full equivariant policy head symmetrization enabled.",
    )
    parser.add_argument(
        "--no-equivariant",
        dest="equivariant",
        action="store_false",
        help="Evaluate raw policy_head output on equivariant visual keypoints (default).",
    )
    args = parser.parse_args()

    try:
        metrics = evaluate_checkpoint(
            args.checkpoint,
            vision_mode=args.vision_mode,
            equivariant=args.equivariant,
        )
    except Exception as e:
        print(f"Error evaluating checkpoint: {e}", file=sys.stderr)
        sys.exit(1)

    if args.json:
        print(json.dumps(metrics))
        return

    b = metrics["mu_neutral_steer"]
    target_str = "✅ TARGET MET" if metrics["is_neutral"] else "⚠️ ACTIVE BIAS"
    brake_str = (
        "✅ ACTIVE BRAKING" if metrics["is_braking_in_turn"] else "❌ NO BRAKING"
    )

    print("=" * 70)
    print(
        f"ARCPro Policy Probe: {metrics['checkpoint']} "
        f"(vision={metrics['vision_mode']}, equivariant={metrics['equivariant']})"
    )
    print("=" * 70)
    print(f"  Neutral Straight Steer: {b:+.4f} (Target |bias| <= 0.02) -> {target_str}")
    print(f"  Neutral Straight Throt: {metrics['mu_neutral_throt']:+.4f}")
    print(
        f"  Yellow-L / White-R:     Steer={metrics['mu_yellow_l_white_r_steer']:+.4f}, "
        f"White-L / Yellow-R: Steer={metrics['mu_white_l_yellow_r_steer']:+.4f}"
    )
    print(
        f"  Turn Token -1.0 Steer:  {metrics['mu_turn_steer']:+.4f} (ΔSteer = {metrics['delta_turn_steer']:+.4f})"
    )
    print(
        f"  Turn Token +1.0 Steer:  {metrics['mu_right_token_steer']:+.4f} "
        f"(Straight Span = {metrics['straight_token_span']:+.4f})"
    )
    print(f"  Turn Token -1.0 Throt:  {metrics['mu_turn_throt']:+.4f} -> {brake_str}")
    print(
        f"  Stop Signal 0.0:        Steer={metrics['mu_stop_steer']:+.4f}, "
        f"Throt={metrics['mu_stop_throt']:+.4f} (ΔThrot = {metrics['delta_stop_throt']:+.4f})"
    )
    print(
        f"  Corner Turn+Curve L/R:  L=({metrics['mu_corner_steer']:+.4f}, {metrics['mu_corner_throt']:+.4f}), "
        f"R=({metrics['mu_right_turn_steer']:+.4f}, {metrics['mu_right_turn_throt']:+.4f})"
    )
    if "critic_v_left" in metrics:
        print(
            f"  Critic Symmetry & Stop: V_L={metrics['critic_v_left']:+.4f}, "
            f"V_R={metrics['critic_v_right']:+.4f} (|Δ|={metrics['critic_lr_diff']:.6f}), "
            f"V_Go={metrics['critic_v_go']:+.4f}, V_Stop={metrics['critic_v_stop']:+.4f}"
        )
    print(f"  Mirror Equiv Error:     {metrics['mirror_equiv_err']:.6f}")
    print(
        f"  Exploration Noise:      Steer σ={metrics['sigma_steer']:.4f}, Throt σ={metrics['sigma_throt']:.4f}"
    )
    print("=" * 70)


if __name__ == "__main__":
    main()
