#!/usr/bin/env python3
"""Pure-CPU M010 Indoor Sim-to-Real Checkpoint Auditor.

Verifies:
  1. Actor map-telemetry weight norms for slots 7 (lat_vel_b) & 10 (lookahead_kappa).
  2. Equivariant steering bias, turn-token span, red-light braking & 32-bin depth braking
     under `ARCPRO_MASK_MAP_TELEMETRY=1`.
  3. Indoor ceiling clutter + dark carpet/epoxy robustness (mean/min throttle, braking-collapse
     rate, and ResNet-18 Spatial Softmax `max_|dk|` keypoint shift) on deterministic bright-sky
     RHD frames and optional real USD MARL video frames (`demo_0_front_cam.mp4`).
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import re
import sys
from typing import Any

import gymnasium as gym
import numpy as np
import torch

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ARCPRO_LAB_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
ROOT_DIR = os.path.abspath(os.path.join(ARCPRO_LAB_DIR, ".."))
for _p in (ROOT_DIR, ARCPRO_LAB_DIR, SCRIPT_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import checkpoint_probe as cp  # noqa: E402
from arcproLab.agents.skrl_models import (  # noqa: E402
    ARCProActor,
    TELEMETRY_DIM,
    preprocess_camera_tensor,
    synthesize_road_image,
)
from arcproLab.mdp.indoor_sim2real_dr import (  # noqa: E402
    INDOOR_EXTRA_MASKED_TELEMETRY_INDICES,
    IndoorSim2RealConfig,
    apply_indoor_visual_dr,
)


def _extract_policy_sd(ckpt_path: str) -> dict[str, torch.Tensor]:
    ckpt = torch.load(ckpt_path, map_location="cpu", weights_only=False)
    if isinstance(ckpt, dict):
        if "policy" in ckpt and isinstance(ckpt["policy"], dict):
            return ckpt["policy"]
        models = ckpt.get("models")
        if isinstance(models, dict) and isinstance(models.get("policy"), dict):
            return models["policy"]
    return ckpt if isinstance(ckpt, dict) else {}


def _load_actor(ckpt_path: str, vision_mode: str = "rgb") -> tuple[ARCProActor, int]:
    sd = _extract_policy_sd(ckpt_path)
    w0 = sd.get("policy_head.0.weight")
    depth_bins = max(0, int(w0.shape[1]) - (64 + TELEMETRY_DIM)) if isinstance(w0, torch.Tensor) and w0.ndim == 2 else 0
    obs_sp = gym.spaces.Box(low=-float("inf"), high=float("inf"), shape=(25088 + TELEMETRY_DIM + depth_bins,))
    act_sp = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,))
    actor = ARCProActor(obs_sp, act_sp, device="cpu", equivariant=True, vision_mode=vision_mode, depth_bins=depth_bins)
    actor.load_state_dict(sd, strict=False)
    actor.eval()
    return actor, depth_bins


def build_bright_usd_sky_road_batch(num_frames: int = 8) -> torch.Tensor:
    """Return `(N, 3, 224, 224)` float32 `[0, 1]` RHD road images with bright USD sky (>0.80)."""
    base = synthesize_road_image(batch_size=1, scenario="yellow_L_white_R", vision_mode="raw", device="cpu").clone()
    # Match real USD outdoor bright neutral sky above horizon (~0.84) and neutral asphalt (~0.48)
    base[:, :, :92, :] = 0.84
    sat = base.amax(dim=1, keepdim=True) - base.amin(dim=1, keepdim=True)
    lum = base.mean(dim=1, keepdim=True)
    is_asphalt = (torch.linspace(0.0, 1.0, 224).view(1, 1, 224, 1) >= 0.42) & (sat < 0.12) & (lum < 0.50)
    base = torch.where(is_asphalt, torch.full_like(base, 0.48), base)
    return base.expand(num_frames, -1, -1, -1).contiguous()


def load_video_rgb_batch(video_path: str, num_frames: int = 16) -> torch.Tensor:
    """Sample `num_frames` evenly spaced `(N, 3, 224, 224)` float32 `[0, 1]` RGB frames from an MP4."""
    import cv2

    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        raise FileNotFoundError(f"Could not open video: {video_path}")
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) or num_frames
    indices = np.linspace(0, max(total - 1, 0), num=max(1, num_frames), dtype=np.int64)
    frames: list[np.ndarray] = []
    for idx in indices:
        cap.set(cv2.CAP_PROP_POS_FRAMES, int(idx))
        ok, bgr = cap.read()
        if not ok or bgr is None:
            continue
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        if rgb.shape[0] != 224 or rgb.shape[1] != 224:
            rgb = cv2.resize(rgb, (224, 224), interpolation=cv2.INTER_AREA)
        frames.append(rgb.astype(np.float32) / 255.0)
    cap.release()
    if not frames:
        raise RuntimeError(f"Zero frames decoded from {video_path}")
    arr = np.stack(frames, axis=0)
    return torch.from_numpy(arr).permute(0, 3, 1, 2).contiguous()


@torch.no_grad()
def evaluate_indoor_checkpoint(
    ckpt_path: str,
    *,
    vision_mode: str = "rgb",
    video_path: str = "",
    num_frames: int = 16,
    seed: int = 2026,
    mask_map_telemetry: bool = True,
) -> dict[str, Any]:
    """Run full CPU indoor sim-to-real forensic evaluation on one checkpoint."""
    prev_mask = os.environ.get("ARCPRO_MASK_MAP_TELEMETRY")
    try:
        if mask_map_telemetry:
            os.environ["ARCPRO_MASK_MAP_TELEMETRY"] = "1"
        else:
            os.environ.pop("ARCPRO_MASK_MAP_TELEMETRY", None)

        base = cp.evaluate_checkpoint(ckpt_path, vision_mode=vision_mode, equivariant=True)
        actor, depth_bins = _load_actor(ckpt_path, vision_mode=vision_mode)

        w0 = actor.policy_head[0].weight
        slot_norms: dict[str, float] = {}
        for slot in INDOOR_EXTRA_MASKED_TELEMETRY_INDICES:
            col = 64 + slot
            slot_norms[f"slot_{slot}_l2"] = round(float(w0[:, col].norm().item()), 6) if w0.shape[1] > col else 0.0

        frames_01 = load_video_rgb_batch(video_path, num_frames=num_frames) if (video_path and os.path.isfile(video_path)) else build_bright_usd_sky_road_batch(num_frames=num_frames)
        n = int(frames_01.shape[0])
        tel = cp.build_masked_telemetry(turn_token=0.0, go_signal=1.0, speed=0.45, lookahead_kappa=0.0).expand(n, -1).clone()
        depth_clear = torch.zeros((n, depth_bins), dtype=torch.float32) if depth_bins > 0 else None

        img_clean = preprocess_camera_tensor(frames_01, vision_mode=vision_mode)
        k_clean = actor.G(img_clean)
        act_clean = actor.forward_from_image(img_clean, tel, depth_bins=depth_clear)

        cfg_ceil = IndoorSim2RealConfig(ceiling_prob=1.0, carpet_prob=0.0, fov_crop_prob=0.0)
        frames_ceil = apply_indoor_visual_dr(frames_01, enabled=True, cfg=cfg_ceil, generator=torch.Generator().manual_seed(seed))
        img_ceil = preprocess_camera_tensor(frames_ceil, vision_mode=vision_mode)
        k_ceil = actor.G(img_ceil)
        act_ceil = actor.forward_from_image(img_ceil, tel, depth_bins=depth_clear)

        cfg_full = IndoorSim2RealConfig(ceiling_prob=1.0, carpet_prob=1.0, fov_crop_prob=0.5)
        frames_full = apply_indoor_visual_dr(frames_01, enabled=True, cfg=cfg_full, generator=torch.Generator().manual_seed(seed + 1))
        img_full = preprocess_camera_tensor(frames_full, vision_mode=vision_mode)
        k_full = actor.G(img_full)
        act_full = actor.forward_from_image(img_full, tel, depth_bins=depth_clear)

        clean_th = act_clean[:, 1]
        ceil_th = act_ceil[:, 1]
        full_th = act_full[:, 1]
        driving_mask = clean_th > 0.0
        n_drv = max(1, int(driving_mask.sum().item()))
        ceil_collapse = float(((ceil_th < -0.50) & driving_mask).sum().item()) / n_drv
        full_collapse = float(((full_th < -0.50) & driving_mask).sum().item()) / n_drv

        return {
            "checkpoint": os.path.basename(ckpt_path),
            "path": os.path.abspath(ckpt_path),
            "frame_source": os.path.basename(video_path) if (video_path and os.path.isfile(video_path)) else "synthetic_bright_usd",
            "num_frames": n,
            "mask_map_telemetry": bool(mask_map_telemetry),
            **slot_norms,
            "mirror_equiv_err": base["mirror_equiv_err"],
            "mu_neutral_steer": base["mu_neutral_steer"],
            "mu_neutral_throt": base["mu_neutral_throt"],
            "delta_turn_steer": base["delta_turn_steer"],
            "straight_token_span": base["straight_token_span"],
            "mu_stop_throt": base["mu_stop_throt"],
            "mu_depth_obs_throt": base.get("mu_depth_obs_throt"),
            "delta_depth_throt": base.get("delta_depth_throt"),
            "clean_mean_throt": round(float(clean_th.mean().item()), 4),
            "ceil_mean_throt": round(float(ceil_th.mean().item()), 4),
            "ceil_min_throt": round(float(ceil_th.min().item()), 4),
            "ceil_delta_throt": round(float((ceil_th - clean_th).mean().item()), 4),
            "ceil_collapse_rate": round(ceil_collapse, 4),
            "ceil_max_dk": round(float((k_ceil - k_clean).abs().max().item()), 4),
            "indoor_mean_throt": round(float(full_th.mean().item()), 4),
            "indoor_min_throt": round(float(full_th.min().item()), 4),
            "indoor_delta_throt": round(float((full_th - clean_th).mean().item()), 4),
            "indoor_collapse_rate": round(full_collapse, 4),
            "indoor_max_dk": round(float((k_full - k_clean).abs().max().item()), 4),
        }
    finally:
        if prev_mask is None:
            os.environ.pop("ARCPRO_MASK_MAP_TELEMETRY", None)
        else:
            os.environ["ARCPRO_MASK_MAP_TELEMETRY"] = prev_mask


def _step_sort_key(path: str) -> tuple[int, str]:
    m = re.search(r"agent_(\d+)\.pt$", os.path.basename(path))
    return (int(m.group(1)) if m else 10**12, os.path.basename(path))


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Pure-CPU M010 Indoor Sim-to-Real Checkpoint Auditor.")
    p.add_argument("checkpoints", nargs="+", help="Checkpoint file(s) or checkpoint directory.")
    p.add_argument("--video", type=str, default="", help="Optional USD rollout MP4 (e.g. demo_0_front_cam.mp4).")
    p.add_argument("--num_frames", type=int, default=16)
    p.add_argument("--vision_mode", type=str, choices=["rgb", "yuv"], default="rgb")
    p.add_argument("--no_mask_map_telemetry", action="store_true", default=False)
    p.add_argument("--json", action="store_true", default=False)
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    paths: list[str] = []
    for item in args.checkpoints:
        if os.path.isdir(item):
            pts = sorted(glob.glob(os.path.join(item, "agent_*.pt")), key=_step_sort_key)
            paths.extend(pts)
        else:
            paths.append(item)
    results = [
        evaluate_indoor_checkpoint(
            p,
            vision_mode=args.vision_mode,
            video_path=args.video,
            num_frames=args.num_frames,
            mask_map_telemetry=not args.no_mask_map_telemetry,
        )
        for p in paths
    ]
    if args.json:
        print(json.dumps(results, indent=2))
        return 0
    hdr = f"{'Checkpoint':<18} {'s7_L2':>6} {'s10_L2':>6} {'EqErr':>6} {'dTurn':>6} {'dDepTh':>7} {'ClnTh':>6} {'CeilTh':>7} {'IndTh':>7} {'Col%':>5} {'max|dk|':>7}"
    print(hdr)
    print("-" * len(hdr))
    for r in results:
        ddep = f"{r['delta_depth_throt']:+.3f}" if r["delta_depth_throt"] is not None else "  n/a "
        print(
            f"{r['checkpoint']:<18} {r['slot_7_l2']:6.2f} {r['slot_10_l2']:6.2f} {r['mirror_equiv_err']:6.4f} "
            f"{r['delta_turn_steer']:+6.3f} {ddep:>7} {r['clean_mean_throt']:+6.3f} "
            f"{r['ceil_mean_throt']:+7.3f} {r['indoor_mean_throt']:+7.3f} "
            f"{100.0 * r['indoor_collapse_rate']:5.1f} {r['indoor_max_dk']:7.4f}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
