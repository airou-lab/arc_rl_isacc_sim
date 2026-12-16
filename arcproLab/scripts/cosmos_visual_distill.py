#!/usr/bin/env python3
"""Offline Visual Distillation Trainer for Cosmos-Transfer2.5 Augmented Rollouts (M010).

Adapts `ARCProActor`'s visual keypoint frontend (`spatial_conv`, 16,416 params) — and
optionally `policy_head` with reduced LR — so Cosmos-translated indoor/weather RGB frames
produce identical Spatial Softmax 2D keypoints (`G(I)`) and actions to the converged USD
teacher while preserving exact bilateral mirror equivariance (`mirror_equiv_err == 0.0`).

CRITICAL: Zero top-level `isaaclab`, `omni`, `pxr`, or `h5py` imports.
"""

from __future__ import annotations

import argparse
import copy
import json
import os
import sys
from dataclasses import asdict, dataclass
from typing import Any, Sequence

import cv2
import gymnasium as gym
import numpy as np
import torch
import torch.nn.functional as F

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ARCPRO_LAB_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
ROOT_DIR = os.path.abspath(os.path.join(ARCPRO_LAB_DIR, ".."))
for _p in (ROOT_DIR, ARCPRO_LAB_DIR, SCRIPT_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from arcproLab.agents.skrl_models import (  # noqa: E402
    ARCProActor,
    ACTION_MIRROR_SIGNS,
    TELEMETRY_DIM,
    TELEMETRY_MIRROR_SIGNS,
    preprocess_camera_tensor,
)
from arcproLab.agents.telemetry_ppo import compute_gaussian_kl_anchor_loss  # noqa: E402
from arcproLab.mdp.depth_corridor import DepthCorridorConfig, DepthCorridorSlicer  # noqa: E402
from arcproLab.mdp.indoor_sim2real_dr import INDOOR_EXTRA_MASKED_TELEMETRY_INDICES  # noqa: E402


@dataclass(frozen=True)
class DistillConfig:
    """Hyperparameters for equivariant Cosmos visual distillation."""

    epochs: int = 12
    batch_size: int = 32
    lr: float = 3e-4
    head_lr_scale: float = 0.1
    weight_decay: float = 1e-4
    freeze_policy_head: bool = True
    keypoint_align_weight: float = 2.0
    action_bc_weight: float = 1.0
    sym_weight: float = 0.5
    kl_weight: float = 0.05
    grad_clip: float = 1.0
    mask_map_telemetry: bool = True
    vision_mode: str = "rgb"
    seed: int = 42


def _decode_mp4_rgb_01(video_path: str, max_frames: int = 0) -> torch.Tensor:
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        raise FileNotFoundError(f"Could not open MP4 video: {video_path}")
    frames: list[np.ndarray] = []
    try:
        while True:
            ok, bgr = cap.read()
            if not ok or bgr is None:
                break
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            if rgb.shape[0] != 224 or rgb.shape[1] != 224:
                rgb = cv2.resize(rgb, (224, 224), interpolation=cv2.INTER_AREA)
            frames.append(rgb.astype(np.float32) * (1.0 / 255.0))
            if max_frames > 0 and len(frames) >= max_frames:
                break
    finally:
        cap.release()
    if not frames:
        raise RuntimeError(f"Decoded 0 frames from {video_path}")
    return torch.from_numpy(np.stack(frames, axis=0)).permute(0, 3, 1, 2).contiguous()


def load_paired_distill_dataset(
    cosmos_mp4_path: str,
    *,
    source_hdf5_path: str = "",
    source_mp4_path: str = "",
    demo_index: int = 0,
    agent_index: int = 0,
    depth_bins: int = 32,
    max_frames: int = 0,
    h5py_mod: Any = None,
) -> dict[str, torch.Tensor]:
    """Load paired `(aug_rgb, clean_rgb, telemetry, depth_bins)` tensors in float32 `[0, 1]`."""
    aug_rgb = _decode_mp4_rgb_01(cosmos_mp4_path, max_frames=max_frames)
    n_aug = int(aug_rgb.shape[0])

    if source_hdf5_path:
        if h5py_mod is None:
            import h5py as h5py_mod  # type: ignore[no-redef]
        pref = "" if int(agent_index) == 0 else f"agent_{int(agent_index)}_"
        rgb_key, dep_key = f"{pref}front_cam", f"{pref}front_cam_depth"
        with h5py_mod.File(source_hdf5_path, "r") as h5f:
            obs_g = h5f[f"data/demo_{int(demo_index)}/obs"]
            raw_clean = np.asarray(obs_g[rgb_key][:n_aug])
            n_t = min(n_aug, int(raw_clean.shape[0]))
            clean_np = np.stack(
                [cv2.resize(f[..., :3], (224, 224), interpolation=cv2.INTER_AREA) if f.shape[:2] != (224, 224) else f[..., :3] for f in raw_clean[:n_t]],
                axis=0,
            ).astype(np.float32)
            if clean_np.max() > 1.5:
                clean_np *= 1.0 / 255.0
            clean_rgb = torch.from_numpy(clean_np).permute(0, 3, 1, 2).contiguous()

            if "telemetry" in obs_g:
                tel_raw = np.asarray(obs_g["telemetry"][:n_t], dtype=np.float32)
                if tel_raw.ndim == 3:
                    tel_raw = tel_raw[:, min(int(agent_index), tel_raw.shape[1] - 1), :]
                telemetry = torch.from_numpy(tel_raw[:, :TELEMETRY_DIM].copy())
            else:
                telemetry = torch.zeros((n_t, TELEMETRY_DIM), dtype=torch.float32)
                telemetry[:, 1] = 1.0
                telemetry[:, 3] = 0.45

            if depth_bins > 0 and dep_key in obs_g:
                dep_raw = np.asarray(obs_g[dep_key][:n_t], dtype=np.float32)
                slicer = DepthCorridorSlicer(cfg=DepthCorridorConfig(num_bins=int(depth_bins))).eval()
                with torch.no_grad():
                    depth_t = slicer(torch.from_numpy(dep_raw), training=False).to(dtype=torch.float32)
            else:
                depth_t = torch.zeros((n_t, max(0, int(depth_bins))), dtype=torch.float32)
        return {"aug_rgb": aug_rgb[:n_t], "clean_rgb": clean_rgb, "telemetry": telemetry, "depth_bins": depth_t}

    if source_mp4_path:
        clean_rgb = _decode_mp4_rgb_01(source_mp4_path, max_frames=n_aug)
    else:
        clean_rgb = aug_rgb.clone()
    n_t = min(n_aug, int(clean_rgb.shape[0]))
    telemetry = torch.zeros((n_t, TELEMETRY_DIM), dtype=torch.float32)
    telemetry[:, 1] = 1.0
    telemetry[:, 3] = 0.45
    depth_t = torch.zeros((n_t, max(0, int(depth_bins))), dtype=torch.float32)
    return {"aug_rgb": aug_rgb[:n_t], "clean_rgb": clean_rgb[:n_t], "telemetry": telemetry, "depth_bins": depth_t}


def _load_ckpt_dict(ckpt_path: str, device: str) -> tuple[dict[str, Any], dict[str, torch.Tensor], int]:
    ckpt = torch.load(ckpt_path, map_location=device, weights_only=False)
    if isinstance(ckpt, dict) and "policy" in ckpt and isinstance(ckpt["policy"], dict):
        sd = ckpt["policy"]
        container = copy.deepcopy(ckpt)
    elif isinstance(ckpt, dict) and isinstance(ckpt.get("models"), dict) and isinstance(ckpt["models"].get("policy"), dict):
        sd = ckpt["models"]["policy"]
        container = copy.deepcopy(ckpt)
    else:
        sd = ckpt if isinstance(ckpt, dict) else {}
        container = {"policy": copy.deepcopy(sd)}
    w0 = sd.get("policy_head.0.weight")
    depth_bins = max(0, int(w0.shape[1]) - (64 + TELEMETRY_DIM)) if isinstance(w0, torch.Tensor) and w0.ndim == 2 else 0
    return container, sd, depth_bins


def _build_actor(sd: dict[str, torch.Tensor], depth_bins: int, vision_mode: str, device: str) -> ARCProActor:
    obs_sp = gym.spaces.Box(low=-float("inf"), high=float("inf"), shape=(25088 + TELEMETRY_DIM + depth_bins,))
    act_sp = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,))
    actor = ARCProActor(obs_sp, act_sp, device=device, equivariant=True, vision_mode=vision_mode, depth_bins=depth_bins).to(device)
    actor.load_state_dict(sd, strict=False)
    return actor


def _precompute_resnet_pair(actor: ARCProActor, img_norm: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
    """Run frozen ResNet-18 once on `(img, flip(img))` so distillation epochs train in milliseconds."""
    backbone = actor.resnet_backbone
    with torch.no_grad():
        f_pos = backbone(img_norm)
        f_neg = backbone(torch.flip(img_norm, dims=[-1]))
    return f_pos, f_neg


def _keypoints_from_pair(actor: ARCProActor, feat_pos: torch.Tensor, feat_neg: torch.Tensor) -> torch.Tensor:
    v_pos = actor.relu(actor.spatial_conv(feat_pos))
    v_neg = actor.relu(actor.spatial_conv(feat_neg))
    k_pos = actor.spatial_softmax(v_pos)
    k_neg = actor.spatial_softmax(v_neg)
    parity = actor.spatial_parity.to(device=k_pos.device, dtype=k_pos.dtype)
    return 0.5 * (k_pos + parity * k_neg)


def distill_actor_from_tensors(
    teacher_ckpt_path: str,
    aug_rgb_01: torch.Tensor,
    clean_rgb_01: torch.Tensor,
    telemetry: torch.Tensor,
    depth_bins_t: torch.Tensor | None = None,
    cfg: DistillConfig | None = None,
    *,
    output_ckpt_path: str = "",
    device: str = "cpu",
) -> dict[str, Any]:
    """Distill `ARCProActor` visual frontend from paired clean USD + Cosmos RGB tensors."""
    c = cfg if cfg is not None else DistillConfig()
    torch.manual_seed(int(c.seed))
    np.random.seed(int(c.seed))

    prev_mask = os.environ.get("ARCPRO_MASK_MAP_TELEMETRY")
    try:
        if c.mask_map_telemetry:
            os.environ["ARCPRO_MASK_MAP_TELEMETRY"] = "1"
        container, sd, depth_bins = _load_ckpt_dict(teacher_ckpt_path, device)
        teacher = _build_actor(sd, depth_bins, c.vision_mode, device)
        student = _build_actor(sd, depth_bins, c.vision_mode, device)
        teacher.eval()
        for p in teacher.parameters():
            p.requires_grad_(False)

        if c.mask_map_telemetry:
            with torch.no_grad():
                for slot in INDOOR_EXTRA_MASKED_TELEMETRY_INDICES:
                    col = 64 + slot
                    if student.policy_head[0].weight.shape[1] > col:
                        student.policy_head[0].weight.data[:, col].zero_()

        param_groups: list[dict[str, Any]] = [{"params": list(student.spatial_conv.parameters()), "lr": float(c.lr)}]
        if c.freeze_policy_head:
            for p in student.policy_head.parameters():
                p.requires_grad_(False)
            student.log_std_parameter.requires_grad_(False)
        else:
            param_groups.append({"params": list(student.policy_head.parameters()), "lr": float(c.lr) * float(c.head_lr_scale)})
            student.log_std_parameter.requires_grad_(False)

        optimizer = torch.optim.AdamW(param_groups, weight_decay=float(c.weight_decay))
        aug_norm = preprocess_camera_tensor(aug_rgb_01.to(device), vision_mode=c.vision_mode)
        clean_norm = preprocess_camera_tensor(clean_rgb_01.to(device), vision_mode=c.vision_mode)
        tel_dev = telemetry.to(device=device, dtype=torch.float32)
        tel_m = student._mask_actor_telemetry(tel_dev)
        dep_dev = (
            depth_bins_t.to(device=device, dtype=torch.float32)[:, :depth_bins]
            if (depth_bins > 0 and depth_bins_t is not None and depth_bins_t.shape[1] >= depth_bins)
            else (torch.zeros((aug_norm.shape[0], depth_bins), device=device, dtype=torch.float32) if depth_bins > 0 else None)
        )

        # Frozen ResNet-18 features are constant across epochs; precompute once for 20x faster CPU/GPU distillation
        aug_fpos, aug_fneg = _precompute_resnet_pair(student, aug_norm)
        cln_fpos, cln_fneg = _precompute_resnet_pair(teacher, clean_norm)
        with torch.no_grad():
            k_tgt = _keypoints_from_pair(teacher, cln_fpos, cln_fneg)
            mu_tgt, _, _ = teacher._forward_equivariant_head(k_tgt, tel_m, dep_dev)
            ls_tgt = teacher.get_log_std().detach()

            k_pre = _keypoints_from_pair(student, aug_fpos, aug_fneg)
            mu_pre, _, _ = student._forward_equivariant_head(k_pre, tel_m, dep_dev)
            pre_kp_mse = float(F.mse_loss(k_pre, k_tgt).item())
            pre_max_dk = float((k_pre - k_tgt).abs().max().item())
            pre_act_mse = float(F.mse_loss(mu_pre, mu_tgt).item())

        n_samples = int(aug_norm.shape[0])
        bs = max(1, min(int(c.batch_size), n_samples))
        act_signs = torch.tensor(ACTION_MIRROR_SIGNS, device=device, dtype=torch.float32)
        history: list[dict[str, float]] = []

        student.train()
        for ep in range(max(1, int(c.epochs))):
            perm = torch.randperm(n_samples, device=device)
            ep_loss, ep_kp, ep_bc, steps = 0.0, 0.0, 0.0, 0
            for start in range(0, n_samples, bs):
                idx = perm[start : start + bs]
                dep_b = dep_dev[idx] if dep_dev is not None else None
                k_s = _keypoints_from_pair(student, aug_fpos[idx], aug_fneg[idx])
                mu_s, raw_pos, raw_neg = student._forward_equivariant_head(k_s, tel_m[idx], dep_b)
                l_kp = F.mse_loss(k_s, k_tgt[idx])
                l_bc = F.mse_loss(mu_s, mu_tgt[idx])
                l_sym = F.mse_loss(raw_neg, act_signs * raw_pos)
                l_kl = compute_gaussian_kl_anchor_loss(mu_s, student.get_log_std(), mu_tgt[idx], ls_tgt)
                loss = c.keypoint_align_weight * l_kp + c.action_bc_weight * l_bc + c.sym_weight * l_sym + c.kl_weight * l_kl

                optimizer.zero_grad(set_to_none=True)
                loss.backward()
                torch.nn.utils.clip_grad_norm_(student.parameters(), float(c.grad_clip))
                optimizer.step()
                if c.mask_map_telemetry and not c.freeze_policy_head:
                    with torch.no_grad():
                        for slot in INDOOR_EXTRA_MASKED_TELEMETRY_INDICES:
                            col = 64 + slot
                            if student.policy_head[0].weight.shape[1] > col:
                                student.policy_head[0].weight.data[:, col].zero_()
                ep_loss += float(loss.item())
                ep_kp += float(l_kp.item())
                ep_bc += float(l_bc.item())
                steps += 1
            history.append({"epoch": ep + 1, "loss": round(ep_loss / steps, 6), "kp_mse": round(ep_kp / steps, 6), "bc_mse": round(ep_bc / steps, 6)})

        student.eval()
        with torch.no_grad():
            k_post = _keypoints_from_pair(student, aug_fpos, aug_fneg)
            mu_post, _, _ = student._forward_equivariant_head(k_post, tel_m, dep_dev)
            post_kp_mse = float(F.mse_loss(k_post, k_tgt).item())
            post_max_dk = float((k_post - k_tgt).abs().max().item())
            post_act_mse = float(F.mse_loss(mu_post, mu_tgt).item())
            # Exact mirror equivariance verification on first sample
            t0 = tel_m[:1]
            t_signs = torch.tensor(TELEMETRY_MIRROR_SIGNS, device=device, dtype=torch.float32)
            d0 = dep_dev[:1] if dep_dev is not None else None
            d0_flip = torch.flip(d0, dims=[-1]) if d0 is not None else None
            m0 = student.forward_from_image(aug_norm[:1], t0, depth_bins=d0)
            m0_flip = student.forward_from_image(torch.flip(aug_norm[:1], dims=[-1]), t0 * t_signs, depth_bins=d0_flip)
            equiv_err = float((m0_flip - act_signs * m0).abs().max().item())

        metrics: dict[str, Any] = {
            "teacher_ckpt": os.path.abspath(teacher_ckpt_path),
            "num_samples": n_samples,
            "depth_bins": int(depth_bins),
            "freeze_policy_head": bool(c.freeze_policy_head),
            "pre_kp_mse": round(pre_kp_mse, 6),
            "post_kp_mse": round(post_kp_mse, 6),
            "pre_max_dk": round(pre_max_dk, 6),
            "post_max_dk": round(post_max_dk, 6),
            "pre_action_mse": round(pre_act_mse, 6),
            "post_action_mse": round(post_act_mse, 6),
            "mirror_equiv_err": round(equiv_err, 6),
            "history": history,
        }
        if output_ckpt_path:
            out_sd = {k: v.detach().cpu() for k, v in student.state_dict().items()}
            if "policy" in container:
                container["policy"] = out_sd
            elif isinstance(container.get("models"), dict) and "policy" in container["models"]:
                container["models"]["policy"] = out_sd
            else:
                container["policy"] = out_sd
            container["cosmos_distill_meta"] = {"config": asdict(c), "metrics": metrics}
            os.makedirs(os.path.dirname(os.path.abspath(output_ckpt_path)), exist_ok=True)
            torch.save(container, output_ckpt_path)
            metrics["output_ckpt"] = os.path.abspath(output_ckpt_path)
        return metrics
    finally:
        if prev_mask is None:
            os.environ.pop("ARCPRO_MASK_MAP_TELEMETRY", None)
        else:
            os.environ["ARCPRO_MASK_MAP_TELEMETRY"] = prev_mask


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Offline equivariant Cosmos visual distillation for ARCProActor.")
    p.add_argument("--teacher_ckpt", type=str, required=True)
    p.add_argument("--cosmos_mp4", type=str, required=True, help="Cosmos-Transfer augmented RGB MP4.")
    p.add_argument("--source_hdf5", type=str, default="", help="Source IsaacLab Cosmos HDF5 with clean RGB, depth & telemetry.")
    p.add_argument("--source_mp4", type=str, default="", help="Optional clean USD RGB MP4 when source HDF5 is absent.")
    p.add_argument("--output_ckpt", type=str, required=True)
    p.add_argument("--demo_index", type=int, default=0)
    p.add_argument("--agent_index", type=int, default=0)
    p.add_argument("--max_frames", type=int, default=0)
    p.add_argument("--epochs", type=int, default=12)
    p.add_argument("--batch_size", type=int, default=32)
    p.add_argument("--lr", type=float, default=3e-4)
    p.add_argument("--unfreeze_head", action="store_true", default=False)
    p.add_argument("--no_mask_map_telemetry", action="store_true", default=False)
    p.add_argument("--vision_mode", type=str, choices=["rgb", "yuv"], default="rgb")
    p.add_argument("--device", type=str, default="cpu")
    return p


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    _, _, depth_bins = _load_ckpt_dict(args.teacher_ckpt, "cpu")
    ds = load_paired_distill_dataset(
        args.cosmos_mp4,
        source_hdf5_path=args.source_hdf5,
        source_mp4_path=args.source_mp4,
        demo_index=args.demo_index,
        agent_index=args.agent_index,
        depth_bins=depth_bins,
        max_frames=args.max_frames,
    )
    cfg = DistillConfig(
        epochs=args.epochs,
        batch_size=args.batch_size,
        lr=args.lr,
        freeze_policy_head=not args.unfreeze_head,
        mask_map_telemetry=not args.no_mask_map_telemetry,
        vision_mode=args.vision_mode,
    )
    metrics = distill_actor_from_tensors(
        args.teacher_ckpt,
        ds["aug_rgb"],
        ds["clean_rgb"],
        ds["telemetry"],
        ds["depth_bins"],
        cfg,
        output_ckpt_path=args.output_ckpt,
        device=args.device,
    )
    print(json.dumps({k: v for k, v in metrics.items() if k != "history"}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
