#!/usr/bin/env python3
"""End-to-End ONNX / TensorRT Exporter for Equivariant `ARCProActor` (Milestone M010 Jetson Deploy).

Exports a single self-contained ONNX graph combining:
  - In-graph ImageNet RGB (or BT.601 YUV) normalization on float32 `[0, 1]` `(B, 3, 224, 224)` RGB
  - Frozen ImageNet ResNet-18 backbone (`conv1..layer4`)
  - Exact bilateral mirror-equivariant Spatial Softmax keypoint frontend `G(I)`
  - Hard-wired Actor telemetry masking (zeroing privileged slots `(5, 6, 8, 9, 11)` plus
    indoor unmapped slots `(7, 10)` when `--mask_map_telemetry` is active)
  - Exact mirror-equivariant `policy_head` (`108D` with 32 depth bins or `76D` without depth)

CRITICAL: Zero top-level `isaaclab`, `omni`, `pxr`, or `onnx` imports.
Run ONNX export via `/home/arika/IsaacLab/_isaac_sim/python.sh` (which bundles `onnx`) or any venv with `onnx`.
"""

from __future__ import annotations

import argparse
import json
import os
import shlex
import sys
from typing import Any, Sequence

import gymnasium as gym
import numpy as np
import torch
import torch.nn as nn

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ARCPRO_LAB_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
ROOT_DIR = os.path.abspath(os.path.join(ARCPRO_LAB_DIR, ".."))
for _p in (ROOT_DIR, ARCPRO_LAB_DIR, SCRIPT_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from arcproLab.agents.skrl_models import (  # noqa: E402
    ACTION_MIRROR_SIGNS,
    ACTOR_MASKED_TELEMETRY_INDICES,
    ARCProActor,
    BT601_YUV_MATRIX,
    IMAGENET_MEAN,
    IMAGENET_STD,
    TELEMETRY_DIM,
    TELEMETRY_MIRROR_SIGNS,
    YUV_MEAN,
    YUV_STD,
    load_resnet18_backbone,
    preprocess_camera_tensor,
)
from arcproLab.mdp.indoor_sim2real_dr import INDOOR_EXTRA_MASKED_TELEMETRY_INDICES  # noqa: E402

PHYSICAL_KINEMATICS_META: dict[str, float] = {
    "wheelbase_m": 0.33,
    "track_width_m": 0.28,
    "max_steering_angle_rad": 0.68,
    "wheel_radius_m": 0.05,
    "drive_scale_rad_s": 20.0,
    "drive_offset_rad_s": 20.0,
    "max_wheel_vel_rad_s": 40.0,
    "max_speed_mps_sim": 2.0,
}


def extract_policy_state_dict(ckpt_path: str) -> tuple[dict[str, torch.Tensor], int]:
    """Load policy state dict from an SKRL checkpoint and infer `depth_bins`."""
    ckpt = torch.load(ckpt_path, map_location="cpu", weights_only=False)
    if isinstance(ckpt, dict) and "policy" in ckpt and isinstance(ckpt["policy"], dict):
        sd = ckpt["policy"]
    elif isinstance(ckpt, dict) and isinstance(ckpt.get("models"), dict) and isinstance(ckpt["models"].get("policy"), dict):
        sd = ckpt["models"]["policy"]
    else:
        sd = ckpt if isinstance(ckpt, dict) else {}
    w0 = sd.get("policy_head.0.weight")
    depth_bins = max(0, int(w0.shape[1]) - (64 + TELEMETRY_DIM)) if isinstance(w0, torch.Tensor) and w0.ndim == 2 else 0
    return sd, depth_bins


class ARCProDeployModule(nn.Module):
    """Self-contained ONNX/TensorRT-friendly wrapper around ResNet-18 + equivariant `ARCProActor`."""

    def __init__(
        self,
        actor: ARCProActor,
        *,
        vision_mode: str = "rgb",
        mask_map_telemetry: bool = True,
        pretrained_backbone: bool = True,
    ) -> None:
        super().__init__()
        self.vision_mode = (vision_mode or "rgb").strip().lower()
        self.equivariant = bool(actor.equivariant)
        self.depth_bins = int(actor.depth_bins)
        self.mask_map_telemetry = bool(mask_map_telemetry)

        self.backbone = load_resnet18_backbone(device="cpu", pretrained=pretrained_backbone)
        self.spatial_conv = actor.spatial_conv
        self.spatial_softmax = actor.spatial_softmax
        self.relu = nn.ReLU()
        self.policy_head = actor.policy_head

        if self.vision_mode == "rgb":
            self.register_buffer("img_mean", torch.tensor(IMAGENET_MEAN, dtype=torch.float32).view(1, 3, 1, 1))
            self.register_buffer("img_std", torch.tensor(IMAGENET_STD, dtype=torch.float32).view(1, 3, 1, 1))
            self.register_buffer("yuv_mat", torch.eye(3, dtype=torch.float32))
        elif self.vision_mode == "yuv":
            self.register_buffer("img_mean", torch.tensor(YUV_MEAN, dtype=torch.float32).view(1, 3, 1, 1))
            self.register_buffer("img_std", torch.tensor(YUV_STD, dtype=torch.float32).view(1, 3, 1, 1))
            self.register_buffer("yuv_mat", torch.tensor(BT601_YUV_MATRIX, dtype=torch.float32))
        else:
            raise ValueError(f"Unsupported vision_mode '{vision_mode}'")

        masked = set(ACTOR_MASKED_TELEMETRY_INDICES)
        if self.mask_map_telemetry:
            masked.update(INDOOR_EXTRA_MASKED_TELEMETRY_INDICES)
        tel_mask = torch.ones((1, TELEMETRY_DIM), dtype=torch.float32)
        for idx in sorted(masked):
            if 0 <= idx < TELEMETRY_DIM:
                tel_mask[0, idx] = 0.0
        self.register_buffer("telemetry_mask", tel_mask)
        self.register_buffer("spatial_parity", torch.tensor([-1.0, 1.0] * int(actor.num_keypoints), dtype=torch.float32))
        self.register_buffer("telemetry_mirror_signs", torch.tensor(TELEMETRY_MIRROR_SIGNS, dtype=torch.float32))
        self.register_buffer("action_mirror_signs", torch.tensor(ACTION_MIRROR_SIGNS, dtype=torch.float32))
        self.eval()

    def _normalize_rgb(self, rgb_01: torch.Tensor) -> torch.Tensor:
        if self.vision_mode == "yuv":
            # Static matmul for ONNX compatibility (avoids einsum lowering edge cases in older TensorRT)
            b, _, h, w = rgb_01.shape
            flat = rgb_01.reshape(b, 3, h * w)
            rgb_01 = torch.matmul(self.yuv_mat, flat).reshape(b, 3, h, w)
        return (rgb_01 - self.img_mean) / self.img_std

    def forward(
        self,
        rgb_01: torch.Tensor,
        telemetry: torch.Tensor,
        depth_bins: torch.Tensor | None = None,
    ) -> torch.Tensor:
        """Compute deterministic `[steer_norm, drive_norm]` in `[-1, 1]` from onboard inputs only."""
        img = self._normalize_rgb(rgb_01)
        tel_m = telemetry * self.telemetry_mask
        if self.equivariant:
            img_flip = torch.flip(img, dims=[-1])
            f_pos = self.backbone(img)
            f_neg = self.backbone(img_flip)
            k_pos = self.spatial_softmax(self.relu(self.spatial_conv(f_pos)))
            k_neg = self.spatial_softmax(self.relu(self.spatial_conv(f_neg)))
            k = 0.5 * (k_pos + self.spatial_parity * k_neg)
        else:
            k = self.spatial_softmax(self.relu(self.spatial_conv(self.backbone(img))))

        if self.depth_bins > 0:
            if depth_bins is None:
                dep = torch.zeros((rgb_01.shape[0], self.depth_bins), device=rgb_01.device, dtype=rgb_01.dtype)
            else:
                dep = depth_bins[:, : self.depth_bins]
            feat_pos = torch.cat([k, tel_m, dep], dim=-1)
            raw_pos = self.policy_head(feat_pos)
            if self.equivariant:
                feat_neg = torch.cat([self.spatial_parity * k, self.telemetry_mirror_signs * tel_m, torch.flip(dep, dims=[-1])], dim=-1)
                raw_neg = self.policy_head(feat_neg)
                return torch.tanh(0.5 * (raw_pos + self.action_mirror_signs * raw_neg))
            return torch.tanh(raw_pos)

        feat_pos = torch.cat([k, tel_m], dim=-1)
        raw_pos = self.policy_head(feat_pos)
        if self.equivariant:
            feat_neg = torch.cat([self.spatial_parity * k, self.telemetry_mirror_signs * tel_m], dim=-1)
            raw_neg = self.policy_head(feat_neg)
            return torch.tanh(0.5 * (raw_pos + self.action_mirror_signs * raw_neg))
        return torch.tanh(raw_pos)


def build_deploy_module_from_checkpoint(
    ckpt_path: str,
    *,
    vision_mode: str = "rgb",
    mask_map_telemetry: bool = True,
    device: str = "cpu",
) -> tuple[ARCProDeployModule, ARCProActor, int]:
    """Instantiate `(deploy_module, ref_actor, depth_bins)` on `device` from a checkpoint."""
    sd, depth_bins = extract_policy_state_dict(ckpt_path)
    obs_sp = gym.spaces.Box(low=-float("inf"), high=float("inf"), shape=(25088 + TELEMETRY_DIM + depth_bins,))
    act_sp = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,))
    actor = ARCProActor(obs_sp, act_sp, device="cpu", equivariant=True, vision_mode=vision_mode, depth_bins=depth_bins)
    actor.load_state_dict(sd, strict=False)
    actor.eval()
    deploy = ARCProDeployModule(actor, vision_mode=vision_mode, mask_map_telemetry=mask_map_telemetry).to(device)
    deploy.eval()
    return deploy, actor.to(device), depth_bins


def build_trtexec_command(onnx_path: str, engine_path: str = "", fp16: bool = True) -> list[str]:
    """Build the Jetson Orin TensorRT `trtexec` compilation command for the exported ONNX graph."""
    eng = engine_path or (os.path.splitext(onnx_path)[0] + ("_fp16.engine" if fp16 else "_fp32.engine"))
    cmd = ["trtexec", f"--onnx={onnx_path}", f"--saveEngine={eng}"]
    if fp16:
        cmd.append("--fp16")
    return cmd


@torch.no_grad()
def verify_deploy_parity(
    deploy: ARCProDeployModule,
    ref_actor: ARCProActor,
    *,
    vision_mode: str = "rgb",
    mask_map_telemetry: bool = True,
) -> dict[str, float]:
    """Verify bit-level parity vs `ARCProActor`, mirror equivariance, and masked-slot invariance."""
    prev_mask = os.environ.get("ARCPRO_MASK_MAP_TELEMETRY")
    try:
        if mask_map_telemetry:
            os.environ["ARCPRO_MASK_MAP_TELEMETRY"] = "1"
        else:
            os.environ.pop("ARCPRO_MASK_MAP_TELEMETRY", None)
        gen = torch.Generator().manual_seed(17)
        rgb = torch.rand((2, 3, 224, 224), generator=gen, dtype=torch.float32)
        tel = torch.randn((2, TELEMETRY_DIM), generator=gen, dtype=torch.float32)
        dep = torch.rand((2, deploy.depth_bins), generator=gen, dtype=torch.float32) if deploy.depth_bins > 0 else None

        out_dep = deploy(rgb, tel, dep) if dep is not None else deploy(rgb, tel)
        out_ref = ref_actor.forward_from_image(preprocess_camera_tensor(rgb, vision_mode=vision_mode), tel, depth_bins=dep)
        parity_err = float((out_dep - out_ref).abs().max().item())

        # Mirror equivariance check
        tel_m = tel * deploy.telemetry_mirror_signs
        rgb_f = torch.flip(rgb, dims=[-1])
        dep_f = torch.flip(dep, dims=[-1]) if dep is not None else None
        out_f = deploy(rgb_f, tel_m, dep_f) if dep_f is not None else deploy(rgb_f, tel_m)
        equiv_err = float((out_f - deploy.action_mirror_signs * out_dep).abs().max().item())

        # Masked telemetry invariance check (perturbing privileged/unmapped slots must give 0.0 delta)
        tel_pert = tel.clone()
        for idx in ACTOR_MASKED_TELEMETRY_INDICES:
            tel_pert[:, idx] += 99.0
        if mask_map_telemetry:
            for idx in INDOOR_EXTRA_MASKED_TELEMETRY_INDICES:
                tel_pert[:, idx] += 99.0
        out_pert = deploy(rgb, tel_pert, dep) if dep is not None else deploy(rgb, tel_pert)
        mask_leak = float((out_pert - out_dep).abs().max().item())
        return {"pytorch_parity_err": parity_err, "mirror_equiv_err": equiv_err, "masked_slot_leak": mask_leak}
    finally:
        if prev_mask is None:
            os.environ.pop("ARCPRO_MASK_MAP_TELEMETRY", None)
        else:
            os.environ["ARCPRO_MASK_MAP_TELEMETRY"] = prev_mask


def export_checkpoint_to_onnx(
    ckpt_path: str,
    output_onnx_path: str,
    *,
    vision_mode: str = "rgb",
    mask_map_telemetry: bool = True,
    opset: int = 17,
    dynamic_batch: bool = False,
    trt_fp16: bool = True,
) -> dict[str, Any]:
    """Export `ARCProActor` checkpoint to ONNX + `<output>.meta.json` and run parity/checker validation."""
    deploy, ref_actor, depth_bins = build_deploy_module_from_checkpoint(
        ckpt_path, vision_mode=vision_mode, mask_map_telemetry=mask_map_telemetry, device="cpu",
    )
    parity = verify_deploy_parity(deploy, ref_actor, vision_mode=vision_mode, mask_map_telemetry=mask_map_telemetry)
    if parity["pytorch_parity_err"] > 1e-4 or parity["masked_slot_leak"] > 1e-6:
        raise RuntimeError(f"Deploy parity/masking verification failed before export: {parity}")

    os.makedirs(os.path.dirname(os.path.abspath(output_onnx_path)), exist_ok=True)
    dummy_rgb = torch.rand((1, 3, 224, 224), dtype=torch.float32)
    dummy_tel = torch.zeros((1, TELEMETRY_DIM), dtype=torch.float32)
    dummy_tel[:, 1] = 1.0
    if depth_bins > 0:
        dummy_dep = torch.zeros((1, depth_bins), dtype=torch.float32)
        inputs: tuple[torch.Tensor, ...] = (dummy_rgb, dummy_tel, dummy_dep)
        input_names = ["rgb_01", "telemetry", "depth_bins"]
    else:
        inputs = (dummy_rgb, dummy_tel)
        input_names = ["rgb_01", "telemetry"]
    dyn_axes = ({n: {0: "batch"} for n in input_names} | {"actions": {0: "batch"}}) if dynamic_batch else None

    export_kwargs: dict[str, Any] = {
        "input_names": input_names, "output_names": ["actions"],
        "opset_version": int(opset), "do_constant_folding": True,
    }
    if dyn_axes is not None:
        export_kwargs["dynamic_axes"] = dyn_axes
    try:
        torch.onnx.export(deploy, inputs, output_onnx_path, dynamo=False, **export_kwargs)
    except TypeError:
        torch.onnx.export(deploy, inputs, output_onnx_path, **export_kwargs)

    onnx_checked = False
    try:
        import onnx  # type: ignore[import-not-found]

        onnx.checker.check_model(output_onnx_path)
        onnx_checked = True
    except ImportError:
        pass

    ort_parity_err: float | None = None
    try:
        import onnxruntime as ort  # type: ignore[import-not-found]

        sess = ort.InferenceSession(output_onnx_path, providers=["CPUExecutionProvider"])
        ort_in = {name: arr.numpy() for name, arr in zip(input_names, inputs)}
        ort_out = sess.run(["actions"], ort_in)[0]
        with torch.no_grad():
            pt_out = deploy(*inputs).numpy()
        ort_parity_err = float(np.max(np.abs(ort_out - pt_out)))
    except ImportError:
        pass

    masked_slots = sorted(set(ACTOR_MASKED_TELEMETRY_INDICES) | (set(INDOOR_EXTRA_MASKED_TELEMETRY_INDICES) if mask_map_telemetry else set()))
    trt_cmd = build_trtexec_command(output_onnx_path, fp16=trt_fp16)
    meta = {
        "checkpoint": os.path.abspath(ckpt_path),
        "onnx_path": os.path.abspath(output_onnx_path),
        "onnx_bytes": os.path.getsize(output_onnx_path),
        "opset_version": int(opset),
        "vision_mode": vision_mode,
        "equivariant": True,
        "depth_bins": int(depth_bins),
        "mask_map_telemetry": bool(mask_map_telemetry),
        "masked_telemetry_indices": masked_slots,
        "input_names": input_names,
        "output_names": ["actions"],
        "kinematics": PHYSICAL_KINEMATICS_META,
        "onnx_checker_passed": onnx_checked,
        "ort_parity_err": ort_parity_err,
        **parity,
        "trtexec_cmd": shlex.join(trt_cmd),
    }
    meta_path = os.path.splitext(output_onnx_path)[0] + ".meta.json"
    with open(meta_path, "w", encoding="utf-8") as fp:
        json.dump(meta, fp, indent=2)
    meta["meta_path"] = os.path.abspath(meta_path)
    return meta


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Export equivariant ARCProActor checkpoint to ONNX for Jetson TensorRT.")
    p.add_argument("--checkpoint", type=str, required=True)
    p.add_argument("--output", type=str, required=True, help="Output .onnx file path.")
    p.add_argument("--vision_mode", type=str, choices=["rgb", "yuv"], default="rgb")
    p.add_argument("--opset", type=int, default=17)
    p.add_argument("--dynamic_batch", action="store_true", default=False)
    p.add_argument("--no_mask_map_telemetry", action="store_true", default=False)
    p.add_argument("--fp32", action="store_true", default=False)
    return p


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    meta = export_checkpoint_to_onnx(
        args.checkpoint, args.output,
        vision_mode=args.vision_mode, mask_map_telemetry=not args.no_mask_map_telemetry,
        opset=args.opset, dynamic_batch=args.dynamic_batch, trt_fp16=not args.fp32,
    )
    print(json.dumps(meta, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
