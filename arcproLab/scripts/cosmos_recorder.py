"""Single-Agent & MARL Multimodal Cosmos / HDF5 Rollout Recorder (Milestone M005.5 Phase 03)."""

from __future__ import annotations

import argparse
import contextlib
import json
import os
import sys
import traceback
from collections.abc import Sequence
from typing import Any

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ARCPRO_LAB_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
ROOT_DIR = os.path.abspath(os.path.join(ARCPRO_LAB_DIR, ".."))

COSMOS_CAMERA_DATA_TYPES: tuple[str, ...] = ("rgb", "distance_to_image_plane", "normals", "semantic_segmentation")
DEFAULT_OUTPUT_PATH = "logs/cosmos_demos/arcpro_cosmos_demo.hdf5"
_LIGHT_SOURCE = np.array([0.0, 0.0, 1.0], dtype=np.float64)


def build_arg_parser(include_app_launcher: bool = True) -> argparse.ArgumentParser:
    """Build pure-CPU CLI parser for single-agent and MARL Cosmos HDF5 recording."""
    p = argparse.ArgumentParser(description="Record multimodal Cosmos HDF5 demonstrations for ARCPro.")
    p.add_argument("--mode", type=str, choices=["single", "marl"], default="marl")
    p.add_argument("--checkpoint", type=str, required=False, default=None)
    p.add_argument("--output", type=str, default=DEFAULT_OUTPUT_PATH)
    p.add_argument("--num_demos", "--num-demos", dest="num_demos", type=int, default=1)
    p.add_argument("--steps", type=int, default=200)
    p.add_argument("--num_agents", "--num-agents", dest="num_agents", type=int, choices=[2, 3], default=3)
    p.add_argument("--marl_stage", "--marl-stage", dest="marl_stage", type=int, choices=[1, 2, 3], default=3)
    p.add_argument("--unarbitrated", action="store_true", default=False)
    p.add_argument("--enable_light_dr", "--enable-light-dr", dest="enable_light_dr", action="store_true", default=False)
    p.add_argument("--track_backend", "--track-backend", dest="track_backend", type=str, choices=["usd", "nurec"], default="usd")
    p.add_argument("--track_visual_usd", "--track-visual-usd", dest="track_visual_usd", type=str, default="")
    p.add_argument("--vision_mode", "--vision-mode", dest="vision_mode", type=str, choices=["rgb", "yuv"], default="rgb")
    p.add_argument("--headed", action="store_true", default=False)
    if include_app_launcher:
        try:
            from isaaclab.app import AppLauncher

            AppLauncher.add_app_launcher_args(p)
        except ImportError:
            p.add_argument("--headless", action="store_true", default=True)
            p.add_argument("--enable_cameras", action="store_true", default=True)
            p.add_argument("--device", type=str, default="cuda:0")
    return p


def _to_numpy(val: Any) -> np.ndarray:
    return np.asarray(val.detach().cpu().numpy() if hasattr(val, "detach") else val)


def _to_uint8_channels(arr: np.ndarray) -> np.ndarray:
    if np.issubdtype(arr.dtype, np.floating):
        f = np.nan_to_num(arr.astype(np.float32, copy=False), nan=0.0, posinf=1.0, neginf=0.0)
        if f.size > 0 and float(f.max()) <= 1.0 + 1e-4:
            f = f * 255.0
        return np.clip(f, 0.0, 255.0).astype(np.uint8)
    return arr if arr.dtype == np.uint8 else np.clip(arr, 0, 255).astype(np.uint8)


def _format_rgb_hw3(rgb: np.ndarray) -> np.ndarray:
    arr = np.asarray(rgb)
    return np.ascontiguousarray(_to_uint8_channels(arr[..., :3] if arr.ndim == 3 and arr.shape[-1] > 3 else arr))


def normalize_normals_to_01(normals: np.ndarray) -> np.ndarray:
    """Convert (..., 3) normals from [-1, 1] (or [0, 1]) into finite float32 [0.0, 1.0]."""
    arr = np.asarray(normals, dtype=np.float32)
    if arr.ndim >= 1 and arr.shape[-1] > 3:
        arr = arr[..., :3]
    arr = np.nan_to_num(arr, nan=0.0, posinf=1.0, neginf=-1.0)
    if arr.size > 0:
        vmin, vmax = float(arr.min()), float(arr.max())
        arr = arr * 0.5 + 0.5 if vmin < -1e-4 else (arr * (1.0 / 255.0) if vmax > 1.5 else arr)
    return np.clip(arr, 0.0, 1.0).astype(np.float32, copy=False)


def format_segmentation_rgba(seg: np.ndarray) -> np.ndarray:
    """Normalize segmentation frame (RGBA, RGB, float [0,1], or class-ID map) to (H, W, 4) uint8."""
    arr = np.asarray(seg)
    if arr.ndim == 3 and arr.shape[-1] == 1:
        arr = arr[..., 0]
    if arr.ndim == 2:
        ids = np.nan_to_num(arr, nan=0.0).astype(np.int64)
        nz = ids != 0
        rgba = np.full((*ids.shape, 4), 255, dtype=np.uint8)
        for ch, (mul, add) in enumerate(((67, 41), (131, 83), (197, 127))):
            rgba[..., ch] = np.where(nz, (ids * mul + add) & 255, 0).astype(np.uint8)
        return rgba
    if arr.ndim != 3 or arr.shape[-1] not in (3, 4):
        raise ValueError(f"Unsupported segmentation shape: {arr.shape}")
    u8 = _to_uint8_channels(arr)
    if u8.shape[-1] == 3:
        return np.concatenate((u8, np.full((*u8.shape[:2], 1), 255, dtype=np.uint8)), axis=-1)
    return np.ascontiguousarray(u8)


def compute_shaded_segmentation(seg_rgba: np.ndarray, normals_01: np.ndarray) -> np.ndarray:
    """Compute hdf5_to_mp4.py Lambertian shading (LIGHT_SOURCE=[0, 0, 1]) -> (..., 4) uint8."""
    raw = np.asarray(seg_rgba)
    seg = format_segmentation_rgba(raw) if raw.ndim <= 3 else np.clip(raw, 0, 255).astype(np.uint8, copy=False)
    shade = 0.5 + (normalize_normals_to_01(normals_01) * _LIGHT_SOURCE).sum(axis=-1) * 0.5
    shaded_rgb = np.clip(shade[..., None] * seg[..., :-1], 0.0, 255.0).astype(np.uint8)
    return np.concatenate((shaded_rgb, seg[..., -1:]), axis=-1)


def format_depth_hw1(depth: np.ndarray, max_depth: float = 10.0) -> np.ndarray:
    """Return finite float32 (H, W, 1) depth clipped to [0.0, max_depth]."""
    arr = np.asarray(depth, dtype=np.float32)
    if arr.ndim == 2:
        arr = arr[..., None]
    elif arr.ndim == 3 and arr.shape[0] == 1 and arr.shape[-1] != 1:
        arr = np.transpose(arr, (1, 2, 0))
    elif arr.ndim == 3 and arr.shape[-1] > 1:
        arr = arr[..., :1]
    elif arr.ndim != 3:
        raise ValueError(f"Unsupported depth shape: {arr.shape}")
    md = max(0.0, float(max_depth))
    return np.clip(np.nan_to_num(arr, nan=md, posinf=md, neginf=0.0), 0.0, md).astype(np.float32, copy=False)


def _create_dataset(group: Any, name: str, data: np.ndarray) -> Any:
    try:
        return group.create_dataset(name, data=data, compression="gzip")
    except TypeError:
        return group.create_dataset(name, data=data)


def _coerce_obs_dataset(key: str, value: Any) -> np.ndarray:
    arr = _to_numpy(value)
    if key.endswith("_segmentation"):
        if arr.ndim == 4 and arr.shape[-1] == 4 and arr.dtype == np.uint8:
            return arr
        return np.stack([format_segmentation_rgba(f) for f in arr], axis=0) if arr.ndim >= 3 else format_segmentation_rgba(arr)
    if key.endswith("_normals"):
        return normalize_normals_to_01(arr)
    if key.endswith("_depth"):
        return np.stack([format_depth_hw1(f) for f in arr], axis=0) if arr.ndim >= 3 else format_depth_hw1(arr)
    if key == "front_cam" or key.endswith("_front_cam"):
        if arr.ndim == 4 and arr.shape[-1] == 3 and arr.dtype == np.uint8:
            return arr
        return np.stack([_format_rgb_hw3(f) for f in arr], axis=0)
    return np.asarray(arr, dtype=np.float32)


def write_cosmos_hdf5(
    output_path: str, demos: list[dict[str, Any]], metadata: dict[str, Any] | None = None, h5py_mod: Any = None,
) -> str:
    """Write IsaacLab-compatible Cosmos multimodal demonstrations to HDF5."""
    if h5py_mod is None:
        import h5py as h5py_mod  # type: ignore[no-redef]
    out_dir = os.path.dirname(os.path.abspath(output_path))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    total_steps = 0
    with h5py_mod.File(output_path, "w") as h5f:
        data_grp = h5f.create_group("data")
        for idx, demo in enumerate(demos):
            demo_grp = data_grp.create_group(f"demo_{idx}")
            obs_grp = demo_grp.create_group("obs")
            raw_obs = demo["obs"] if isinstance(demo.get("obs"), dict) else {k: v for k, v in demo.items() if k != "actions"}
            obs_fmt = {k: _coerce_obs_dataset(k, v) for k, v in raw_obs.items()}
            for k in list(obs_fmt):
                if k.endswith("_segmentation") and not k.endswith("_shaded_segmentation"):
                    pref = k[: -len("_segmentation")]
                    if f"{pref}_shaded_segmentation" not in obs_fmt and f"{pref}_normals" in obs_fmt:
                        obs_fmt[f"{pref}_shaded_segmentation"] = compute_shaded_segmentation(obs_fmt[k], obs_fmt[f"{pref}_normals"])
            for k, arr in obs_fmt.items():
                _create_dataset(obs_grp, k, arr)
            actions = np.asarray(_to_numpy(demo["actions"]), dtype=np.float32) if "actions" in demo else np.zeros((0, 2), dtype=np.float32)
            _create_dataset(demo_grp, "actions", actions)
            n_s = int(actions.shape[0]) if actions.ndim >= 1 and actions.shape[0] > 0 else (int(next(iter(obs_fmt.values())).shape[0]) if obs_fmt else 0)
            demo_grp.attrs["num_samples"] = n_s
            total_steps += n_s
        meta = dict(metadata or {})
        meta.setdefault("env_name", "ARCPro-Cosmos")
        meta.setdefault("type", 2)
        meta.setdefault("num_demos", len(demos))
        data_grp.attrs["total"] = int(total_steps)
        data_grp.attrs["env_args"] = json.dumps(meta)
    return str(output_path)


def _resolve_checkpoint(checkpoint_arg: str | None, mode: str) -> str | None:
    sdirs = (os.path.join(ROOT_DIR, "logs"), os.path.join(ROOT_DIR, "archive", "landmark_checkpoints"))
    if checkpoint_arg is None or checkpoint_arg.strip().lower() in ("", "latest", "default"):
        cands = [os.path.join(r, f) for sd in sdirs if os.path.isdir(sd) for r, _, fs in os.walk(sd) if "corrupted" not in r for f in fs if f.endswith(".pt")]
        pool = [p for p in cands if (("m008_marl" in p or "marl" in os.path.basename(p).lower()) == (mode == "marl"))] or cands
        return max(pool, key=os.path.getmtime) if pool else None
    if os.path.exists(checkpoint_arg):
        return checkpoint_arg
    q, tgt = checkpoint_arg.strip(), os.path.basename(checkpoint_arg.strip())
    cq = q.replace(".pt", "")
    matches = [os.path.join(r, f) for sd in sdirs if os.path.isdir(sd) for r, _, fs in os.walk(sd) for f in fs if f.endswith(".pt") and (f == tgt or cq in f or tgt in f)]
    return max(matches, key=os.path.getmtime) if matches else checkpoint_arg


def _inspect_checkpoint(ckpt_path: str | None, device: str, default_depth_bins: int) -> tuple[dict[str, Any] | None, int]:
    import torch

    if not ckpt_path or not os.path.isfile(ckpt_path):
        return None, default_depth_bins
    ckpt = torch.load(ckpt_path, map_location=device, weights_only=False)
    sub = ckpt.get("models") if isinstance(ckpt, dict) and isinstance(ckpt.get("models"), dict) else {}
    policy_sd = ckpt.get("policy", sub.get("policy", ckpt)) if isinstance(ckpt, dict) else ckpt
    w0 = policy_sd.get("policy_head.0.weight") if isinstance(policy_sd, dict) else None
    depth_bins = max(0, int(w0.shape[1]) - 76) if isinstance(w0, torch.Tensor) and w0.ndim == 2 else default_depth_bins
    return policy_sd if isinstance(policy_sd, dict) else None, depth_bins


def _capture_camera_modalities(cam: Any) -> dict[str, np.ndarray]:
    out = getattr(getattr(cam, "data", None), "output", None) or {}
    rgb = _format_rgb_hw3(_to_numpy(out["rgb"][0]))
    h, w = rgb.shape[:2]
    dep_raw, norm_raw, seg_raw = out.get("distance_to_image_plane", out.get("depth")), out.get("normals"), out.get("semantic_segmentation")
    depth = format_depth_hw1(_to_numpy(dep_raw[0])) if dep_raw is not None else np.zeros((h, w, 1), dtype=np.float32)
    normals = normalize_normals_to_01(_to_numpy(norm_raw[0])) if norm_raw is not None else np.full((h, w, 3), 0.5, dtype=np.float32)
    seg = format_segmentation_rgba(_to_numpy(seg_raw[0])) if seg_raw is not None else format_segmentation_rgba(np.zeros((h, w), dtype=np.int32))
    return {"front_cam": rgb, "front_cam_depth": depth, "front_cam_normals": normals, "front_cam_segmentation": seg, "front_cam_shaded_segmentation": compute_shaded_segmentation(seg, normals)}


def _build_env_and_cameras(args: argparse.Namespace, depth_bins: int, rmode: str | None) -> tuple[Any, list[Any]]:
    if args.mode == "single":
        from agents.skrl_wrappers import SKRLFlattenWrapper
        from isaaclab.envs import ManagerBasedRLEnv
        from skrl.envs.wrappers.torch import IsaacLabWrapper

        from arcproLab.arcpro_env_cfg import ARCProEnvCfg

        cfg = ARCProEnvCfg()
    else:
        from agents.skrl_marl_wrapper import SKRLMARLFlattenWrapper

        from arcproLab.arcpro_marl_env import ARCProDirectMARLEnv
        from arcproLab.arcpro_marl_env_cfg import ARCProMARLEnvCfg

        cfg = ARCProMARLEnvCfg()
        cfg.num_agents, cfg.marl_stage = int(args.num_agents), int(args.marl_stage)
        cfg.use_server, cfg.unarbitrated_prob = not bool(args.unarbitrated), 1.0 if args.unarbitrated else 0.0
        cfg.enable_go_signal_gate = not bool(args.unarbitrated)
    cfg.scene.num_envs, cfg.enable_cameras, cfg.enable_depth = 1, True, depth_bins > 0
    cfg.extra_camera_data_types = COSMOS_CAMERA_DATA_TYPES
    cfg.track_backend, cfg.track_visual_usd, cfg.enable_light_dr = args.track_backend, args.track_visual_usd, bool(args.enable_light_dr)
    cfg.__post_init__()
    if args.mode == "single":
        cam_cfg = getattr(cfg.scene, "tiled_camera", None)
        if cam_cfg is not None:
            cam_cfg.data_types, cam_cfg.depth_clipping_behavior, cam_cfg.colorize_semantic_segmentation = list(COSMOS_CAMERA_DATA_TYPES), "max", True
            if getattr(cam_cfg, "spawn", None) is not None:
                cam_cfg.spawn.clipping_range = (0.05, 10.0)
        raw_env = ManagerBasedRLEnv(cfg=cfg, render_mode=rmode)
        return SKRLFlattenWrapper(IsaacLabWrapper(raw_env), vision_mode=args.vision_mode, training=False, augment=False, equivariant=True, enable_depth=(depth_bins > 0)), [raw_env.scene.sensors["tiled_camera"]]
    raw_env = ARCProDirectMARLEnv(cfg=cfg, render_mode=rmode)
    return SKRLMARLFlattenWrapper(raw_env, vision_mode=args.vision_mode, training=False, augment=False, equivariant=True, enable_depth=(depth_bins > 0)), list(raw_env.cameras)


def main(argv: Sequence[str] | None = None) -> int:
    """Run single-agent or MARL rollout in Isaac Sim and write multimodal Cosmos HDF5."""
    for p in (ROOT_DIR, ARCPRO_LAB_DIR):
        if p not in sys.path:
            sys.path.insert(0, p)
    args = build_arg_parser().parse_args(argv)
    os.environ.update({"ARCPRO_TRACK_BACKEND": args.track_backend, "ARCPRO_TRACK_VISUAL_USD": args.track_visual_usd, "ARCPRO_ENABLE_LIGHT_DR": "1" if args.enable_light_dr else "0"})
    if args.mode == "marl":
        os.environ.update({"ARCPRO_THREE_LOOP_GRAPH": "1", "ARCPRO_RANDOMIZE_TURN_TOKENS": "1", "ARCPRO_ENABLE_GO_SIGNAL": "1", "ARCPRO_INTERSECTION_SERVER": "0" if args.unarbitrated else "1", "ARCPRO_MARL_NUM_AGENTS": str(args.num_agents), "ARCPRO_MARL_STAGE": str(args.marl_stage), "ARCPRO_UNARBITRATED_PROB": "1.0" if args.unarbitrated else "0.0"})

    from isaaclab.app import AppLauncher

    args.enable_cameras, args.headless = True, not bool(args.headed)
    simulation_app, env = AppLauncher(args).app, None
    try:
        import torch
        from agents.skrl_models import ARCProActor

        device = getattr(args, "device", None) or "cuda:0"
        ckpt_path = _resolve_checkpoint(args.checkpoint, args.mode)
        policy_sd, depth_bins = _inspect_checkpoint(ckpt_path, device, 32 if args.mode == "marl" else 0)
        os.environ["ARCPRO_ENABLE_DEPTH"] = "1" if depth_bins > 0 else "0"
        env, cameras = _build_env_and_cameras(args, depth_bins, None if args.headless else "human")
        actor = ARCProActor(env.observation_space, env.action_space, device, equivariant=True, vision_mode=args.vision_mode, depth_bins=depth_bins).to(device)
        if policy_sd is not None:
            actor.load_state_dict(policy_sd, strict=False)
            actor.to(device)
            print(f"[CosmosRecorder] Loaded checkpoint ({depth_bins} depth bins): {ckpt_path}", flush=True)
        else:
            print("[CosmosRecorder] No checkpoint found; recording random policy rollout.", flush=True)
        actor.eval()

        demos: list[dict[str, Any]] = []
        for demo_idx in range(max(1, int(args.num_demos))):
            obs, _ = env.reset()
            obs_buf: dict[str, list[np.ndarray]] = {"telemetry": []}
            act_buf: list[np.ndarray] = []
            with torch.no_grad():
                for _ in range(max(1, int(args.steps))):
                    if not simulation_app.is_running():
                        break
                    action = actor.compute({"states": obs})[0].clone()
                    for ci, cam in enumerate(cameras):
                        pref = "" if ci == 0 else f"agent_{ci}_"
                        for k, frame in _capture_camera_modalities(cam).items():
                            obs_buf.setdefault(f"{pref}{k}", []).append(frame)
                    obs_np = _to_numpy(obs)
                    tel = obs_np[:, 25088:25100] if obs_np.shape[1] >= 25100 else obs_np[:, :12]
                    obs_buf["telemetry"].append(np.asarray(tel[0] if args.mode == "single" else tel, dtype=np.float32))
                    act_np = _to_numpy(action)
                    act_buf.append(np.asarray(act_np[0] if args.mode == "single" else act_np, dtype=np.float32))
                    obs, _, _, _, _ = env.step(action)
            if act_buf:
                demos.append({"obs": {k: np.stack(v, axis=0) for k, v in obs_buf.items() if v}, "actions": np.stack(act_buf, axis=0)})
            print(f"[CosmosRecorder] Demo {demo_idx}: recorded {len(act_buf)} steps.", flush=True)

        meta = {
            "env_name": f"ARCPro-{args.mode.upper()}-Cosmos", "mode": args.mode, "checkpoint": ckpt_path or "", "depth_bins": int(depth_bins),
            "num_agents": 1 if args.mode == "single" else int(args.num_agents), "marl_stage": int(args.marl_stage), "unarbitrated": bool(args.unarbitrated),
            "track_backend": args.track_backend, "track_visual_usd": args.track_visual_usd, "enable_light_dr": bool(args.enable_light_dr),
            "vision_mode": args.vision_mode, "camera_data_types": list(COSMOS_CAMERA_DATA_TYPES),
        }
        print(f"[CosmosRecorder] Wrote {len(demos)} demo(s) to {write_cosmos_hdf5(args.output, demos, metadata=meta)}", flush=True)
        return 0
    except Exception:  # noqa: BLE001
        traceback.print_exc()
        return 1
    finally:
        if env is not None:
            with contextlib.suppress(Exception):
                env.close()
        simulation_app.close()


if __name__ == "__main__":
    sys.exit(main())
