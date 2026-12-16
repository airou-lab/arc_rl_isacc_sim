#!/usr/bin/env python3
"""10m Depth-Clipped Cosmos HDF5-to-MP4 Exporter (Milestone M010 Prep).

Replaces stock IsaacLab `hdf5_to_mp4.py` which hardcodes unclipped `MAX_DEPTH = 1.5 m`
and causes uint8 modulo-256 zebra stripes on ARCPro's 10 m track depth maps.

CRITICAL: Zero top-level `isaaclab`, `omni`, `pxr`, or `h5py` imports so pure-CPU tests
execute cleanly under `./venv/bin/python` as well as `/home/arika/IsaacLab/_isaac_sim/python.sh`.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from typing import Any, Callable, Sequence

import cv2
import numpy as np

DEFAULT_MIN_DEPTH_M: float = 0.05
DEFAULT_MAX_DEPTH_M: float = 10.0
DEFAULT_FRAMERATE: int = 30
_LIGHT_SOURCE = np.array([0.0, 0.0, 1.0], dtype=np.float64)


def encode_depth_frame_u8(
    depth_hw: np.ndarray,
    *,
    min_depth: float = DEFAULT_MIN_DEPTH_M,
    max_depth: float = DEFAULT_MAX_DEPTH_M,
    mode: str = "linear",
    invalid_far: bool = True,
) -> np.ndarray:
    """Convert metric `(H, W)` or `(H, W, 1)` depth [m] to clipped uint8 `[0, 255]` (near=255, far=0).

    Strictly clips `[min_depth, max_depth]` prior to uint8 conversion so modulo-256 wrap-around
    zebra stripes are mathematically impossible at any track range up to `max_depth`.
    """
    arr = np.asarray(depth_hw, dtype=np.float32)
    if arr.ndim == 3:
        arr = arr[..., 0]
    if arr.ndim != 2:
        raise ValueError(f"Expected 2D/3D depth frame, got shape {arr.shape}")
    lo = max(0.0, float(min_depth))
    hi = max(lo + 1e-4, float(max_depth))
    clean = np.nan_to_num(arr, nan=hi, posinf=hi, neginf=lo)
    if invalid_far:
        clean = np.where(clean <= max(1e-4, lo * 0.2), hi, clean)
    clipped = np.clip(clean, lo, hi)
    m = (mode or "linear").strip().lower()
    if m == "log":
        norm = np.log1p(clipped - lo) / max(float(np.log1p(hi - lo)), 1e-6)
    elif m == "linear":
        norm = (clipped - lo) / (hi - lo)
    else:
        raise ValueError(f"Unsupported depth_mode '{mode}'. Expected 'linear' or 'log'.")
    inv = np.clip(1.0 - norm, 0.0, 1.0)
    return np.rint(inv * 255.0).astype(np.uint8)


def format_modality_frame_bgr(
    frame: np.ndarray,
    key: str,
    *,
    min_depth: float = DEFAULT_MIN_DEPTH_M,
    max_depth: float = DEFAULT_MAX_DEPTH_M,
    depth_mode: str = "linear",
    rgb_depth: bool = True,
    normals_frame: np.ndarray | None = None,
) -> np.ndarray:
    """Format one HDF5 modality frame into an OpenCV uint8 BGR (or grayscale) video frame."""
    k = key.lower()
    if "depth" in k:
        u8 = encode_depth_frame_u8(frame, min_depth=min_depth, max_depth=max_depth, mode=depth_mode)
        return np.repeat(u8[..., None], 3, axis=-1) if rgb_depth else u8

    arr = np.asarray(frame)
    if "normals" in k:
        f = np.nan_to_num(arr.astype(np.float32, copy=False), nan=0.5, posinf=1.0, neginf=0.0)
        if f.size > 0 and float(f.min()) < -1e-4:
            f = f * 0.5 + 0.5
        if f.size > 0 and float(f.max()) <= 1.5:
            f = f * 255.0
        rgb = np.clip(f[..., :3], 0.0, 255.0).astype(np.uint8)
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

    if "shaded_segmentation" in k and normals_frame is not None and arr.ndim == 3 and arr.shape[-1] >= 3:
        nrm = np.nan_to_num(np.asarray(normals_frame, dtype=np.float32)[..., :3], nan=0.5)
        if nrm.size > 0 and float(nrm.min()) < -1e-4:
            nrm = nrm * 0.5 + 0.5
        shade = 0.5 + (np.clip(nrm, 0.0, 1.0) * _LIGHT_SOURCE).sum(axis=-1) * 0.5
        rgb = np.clip(shade[..., None] * arr[..., :3].astype(np.float32), 0.0, 255.0).astype(np.uint8)
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

    if np.issubdtype(arr.dtype, np.floating):
        f = np.nan_to_num(arr.astype(np.float32, copy=False), nan=0.0, posinf=1.0, neginf=0.0)
        if f.size > 0 and float(f.max()) <= 1.0 + 1e-4:
            f = f * 255.0
        arr = np.clip(f, 0.0, 255.0).astype(np.uint8)
    else:
        arr = np.clip(arr, 0, 255).astype(np.uint8)
    if arr.ndim == 2:
        return np.repeat(arr[..., None], 3, axis=-1)
    return cv2.cvtColor(arr[..., :3], cv2.COLOR_RGB2BGR)


def discover_visual_obs_keys(obs_group: Any) -> list[str]:
    """Return sorted camera modality dataset keys inside an HDF5 `obs` group (skipping telemetry)."""
    keys = []
    for k in sorted(obs_group.keys()):
        if "cam" in k.lower() and k.lower() != "telemetry":
            keys.append(str(k))
    return keys


def export_hdf5_to_mp4(
    hdf5_path: str,
    output_dir: str,
    *,
    input_keys: Sequence[str] | None = None,
    video_height: int = 0,
    video_width: int = 0,
    framerate: int = DEFAULT_FRAMERATE,
    min_depth: float = DEFAULT_MIN_DEPTH_M,
    max_depth: float = DEFAULT_MAX_DEPTH_M,
    depth_mode: str = "linear",
    rgb_depth: bool = True,
    h5py_mod: Any = None,
    video_writer_factory: Callable[[str, int, tuple[int, int], bool], Any] | None = None,
) -> dict[str, Any]:
    """Export all demonstrations in `hdf5_path` to clipped MP4 files + `manifest.json`."""
    if h5py_mod is None:
        import h5py as h5py_mod  # type: ignore[no-redef]
    os.makedirs(output_dir, exist_ok=True)
    exported: list[dict[str, Any]] = []

    def _default_writer(path: str, fps: int, wh: tuple[int, int], is_color: bool) -> Any:
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(path, fourcc, float(fps), wh, isColor=is_color)
        if not writer.isOpened():
            raise RuntimeError(f"Failed to open OpenCV VideoWriter for {path}")
        return writer

    writer_fn = video_writer_factory or _default_writer
    with h5py_mod.File(hdf5_path, "r") as h5f:
        data_grp = h5f["data"]
        demo_names = sorted(
            [str(k) for k in data_grp.keys() if str(k).startswith("demo_")],
            key=lambda s: int(s.split("_")[-1]) if s.split("_")[-1].isdigit() else 0,
        )
        for dname in demo_names:
            obs_grp = data_grp[dname]["obs"]
            keys = list(input_keys) if input_keys else discover_visual_obs_keys(obs_grp)
            for key in keys:
                if key not in obs_grp:
                    continue
                frames = obs_grp[key]
                n_frames = int(len(frames))
                if n_frames <= 0:
                    continue
                first = np.asarray(frames[0])
                h_src, w_src = int(first.shape[0]), int(first.shape[1])
                w_out = int(video_width) if int(video_width) > 0 else w_src
                h_out = int(video_height) if int(video_height) > 0 else h_src
                is_color = True if ("depth" not in key.lower() or rgb_depth) else False
                out_mp4 = os.path.join(output_dir, f"{dname}_{key}.mp4")
                writer = writer_fn(out_mp4, int(framerate), (w_out, h_out), is_color)
                d_min_seen, d_max_seen, u8_min, u8_max = float("inf"), float("-inf"), 255, 0
                try:
                    for ix in range(n_frames):
                        raw = np.asarray(frames[ix])
                        if "depth" in key.lower():
                            fin = raw[np.isfinite(raw)]
                            if fin.size:
                                d_min_seen = min(d_min_seen, float(fin.min()))
                                d_max_seen = max(d_max_seen, float(fin.max()))
                        vid_f = format_modality_frame_bgr(
                            raw, key, min_depth=min_depth, max_depth=max_depth, depth_mode=depth_mode, rgb_depth=rgb_depth,
                        )
                        u8_min = min(u8_min, int(vid_f.min()))
                        u8_max = max(u8_max, int(vid_f.max()))
                        if vid_f.shape[0] != h_out or vid_f.shape[1] != w_out:
                            interp = cv2.INTER_NEAREST if "segmentation" in key.lower() else cv2.INTER_LINEAR
                            vid_f = cv2.resize(vid_f, (w_out, h_out), interpolation=interp)
                        writer.write(vid_f)
                finally:
                    writer.release()
                rec: dict[str, Any] = {
                    "demo": dname, "key": key, "path": os.path.abspath(out_mp4),
                    "num_frames": n_frames, "width": w_out, "height": h_out,
                    "framerate": int(framerate), "u8_min": u8_min, "u8_max": u8_max,
                }
                if "depth" in key.lower():
                    rec.update({
                        "depth_min_clip_m": float(min_depth), "depth_max_clip_m": float(max_depth),
                        "depth_mode": depth_mode,
                        "raw_depth_min_m": round(d_min_seen, 4) if np.isfinite(d_min_seen) else None,
                        "raw_depth_max_m": round(d_max_seen, 4) if np.isfinite(d_max_seen) else None,
                    })
                exported.append(rec)

    manifest = {
        "input_hdf5": os.path.abspath(hdf5_path),
        "output_dir": os.path.abspath(output_dir),
        "min_depth_m": float(min_depth),
        "max_depth_m": float(max_depth),
        "depth_mode": depth_mode,
        "rgb_depth": bool(rgb_depth),
        "videos": exported,
    }
    manifest_path = os.path.join(output_dir, "manifest.json")
    with open(manifest_path, "w", encoding="utf-8") as fp:
        json.dump(manifest, fp, indent=2)
    manifest["manifest_path"] = os.path.abspath(manifest_path)
    return manifest


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Export ARCPro Cosmos HDF5 demos to 10m depth-clipped MP4 videos.")
    p.add_argument("--input_file", "--input", dest="input_file", type=str, required=True)
    p.add_argument("--output_dir", "--output", dest="output_dir", type=str, required=True)
    p.add_argument("--input_keys", type=str, nargs="+", default=None)
    p.add_argument("--video_height", type=int, default=0, help="0 preserves native frame height.")
    p.add_argument("--video_width", type=int, default=0, help="0 preserves native frame width.")
    p.add_argument("--framerate", type=int, default=DEFAULT_FRAMERATE)
    p.add_argument("--min_depth", type=float, default=DEFAULT_MIN_DEPTH_M)
    p.add_argument("--max_depth", type=float, default=DEFAULT_MAX_DEPTH_M)
    p.add_argument("--depth_mode", type=str, choices=["linear", "log"], default="linear")
    p.add_argument("--grayscale_depth", action="store_true", default=False)
    return p


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    info = export_hdf5_to_mp4(
        args.input_file, args.output_dir,
        input_keys=args.input_keys, video_height=args.video_height, video_width=args.video_width,
        framerate=args.framerate, min_depth=args.min_depth, max_depth=args.max_depth,
        depth_mode=args.depth_mode, rgb_depth=not args.grayscale_depth,
    )
    print(f"[CosmosMP4] Exported {len(info['videos'])} video(s) (depth=[{args.min_depth}, {args.max_depth}]m {args.depth_mode}) -> {info['output_dir']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
