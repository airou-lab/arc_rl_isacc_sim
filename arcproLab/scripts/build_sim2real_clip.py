#!/usr/bin/env python3
"""Compose a 1280x720 H.264 2x2 multimodal & indoor-DR showcase video for slides (pure CPU).

Combines four synchronized real MARL camera streams from `logs/cosmos_demos/`:
  - Top-Left:     Raw Isaac Sim USD Front RGB (224x224, 115 deg FOV)
  - Top-Right:    Indoor Sim-to-Real DR (ceilings, trusses, lights & dark carpet shift)
  - Bottom-Left:  Depth Export Fix (Stock 1.5m modulo-256 zebra bug vs. Fixed 10m clipped)
  - Bottom-Right: Shaded Semantic Segmentation (Cosmos-Transfer2.5 Multi-ControlNet)
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from arcproLab.mdp.indoor_sim2real_dr import IndoorSim2RealConfig, apply_indoor_visual_dr


def _read_video_rgb(path: Path) -> tuple[list[np.ndarray], float]:
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise FileNotFoundError(f"Unable to open video: {path}")
    fps = float(cap.get(cv2.CAP_PROP_FPS) or 30.0)
    frames: list[np.ndarray] = []
    while True:
        ok, bgr = cap.read()
        if not ok or bgr is None:
            break
        frames.append(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
    cap.release()
    if not frames:
        raise RuntimeError(f"No frames decoded from {path}")
    return frames, fps


def _render_tile(rgb: np.ndarray, size: int, label: str, accent_bgr: tuple[int, int, int]) -> np.ndarray:
    """Render a square camera tile with a crisp dedicated top caption bar (no overlap)."""
    bar_h = 30
    img_sz = size - bar_h
    resized = cv2.resize(rgb, (img_sz, img_sz), interpolation=cv2.INTER_CUBIC)
    tile = np.full((size, img_sz, 3), (24, 19, 15), dtype=np.uint8)
    cv2.rectangle(tile, (0, 0), (img_sz, bar_h), (24, 19, 15), -1)
    cv2.rectangle(tile, (0, 0), (5, bar_h), accent_bgr, -1)
    cv2.putText(
        tile,
        label,
        (12, 20),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.50,
        (241, 245, 249),
        1,
        cv2.LINE_AA,
    )
    tile[bar_h:, :] = cv2.cvtColor(resized, cv2.COLOR_RGB2BGR)
    return tile


def _apply_indoor_dr_frame(rgb: np.ndarray, seed: int) -> np.ndarray:
    t = torch.from_numpy(rgb.astype(np.float32) / 255.0).permute(2, 0, 1).unsqueeze(0)
    cfg = IndoorSim2RealConfig(
        ceiling_prob=1.0,
        carpet_prob=1.0,
        fov_crop_prob=0.0,
    )
    out = apply_indoor_visual_dr(t, enabled=True, cfg=cfg, generator=torch.Generator().manual_seed(seed))
    arr = (out.squeeze(0).permute(1, 2, 0).clamp(0.0, 1.0).numpy() * 255.0).astype(np.uint8)
    return arr


def build_multimodal_clip(
    output_mp4: Path,
    poster_jpg: Path | None = None,
    clipped_dir: Path = ROOT / "logs" / "cosmos_demos" / "clipped_10m_mp4s",
    smoke_dir: Path = ROOT / "logs" / "cosmos_demos" / "smoke_mp4s",
) -> Path:
    rgb_frames, fps = _read_video_rgb(clipped_dir / "demo_0_front_cam.mp4")
    depth_ok_frames, _ = _read_video_rgb(clipped_dir / "demo_0_front_cam_depth.mp4")
    depth_bug_frames, _ = _read_video_rgb(smoke_dir / "demo_0_front_cam_depth.mp4")
    seg_frames, _ = _read_video_rgb(clipped_dir / "demo_0_front_cam_shaded_segmentation.mp4")

    n_frames = min(len(rgb_frames), len(depth_ok_frames), len(depth_bug_frames), len(seg_frames))
    gap = 10
    img_sz = 340
    bar_h = 30
    tile_h = img_sz + bar_h
    W = 2 * img_sz + 3 * gap  # 710 (even -> H.264 yuv420p clean)
    H = 2 * tile_h + 3 * gap  # 770 (even -> H.264 yuv420p clean)

    output_mp4.parent.mkdir(parents=True, exist_ok=True)
    tmp_raw = output_mp4.with_suffix(".raw.mp4")
    writer = cv2.VideoWriter(str(tmp_raw), cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))

    room_seeds = (2027, 2033, 2049)
    seg_len = max(1, n_frames // len(room_seeds))

    for i in range(n_frames):
        canvas = np.full((H, W, 3), (38, 28, 18), dtype=np.uint8)  # dark slate frame

        # Panel 1 (TL): Raw USD Front RGB
        p_rgb = _render_tile(rgb_frames[i], tile_h, "1. Raw USD Front RGB (115 deg)", (235, 99, 37))

        # Panel 2 (TR): Indoor Ceiling + Dark Carpet DR
        room_idx = min(len(room_seeds) - 1, i // seg_len)
        dr_rgb = _apply_indoor_dr_frame(rgb_frames[i], seed=room_seeds[room_idx])
        p_dr = _render_tile(dr_rgb, tile_h, f"2. Indoor Ceiling + Carpet DR ({room_idx + 1}/3)", (136, 148, 13))

        # Panel 3 (BL): Side-by-side Depth Fix (Stock 1.5m Zebra vs Fixed 10m Clipped)
        d_bug = depth_bug_frames[i]
        d_ok = depth_ok_frames[i]
        half = d_ok.shape[1] // 2
        d_split = np.concatenate([d_bug[:, :half], d_ok[:, half:]], axis=1)
        p_dep = _render_tile(d_split, tile_h, "3. Depth: 1.5m Bug  |  Fixed 10m", (12, 88, 234))
        cv2.line(p_dep, (img_sz // 2, bar_h), (img_sz // 2, tile_h), (12, 88, 234), 2)

        # Panel 4 (BR): Shaded Semantic Segmentation
        p_seg = _render_tile(seg_frames[i], tile_h, "4. Cosmos ControlNet Segmentation", (229, 70, 79))

        x1, x2 = gap, 2 * gap + img_sz
        y1, y2 = gap, 2 * gap + tile_h
        canvas[y1 : y1 + tile_h, x1 : x1 + img_sz] = p_rgb
        canvas[y1 : y1 + tile_h, x2 : x2 + img_sz] = p_dr
        canvas[y2 : y2 + tile_h, x1 : x1 + img_sz] = p_dep
        canvas[y2 : y2 + tile_h, x2 : x2 + img_sz] = p_seg

        writer.write(canvas)
        if poster_jpg is not None and i == min(45, n_frames - 1):
            poster_jpg.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(poster_jpg), canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 92])

    writer.release()

    subprocess.run(
        [
            "ffmpeg",
            "-y",
            "-loglevel",
            "error",
            "-i",
            str(tmp_raw),
            "-c:v",
            "libx264",
            "-pix_fmt",
            "yuv420p",
            "-crf",
            "20",
            "-movflags",
            "+faststart",
            str(output_mp4),
        ],
        check=True,
    )
    if tmp_raw.exists():
        tmp_raw.unlink()
    return output_mp4


def main() -> int:
    parser = argparse.ArgumentParser(description="Build 1280x720 H.264 sim-to-real multimodal showcase video.")
    parser.add_argument("--output", type=Path, default=ROOT / "presentation" / "clips" / "sim2real_multimodal.mp4")
    parser.add_argument("--poster", type=Path, default=ROOT / "presentation" / "assets" / "sim2real_poster.jpg")
    args = parser.parse_args()
    out = build_multimodal_clip(args.output, poster_jpg=args.poster)
    print(f"[Sim2RealClip] Wrote {out} ({os.path.getsize(out) / 1024:.1f} KB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
