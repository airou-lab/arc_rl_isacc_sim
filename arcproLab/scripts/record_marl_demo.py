#!/usr/bin/env python3
"""Headless 720p Offscreen Showcase Recorder for ARCPro M008 Multi-Agent RL."""

from __future__ import annotations

import argparse, contextlib, datetime, json, math, os, subprocess, sys, traceback
from dataclasses import dataclass
from typing import Any, Sequence

import cv2, numpy as np
from PIL import Image, ImageDraw, ImageFont

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ARCPRO_LAB_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
ROOT_DIR = os.path.abspath(os.path.join(ARCPRO_LAB_DIR, ".."))
for _p in (ROOT_DIR, ARCPRO_LAB_DIR, SCRIPT_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from mdp.track_topology import DEPTH_BINS_DIM, DEPTH_ROI_COLS, DEPTH_ROI_ROWS  # noqa: E402
from play_marl import _load_ckpt, _resolve_checkpoint  # noqa: E402

AGENT_CHASSIS_COLORS = ((0.92, 0.34, 0.06), (0.12, 0.55, 0.90), (0.20, 0.78, 0.32), (0.85, 0.72, 0.12))

STEP_DT, SIM_HZ, CROSSFADE_FRAMES, PIP_SIZE = 0.02, 50.0, 8, 240
DEFAULT_OUTPUT = "presentation/arcpro_marl_showcase.mp4"
MONTAGE_CLIP_ORDER = ("convoy_pip", "v2i_four_way", "visual_yield", "platoon_queue", "hill_3d")
_FONT_CACHE: dict[tuple[bool, int], Any] = {}


@dataclass(frozen=True)
class ClipSpec:
    name: str
    steps: int
    stride: int
    title: str
    subtitle: str
    mode_badge: str
    unarbitrated: bool
    camera_mode: str
    follow_agent: int
    pip_agent: int
    edges: tuple[int, int, int]
    tokens: tuple[float, float, float]
    s_offsets: tuple[float, float, float]
    from_edge_end: bool = False
    static_eye: tuple[float, float, float] | None = None
    static_target: tuple[float, float, float] | None = None


CLIP_CATALOG: dict[str, ClipSpec] = {c.name: c for c in (
    ClipSpec("convoy_pip", 1800, 12, "1/5  Decentralized 3-Car Driving", "One tiny 21k-param camera+depth policy shared across all robots",
             "V2I Active", False, "chase_34", 0, 0, (2, 2, 2), (0.0, 0.0, 0.0), (2.0, 4.6, 7.2)),
    ClipSpec("v2i_four_way", 1800, 10, "2/5  Coordinated 4-Way Intersection (V2I)", "Unshielded neural braking at stop bars & turn-taking",
             "V2I Active", False, "static_drone", 0, 1, (0, 3, 5), (-1.0, 0.0, 1.0), (2.6, 2.95, 3.3), True, (-11.2, -11.4, 6.2), (-15.97, -6.88, 0.2)),
    ClipSpec("visual_yield", 1620, 10, "3/5  Vision-Only Yielding (No Comms)", "Zero V2I signals — robots yield purely from onboard camera + depth",
             "Vision Only", True, "static_drone", 1, 1, (1, 4, 2), (0.0, 0.0, 0.0), (2.1, 3.3, 3.7), True, (-11.2, 11.4, 6.2), (-15.97, 6.88, 0.2)),
    ClipSpec("platoon_queue", 1540, 11, "4/5  Adaptive Headway & Platooning", "32-bin forward depth maintains safe spacing behind lead cars",
             "V2I Active", False, "chase_34", 2, 2, (0, 0, 0), (0.0, 0.0, 0.0), (9.4, 7.2, 5.0)),
    ClipSpec("hill_3d", 2400, 16, "5/5  3D Hill Climb (±27°) + Oncoming Traffic", "Slope-invariant depth climbs 2.5m ramps with zero false stops",
             "V2I Active", False, "hill_side", 0, 0, (6, 6, 7), (0.0, 0.0, 0.0), (102.0, 105.0, 46.0)),
    ClipSpec("full_lap", 6000, 8, "ARCPro Full East-Loop Circuit (3 Cars)", "Complete 51.4m loop (2 min real-time) compressed into 25 seconds",
             "V2I Active", False, "chase_34", 0, 0, (2, 2, 2), (-1.0, -1.0, -1.0), (2.0, 5.0, 8.0)),
    ClipSpec("grand_loop", 19500, 26, "ARCPro Outer 3D Grand Loop (191 m)", "Full 6.5-minute 3D hill grand loop compressed into 25 seconds",
             "V2I Active", False, "chase_34", 0, 0, (1, 1, 1), (0.0, 0.0, 0.0), (2.0, 5.0, 8.0)),
)}


def build_arg_parser(include_app_launcher: bool = True) -> argparse.ArgumentParser:
    """Build pure-CPU CLI parser (never defines --video to avoid AppLauncher viewport hook)."""
    p = argparse.ArgumentParser(description="Record headless 720p M008 MARL showcase MP4.")
    for flag, tp, df in (("--output", str, DEFAULT_OUTPUT), ("--checkpoint", str, None), ("--clips", str, "montage"),
                         ("--width", int, 1280), ("--height", int, 720), ("--fps", int, 30)):
        p.add_argument(flag, type=tp, default=df)
    p.add_argument("--save_clips_dir", "--save-clips-dir", dest="save_clips_dir", type=str, default=None)
    p.add_argument("--headed", action="store_true", default=False)
    p.add_argument("--vision_mode", "--vision-mode", dest="vision_mode", type=str, default="rgb", choices=["rgb", "yuv"])
    if include_app_launcher:
        try:
            from isaaclab.app import AppLauncher
            AppLauncher.add_app_launcher_args(p)
        except ImportError:
            p.add_argument("--headless", action="store_true", default=True)
            p.add_argument("--enable_cameras", action="store_true", default=True)
            p.add_argument("--device", type=str, default="cuda:0")
    return p


def clip_speedup(stride: int, fps: int = 30) -> float:
    return float(stride) * float(fps) / SIM_HZ


def clip_frame_count(steps: int, stride: int) -> int:
    return int(steps) // max(1, int(stride))


def clip_duration_s(spec: ClipSpec, fps: int = 30) -> float:
    return clip_frame_count(spec.steps, spec.stride) / float(fps)


def estimate_montage_duration_s(specs: Sequence[ClipSpec], fps: int = 30, crossfade_frames: int = CROSSFADE_FRAMES) -> float:
    return 0.0 if not specs else max(0, sum(clip_frame_count(s.steps, s.stride) for s in specs) - (len(specs) - 1) * max(0, int(crossfade_frames))) / float(fps)


def resolve_clip_specs(clips_arg: str) -> list[ClipSpec]:
    raw = (clips_arg or "montage").strip()
    names = list(MONTAGE_CLIP_ORDER) if raw.lower() == "montage" else [s.strip() for s in raw.split(",") if s.strip()]
    unknown = [n for n in names if n not in CLIP_CATALOG]
    if not names or unknown:
        raise ValueError(f"Unknown clip(s): {unknown}. Available: {sorted(CLIP_CATALOG)}")
    return [CLIP_CATALOG[n] for n in names]


def smooth_camera_pose(
    prev_eye: Sequence[float] | None, prev_tgt: Sequence[float] | None,
    new_eye: Sequence[float], new_tgt: Sequence[float], alpha: float = 0.18,
) -> tuple[list[float], list[float]]:
    """Exponentially smooth camera eye/target and enforce >=0.05m XY offset (gimbal-safe)."""
    a = max(0.0, min(1.0, float(alpha)))
    ne, nt = [float(v) for v in new_eye], [float(v) for v in new_tgt]
    eye = ne if prev_eye is None else [(1.0 - a) * float(p) + a * n for p, n in zip(prev_eye, ne)]
    tgt = nt if prev_tgt is None else [(1.0 - a) * float(p) + a * n for p, n in zip(prev_tgt, nt)]
    if math.hypot(eye[0] - tgt[0], eye[1] - tgt[1]) < 0.05:
        eye[1] = tgt[1] + (-0.05 if eye[1] < tgt[1] else 0.05)
    return eye, tgt


def compute_tracking_camera(
    pos: Sequence[float], quat: Sequence[float], camera_mode: str,
    static_eye: Sequence[float] | None = None, static_target: Sequence[float] | None = None,
) -> tuple[list[float], list[float]]:
    if camera_mode == "static_drone" and static_eye is not None and static_target is not None:
        return [float(v) for v in static_eye], [float(v) for v in static_target]
    px, py, pz = float(pos[0]), float(pos[1]), float(pos[2])
    w, x, y, z = float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
    fx, fy = 1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + w * z)
    norm = math.hypot(fx, fy)
    fx, fy = (fx / norm, fy / norm) if norm > 1e-3 else (1.0, 0.0)
    rx, ry = fy, -fx
    if camera_mode == "hill_side":
        return [px - 2.6 * fx + 2.8 * rx, py - 2.6 * fy + 2.8 * ry, pz + 1.50], [px + 2.2 * fx, py + 2.2 * fy, pz + 0.45]
    return [px - 2.3 * fx + 0.85 * rx, py - 2.3 * fy + 0.85 * ry, pz + 1.25], [px + 2.6 * fx, py + 2.6 * fy, pz + 0.25]


def blend_crossfade_frames(tail_a: Sequence[np.ndarray], head_b: Sequence[np.ndarray], crossfade_frames: int = CROSSFADE_FRAMES) -> list[np.ndarray]:
    n = min(int(crossfade_frames), len(tail_a), len(head_b))
    return [np.clip((1.0 - (k + 1) / (n + 1)) * tail_a[k].astype(np.float32) + ((k + 1) / (n + 1)) * head_b[k].astype(np.float32), 0, 255).astype(np.uint8) for k in range(n)]


def _get_font(size: int, bold: bool = False) -> Any:
    key = (bold, int(size))
    if key not in _FONT_CACHE:
        cands = (("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf")
                 if bold else ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf"))
        _FONT_CACHE[key] = next((ImageFont.truetype(fp, size=int(size)) for fp in cands if os.path.isfile(fp)), ImageFont.load_default())
    return _FONT_CACHE[key]


def _to_uint8_rgb(img: np.ndarray) -> np.ndarray:
    arr = np.asarray(img)
    arr = np.repeat(arr[:, :, None], 3, axis=2) if arr.ndim == 2 else arr[:, :, :3]
    arr = arr * 255.0 if (np.issubdtype(arr.dtype, np.floating) and float(np.nanmax(arr)) <= 1.01) else arr
    return np.ascontiguousarray(np.clip(np.nan_to_num(arr, nan=0.0), 0, 255).astype(np.uint8))


def _render_depth_strip(depth_bins: Sequence[float] | np.ndarray, width: int = PIP_SIZE, height: int = 36) -> np.ndarray:
    strip, bins = np.full((height, width, 3), (15, 23, 42), dtype=np.uint8), np.zeros(DEPTH_BINS_DIM, dtype=np.float32)
    raw = np.asarray(depth_bins, dtype=np.float32).reshape(-1)
    if raw.size > 0:
        n = min(DEPTH_BINS_DIM, raw.size)
        bins[:n] = np.clip(np.nan_to_num(raw[:n], nan=0.0), 0.0, 1.0)
    c0, c1, c2 = (34, 197, 94), (245, 158, 11), (239, 68, 68)
    for b in range(DEPTH_BINS_DIM):
        p = float(bins[b])
        lo, hi, t = (c0, c1, p * 2.0) if p < 0.5 else (c1, c2, (p - 0.5) * 2.0)
        x0 = int(b * width / DEPTH_BINS_DIM)
        x1 = max(x0 + 1, int((b + 1) * width / DEPTH_BINS_DIM) - 1)
        strip[height - 3 - max(3, int(round(p * (height - 6)))) : height - 3, x0:x1] = tuple(int(round(lo[j] + t * (hi[j] - lo[j]))) for j in range(3))
    cv2.rectangle(strip, (0, 0), (width - 1, height - 1), (71, 85, 105), 1)
    return strip


def composite_showcase_frame(
    main_rgb: np.ndarray, pip_rgb: np.ndarray | None, depth_bins: Sequence[float] | np.ndarray,
    title: str, subtitle: str, speed_badge: str, agent_hud: Sequence[dict[str, Any]], mode_badge: str,
) -> np.ndarray:
    """Pure-CPU HUD + bottom-right 240x240 onboard PiP + 32-bin depth compositor."""
    base_rgb = _to_uint8_rgb(main_rgb)
    h, w = base_rgb.shape[:2]
    ov = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    dr = ImageDraw.Draw(ov, "RGBA")
    f_t, f_s, f_b, f_h = _get_font(22, True), _get_font(14, False), _get_font(15, True), _get_font(13, True)
    # Top-left title banner
    bx1 = min(w - 250, max(360, int(max(dr.textlength(title, font=f_t), dr.textlength(subtitle, font=f_s))) + 46))
    dr.rounded_rectangle((18, 16, 18 + bx1, 84), radius=10, fill=(12, 18, 28, 198), outline=(255, 255, 255, 48), width=1)
    dr.rounded_rectangle((18, 16, 24, 84), radius=3, fill=(34, 211, 238, 255))
    dr.text((34, 24), title, font=f_t, fill=(248, 250, 252, 255))
    dr.text((34, 54), subtitle, font=f_s, fill=(203, 213, 225, 255))
    # Top-right speed badge + mode pill + 3-car dots
    sw, mw = max(62, int(dr.textlength(speed_badge, font=f_b)) + 24), max(112, int(dr.textlength(mode_badge, font=f_b)) + 26)
    vis, sx0 = ("vision" in mode_badge.lower()), w - 18 - sw
    mx0 = sx0 - 10 - mw
    dr.rounded_rectangle((mx0, 16, mx0 + mw, 48), radius=8, fill=(180, 83, 9, 220) if vis else (14, 116, 144, 220),
                         outline=(251, 191, 36, 220) if vis else (56, 189, 248, 220), width=1)
    dr.text((mx0 + (mw - dr.textlength(mode_badge, font=f_b)) * 0.5, 23), mode_badge, font=f_b, fill=(255, 255, 255, 255))
    dr.rounded_rectangle((sx0, 16, w - 18, 48), radius=8, fill=(15, 23, 42, 215), outline=(255, 255, 255, 55), width=1)
    dr.text((sx0 + (sw - dr.textlength(speed_badge, font=f_b)) * 0.5, 23), speed_badge, font=f_b, fill=(248, 250, 252, 255))
    n_hud = min(3, len(agent_hud))
    if n_hud > 0:
        cx0, cy0, cw = w - 214, 56, 196
        dr.rounded_rectangle((cx0, cy0, cx0 + cw, cy0 + 14 + n_hud * 24), radius=9, fill=(12, 18, 28, 196), outline=(255, 255, 255, 44), width=1)
        for i, it in enumerate(agent_hud[:n_hud]):
            rc = it.get("color", AGENT_CHASSIS_COLORS[i % len(AGENT_CHASSIS_COLORS)])
            col = tuple(int(round(c * 255.0)) if float(c) <= 1.0 else int(round(c)) for c in rc[:3])
            st, ry = str(it.get("status", "GO" if bool(it.get("go", True)) else "STOP")), cy0 + 8 + i * 24
            dr.ellipse((cx0 + 12, ry + 3, cx0 + 24, ry + 15), fill=(*col, 255), outline=(255, 255, 255, 190), width=1)
            dr.text((cx0 + 34, ry + 1), f"{float(it.get('speed', 0.0)):4.2f} m/s", font=f_h, fill=(241, 245, 249, 255))
            dr.text((cx0 + cw - 12 - dr.textlength(st, font=f_h), ry + 1), st, font=f_h, fill=(34, 197, 94, 255) if st.upper() == "GO" else (239, 68, 68, 255))
    # Bottom-right PiP card (240x240 RGB + cyan depth corridor ROI + 32-bar depth strip)
    pip_px, strip_h, pad, cap_h = min(PIP_SIZE, max(96, h - 180)), 36, 10, 24
    card_w, card_h = pip_px + 2 * pad, pip_px + strip_h + cap_h + 2 * pad + 6
    px0, py0, cap = w - 18 - card_w, h - 18 - card_h, "Onboard View + 32-Bin Depth"
    dr.rounded_rectangle((px0, py0, px0 + card_w, py0 + card_h), radius=10, fill=(12, 18, 28, 215), outline=(255, 255, 255, 62), width=1)
    dr.text((px0 + (card_w - dr.textlength(cap, font=f_h)) * 0.5, py0 + card_h - cap_h + 2), cap, font=f_h, fill=(226, 232, 240, 255))
    out = np.ascontiguousarray(np.array(Image.alpha_composite(Image.fromarray(base_rgb, "RGB").convert("RGBA"), ov).convert("RGB"), dtype=np.uint8))
    pip = cv2.resize(_to_uint8_rgb(pip_rgb), (pip_px, pip_px), interpolation=cv2.INTER_LINEAR) if (pip_rgb is not None and np.asarray(pip_rgb).size > 0) else np.full((pip_px, pip_px, 3), (20, 28, 40), dtype=np.uint8)
    sc, ix, iy = pip_px / 224.0, px0 + pad, py0 + pad
    cv2.rectangle(pip, (int(round(DEPTH_ROI_COLS[0] * sc)), int(round(DEPTH_ROI_ROWS[0] * sc))), (int(round(DEPTH_ROI_COLS[1] * sc)), int(round(DEPTH_ROI_ROWS[1] * sc))), (34, 211, 238), 2)
    cv2.rectangle(pip, (0, 0), (pip_px - 1, pip_px - 1), (100, 116, 139), 1)
    out[iy : iy + pip_px, ix : ix + pip_px] = pip
    out[iy + pip_px + 6 : iy + pip_px + 6 + strip_h, ix : ix + pip_px] = _render_depth_strip(depth_bins, pip_px, strip_h)
    return out


class _FFmpegPipe:
    def __init__(self, out_path: str, width: int, height: int, fps: int):
        self.out_path, self.width, self.height, self.fps, self.frames_written = out_path, int(width), int(height), int(fps), 0
        os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
        cmd = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-vcodec", "rawvideo", "-pix_fmt", "rgb24",
               "-s", f"{self.width}x{self.height}", "-r", str(self.fps), "-i", "-",
               "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "18", "-preset", "medium", "-movflags", "+faststart", self.out_path]
        self._proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)

    def write(self, frame: np.ndarray) -> None:
        if self._proc is None or self._proc.stdin is None:
            return
        img = cv2.resize(frame, (self.width, self.height), interpolation=cv2.INTER_LINEAR) if frame.shape[:2] != (self.height, self.width) else frame
        self._proc.stdin.write(np.ascontiguousarray(img[:, :, :3], dtype=np.uint8).tobytes())
        self.frames_written += 1

    def close(self) -> None:
        proc, self._proc = self._proc, None
        if proc is None:
            return
        try:
            proc.stdin and proc.stdin.close()
            err = proc.stderr.read() if proc.stderr else b""
            if proc.wait(timeout=60) != 0:
                raise RuntimeError(f"ffmpeg failed for {self.out_path}: {err.decode('utf-8', 'ignore')[-400:]}")
        finally:
            if proc.poll() is None:
                proc.kill()
            proc.stderr and proc.stderr.close()


class _CrossfadeWriter:
    def __init__(self, pipe: _FFmpegPipe, cf: int = CROSSFADE_FRAMES):
        self.pipe, self.cf, self._tail = pipe, max(0, int(cf)), []

    def add_clip(self, frames: Sequence[np.ndarray]) -> None:
        if not frames:
            return
        n = min(self.cf, len(self._tail), len(frames)) if self._tail else 0
        [self.pipe.write(f) for f in (*self._tail[: len(self._tail) - n], *blend_crossfade_frames(self._tail[len(self._tail) - n :], frames[:n], n))]
        rem = frames[n:]
        cut = len(rem) - self.cf if (self.cf > 0 and len(rem) > self.cf) else 0
        [self.pipe.write(f) for f in rem[:cut]]
        self._tail = list(rem[cut:])

    def flush(self) -> None:
        [self.pipe.write(f) for f in self._tail]
        self._tail = []


def _resolve_clip_s(graph: Any, spec: ClipSpec, stagger_m: float = 0.0) -> list[float]:
    shifts = (0.0, stagger_m, 2.0 * stagger_m) if spec.from_edge_end else ((stagger_m, 0.0, -stagger_m) if spec.s_offsets[0] > spec.s_offsets[1] else (-stagger_m, 0.0, stagger_m))
    return [max(0.8, min((em := float(graph.route_edge_end_idx[int(e) * 3 + 1].item()) * float(graph.ds)) - 1.2, (em - off - sh) if spec.from_edge_end else (off + sh)))
            for e, off, sh in zip(spec.edges, spec.s_offsets, shifts)]


def _record_clip_attempt(
    env: Any, raw_env: Any, agent: Any, graph: Any, spec: ClipSpec, fps: int,
    stagger_m: float = 0.0, stream_pipe: _FFmpegPipe | None = None,
) -> tuple[list[np.ndarray], dict[str, Any]]:
    import torch

    s_vals = _resolve_clip_s(graph, spec, stagger_m=stagger_m)
    raw_env.go_signal_manager.set_unarbitrated_prob(1.0 if spec.unarbitrated else 0.0)
    raw_obs, _ = raw_env.teleport_marl_fleet([list(spec.edges)], [list(spec.tokens)], [s_vals], shield_on=False, unarbitrated_mask=bool(spec.unarbitrated))
    obs = env._flatten_obs(raw_obs)

    def _cam() -> tuple[list[float], list[float]]:
        r = raw_env.scene[f"robot_{spec.follow_agent}"]
        return compute_tracking_camera(r.data.root_pos_w[0].detach().cpu().numpy(), r.data.root_quat_w[0].detach().cpu().numpy(), spec.camera_mode, spec.static_eye, spec.static_target)

    cam_eye, cam_tgt = smooth_camera_pose(None, None, *_cam(), alpha=1.0)
    raw_env.sim.set_camera_view(eye=cam_eye, target=cam_tgt)
    _ = raw_env.render()
    raw_env.sim.render()
    raw_env.sim.render()
    frames, spd_badge, auto_reset, reset_step, fault_agents, captured = [], f"{clip_speedup(spec.stride, fps):.1f}x ({int(round(spec.steps * STEP_DT))}s sim)", False, None, [], 0
    with torch.no_grad():
        for step in range(spec.steps):
            cam_eye, cam_tgt = smooth_camera_pose(cam_eye, cam_tgt, *_cam(), alpha=0.18)
            if step % spec.stride == 0:
                raw_env.sim.set_camera_view(eye=cam_eye, target=cam_tgt)
            res = agent.act(obs, timestep=step, timesteps=spec.steps)
            outputs = res[2] if isinstance(res, (tuple, list)) and len(res) >= 3 else {}
            act = outputs.get("mean_actions") if isinstance(outputs, dict) else None
            obs, _, terminated, truncated, _ = env.step((act if act is not None else agent.policy.compute({"states": obs})[0]).clone())
            if bool((terminated[:3] | truncated[:3]).any().item()):
                auto_reset, reset_step = True, step
                ft = getattr(raw_env, "fault_terminated", None)
                fault_agents = [i for i, f in enumerate(ft[0, :3].detach().cpu().tolist()) if bool(f)] if ft is not None else []
                break
            if step % spec.stride == 0:
                ext = getattr(raw_env, "extras", {}) or {}
                spd_t, go_t = ext.get("speed"), ext.get("go_signal")
                hud = [{"speed": float(spd_t[0, i].item()) if spd_t is not None else float(raw_env.scene[f"robot_{i}"].data.root_lin_vel_b[0, 0].abs().item()),
                        "go": (g := (float(go_t[0, i].item()) > 0.5 if go_t is not None else True)), "status": "GO" if g else "STOP",
                        "color": AGENT_CHASSIS_COLORS[i % len(AGENT_CHASSIS_COLORS)]} for i in range(3)]
                pip_rgb = raw_env.cameras[spec.pip_agent].data.output["rgb"][0].detach().cpu().numpy() if raw_env.cameras else None
                d_bins = obs[spec.pip_agent, -DEPTH_BINS_DIM:].detach().cpu().numpy() if obs.shape[-1] >= DEPTH_BINS_DIM else np.zeros(DEPTH_BINS_DIM)
                comp = composite_showcase_frame(raw_env.render(), pip_rgb, d_bins, spec.title, spec.subtitle, spd_badge, hud, spec.mode_badge)
                stream_pipe.write(comp) if stream_pipe is not None else frames.append(comp)
                captured += 1
    return frames, {"name": spec.name, "planned_steps": spec.steps, "completed_steps": reset_step if auto_reset else spec.steps,
                    "frames": captured, "duration_s": round(captured / float(fps), 2), "speedup": round(clip_speedup(spec.stride, fps), 2),
                    "mode": spec.mode_badge, "s_init_m": [round(v, 2) for v in s_vals], "auto_reset": auto_reset,
                    "reset_step": reset_step, "fault_agents": fault_agents, "stagger_m": stagger_m}


def main(argv: Sequence[str] | None = None) -> int:
    args_cli = build_arg_parser().parse_args(argv)
    specs = resolve_clip_specs(args_cli.clips)
    ep_s = max(180.0, max(s.steps for s in specs) * STEP_DT + 60.0)
    os.environ.update({"ARCPRO_THREE_LOOP_GRAPH": "1", "ARCPRO_RANDOMIZE_TURN_TOKENS": "0", "ARCPRO_ENABLE_GO_SIGNAL": "1",
                       "ARCPRO_INTERSECTION_SERVER": "1", "ARCPRO_ENABLE_DEPTH": "1", "ARCPRO_MARL_NUM_AGENTS": "3",
                       "ARCPRO_MARL_STAGE": "2", "ARCPRO_UNARBITRATED_PROB": "0.0", "ARCPRO_EPISODE_LENGTH_S": str(ep_s)})
    from isaaclab.app import AppLauncher

    args_cli.enable_cameras, args_cli.headless = True, not bool(args_cli.headed)
    simulation_app, env, main_pipe = AppLauncher(args_cli).app, None, None
    try:
        from agents.skrl_marl_wrapper import SKRLMARLFlattenWrapper
        from agents.skrl_models import ARCProActor, ARCProCritic
        from arcproLab.arcpro_marl_env import ARCProDirectMARLEnv
        from arcproLab.arcpro_marl_env_cfg import ARCProMARLEnvCfg
        from mdp.track_graph import load_three_loop_graph
        from skrl.agents.torch.ppo import PPO, PPO_DEFAULT_CONFIG

        dev, cfg = getattr(args_cli, "device", None) or "cuda:0", ARCProMARLEnvCfg()
        cfg.viewer.resolution, cfg.scene.num_envs, cfg.num_agents, cfg.marl_stage = (int(args_cli.width), int(args_cli.height)), 1, 3, 2
        cfg.episode_length_s = ep_s
        cfg.enable_cameras, cfg.enable_depth, cfg.use_server, cfg.unarbitrated_prob, cfg.enable_go_signal_gate = True, True, True, 0.0, False
        cfg.__post_init__()
        raw_env = ARCProDirectMARLEnv(cfg=cfg, render_mode="rgb_array")
        env = SKRLMARLFlattenWrapper(raw_env, vision_mode=args_cli.vision_mode, training=False, augment=False, equivariant=True, enable_depth=True)
        acfg = dict(PPO_DEFAULT_CONFIG, experiment=dict(PPO_DEFAULT_CONFIG.get("experiment", {}), write_interval=0, checkpoint_interval=0))
        models = {"policy": ARCProActor(env.observation_space, env.action_space, dev, equivariant=True, vision_mode=args_cli.vision_mode),
                  "value": ARCProCritic(env.state_space, env.action_space, dev)}
        agent = PPO(models=models, memory=None, cfg=acfg, observation_space=env.observation_space, action_space=env.action_space, device=dev)
        ckpt_path = _resolve_checkpoint(args_cli.checkpoint)
        _load_ckpt(agent, ckpt_path, dev)
        graph = load_three_loop_graph(device=raw_env.device)
        env.reset()

        out_mp4 = os.path.abspath(args_cli.output)
        main_pipe = _FFmpegPipe(out_mp4, args_cli.width, args_cli.height, args_cli.fps)
        montage, clip_metas, direct = _CrossfadeWriter(main_pipe, CROSSFADE_FRAMES), [], (len(specs) == 1 and specs[0].name in ("full_lap", "grand_loop"))
        for spec in specs:
            frames, meta = _record_clip_attempt(env, raw_env, agent, graph, spec, args_cli.fps, 0.0, main_pipe if direct else None)
            meta["retried"] = False
            if not direct:
                if meta["auto_reset"]:
                    rf, rm = _record_clip_attempt(env, raw_env, agent, graph, spec, args_cli.fps, 0.3)
                    rm["retried"], rm["first_attempt_reset_step"] = True, meta["reset_step"]
                    if (not rm["auto_reset"]) or rm["completed_steps"] >= meta["completed_steps"]:
                        frames, meta = rf, rm
                if args_cli.save_clips_dir:
                    cp = _FFmpegPipe(os.path.join(args_cli.save_clips_dir, f"{spec.name}.mp4"), args_cli.width, args_cli.height, args_cli.fps)
                    try:
                        [cp.write(f) for f in frames]
                    finally:
                        cp.close()
                montage.add_clip(frames)
            clip_metas.append(meta)
            print(f"[MARLRecorder] {spec.name}: {meta['frames']}f ({meta['duration_s']}s @ {meta['speedup']}x) reset={meta['auto_reset']}", flush=True)
        if not direct:
            montage.flush()
        total_frames, pipe_ref, main_pipe = main_pipe.frames_written, main_pipe, None
        pipe_ref.close()
        payload = {"timestamp": datetime.datetime.now(datetime.timezone.utc).isoformat(), "output": out_mp4, "checkpoint": ckpt_path,
                   "width": int(args_cli.width), "height": int(args_cli.height), "fps": int(args_cli.fps),
                   "crossfade_frames": 0 if direct else CROSSFADE_FRAMES, "total_frames": total_frames,
                   "total_duration_s": round(total_frames / float(args_cli.fps), 2), "clips": clip_metas}
        with open(f"{out_mp4}.json", "w", encoding="utf-8") as fp:
            json.dump(payload, fp, indent=2)
        print(f"[MARLRecorder] Saved ({payload['total_duration_s']}s, {total_frames}f): {out_mp4}", flush=True)
        return 0
    except Exception:
        traceback.print_exc()
        return 1
    finally:
        for obj in (main_pipe, env):
            if obj is not None:
                with contextlib.suppress(Exception):
                    obj.close()
        simulation_app.close()


if __name__ == "__main__":
    sys.exit(main())
