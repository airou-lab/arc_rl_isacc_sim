#!/usr/bin/env python3
"""Headed Isaac Sim 5.1 GUI Viewer for Reconstructed Metric AIROU Mini-City NuRec `.usdz` Twins.

Features:
  - Disables DLSS & TAA by default (`/rtx/post/aa/op=0`, `/rtx/post/taa/enabled=False`,
    `/rtx-transient/dlssg/enabled=False`) for razor-sharp native 3DGUT splat rendering
    (pass `--keep_dlss` to restore default AA).
  - Supports spawning F1Tenth robots directly on any extracted lane pose from
    `minicity_lanes_and_spawns.json` via `--spawn_id S03` or `--spawn_id S03,S12`
    (pass `--list_spawns` to print all available spawn IDs without launching Isaac Sim).
  - Falls back cleanly to legacy `--boundaries_npz` closed-loop centerlines if `--lanes_json`
    is unavailable.

Example usage:
  ./venv/bin/python arcproLab/scripts/view_minicity_gui.py --list_spawns
  /home/arika/IsaacLab/isaaclab.sh -p arcproLab/scripts/view_minicity_gui.py --spawn_id S03,S12
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import warnings
from collections.abc import Sequence
from pathlib import Path
from typing import Any

_REPO_ROOT = Path(__file__).resolve().parents[2]
_ARCPRO_DIR = _REPO_ROOT / "arcproLab"
for _p in (str(_REPO_ROOT), str(_ARCPRO_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from arcproLab.mdp.minicity_lanes import (
    F1TENTH_SPAWN_Z_M,
    configure_nurec_gui_rtx_settings,
    load_lanes_and_spawns,
    resolve_spawn_poses,
)


def build_arg_parser(*, include_app_launcher: bool = True) -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Headed Isaac Sim 5.1 GUI Viewer for AIROU Mini-City NuRec Twin.")
    p.add_argument(
        "--usdz",
        type=str,
        default="logs/nurec_recon/minicity_20261225/minicity_metric_sh3.usdz",
        help="Path to calibrated metric mini-city .usdz",
    )
    p.add_argument(
        "--lanes_json",
        type=str,
        default="logs/nurec_recon/minicity_20261225/renders/minicity_lanes_and_spawns.json",
        help="Path to extracted minicity_lanes_and_spawns.json (or .npz)",
    )
    p.add_argument(
        "--boundaries_npz",
        type=str,
        default="logs/nurec_recon/minicity_20261225/renders/minicity_road_boundaries.npz",
        help="Fallback path to legacy minicity_road_boundaries.npz",
    )
    p.add_argument(
        "--spawn_id",
        type=str,
        default="auto",
        help="Spawn ID(s) from lanes_json: 'auto', 'S03', 'S03,S12', or integer index",
    )
    p.add_argument(
        "--list_spawns",
        action="store_true",
        default=False,
        help="Print available spawn IDs from --lanes_json and exit without launching Isaac Sim",
    )
    p.add_argument(
        "--checkpoint",
        type=str,
        default="logs/nurec_recon/minicity_20261225/marl_adaptation/minicity_kl_adapted_final.pt",
        help="Policy checkpoint (.pt) to drive the F1Tenth cars live",
    )
    p.add_argument("--num_agents", type=int, default=2, choices=[1, 2, 3])
    p.add_argument("--keep_dlss", action="store_true", default=False, help="Keep default RTX DLSS/TAA (disabled by default for crisp 3DGUT splats)")
    p.add_argument("--eye", type=float, nargs=3, default=[-0.35, -2.15, 1.85], help="Initial GUI camera eye (below ceiling)")
    p.add_argument("--lookat", type=float, nargs=3, default=[-2.20, 0.45, 0.18], help="Initial GUI camera look-at target")
    if include_app_launcher:
        from isaaclab.app import AppLauncher

        AppLauncher.add_app_launcher_args(p)
    return p


def print_spawn_table(lanes_path: str | Path) -> int:
    """Pure-CPU helper printing all verified spawn poses from `lanes_path`."""
    data = load_lanes_and_spawns(lanes_path)
    spawns = data.get("spawn_poses", [])
    print(f"Available F1Tenth Spawns in {lanes_path} ({len(spawns)} total):")
    print(f"  {'ID':<5} {'Lane Name':<18} {'X (m)':>8} {'Y (m)':>8} {'Z (m)':>7} {'Yaw':>8} {'Width':>7} {'NoseClr':>8}")
    for sp in spawns:
        px, py, pz = sp["pos_xyz"]
        print(
            f"  {sp['spawn_id']:<5} {sp.get('lane_name', ''):<18} {px:+8.3f} {py:+8.3f} {pz:7.3f} "
            f"{sp.get('travel_yaw_deg', 0.0):+7.1f}d {sp.get('lane_width_m', 0.0):6.2f}m {sp.get('nose_clear_m', 0.0):7.2f}m"
        )
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    # Handle --list_spawns cleanly on pure CPU without importing IsaacLab/Omniverse!
    pre_parser = build_arg_parser(include_app_launcher=False)
    pre_args, _ = pre_parser.parse_known_args(argv)
    if pre_args.list_spawns:
        return print_spawn_table(Path(pre_args.lanes_json).resolve())

    from isaaclab.app import AppLauncher

    parser = build_arg_parser(include_app_launcher=True)
    args = parser.parse_args(argv)

    usdz_abs = str(Path(args.usdz).resolve())
    lanes_path = Path(args.lanes_json).resolve()
    npz_abs = str(Path(args.boundaries_npz).resolve())
    ckpt_abs = str(Path(args.checkpoint).resolve())

    lanes_data: dict[str, Any] | None = None
    selected_spawns: list[dict[str, Any]] = []
    if lanes_path.is_file():
        lanes_data = load_lanes_and_spawns(lanes_path)
        selected_spawns = resolve_spawn_poses(
            lanes_data,
            spawn_spec=str(args.spawn_id),
            num_agents=int(args.num_agents),
        )
    elif str(args.spawn_id).strip().lower() != "auto":
        raise FileNotFoundError(f"--spawn_id '{args.spawn_id}' requested, but --lanes_json not found: {lanes_path}")

    # Configure NuRec split backend + flat_indoor Z=0 PhysX floor proxy BEFORE AppLauncher
    os.environ["ARCPRO_TRACK_BACKEND"] = "nurec"
    os.environ["ARCPRO_TRACK_VISUAL_USD"] = usdz_abs
    os.environ["ARCPRO_TRACK_COLLISION_USD"] = "flat_indoor"
    os.environ.pop("ARCPRO_NUREC_ALIGN_JSON", None)
    os.environ["ARCPRO_MASK_MAP_TELEMETRY"] = "1"
    os.environ["ARCPRO_INDOOR_PHYSICS_DR"] = "0"
    os.environ["ARCPRO_ENABLE_INDOOR_VISUAL_DR"] = "0"
    os.environ["ARCPRO_INDOOR_MIMIC_ENV"] = "0"
    os.environ["ARCPRO_ENABLE_DEPTH"] = "1"
    os.environ["ARCPRO_MARL_NUM_AGENTS"] = str(args.num_agents)
    os.environ["ARCPRO_MARL_STAGE"] = "2"
    os.environ["ARCPRO_UNARBITRATED_PROB"] = "1.0"
    args.enable_cameras = True
    args.headless = False

    app_launcher = AppLauncher(args)
    simulation_app = app_launcher.app

    applied_rtx = configure_nurec_gui_rtx_settings(disable_dlss_taa=not bool(args.keep_dlss))
    warnings.filterwarnings("ignore", category=DeprecationWarning)

    import numpy as np
    import torch
    from agents.skrl_marl_wrapper import SKRLMARLFlattenWrapper
    from agents.skrl_models import ARCProActor

    from arcproLab.arcpro_marl_env import ARCProDirectMARLEnv, _quat_to_yaw, _wrap_angle
    from arcproLab.arcpro_marl_env_cfg import ARCProMARLEnvCfg
    from arcproLab.mdp.marl_fleet_core import build_marl_critic_state
    from arcproLab.mdp.traffic_manager import (
        compute_obb_collision_2d,
        compute_rss_safe_distance,
    )

    class MiniCityGUIEnv(ARCProDirectMARLEnv):
        """Interactive GUI MARL environment on extracted Mini-City RHD lanes or legacy loop."""

        def __init__(
            self,
            cfg: ARCProMARLEnvCfg,
            *,
            lanes_payload: dict[str, Any] | None,
            spawns_list: list[dict[str, Any]],
            fallback_npz_path: str,
            **kwargs: Any,
        ):
            super().__init__(cfg, **kwargs)
            dev = self.device
            self._mc_spawns = spawns_list
            self._mc_multi_lane = lanes_payload is not None and lanes_payload["_flat_xy"].shape[0] > 0

            if self._mc_multi_lane and lanes_payload is not None:
                self._mc_cl_xy = torch.tensor(lanes_payload["_flat_xy"], device=dev, dtype=torch.float32)
                self._mc_cl_yaw = torch.tensor(lanes_payload["_flat_yaw"], device=dev, dtype=torch.float32)
                self._mc_cl_kappa = torch.tensor(lanes_payload["_flat_kappa"], device=dev, dtype=torch.float32)
                self._mc_n_wp = int(self._mc_cl_xy.shape[0])
                self._mc_loop_len = 16.0
                self._mc_ds = 0.04
                self._mc_max_lat = 0.65
            else:
                topo = np.load(fallback_npz_path)
                self._mc_cl_xy = torch.tensor(topo["centerline_xyz"][:, :2], device=dev, dtype=torch.float32)
                self._mc_cl_yaw = torch.tensor(topo["centerline_yaw"], device=dev, dtype=torch.float32)
                self._mc_cl_kappa = torch.tensor(topo["centerline_kappa"], device=dev, dtype=torch.float32)
                self._mc_n_wp = int(self._mc_cl_xy.shape[0])
                self._mc_loop_len = float(topo["loop_length_m"][0])
                self._mc_ds = max(self._mc_loop_len / max(self._mc_n_wp, 1), 1e-3)
                half_road = float(topo["half_road_width_m"][0])
                self._mc_max_lat = max(0.45, min(0.65, 0.85 * half_road))

            self._mc_prev_idx = torch.zeros((self.num_envs, int(self.cfg.num_agents)), device=dev, dtype=torch.long)
            self._mc_turn_tokens = torch.zeros((self.num_envs, int(self.cfg.num_agents)), device=dev, dtype=torch.float32)

        def _query_minicity_geometry(self, pos_xy: torch.Tensor, phys_yaw: torch.Tensor) -> dict[str, torch.Tensor]:
            E, N = pos_xy.shape[0], pos_xy.shape[1]
            flat = pos_xy.reshape(E * N, 2)
            flat_yaw = phys_yaw.reshape(E * N)
            d2 = ((flat[:, None, :] - self._mc_cl_xy[None, :, :]) ** 2).sum(dim=-1)
            if self._mc_multi_lane:
                # Prefer nearest lane waypoint aligned with current heading (distinguishes opposing RHD lanes!)
                dyaw = _wrap_angle(flat_yaw[:, None] - self._mc_cl_yaw[None, :]).abs()
                cost = d2 + 0.18 * (dyaw > (0.5 * math.pi)).float()
                wp_idx = torch.argmin(cost, dim=1)
            else:
                wp_idx = torch.argmin(d2, dim=1)
            cl_p = self._mc_cl_xy[wp_idx]
            cl_yaw = self._mc_cl_yaw[wp_idx]
            kappa = self._mc_cl_kappa[wp_idx]
            if self._mc_multi_lane:
                look_kappa = kappa
            else:
                step_offs = torch.tensor([6, 10, 14, 18, 22], device=self.device, dtype=torch.long)
                la_k = self._mc_cl_kappa[(wp_idx[:, None] + step_offs[None, :]) % self._mc_n_wp]
                look_kappa = la_k[torch.arange(E * N, device=self.device), torch.argmax(la_k.abs(), dim=1)]
            rel = flat - cl_p
            lat_err = -torch.sin(cl_yaw) * rel[:, 0] + torch.cos(cl_yaw) * rel[:, 1]
            head_err = _wrap_angle(flat_yaw - cl_yaw)
            return {
                "wp_idx": wp_idx.view(E, N),
                "lat_err": lat_err.view(E, N),
                "head_err": head_err.view(E, N),
                "kappa": kappa.view(E, N),
                "look_kappa": look_kappa.view(E, N),
            }

        def _evaluate_fleet_state(self, *, step_fsm: bool) -> None:
            e_num, n_agents, origins = self.num_envs, int(self.cfg.num_agents), self.scene.env_origins
            pos_en = torch.stack([r.data.root_pos_w - origins for r in self.robots], dim=1)
            phys_yaw = torch.stack([_quat_to_yaw(r.data.root_quat_w) for r in self.robots], dim=1)
            lin_b = torch.stack([r.data.root_lin_vel_b for r in self.robots], dim=1)
            tel_speed = torch.norm(lin_b[..., :2], dim=-1)
            lat_vel_b = torch.clamp(lin_b[..., 1], min=-2.0, max=2.0)
            yaw_rate = torch.stack([r.data.root_ang_vel_b[:, 2] for r in self.robots], dim=1)

            geo = self._query_minicity_geometry(pos_en[..., :2], phys_yaw)
            wp_idx = geo["wp_idx"]
            if step_fsm:
                self._distance = torch.nan_to_num(self._distance + tel_speed * self.step_dt, nan=0.0)
                self._mc_prev_idx = wp_idx.clone()

            inter_car_col = torch.zeros((e_num, n_agents), device=self.device, dtype=torch.bool)
            opp_in_lane = torch.zeros((e_num, n_agents), device=self.device, dtype=torch.bool)
            d_gap_lead = torch.full((e_num, n_agents), 5.0, device=self.device, dtype=torch.float32)
            v_rel_lead = torch.zeros((e_num, n_agents), device=self.device, dtype=torch.float32)
            ttc_inv = torch.zeros((e_num, n_agents), device=self.device, dtype=torch.float32)
            rss_viol = torch.zeros((e_num, n_agents), device=self.device, dtype=torch.float32)
            nearest_lat = torch.zeros((e_num, n_agents), device=self.device, dtype=torch.float32)
            if n_agents >= 2:
                ones_active = torch.ones((e_num, 1), device=self.device, dtype=torch.bool)
                for i in range(n_agents):
                    for j in range(n_agents):
                        if i == j:
                            continue
                        col_ij, _ = compute_obb_collision_2d(
                            pos_en[:, i, :2], phys_yaw[:, i],
                            pos_en[:, j : j + 1, :2], phys_yaw[:, j : j + 1],
                            ones_active, half_len=0.24, half_wid=0.155,
                        )
                        inter_car_col[:, i] |= col_ij
                        rel_ij = pos_en[:, j, :2] - pos_en[:, i, :2]
                        ci, si = torch.cos(phys_yaw[:, i]), torch.sin(phys_yaw[:, i])
                        fwd_ij = ci * rel_ij[:, 0] + si * rel_ij[:, 1]
                        lat_ij = -si * rel_ij[:, 0] + ci * rel_ij[:, 1]
                        in_front = (fwd_ij > 0.15) & (fwd_ij <= 2.50) & (lat_ij.abs() < 0.28)
                        gap_ij = torch.clamp(fwd_ij - 0.45, min=0.0)
                        better = in_front & (gap_ij < d_gap_lead[:, i])
                        opp_in_lane[:, i] |= in_front
                        d_gap_lead[:, i] = torch.where(better, gap_ij, d_gap_lead[:, i])
                        v_close = torch.clamp(tel_speed[:, i] - tel_speed[:, j], min=0.0)
                        v_rel_lead[:, i] = torch.where(better, tel_speed[:, i] - tel_speed[:, j], v_rel_lead[:, i])
                        ttc_ij = torch.where(v_close > 0.05, 1.0 / torch.clamp(gap_ij / v_close.clamp(min=0.05), min=0.20), torch.zeros_like(gap_ij))
                        ttc_inv[:, i] = torch.where(better, ttc_ij, ttc_inv[:, i])
                        d_rss = compute_rss_safe_distance(tel_speed[:, i], tel_speed[:, j])
                        rss_viol[:, i] = torch.where(better, torch.clamp((d_rss - gap_ij) / d_rss.clamp(min=0.10), 0.0, 1.0), rss_viol[:, i])
                        nearest_lat[:, i] = torch.where(better, lat_ij, nearest_lat[:, i])

            ttc_lead = torch.where(ttc_inv > 1e-4, 1.0 / ttc_inv.clamp(min=1e-4), torch.full_like(ttc_inv, 10.0))
            fleet = {
                "opp_in_lane": opp_in_lane, "d_gap_lead": d_gap_lead, "v_rel_lead": v_rel_lead,
                "ttc_lead": ttc_lead, "ttc_inv": ttc_inv, "rss_violation_ratio": rss_viol,
                "nearest_opp_lat_signed": nearest_lat, "inter_car_collision": inter_car_col,
                "peer2_d_gap_norm": torch.ones((e_num, n_agents), device=self.device),
                "peer2_v_rel": torch.zeros((e_num, n_agents), device=self.device),
                "peer2_lat_signed": torch.zeros((e_num, n_agents), device=self.device),
                "jct_priority_rank_norm": torch.zeros((e_num, n_agents), device=self.device),
                "jct_conflict_ttc_inv": torch.zeros((e_num, n_agents), device=self.device),
                "pass_corridor_clear": torch.zeros((e_num, n_agents), device=self.device),
            }
            self._go_signal.fill_(1.0)
            pass_cmd = torch.zeros_like(self._go_signal)
            self._mc_turn_tokens.zero_()
            self._tel_12d = torch.nan_to_num(
                torch.stack([
                    self._mc_turn_tokens, self._go_signal, pass_cmd, tel_speed, yaw_rate,
                    self._eff_actions[..., 0], self._eff_actions[..., 1], lat_vel_b,
                    geo["lat_err"], geo["head_err"], geo["look_kappa"], self._distance,
                ], dim=-1),
                nan=0.0, posinf=0.0, neginf=0.0,
            )
            self._critic_24d = build_marl_critic_state(self._tel_12d, fleet)
            self._fleet_metrics = fleet
            self._step_cache = {"pos_en": pos_en, "tel_speed": tel_speed, "lat_err": geo["lat_err"], "head_err": geo["head_err"], "wp_idx": wp_idx}

        def _get_dones(self) -> tuple[dict[str, torch.Tensor], dict[str, torch.Tensor]]:
            sc = self._step_cache
            grace = (self.episode_length_buf <= 20).unsqueeze(1)
            fault = (~grace) & (
                (sc["lat_err"].abs() > self._mc_max_lat)
                | (sc["head_err"].abs() > 1.45)
                | (sc["pos_en"][..., 2] < -0.05)
                | (sc["pos_en"][..., 2] > 0.60)
                | self._fleet_metrics["inter_car_collision"]
            )
            any_fault = fault.any(dim=1)
            t_out = self.episode_length_buf >= self.max_episode_length
            self.fault_terminated = fault
            self.innocent_truncated = any_fault.unsqueeze(1) & (~fault)
            self.time_out_buf = t_out
            self._env_reset_mask = any_fault | t_out
            self._sync_fault_extras(speed=sc["tel_speed"], lat_err=sc["lat_err"])
            return (
                {aid: self.fault_terminated[:, i] for i, aid in enumerate(self.possible_agents)},
                {aid: (self.time_out_buf | self.innocent_truncated[:, i]) for i, aid in enumerate(self.possible_agents)},
            )

        def _get_rewards(self) -> dict[str, torch.Tensor]:
            return {aid: torch.zeros((self.num_envs,), device=self.device) for aid in self.possible_agents}

        def _reset_idx(self, env_ids: Sequence[int] | torch.Tensor) -> None:
            ids = torch.as_tensor(env_ids, device=self.device, dtype=torch.long).view(-1)
            if ids.numel() == 0:
                return
            super(ARCProDirectMARLEnv, self)._reset_idx(ids)
            e_sub, n_agents = int(ids.numel()), int(self.cfg.num_agents)
            origins = self.scene.env_origins[ids]
            zeros_vel = torch.zeros((e_sub, 6), device=self.device, dtype=torch.float32)

            if self._mc_spawns:
                for i, robot in enumerate(self.robots):
                    sp = self._mc_spawns[i % len(self._mc_spawns)]
                    pos = torch.tensor([sp["pos_xyz"]], device=self.device, dtype=torch.float32).expand(e_sub, -1)
                    quat = torch.tensor([sp["quat_wxyz"]], device=self.device, dtype=torch.float32).expand(e_sub, -1)
                    robot.write_root_pose_to_sim(torch.cat([origins + pos, quat], dim=-1), env_ids=ids)
                    robot.write_root_velocity_to_sim(zeros_vel, env_ids=ids)
                    robot.write_joint_state_to_sim(robot.data.default_joint_pos[ids], torch.zeros_like(robot.data.joint_vel[ids]), env_ids=ids)
            else:
                base_wp = 140
                sep_wps = self._mc_n_wp // max(n_agents, 1)
                for i, robot in enumerate(self.robots):
                    wi = torch.full((e_sub,), (base_wp + i * sep_wps) % self._mc_n_wp, device=self.device, dtype=torch.long)
                    xy, yaw = self._mc_cl_xy[wi], self._mc_cl_yaw[wi]
                    pos = torch.stack([xy[:, 0], xy[:, 1], torch.full_like(xy[:, 0], F1TENTH_SPAWN_Z_M)], dim=-1)
                    quat = torch.stack([torch.cos(0.5 * yaw), torch.zeros_like(yaw), torch.zeros_like(yaw), torch.sin(0.5 * yaw)], dim=-1)
                    robot.write_root_pose_to_sim(torch.cat([origins + pos, quat], dim=-1), env_ids=ids)
                    robot.write_root_velocity_to_sim(zeros_vel, env_ids=ids)
                    robot.write_joint_state_to_sim(robot.data.default_joint_pos[ids], torch.zeros_like(robot.data.joint_vel[ids]), env_ids=ids)
                    self._mc_prev_idx[ids, i] = wi

            self.stalled_agent_mask[ids] = False
            self._go_signal[ids] = 1.0
            for buf in (self._raw_actions, self._eff_actions, self._steer_targets, self._drive_targets, self._distance):
                buf[ids] = 0.0
            self.scene.write_data_to_sim()
            self.sim.forward()
            self.sim.render()
            self.scene.update(dt=0.0)
            self._evaluate_fleet_state(step_fsm=False)

    env = None
    try:
        device = getattr(args, "device", None) or "cuda:0"
        env_cfg = ARCProMARLEnvCfg()
        env_cfg.scene.num_envs = 1
        env_cfg.num_agents = int(args.num_agents)
        env_cfg.marl_stage = 2
        env_cfg.enable_cameras = True
        env_cfg.enable_depth = True
        env_cfg.use_server = False
        env_cfg.enable_go_signal_gate = False
        env_cfg.unarbitrated_prob = 1.0
        env_cfg.episode_length_s = 120.0
        env_cfg.viewer.eye = tuple(float(v) for v in args.eye)
        env_cfg.viewer.lookat = tuple(float(v) for v in args.lookat)
        env_cfg.__post_init__()

        raw_env = MiniCityGUIEnv(
            cfg=env_cfg,
            lanes_payload=lanes_data,
            spawns_list=selected_spawns,
            fallback_npz_path=npz_abs,
        )
        env = SKRLMARLFlattenWrapper(raw_env, vision_mode="rgb", training=False, equivariant=True, enable_depth=True)

        policy = ARCProActor(env.observation_space, env.action_space, device, equivariant=True, vision_mode="rgb").to(device)
        ckpt_data = torch.load(ckpt_abs, map_location=device, weights_only=False)
        sub = ckpt_data.get("models") if isinstance(ckpt_data, dict) and isinstance(ckpt_data.get("models"), dict) else {}
        policy_sd = ckpt_data.get("policy", sub.get("policy", ckpt_data)) if isinstance(ckpt_data, dict) else ckpt_data
        policy.load_state_dict(policy_sd, strict=False)
        policy.eval()

        spawn_desc = ", ".join(f"{s['spawn_id']}({s.get('lane_name', '')})" for s in selected_spawns) if selected_spawns else "legacy_loop"
        print("=" * 76, flush=True)
        print("  AIROU Mini-City NuRec 3DGUT Twin — Interactive Isaac Sim 5.1 GUI", flush=True)
        print(f"  USDZ:   {usdz_abs}", flush=True)
        print(f"  Policy: {ckpt_abs}", flush=True)
        print(f"  Spawns: {spawn_desc}", flush=True)
        print(f"  RTX AA: /rtx/post/aa/op={applied_rtx.get('/rtx/post/aa/op', 'default')} (DLSS/TAA {'OFF' if not args.keep_dlss else 'DEFAULT'})", flush=True)
        print("  Tip:    Switch Perspective -> Cameras -> Robot_0/Chassis/CameraSensor for bumper view!", flush=True)
        print("=" * 76, flush=True)

        states, _ = env.reset()
        step_i = 0
        while simulation_app.is_running():
            with torch.no_grad():
                mean_act, _, _ = policy.compute({"states": states}, role="policy")
                actions = torch.clamp(mean_act, -1.0, 1.0)
            states, _, _, _, _ = env.step(actions)
            step_i += 1
            if step_i % 100 == 0:
                spd = float(raw_env.extras["speed"].mean().item()) if "speed" in raw_env.extras else 0.0
                lat = float(raw_env.extras["lat_err"].abs().mean().item()) if "lat_err" in raw_env.extras else 0.0
                print(f"[MiniCity GUI] Step {step_i:5d} | mean_speed={spd:.2f} m/s | mean_|lat|={lat:.3f} m", flush=True)
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        if env is not None:
            env.close()
        simulation_app.close()


if __name__ == "__main__":
    raise SystemExit(main())
