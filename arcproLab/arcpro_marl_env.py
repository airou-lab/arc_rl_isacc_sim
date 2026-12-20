# Copyright (c) 2022-2024, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause
"""DirectMARLEnv implementation with Multi-TiledCamera for Milestone M008."""

from __future__ import annotations

from collections.abc import Sequence
import math
import sys
from typing import Any

import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation
from isaaclab.envs import DirectMARLEnv
from isaaclab.envs.common import AgentID, EnvStepReturn, ObsType, StateType
from isaaclab.sensors import ContactSensor, ContactSensorCfg, TiledCamera, TiledCameraCfg
import torch

try:
    from arcproLab.arcpro_marl_env_cfg import AGENT_CHASSIS_COLORS, ARCProMARLEnvCfg, build_marl_camera_data_types, build_marl_track_spawns
    from arcproLab.mdp.curriculum_config import get_lookahead_distance
    from arcproLab.mdp.go_signal_manager import GoSignalManager
    from arcproLab.mdp.indoor_mimic_env import build_indoor_dome_light_cfg, randomize_indoor_mimic_materials, spawn_indoor_mimic_env
    from arcproLab.mdp.intersection_adapter import IntersectionAdapter
    from arcproLab.mdp.marl_fleet_core import build_marl_critic_state, compute_marl_fleet_metrics, sample_conflict_free_marl_spawns
    from arcproLab.mdp.marl_rewards import OvertakeStateMachine, compute_marl_step_dones, compute_marl_step_rewards
    from arcproLab.mdp.road_manager import RoadManager
    from arcproLab.mdp.track_graph import JUNCTION_18_CENTER, JUNCTION_55_CENTER, sample_route_pose_3d
    from arcproLab.mdp.track_manager import TrackManager
    from arcproLab.mdp.track_topology import TELEMETRY_DIM, in_four_way_junction, in_stop_bar, in_stop_bar_approach
except ImportError:
    from arcpro_marl_env_cfg import AGENT_CHASSIS_COLORS, ARCProMARLEnvCfg, build_marl_camera_data_types, build_marl_track_spawns
    from mdp.curriculum_config import get_lookahead_distance
    from mdp.go_signal_manager import GoSignalManager
    from mdp.indoor_mimic_env import build_indoor_dome_light_cfg, randomize_indoor_mimic_materials, spawn_indoor_mimic_env
    from mdp.intersection_adapter import IntersectionAdapter
    from mdp.marl_fleet_core import build_marl_critic_state, compute_marl_fleet_metrics, sample_conflict_free_marl_spawns
    from mdp.marl_rewards import OvertakeStateMachine, compute_marl_step_dones, compute_marl_step_rewards
    from mdp.road_manager import RoadManager
    from mdp.track_graph import JUNCTION_18_CENTER, JUNCTION_55_CENTER, sample_route_pose_3d
    from mdp.track_manager import TrackManager
    from mdp.track_topology import TELEMETRY_DIM, in_four_way_junction, in_stop_bar, in_stop_bar_approach

_WHEELBASE_M, _HALF_TRACK_M, _MAX_STEER_RAD = 0.33, 0.14, 0.68
_DRIVE_SCALE, _DRIVE_OFFSET, _HALF_HFOV_RAD = 20.0, 20.0, math.atan(6.06 / (2.0 * 1.93))


def _wrap_angle(angle: torch.Tensor) -> torch.Tensor:
    return torch.atan2(torch.sin(angle), torch.cos(angle))


def _quat_to_yaw(q: torch.Tensor) -> torch.Tensor:
    return torch.atan2(2.0 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]), 1.0 - 2.0 * (q[:, 2] ** 2 + q[:, 3] ** 2))


def _split_drive_joints(joint_names: list[str]) -> tuple[list[int], list[int]]:
    right = [i for i, n in enumerate(joint_names) if n.endswith(("_R", "R")) or "_R_" in n or "Right" in n]
    rset = set(right)
    return [i for i in range(len(joint_names)) if i not in rset], right


class ARCProDirectMARLEnv(DirectMARLEnv):
    """Multi-ego decentralized F1Tenth MARL environment with per-agent TiledCameras."""

    cfg: ARCProMARLEnvCfg

    def __init__(self, cfg: ARCProMARLEnvCfg, render_mode: str | None = None, **kwargs: Any):
        if len(cfg.possible_agents) != int(cfg.num_agents):
            cfg.__post_init__()
        super().__init__(cfg, render_mode, **kwargs)
        e_num, n_agents, dev = self.num_envs, int(self.cfg.num_agents), self.device
        self.robots = [self.scene.articulations[f"robot_{i}"] for i in range(n_agents)]
        self.contact_sensors = [self.scene.sensors[f"contact_forces_{i}"] for i in range(n_agents)]
        self.ground_sensors = [self.scene.sensors[f"ground_contact_{i}"] for i in range(n_agents)]
        self.cameras = [self.scene.sensors[f"tiled_camera_{i}"] for i in range(n_agents)] if self.cfg.enable_cameras else []

        self._steer_joint_ids, self._drive_joint_ids, self._drive_left_idx, self._drive_right_idx = [], [], [], []
        for robot in self.robots:
            s_ids, s_names = robot.find_joints(["Joint_Steer_L", "Joint_Steer_R"])
            self._steer_joint_ids.append([s_ids[s_names.index("Joint_Steer_L")], s_ids[s_names.index("Joint_Steer_R")]])
            d_ids, d_names = robot.find_joints(["Joint_Drive_.*"])
            self._drive_joint_ids.append(d_ids)
            l_idx, r_idx = _split_drive_joints(d_names)
            self._drive_left_idx.append(l_idx)
            self._drive_right_idx.append(r_idx)

        self.track_manager = TrackManager(device=dev)
        self.track_manager.ensure_synced()
        self.graph = self.track_manager.ensure_graph_loaded()
        self.road_manager = RoadManager(num_envs=e_num, num_agents=n_agents, device=dev)
        self.road_manager.set_graph_mode(True, allowed_tokens=list(self.cfg.allowed_tokens))
        self.intersection_adapter = IntersectionAdapter(num_envs=e_num, device=dev, num_agents=n_agents, virtual_traffic_enabled=False)
        self.go_signal_manager = GoSignalManager(
            num_envs=e_num, device=dev, enabled=True, use_server=bool(self.cfg.use_server),
            adapter=self.intersection_adapter, num_agents=n_agents, unarbitrated_prob=float(self.cfg.unarbitrated_prob),
        )
        self.overtake_sm = OvertakeStateMachine(e_num, n_agents, device=dev)

        self._j55_xy = torch.tensor(JUNCTION_55_CENTER, device=dev, dtype=torch.float32)
        self._j18_xy = torch.tensor(JUNCTION_18_CENTER, device=dev, dtype=torch.float32)
        self._raw_actions = torch.zeros((e_num, n_agents, 2), device=dev, dtype=torch.float32)
        self._eff_actions = torch.zeros((e_num, n_agents, 2), device=dev, dtype=torch.float32)
        self._steer_targets = torch.zeros((e_num, n_agents, 2), device=dev, dtype=torch.float32)
        self._drive_targets = torch.zeros((e_num, n_agents, max(1, len(self._drive_joint_ids[0]))), device=dev, dtype=torch.float32)
        self._go_signal = torch.ones((e_num, n_agents), device=dev, dtype=torch.float32)
        for dt, names in (
            (torch.float32, ("_distance", "_cumulative_wp_index", "_max_cumulative_wp_index", "_wp_delta", "_prev_pbrs_phi")),
            (torch.long, ("_prev_wp_idx", "_prev_route_ids", "_stationary_timer")),
            (torch.bool, ("stalled_agent_mask", "fault_terminated", "innocent_truncated", "_holding_legally")),
        ):
            for name in names:
                setattr(self, name, torch.zeros((e_num, n_agents), device=dev, dtype=dt))
        self._jct_entry_steps = torch.full((e_num, n_agents), -1, device=dev, dtype=torch.long)
        self._stagnation_state = {
            k: torch.zeros((e_num, n_agents), device=dev, dtype=dt)
            for k, dt in (("timer", torch.long), ("ref_wp", torch.float32), ("cum_wp", torch.float32), ("prev_wp", torch.long))
        }
        self.time_out_buf = torch.zeros((e_num,), device=dev, dtype=torch.bool)
        self._env_reset_mask = torch.zeros((e_num,), device=dev, dtype=torch.bool)
        self._tel_12d = torch.zeros((e_num, n_agents, TELEMETRY_DIM), device=dev, dtype=torch.float32)
        self._critic_24d = build_marl_critic_state(self._tel_12d, None)
        self._fleet_metrics, self._overtake_out, self._step_cache = {}, {}, {}

    def _setup_scene(self) -> None:
        for path, cfg_obj, kw in (
            ("/World/light", sim_utils.DistantLightCfg(intensity=1500.0, color=(1.0, 1.0, 1.0)), {}),
            ("/World/domeLight", build_indoor_dome_light_cfg(sim_utils, self.cfg.indoor_mimic_env), {}),
            ("/World/defaultGroundPlane", sim_utils.GroundPlaneCfg(size=(800.0, 800.0)), {"translation": (0.0, 0.0, -0.50)}),
            *build_marl_track_spawns(self.cfg, self.scene.env_regex_ns),
        ):
            cfg_obj.func(path, cfg_obj, **kw)
        if not self.scene.stage.GetPrimAtPath("/World/Looks").IsValid():
            sim_utils.create_prim("/World/Looks", "Scope", stage=self.scene.stage)
        spawn_indoor_mimic_env(self.scene, self.cfg)
        for i in range(int(self.cfg.num_agents)):
            self.scene.articulations[f"robot_{i}"] = Articulation(self.cfg.robot_cfg.replace(prim_path=f"{self.scene.env_regex_ns}/Robot_{i}", init_state=self.cfg.robot_cfg.init_state.replace(pos=(-16.20, 5.50 - 2.0 * float(i), 0.15), rot=(0.7071, 0.0, 0.0, -0.7071))))
            mat_path, mat_cfg = f"/World/Looks/AgentChassisMat_{i}", sim_utils.PreviewSurfaceCfg(diffuse_color=AGENT_CHASSIS_COLORS[i % len(AGENT_CHASSIS_COLORS)], roughness=0.45, metallic=0.1)
            mat_cfg.func(mat_path, mat_cfg)
            sim_utils.bind_visual_material(f"{self.scene.env_prim_paths[0]}/Robot_{i}/Chassis", mat_path, stronger_than_descendants=True)
            deck_cfg = sim_utils.CuboidCfg(size=(0.26, 0.16, 0.090), visual_material=mat_cfg)
            deck_cfg.func(f"{self.scene.env_prim_paths[0]}/Robot_{i}/Chassis/ElectronicsDeck", deck_cfg, translation=(-0.03, 0.0, 0.068))
            chassis = f"{self.scene.env_regex_ns}/Robot_{i}/Chassis"
            self.scene.sensors[f"contact_forces_{i}"] = ContactSensor(ContactSensorCfg(prim_path=chassis, update_period=0.0, history_length=3, debug_vis=False))
            self.scene.sensors[f"ground_contact_{i}"] = ContactSensor(ContactSensorCfg(prim_path=chassis, filter_prim_paths_expr=["/World/defaultGroundPlane"], update_period=0.0, history_length=3, debug_vis=False))
            if self.cfg.enable_cameras:
                self.scene.sensors[f"tiled_camera_{i}"] = TiledCamera(TiledCameraCfg(
                    prim_path=f"{chassis}/CameraSensor", update_period=0.0, width=224, height=224, data_types=build_marl_camera_data_types(self.cfg), depth_clipping_behavior="max",
                    spawn=sim_utils.PinholeCameraCfg(horizontal_aperture=6.06, focal_length=1.93, clipping_range=(0.05, 70.0 if self.cfg.indoor_mimic_env else 10.0)),
                    offset=TiledCameraCfg.OffsetCfg(pos=(0.22, 0.0, 0.18), rot=(0.9914, 0.0, 0.1305, 0.0), convention="world"),
                ))
        self.scene.clone_environments(copy_from_source=False)
        if self.device == "cpu":
            self.scene.filter_collisions(global_prim_paths=["/World/defaultGroundPlane"])

    def _pre_physics_step(self, actions: dict[AgentID, torch.Tensor]) -> None:
        self.actions = actions
        for i, agent in enumerate(self.possible_agents):
            raw = torch.clamp(actions[agent].to(device=self.device, dtype=torch.float32), min=-1.0, max=1.0)
            self._raw_actions[:, i, :] = raw
            steer_ang = torch.clamp(raw[:, 0] * _MAX_STEER_RAD, min=-_MAX_STEER_RAD, max=_MAX_STEER_RAD)
            is_str = torch.abs(steer_ang) < 1e-4
            turn_r = _WHEELBASE_M / torch.tan(torch.abs(steer_ang) + 1e-6)
            inner, outer = torch.atan(_WHEELBASE_M / (turn_r - _HALF_TRACK_M)), torch.atan(_WHEELBASE_M / (turn_r + _HALF_TRACK_M))
            self._steer_targets[:, i, 0] = torch.where(is_str, 0.0, torch.where(steer_ang > 0, inner, -outer))
            self._steer_targets[:, i, 1] = torch.where(is_str, 0.0, torch.where(steer_ang > 0, outer, -inner))
            n_dj = len(self._drive_joint_ids[i])
            drv = (_DRIVE_OFFSET + _DRIVE_SCALE * raw[:, 1]).unsqueeze(1).expand(self.num_envs, n_dj).clone()
            diff_fac = torch.clamp((_HALF_TRACK_M * torch.tan(steer_ang)) / _WHEELBASE_M, min=-0.60, max=0.60).unsqueeze(1)
            if self._drive_left_idx[i] and self._drive_right_idx[i]:
                drv[:, self._drive_left_idx[i]] *= 1.0 - diff_fac
                drv[:, self._drive_right_idx[i]] *= 1.0 + diff_fac
            eff_drv = raw[:, 1].clone()
            brake_i = self.stalled_agent_mask[:, i] | (self._go_signal[:, i] <= 0.5) if self.cfg.enable_go_signal_gate else self.stalled_agent_mask[:, i]
            if bool(brake_i.any().item()):
                drv = torch.where(brake_i.unsqueeze(1), torch.zeros_like(drv), drv)
                eff_drv = torch.where(brake_i, torch.full_like(eff_drv, -1.0), eff_drv)
            self._drive_targets[:, i, :n_dj] = drv
            self._eff_actions[:, i, 0], self._eff_actions[:, i, 1] = raw[:, 0], eff_drv

    def _apply_action(self) -> None:
        for i, robot in enumerate(self.robots):
            robot.set_joint_position_target(self._steer_targets[:, i, :], joint_ids=self._steer_joint_ids[i])
            robot.set_joint_velocity_target(self._drive_targets[:, i, : len(self._drive_joint_ids[i])], joint_ids=self._drive_joint_ids[i])

    def _compute_peer_corridor_signals(
        self, pos_xy: torch.Tensor, phys_yaw: torch.Tensor, fwd_speed: torch.Tensor,
        route_ids: torch.Tensor, wp_idx: torch.Tensor, in_jct: torch.Tensor, fleet: dict[str, torch.Tensor],
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        e_num, n_agents, dev = pos_xy.shape[0], pos_xy.shape[1], self.device
        if n_agents <= 1:
            return (torch.full((e_num, 1), -1, dtype=torch.long, device=dev), torch.ones((e_num, 1), dtype=torch.bool, device=dev),
                    torch.ones((e_num, 1), dtype=torch.bool, device=dev), torch.zeros((e_num, 1), dtype=torch.bool, device=dev))
        k_peers, batch, ds = n_agents - 1, e_num * n_agents, float(self.graph.ds)
        peer_idx = torch.nonzero(~torch.eye(n_agents, dtype=torch.bool, device=dev), as_tuple=False)[:, 1].view(n_agents, k_peers)
        n_s = int(math.ceil(6.6 / (ds * 4))) + 1
        rids_b, wps_b = route_ids.reshape(batch).clamp(0, self.graph.route_waypoints.shape[0] - 1), wp_idx.reshape(batch).clamp(min=0)
        sample_idx = torch.minimum(wps_b.unsqueeze(1) + torch.arange(n_s, device=dev, dtype=torch.long).unsqueeze(0) * 4, (self.graph.route_lengths[rids_b] - 1).unsqueeze(1))
        wps = self.graph.route_waypoints[rids_b.unsqueeze(1), sample_idx]
        wp_xy, hdg = wps[:, :, :2], wps[:, :, 2] - math.pi

        peer_xy, peer_yaw, peer_spd = pos_xy[:, peer_idx].reshape(batch, k_peers, 2), phys_yaw[:, peer_idx].reshape(batch, k_peers), fwd_speed[:, peer_idx].reshape(batch, k_peers)
        best_s = torch.argmin(((peer_xy.unsqueeze(2) - wp_xy.unsqueeze(1)) ** 2).sum(dim=-1), dim=-1)
        b_ar = torch.arange(batch, device=dev).unsqueeze(1).expand(batch, k_peers)
        delta_s = (sample_idx[b_ar, best_s] - wps_b.unsqueeze(1)).float() * ds
        rel, m_hdg = peer_xy - wp_xy[b_ar, best_s], hdg[b_ar, best_s]
        delta_s = delta_s + torch.cos(m_hdg) * rel[..., 0] + torch.sin(m_hdg) * rel[..., 1]
        n_opp = -torch.sin(m_hdg) * rel[..., 0] + torch.cos(m_hdg) * rel[..., 1]

        opp_band = (n_opp >= 0.15) & (n_opp <= 0.75) & (delta_s >= -0.50)
        clear_5m, clear_3m = ~(opp_band & (delta_s <= 6.2)).any(dim=1).view(e_num, n_agents), ~(opp_band & (delta_s <= 3.0)).any(dim=1).view(e_num, n_agents)
        h_cos, in_j_b = torch.cos(peer_yaw - m_hdg), in_jct.reshape(batch, 1)
        in_lane = torch.where(in_j_b, (delta_s > 0.05) & (delta_s <= 2.50) & (n_opp.abs() < 0.32), (delta_s > 0.05) & (delta_s <= 3.0) & (n_opp.abs() < 0.22) & ((h_cos > 0.30) | (peer_spd < 0.05)))
        min_s, min_k = torch.where(in_lane, delta_s, torch.full_like(delta_s, 100.0)).min(dim=1)
        mapped_idx = peer_idx.unsqueeze(0).expand(e_num, n_agents, k_peers).reshape(batch, k_peers)[torch.arange(batch, device=dev), min_k]
        lead_peer_idx = torch.where(fleet["opp_in_lane"].reshape(batch) & (min_s < 50.0), mapped_idx, torch.full_like(mapped_idx, -1)).view(e_num, n_agents)

        ego_xy_b, ego_yaw_b = pos_xy.reshape(batch, 2), phys_yaw.reshape(batch)
        dp = peer_xy - ego_xy_b.unsqueeze(1)
        d_eu, ce, se = torch.norm(dp, dim=-1), torch.cos(ego_yaw_b).unsqueeze(1), torch.sin(ego_yaw_b).unsqueeze(1)
        fwd_x, left_y = ce * dp[..., 0] + se * dp[..., 1], -se * dp[..., 0] + ce * dp[..., 1]
        in_fov = (fwd_x > 0.05) & (d_eu <= 8.0) & (torch.atan2(left_y, fwd_x).abs() <= _HALF_HFOV_RAD)
        crossing = (torch.cos(ego_yaw_b.unsqueeze(1) - peer_yaw) < 0.707) | (in_j_b & in_jct[:, peer_idx].reshape(batch, k_peers))
        cam_vis = torch.where((fleet["jct_conflict_ttc_inv"].reshape(batch) > 0.0).unsqueeze(1), in_fov & crossing & (d_eu <= 5.0), in_fov).any(dim=1).view(e_num, n_agents)
        return lead_peer_idx, clear_5m, clear_3m, cam_vis

    def _evaluate_fleet_state(self, *, step_fsm: bool) -> None:
        e_num, n_agents, origins = self.num_envs, int(self.cfg.num_agents), self.scene.env_origins
        batch = e_num * n_agents
        pos_en = torch.stack([r.data.root_pos_w - origins for r in self.robots], dim=1)
        phys_yaw = torch.stack([_quat_to_yaw(r.data.root_quat_w) for r in self.robots], dim=1)
        obs_yaw = _wrap_angle(phys_yaw + math.pi)
        lin_b = torch.stack([r.data.root_lin_vel_b for r in self.robots], dim=1)
        tel_speed, fwd_speed, lat_vel_b = torch.norm(lin_b[..., :2], dim=-1), -lin_b[..., 0], torch.clamp(lin_b[..., 1], min=-2.0, max=2.0)
        yaw_rate = torch.stack([r.data.root_ang_vel_b[:, 2] for r in self.robots], dim=1)
        ground_force = torch.stack([torch.norm(s.data.net_forces_w_history, dim=-1).amax(dim=(-2, -1)) for s in self.ground_sensors], dim=1)

        pos_flat = pos_en.reshape(batch, 3)
        dist_y_f, dist_w_f, dist_g_f = self.track_manager.compute_marker_distances(pos_flat)
        dist_y, dist_w, dist_g = dist_y_f.view(e_num, n_agents), dist_w_f.view(e_num, n_agents), dist_g_f.view(e_num, n_agents)
        in_jct, in_sb_app = in_four_way_junction(pos_en[..., 0], pos_en[..., 1]), in_stop_bar_approach(pos_en[..., 0], pos_en[..., 1], dist_g)
        if step_fsm:
            imgs = torch.stack([cam.data.output["rgb"] for cam in self.cameras], dim=1).reshape(batch, 224, 224, 3) if (self.cfg.enable_cameras and len(self.cameras) == n_agents) else None
            srv_ctx = {"local_pos": pos_en, "yaw": obs_yaw, "speed": tel_speed, "edge_ids": self.road_manager.agent_edge_ids, "mission_tokens": self.road_manager.mission_tokens, "stop_bar_mask": in_stop_bar(pos_en[..., 0], pos_en[..., 1], dist_g), "just_exited": self.road_manager.agent_just_exited, "server_active_mask": in_sb_app | in_jct}
            self._go_signal = self.go_signal_manager.update(imgs, active_mask=in_sb_app if n_agents > 1 else in_sb_app[:, 0], server_context=srv_ctx).view(e_num, n_agents).clone()
            wp_prev_rm = self.track_manager.last_indices.view(e_num, n_agents) if (self.track_manager.last_indices is not None and self.track_manager.last_indices.numel() == batch) else torch.zeros((e_num, n_agents), device=self.device, dtype=torch.long)
            turn_tokens, route_ids_en, just_exited = self.road_manager.update_multi_agent(pos_en[..., :2], wp_prev_rm, go_signals_en=self._go_signal)
        else:
            turn_tokens, route_ids_en, just_exited = self.road_manager.turn_tokens, self.road_manager.agent_route_ids, self.road_manager.agent_just_exited
        rids_flat = route_ids_en.reshape(batch)
        lat_f, head_f, kappa_f = self.track_manager.compute_errors(pos_flat, obs_yaw.reshape(batch), route_ids=rids_flat)
        look_f = self.track_manager.get_lookahead_curvature(lookahead_distance=get_lookahead_distance(), route_ids=rids_flat)
        lat_err, head_err, kappa, look_kappa = lat_f.view(e_num, n_agents), head_f.view(e_num, n_agents), kappa_f.view(e_num, n_agents), look_f.view(e_num, n_agents).to(dtype=torch.float32)
        wp_idx = self.track_manager.last_indices.view(e_num, n_agents)
        s_m = wp_idx.to(dtype=torch.float32) * float(self.graph.ds)
        if step_fsm:
            self._distance = torch.nan_to_num(self._distance + torch.nan_to_num(fwd_speed * self.step_dt, nan=0.0, posinf=0.0, neginf=0.0), nan=0.0, posinf=0.0, neginf=0.0)
            prev_wp = torch.where(route_ids_en != self._prev_route_ids, wp_idx, self._prev_wp_idx)
            self._cumulative_wp_index = self._cumulative_wp_index + torch.clamp((wp_idx - prev_wp).float(), min=-10.0, max=10.0)
            raw_delta = torch.clamp(self._cumulative_wp_index - self._max_cumulative_wp_index, min=0.0)
            self._wp_delta = torch.where(self._go_signal > 0.5, raw_delta, torch.zeros_like(raw_delta))
            self._max_cumulative_wp_index = torch.maximum(self._max_cumulative_wp_index, self._cumulative_wp_index)
            self._prev_wp_idx, self._prev_route_ids = wp_idx.clone(), route_ids_en.clone()
            self._jct_entry_steps = torch.where(in_jct, torch.where(self._jct_entry_steps < 0, int(self.common_step_counter), self._jct_entry_steps), -1)
        fleet = compute_marl_fleet_metrics(graph=self.graph, pos_local=pos_en, travel_yaw=phys_yaw, speed=fwd_speed, route_ids=route_ids_en, wp_idx=wp_idx, in_junction=in_jct, jct_entry_order=self._jct_entry_steps, stage=int(self.cfg.marl_stage), kappa=kappa)
        lead_peer_idx, clear_5m, clear_3m, cam_vis = self._compute_peer_corridor_signals(pos_en[..., :2], phys_yaw, fwd_speed, route_ids_en, wp_idx, in_jct, fleet)
        if step_fsm:
            d_jct = torch.minimum(torch.norm(pos_en[..., :2] - self._j55_xy, dim=-1), torch.norm(pos_en[..., :2] - self._j18_xy, dim=-1))
            self._overtake_out = self.overtake_sm.step(marl_stage=int(self.cfg.marl_stage), opp_in_lane=fleet["opp_in_lane"], lead_peer_idx=lead_peer_idx, d_gap_lead=fleet["d_gap_lead"], v_lead=fleet["v_lead"], kappa=kappa, lookahead_kappa=look_kappa, dist_to_junction=d_jct, in_stop_bar_app=in_sb_app, go_signal=self._go_signal, oncoming_clear_5m=clear_5m, oncoming_clear_3m=clear_3m, ego_s=s_m, peer_s=s_m, lat_err=lat_err, dist_y=dist_y)
        pass_cmd = self._overtake_out["pass_cmd"] if (step_fsm and int(self.cfg.marl_stage) >= 3 and self._overtake_out) else torch.zeros_like(self._go_signal)
        if step_fsm and int(self.cfg.marl_stage) >= 3 and self._overtake_out:
            fleet["pass_corridor_clear"] = self._overtake_out["pass_corridor_clear"]
        self._tel_12d = torch.nan_to_num(torch.stack([turn_tokens, self._go_signal, pass_cmd, tel_speed, yaw_rate, self._eff_actions[..., 0], self._eff_actions[..., 1], lat_vel_b, lat_err, head_err, look_kappa, self._distance], dim=-1), nan=0.0, posinf=0.0, neginf=0.0)
        self._critic_24d, self._fleet_metrics = build_marl_critic_state(self._tel_12d, fleet), fleet
        self._step_cache = {"pos_en": pos_en, "phys_yaw": phys_yaw, "tel_speed": tel_speed, "fwd_speed": fwd_speed, "s_m": s_m, "lat_err": lat_err, "head_err": head_err, "kappa": kappa, "look_kappa": look_kappa, "dist_y": dist_y, "dist_w": dist_w, "dist_g": dist_g, "turn_tokens": turn_tokens, "just_exited": just_exited, "ground_force": ground_force, "cam_vis": cam_vis, "clear_5m": clear_5m, "wp_idx": wp_idx, "in_sb_app": in_sb_app}

    def _sync_fault_extras(self, *, clear_flags: bool = False, **extra_fields: Any) -> None:
        if clear_flags:
            for buf in (self.fault_terminated, self.innocent_truncated, self.time_out_buf):
                buf.zero_()
        self.extras.update({"fault_terminated": self.fault_terminated, "innocent_truncated": self.innocent_truncated, "time_out": self.time_out_buf, **extra_fields})
        for i, aid in enumerate(self.possible_agents):
            a_ext = self.extras.setdefault(aid, {})
            a_ext["fault_terminated"], a_ext["innocent_truncated"] = self.fault_terminated[:, i], self.innocent_truncated[:, i]

    def _get_dones(self) -> tuple[dict[AgentID, torch.Tensor], dict[AgentID, torch.Tensor]]:
        sc, fleet, n_agents = self._step_cache, self._fleet_metrics, int(self.cfg.num_agents)
        is_yielding_jct = self.go_signal_manager.unarbitrated_mask.unsqueeze(1) & sc["in_sb_app"] & (fleet["jct_conflict_ttc_inv"] > (1.0 / 2.2)) & (fleet["jct_priority_rank_norm"] > 0.5)
        s3 = int(self.cfg.marl_stage) >= 3
        in_pass = (self.overtake_sm.pass_phase > 0) if s3 else torch.zeros_like(self._go_signal, dtype=torch.bool)
        used_pass = self._overtake_out.get("pass_used_for_lead", torch.zeros_like(in_pass)) if (s3 and self._overtake_out) else torch.zeros_like(in_pass)
        blocked_ok = fleet["is_blocked_by_lead"] & (~in_pass) & (~(used_pass & (fleet["v_lead"] < 0.12) & sc["clear_5m"]))
        holding = (~(self._go_signal > 0.5)) | blocked_ok | is_yielding_jct | self.stalled_agent_mask
        dones_out = compute_marl_step_dones(
            marl_stage=int(self.cfg.marl_stage), obs_pos_local=sc["pos_en"], obs_yaw_travel=sc["phys_yaw"], speeds=sc["fwd_speed"],
            edge_ids=self.road_manager.agent_edge_ids, s_m=sc["s_m"], lat_err=sc["lat_err"], dist_y=sc["dist_y"], dist_w=sc["dist_w"], dist_g=sc["dist_g"],
            go_signal=self._go_signal, collision_pairs=fleet["collision_pairs"], inter_car_collision=fleet["inter_car_collision"],
            ground_contact_force=sc["ground_force"], holding_legally=holding, wp_indices=self._cumulative_wp_index, stagnation_state=self._stagnation_state,
            episode_length_buf=self.episode_length_buf, max_episode_length=self.max_episode_length, overtake_out=self._overtake_out,
            entry_steps=self._jct_entry_steps, current_step=int(self.common_step_counter),
        )
        self.fault_terminated = dones_out["fault_terminated"].to(device=self.device, dtype=torch.bool).view(self.num_envs, n_agents)
        self.innocent_truncated = dones_out["innocent_truncated"].to(device=self.device, dtype=torch.bool).view(self.num_envs, n_agents)
        t_out = dones_out.get("episode_timeout", dones_out.get("time_out", self.episode_length_buf >= self.max_episode_length))
        self.time_out_buf = t_out.to(device=self.device, dtype=torch.bool).view(self.num_envs)
        self._env_reset_mask = dones_out.get("env_reset_mask", self.fault_terminated.any(dim=1) | self.innocent_truncated.any(dim=1) | self.time_out_buf).to(device=self.device, dtype=torch.bool).view(self.num_envs)
        self._holding_legally = holding
        self._sync_fault_extras(
            go_signal=self._go_signal, inter_car_collision=fleet["inter_car_collision"], junction_completions=self.road_manager.agent_junction_completions,
            speed=sc["tel_speed"], dist_white=sc["dist_w"], dist_yellow=sc["dist_y"], track_wp_delta=self._cumulative_wp_index, reward_wp_delta_step=self._wp_delta,
            lat_err=sc["lat_err"], jct_conflict_ttc_inv=fleet["jct_conflict_ttc_inv"], jct_conflict_cam_vis=sc["cam_vis"] & sc["in_sb_app"],
            opp_in_lane=fleet["opp_in_lane"], d_gap_lead=fleet["d_gap_lead"], oncoming_clear_4p5m=sc["clear_5m"], wp_idx=sc["wp_idx"],
            pass_phase=self.overtake_sm.pass_phase, overtake_completed=(self._overtake_out["overtake_complete_bonus"] > 0.0) if self._overtake_out else None,
        )
        return ({aid: self.fault_terminated[:, i] for i, aid in enumerate(self.possible_agents)}, {aid: (self.time_out_buf | self.innocent_truncated[:, i]) for i, aid in enumerate(self.possible_agents)})

    def _get_rewards(self) -> dict[AgentID, torch.Tensor]:
        sc = self._step_cache
        wp_delta = torch.where((self.episode_length_buf <= 1).unsqueeze(1) | self.fault_terminated, torch.zeros_like(self._wp_delta), self._wp_delta)
        rewards, self._prev_pbrs_phi, self._stationary_timer = compute_marl_step_rewards(
            step_dt=self.step_dt, marl_stage=int(self.cfg.marl_stage), raw_actions=self._raw_actions, wp_delta=wp_delta, lat_err=sc["lat_err"],
            head_err=sc["head_err"], kappa=sc["kappa"], lookahead_kappa=sc["look_kappa"], speed=sc["tel_speed"], dist_y=sc["dist_y"], dist_w=sc["dist_w"],
            dist_g=sc["dist_g"], pos_x=sc["pos_en"][..., 0], pos_y=sc["pos_en"][..., 1], turn_token=sc["turn_tokens"], go_signal=self._go_signal,
            just_exited=sc["just_exited"], fleet_metrics=self._fleet_metrics, fault_terminated=self.fault_terminated, holding_legally=self._holding_legally,
            stationary_timer=self._stationary_timer, prev_pbrs_phi=self._prev_pbrs_phi, unarbitrated_mask=self.go_signal_manager.unarbitrated_mask,
            overtake_out=self._overtake_out, cam_bearing_visible=sc["cam_vis"],
        )
        return {aid: rewards[:, i] for i, aid in enumerate(self.possible_agents)}

    def _get_observations(self) -> dict[AgentID, ObsType]:
        return {aid: self._tel_12d[:, i, :].clone() for i, aid in enumerate(self.possible_agents)}

    def _get_states(self) -> StateType:
        return self._critic_24d.clone()

    def _write_fleet_poses_and_reset_state(self, env_ids: torch.Tensor, pos_local: torch.Tensor, quat_wxyz: torch.Tensor, edge_ids: torch.Tensor, route_ids: torch.Tensor, tokens: torch.Tensor, stalled_mask: torch.Tensor) -> None:
        e_num, n_agents, origins = self.num_envs, int(self.cfg.num_agents), self.scene.env_origins[env_ids]
        pos_drop, zeros_vel = pos_local.clone(), torch.zeros((len(env_ids), 6), device=self.device, dtype=torch.float32)
        pos_drop[..., 2] += 0.015
        for i, robot in enumerate(self.robots):
            robot.write_root_pose_to_sim(torch.cat([origins + pos_drop[:, i, :], quat_wxyz[:, i, :]], dim=-1), env_ids=env_ids)
            robot.write_root_velocity_to_sim(zeros_vel, env_ids=env_ids)
            robot.write_joint_state_to_sim(robot.data.default_joint_pos[env_ids], torch.zeros_like(robot.data.joint_vel[env_ids]), env_ids=env_ids)
        self.road_manager.reset_multi_agent(env_ids, edge_ids, mission_tokens_en=tokens)
        full_reset = len(env_ids) == e_num and self.track_manager.last_indices is None
        if self.track_manager.last_indices is None and not full_reset:
            self.track_manager.last_indices = torch.zeros(e_num * n_agents, dtype=torch.long, device=self.device)
        flat_ids = None if full_reset else (env_ids.unsqueeze(1) * n_agents + torch.arange(n_agents, device=self.device, dtype=torch.long).unsqueeze(0)).reshape(-1)
        self.track_manager.reset_indices(env_ids=flat_ids, new_pos=pos_local.reshape(-1, 3), route_ids=route_ids.reshape(-1))
        self.go_signal_manager.reset(env_ids)
        self.overtake_sm.reset(env_ids)
        self.stalled_agent_mask[env_ids], self._go_signal[env_ids], self._jct_entry_steps[env_ids] = stalled_mask, 1.0, -1
        for buf in (self._raw_actions, self._eff_actions, self._steer_targets, self._drive_targets, self._distance, self._cumulative_wp_index,
                    self._max_cumulative_wp_index, self._wp_delta, self._prev_pbrs_phi, self._stationary_timer, *self._stagnation_state.values()):
            buf[env_ids] = 0.0 if buf.is_floating_point() else 0
        self._prev_wp_idx[env_ids], self._prev_route_ids[env_ids] = self.track_manager.last_indices.view(e_num, n_agents)[env_ids], route_ids
        self.scene.write_data_to_sim()
        self.sim.forward()
        if self.sim.has_rtx_sensors():
            self.sim.render()
        self.scene.update(dt=0.0)
        self._evaluate_fleet_state(step_fsm=False)

    def _reset_idx(self, env_ids: Sequence[int] | torch.Tensor) -> None:
        ids = torch.as_tensor(env_ids, device=self.device, dtype=torch.long).view(-1)
        if ids.numel() == 0:
            return
        super()._reset_idx(ids)
        if self.cfg.enable_light_dr:
            from mdp.visual_dr import apply_stage_light_dr
            apply_stage_light_dr(self.scene.stage)
            if self.cfg.indoor_mimic_env:
                randomize_indoor_mimic_materials(self.scene.stage)
        spawns = sample_conflict_free_marl_spawns(graph=self.graph, num_envs=int(ids.numel()), num_agents=int(self.cfg.num_agents), stage=int(self.cfg.marl_stage), device=self.device)
        self._write_fleet_poses_and_reset_state(ids, spawns["pos_local"], spawns["quat_wxyz"], spawns["edge_ids"], spawns["route_ids"], spawns["mission_tokens"], spawns["is_stalled_lead"])

    def teleport_marl_fleet(self, edge_ids: torch.Tensor | Sequence[Sequence[int]], tokens: torch.Tensor | Sequence[Sequence[float]], s_m: torch.Tensor | Sequence[Sequence[float]], shield_on: bool | None = None, unarbitrated_mask: torch.Tensor | bool | None = None, stalled_mask: torch.Tensor | None = None) -> tuple[dict[AgentID, ObsType], dict[Any, Any]]:
        """Deterministically teleport all `(E, N)` agents for closed-loop compliance audits."""
        e_num, n_agents = self.num_envs, int(self.cfg.num_agents)
        all_ids = torch.arange(e_num, device=self.device, dtype=torch.long)
        e_t, tok_t, s_t = torch.as_tensor(edge_ids, device=self.device, dtype=torch.long).view(e_num, n_agents).clamp(0, 7), torch.as_tensor(tokens, device=self.device, dtype=torch.float32).view(e_num, n_agents), torch.as_tensor(s_m, device=self.device, dtype=torch.float32).view(e_num, n_agents)
        if shield_on is not None:
            self.cfg.enable_go_signal_gate = bool(shield_on)
        r_t = e_t * 3 + RoadManager._tokens_to_branch_ids(tok_t.reshape(-1)).view(e_num, n_agents)
        pos_3d, quat_wxyz, _ = sample_route_pose_3d(self.graph, r_t, s_t)
        stall_t = stalled_mask.to(device=self.device, dtype=torch.bool).view(e_num, n_agents) if stalled_mask is not None else torch.zeros((e_num, n_agents), device=self.device, dtype=torch.bool)
        super()._reset_idx(all_ids)
        self._write_fleet_poses_and_reset_state(all_ids, pos_3d, quat_wxyz, e_t, r_t, tok_t, stall_t)
        if unarbitrated_mask is not None:
            m_t = torch.full((e_num,), bool(unarbitrated_mask), device=self.device, dtype=torch.bool) if isinstance(unarbitrated_mask, bool) else unarbitrated_mask.to(device=self.device, dtype=torch.bool).view(e_num)
            self.go_signal_manager.set_unarbitrated_mask(m_t)
        self.obs_dict, self.agents = self._get_observations(), list(self.possible_agents)
        self._sync_fault_extras(clear_flags=True, stalled_agent_mask=self.stalled_agent_mask)
        return self.obs_dict, self.extras

    def reset(self, seed: int | None = None, options: dict[str, Any] | None = None) -> tuple[dict[AgentID, ObsType], dict[Any, Any]]:
        self._sync_fault_extras(clear_flags=True)
        obs, extras = super().reset(seed=seed, options=options)
        if self.sim.has_rtx_sensors():
            try:
                from isaacsim.core.simulation_manager import SimulationManager
                while SimulationManager.assets_loading():
                    self.sim.render()
            except Exception:
                pass
        return obs, extras

    def step(self, actions: dict[AgentID, torch.Tensor]) -> EnvStepReturn:
        actions = {a: (self._action_noise_model[a](act.to(self.device)) if (self.cfg.action_noise_model and a in self._action_noise_model) else act.to(self.device)) for a, act in actions.items()}
        self._pre_physics_step(actions)
        is_rendering = self.sim.has_gui() or self.sim.has_rtx_sensors()
        for _ in range(self.cfg.decimation):
            self._sim_step_counter += 1
            self._apply_action()
            self.scene.write_data_to_sim()
            self.sim.step(render=False)
            if self._sim_step_counter % self.cfg.sim.render_interval == 0 and is_rendering:
                self.sim.render()
            self.scene.update(dt=self.physics_dt)
        self.episode_length_buf += 1
        self.common_step_counter += 1
        self._evaluate_fleet_state(step_fsm=True)
        self.terminated_dict, self.time_out_dict = self._get_dones()
        self.reset_buf[:] = self._env_reset_mask
        self.reward_dict = self._get_rewards()
        reset_env_ids = self.reset_buf.nonzero(as_tuple=False).squeeze(-1)
        if len(reset_env_ids) > 0:
            self._reset_idx(reset_env_ids)
        if self.cfg.events and "interval" in self.event_manager.available_modes:
            self.event_manager.apply(mode="interval", dt=self.step_dt)
        self.obs_dict = self._get_observations()
        self.agents = [a for a in self.possible_agents if a in self.obs_dict]
        if self.cfg.observation_noise_model:
            self.obs_dict = {a: (self._observation_noise_model[a](o) if a in self._observation_noise_model else o) for a, o in self.obs_dict.items()}
        return self.obs_dict, self.reward_dict, self.terminated_dict, self.time_out_dict, self.extras

    def close(self) -> None:
        if getattr(self, "intersection_adapter", None) is not None:
            self.intersection_adapter.close()
        super().close()


if __name__ in ("arcproLab.arcpro_marl_env", "arcpro_marl_env"):
    sys.modules.setdefault("arcproLab.arcpro_marl_env", sys.modules[__name__])
    sys.modules.setdefault("arcpro_marl_env", sys.modules[__name__])
