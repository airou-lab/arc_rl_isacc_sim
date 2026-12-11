"""Pure-CPU MARL Rewards, Fault-Attributed Dones, Stage 2 Visual Yielding & Stage 3 Overtaking FSM (M008 Phase 01/04).

Zero `isaaclab` or `omni` imports — 100% pure-CPU / PyTorch testable under `pytest -m cpu`.
"""

from __future__ import annotations

import sys
from typing import Dict, Optional, Tuple

import torch

try:
    from mdp.marl_fleet_core import attribute_collision_fault
    from mdp.track_topology import (
        BOUNDARY_CONTACT_WHITE_STRAIGHT, BOUNDARY_CONTACT_YELLOW_STRAIGHT, BOUNDARY_WARN_MARGIN,
        FLARED_LANE_WIDTH_THRESH, MAX_LAT_ERR_DEFAULT, OFF_ROAD_SHOULDER_LAT_ERR,
        in_branch_permeable_gate, in_four_way_junction, in_stop_bar,
    )
except ImportError:
    from arcproLab.mdp.marl_fleet_core import attribute_collision_fault
    from arcproLab.mdp.track_topology import (
        BOUNDARY_CONTACT_WHITE_STRAIGHT, BOUNDARY_CONTACT_YELLOW_STRAIGHT, BOUNDARY_WARN_MARGIN,
        FLARED_LANE_WIDTH_THRESH, MAX_LAT_ERR_DEFAULT, OFF_ROAD_SHOULDER_LAT_ERR,
        in_branch_permeable_gate, in_four_way_junction, in_stop_bar,
    )

PASS_INACTIVE, PASS_LEFT, PASS_RETURNING = 0, 1, 2
PASS_LAT_TARGET_M, PASS_MAX_LAT_ERR_M, PASS_WHITE_WARN_MARGIN_M = 0.40, 0.68, 0.12
PASS_MAX_STEPS_LEFT, PASS_MAX_STEPS_RETURN, PASS_RETURN_RAMP_STEPS = 320, 120, 25
PASS_COOLDOWN_STEPS, PASS_ABORT_COOLDOWN_STEPS, PASS_STALL_TRIGGER_STEPS = 250, 25, 25
PASS_CLEAR_MARGIN_M, PASS_COMPLETE_BONUS = 0.65, 25.0
MAX_LAT_ERR_FOUR_WAY_JCT, TERMINATION_PENALTY_VAL = 0.55, 400.0


def _as_en(t: torch.Tensor, E: int, N: int, dev: torch.device, dtype: torch.dtype) -> torch.Tensor:
    t_dev = t.to(device=dev, dtype=dtype)
    return t_dev.view(E, 1).expand(E, N) if (t_dev.ndim == 1 and t_dev.numel() == E) else t_dev.view(E, N)


def _gather_target_s(peer_s: torch.Tensor, target_idx: torch.Tensor, dev: torch.device) -> torch.Tensor:
    E, N = target_idx.shape
    safe_idx = torch.clamp(target_idx, 0, max(0, N - 1))
    ps = peer_s.to(device=dev, dtype=torch.float32)
    if ps.ndim == 3:
        return torch.gather(ps.view(E, N, -1), 2, safe_idx.unsqueeze(-1)).squeeze(-1)
    return torch.gather(ps.view(E, N), 1, safe_idx)


def _extract_overtake_state(
    overtake_out: Optional[Dict[str, torch.Tensor]], marl_stage: int, E: int, N: int, dev: torch.device,
) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
    """Decode optional `OvertakeStateMachine.step()` dict safely (gated by `marl_stage >= 3`)."""
    if overtake_out is None or int(marl_stage) < 3:
        zb = torch.zeros((E, N), dtype=torch.bool, device=dev)
        zf = torch.zeros((E, N), dtype=torch.float32, device=dev)
        return (
            zb, zf, zb, torch.full((E, N), -1, dtype=torch.long, device=dev),
            torch.full((E, N), PASS_MAX_LAT_ERR_M, dtype=torch.float32, device=dev),
            torch.full((E, N), BOUNDARY_WARN_MARGIN, dtype=torch.float32, device=dev), zb, zf,
        )
    in_pass = overtake_out["pass_phase"].to(device=dev, dtype=torch.long).view(E, N) > PASS_INACTIVE
    lat_t = torch.where(in_pass, overtake_out["lat_target"].to(dev, torch.float32).view(E, N), torch.zeros((E, N), device=dev))
    ex_yel = in_pass & overtake_out["exempt_yellow"].to(device=dev, dtype=torch.bool).view(E, N)
    excl_p = torch.where(in_pass, overtake_out["exclude_peer_idx"].to(dev, torch.long).view(E, N), torch.full((E, N), -1, dtype=torch.long, device=dev))
    max_lat = overtake_out["max_lat_err"].to(device=dev, dtype=torch.float32).view(E, N)
    w_marg = torch.where(in_pass, overtake_out["white_warn_margin"].to(dev, torch.float32).view(E, N), torch.full((E, N), BOUNDARY_WARN_MARGIN, device=dev))
    linger = in_pass & overtake_out["linger_penalty_mask"].to(device=dev, dtype=torch.bool).view(E, N)
    bonus = overtake_out["overtake_complete_bonus"].to(device=dev, dtype=torch.float32).view(E, N)
    return in_pass, lat_t, ex_yel, excl_p, max_lat, w_marg, linger, bonus


class OvertakeStateMachine:
    """Two-phase gated straightaway overtaking state machine (Stage >= 3, Pitfall #61 safe)."""

    def __init__(self, num_envs: int, num_agents: int, device: str | torch.device = "cpu") -> None:
        self.num_envs, self.num_agents = int(num_envs), int(num_agents)
        if self.num_envs < 1 or self.num_agents < 1:
            raise ValueError(f"num_envs and num_agents must be >= 1, got ({num_envs}, {num_agents})")
        self.device = torch.device(device)
        E, N, dev = self.num_envs, self.num_agents, self.device
        self.lead_stall_steps = torch.zeros((E, N), dtype=torch.long, device=dev)
        self.pass_used_for_peer = torch.zeros((E, N, N), dtype=torch.bool, device=dev)
        self.pass_cooldown = torch.zeros((E, N), dtype=torch.long, device=dev)
        self.pass_phase = torch.zeros((E, N), dtype=torch.long, device=dev)
        self.target_peer_idx = torch.full((E, N), -1, dtype=torch.long, device=dev)
        self.pass_timer = torch.zeros((E, N), dtype=torch.long, device=dev)
        self.return_timer = torch.zeros((E, N), dtype=torch.long, device=dev)
        self.rhd_clean_steps = torch.zeros((E, N), dtype=torch.long, device=dev)
        self.pass_aborted = torch.zeros((E, N), dtype=torch.bool, device=dev)

    def reset(self, env_ids: torch.Tensor | None = None) -> None:
        if env_ids is None:
            for buf in (self.lead_stall_steps, self.pass_cooldown, self.pass_phase, self.pass_timer, self.return_timer, self.rhd_clean_steps, self.pass_aborted):
                buf.zero_()
            self.pass_used_for_peer.zero_()
            self.target_peer_idx.fill_(-1)
            return
        ids = env_ids.to(device=self.device, dtype=torch.long).view(-1)
        if ids.numel() == 0:
            return
        for buf in (self.lead_stall_steps, self.pass_cooldown, self.pass_phase, self.pass_timer, self.return_timer, self.rhd_clean_steps, self.pass_aborted):
            buf[ids] = False if buf.dtype == torch.bool else 0
        self.pass_used_for_peer[ids] = False
        self.target_peer_idx[ids] = -1

    def step(
        self, *, marl_stage: int, opp_in_lane: torch.Tensor, lead_peer_idx: torch.Tensor,
        d_gap_lead: torch.Tensor, v_lead: torch.Tensor, kappa: torch.Tensor, lookahead_kappa: torch.Tensor,
        dist_to_junction: torch.Tensor, in_stop_bar_app: torch.Tensor, go_signal: torch.Tensor,
        oncoming_clear_5m: torch.Tensor, oncoming_clear_3m: torch.Tensor, ego_s: torch.Tensor,
        peer_s: torch.Tensor, lat_err: torch.Tensor, dist_y: torch.Tensor,
    ) -> Dict[str, torch.Tensor]:
        E, N, dev = self.num_envs, self.num_agents, self.device
        opp_b = _as_en(opp_in_lane, E, N, dev, torch.bool)
        lead_idx = _as_en(lead_peer_idx, E, N, dev, torch.long)
        d_gap, v_ld = _as_en(d_gap_lead, E, N, dev, torch.float32), _as_en(v_lead, E, N, dev, torch.float32)
        kap, lk_kap = _as_en(kappa, E, N, dev, torch.float32), _as_en(lookahead_kappa, E, N, dev, torch.float32)
        d_jct, go_sig = _as_en(dist_to_junction, E, N, dev, torch.float32), _as_en(go_signal, E, N, dev, torch.float32)
        stop_app = _as_en(in_stop_bar_app, E, N, dev, torch.bool)
        clr_5m, clr_3m = _as_en(oncoming_clear_5m, E, N, dev, torch.bool), _as_en(oncoming_clear_3m, E, N, dev, torch.bool)
        ego_s_f, lat_f, dy_f = _as_en(ego_s, E, N, dev, torch.float32), _as_en(lat_err, E, N, dev, torch.float32), _as_en(dist_y, E, N, dev, torch.float32)

        phase_prev = self.pass_phase.clone()
        self.lead_stall_steps = torch.where(opp_b & (v_ld < 0.12), self.lead_stall_steps + 1, torch.zeros_like(self.lead_stall_steps))

        self_ids = torch.arange(N, device=dev, dtype=torch.long).unsqueeze(0)
        valid_lead = (lead_idx >= 0) & (lead_idx < N) & (lead_idx != self_ids)
        safe_lead = torch.clamp(lead_idx, 0, max(0, N - 1))
        already_used = torch.gather(self.pass_used_for_peer, 2, safe_lead.unsqueeze(-1)).squeeze(-1) & valid_lead

        pass_allowed = (
            (int(marl_stage) >= 3) & (phase_prev == PASS_INACTIVE) & (~already_used) & (self.pass_cooldown == 0)
            & opp_b & valid_lead & (d_gap >= 0.35) & (d_gap <= 1.40) & (v_ld < 0.12)
            & (self.lead_stall_steps >= PASS_STALL_TRIGGER_STEPS) & (kap.abs() < 0.15) & (lk_kap.abs() < 0.15)
            & (d_jct > 3.5) & (~stop_app) & (go_sig > 0.5) & clr_5m
        )
        self.pass_cooldown = torch.where(phase_prev == PASS_INACTIVE, torch.clamp(self.pass_cooldown - 1, min=0), self.pass_cooldown)

        in_p1 = phase_prev == PASS_LEFT
        self.pass_timer = torch.where(in_p1, self.pass_timer + 1, self.pass_timer)
        target_s_p12 = _gather_target_s(peer_s, self.target_peer_idx, dev)
        cleared_lead = ego_s_f > target_s_p12 + PASS_CLEAR_MARGIN_M
        p1_abort = in_p1 & (~cleared_lead) & (~clr_3m) & (self.pass_timer < PASS_MAX_STEPS_LEFT)
        p1_to_p2 = in_p1 & (cleared_lead | (self.pass_timer >= PASS_MAX_STEPS_LEFT) | (~clr_3m))

        in_p2 = phase_prev == PASS_RETURNING
        self.return_timer = torch.where(in_p2, self.return_timer + 1, self.return_timer)
        clean_rhd = (lat_f <= 0.15) & (dy_f >= 0.16)
        self.rhd_clean_steps = torch.where(in_p2, torch.where(clean_rhd, self.rhd_clean_steps + 1, torch.zeros_like(self.rhd_clean_steps)), self.rhd_clean_steps)
        p2_to_p0 = in_p2 & ((self.rhd_clean_steps >= 3) | (self.return_timer >= PASS_MAX_STEPS_RETURN))
        completed_pass = p2_to_p0 & (self.rhd_clean_steps >= 3) & cleared_lead
        bonus = torch.where(completed_pass, torch.full((E, N), PASS_COMPLETE_BONUS, dtype=torch.float32, device=dev), torch.zeros((E, N), dtype=torch.float32, device=dev))
        burn_peer = p2_to_p0 & (~self.pass_aborted | completed_pass | (self.return_timer >= PASS_MAX_STEPS_RETURN))

        if bool(pass_allowed.any().item()):
            e_i, a_i = torch.nonzero(pass_allowed, as_tuple=True)
            t_i = lead_idx[e_i, a_i]
            self.target_peer_idx[e_i, a_i], self.pass_phase[e_i, a_i], self.pass_aborted[e_i, a_i] = t_i, PASS_LEFT, False
            self.pass_timer[e_i, a_i], self.return_timer[e_i, a_i], self.rhd_clean_steps[e_i, a_i] = 0, 0, 0
        if bool(p1_to_p2.any().item()):
            self.pass_phase = torch.where(p1_to_p2, torch.full_like(self.pass_phase, PASS_RETURNING), self.pass_phase)
            self.pass_aborted = torch.where(p1_to_p2, p1_abort, self.pass_aborted)
            self.pass_timer = torch.where(p1_to_p2, torch.zeros_like(self.pass_timer), self.pass_timer)
            self.return_timer = torch.where(p1_to_p2, torch.zeros_like(self.return_timer), self.return_timer)
            self.rhd_clean_steps = torch.where(p1_to_p2, torch.zeros_like(self.rhd_clean_steps), self.rhd_clean_steps)
        if bool(p2_to_p0.any().item()):
            if bool(burn_peer.any().item()):
                be_i, ba_i = torch.nonzero(burn_peer, as_tuple=True)
                bt_i = torch.clamp(self.target_peer_idx[be_i, ba_i], 0, max(0, N - 1))
                self.pass_used_for_peer[be_i, ba_i, bt_i] = True
            cd_val = torch.where(self.pass_aborted & (~completed_pass), torch.full_like(self.pass_cooldown, PASS_ABORT_COOLDOWN_STEPS), torch.full_like(self.pass_cooldown, PASS_COOLDOWN_STEPS))
            self.pass_phase = torch.where(p2_to_p0, torch.full_like(self.pass_phase, PASS_INACTIVE), self.pass_phase)
            self.target_peer_idx = torch.where(p2_to_p0, torch.full_like(self.target_peer_idx, -1), self.target_peer_idx)
            self.pass_cooldown = torch.where(p2_to_p0, cd_val, self.pass_cooldown)
            self.pass_aborted = torch.where(p2_to_p0, torch.zeros_like(self.pass_aborted), self.pass_aborted)
            for attr in ("pass_timer", "return_timer", "rhd_clean_steps"):
                cur = getattr(self, attr)
                setattr(self, attr, torch.where(p2_to_p0, torch.zeros_like(cur), cur))

        in_pass = self.pass_phase > PASS_INACTIVE
        ramp = PASS_LAT_TARGET_M * torch.clamp(1.0 - self.return_timer.float() / float(PASS_RETURN_RAMP_STEPS), 0.0, 1.0)
        lat_target = torch.where(self.pass_phase == PASS_LEFT, torch.full((E, N), PASS_LAT_TARGET_M, device=dev), torch.where(self.pass_phase == PASS_RETURNING, ramp, torch.zeros((E, N), device=dev)))
        pass_cmd = torch.where(self.pass_phase == PASS_LEFT, torch.ones((E, N), device=dev), torch.where(self.pass_phase == PASS_RETURNING, -torch.ones((E, N), device=dev), torch.zeros((E, N), device=dev)))
        used_now = torch.gather(self.pass_used_for_peer, 2, safe_lead.unsqueeze(-1)).squeeze(-1) & valid_lead
        return {
            "pass_phase": self.pass_phase.clone(), "lat_target": lat_target, "exempt_yellow": in_pass.clone(),
            "exclude_peer_idx": torch.where(in_pass, self.target_peer_idx, torch.full_like(self.target_peer_idx, -1)),
            "max_lat_err": torch.where(in_pass, torch.full((E, N), PASS_MAX_LAT_ERR_M, device=dev), torch.full((E, N), MAX_LAT_ERR_DEFAULT, device=dev)),
            "white_warn_margin": torch.where(in_pass, torch.full((E, N), PASS_WHITE_WARN_MARGIN_M, device=dev), torch.full((E, N), BOUNDARY_WARN_MARGIN, device=dev)),
            "linger_penalty_mask": (self.pass_phase == PASS_RETURNING) & (self.return_timer > PASS_RETURN_RAMP_STEPS) & (lat_f > 0.15),
            "overtake_complete_bonus": bonus, "pass_allowed": pass_allowed, "pass_cmd": pass_cmd, "pass_used_for_lead": used_now,
            "pass_corridor_clear": ((pass_allowed | in_pass) & torch.where(in_pass, clr_3m, clr_5m)).to(dtype=torch.float32),
        }


def compute_marl_step_dones(
    *, marl_stage: int, obs_pos_local: torch.Tensor, obs_yaw_travel: torch.Tensor, speeds: torch.Tensor,
    edge_ids: torch.Tensor, s_m: torch.Tensor, lat_err: torch.Tensor, dist_y: torch.Tensor,
    dist_w: torch.Tensor, dist_g: torch.Tensor, go_signal: torch.Tensor, collision_pairs: torch.Tensor,
    inter_car_collision: torch.Tensor, ground_contact_force: torch.Tensor, holding_legally: torch.Tensor,
    wp_indices: torch.Tensor, stagnation_state: Dict[str, torch.Tensor], episode_length_buf: torch.Tensor,
    max_episode_length: int, overtake_out: Optional[Dict[str, torch.Tensor]] = None,
    entry_steps: Optional[torch.Tensor] = None, current_step: int = 0,
) -> Dict[str, torch.Tensor]:
    """Evaluate per-agent solo terminations, stagnation freeze, and kinematic fault credit assignment."""
    del obs_yaw_travel
    E, N = lat_err.shape[:2]
    dev = lat_err.device
    pos = obs_pos_local.to(device=dev, dtype=torch.float32).view(E, N, -1)
    x, y = pos[..., 0], pos[..., 1]
    z = pos[..., 2] if pos.shape[-1] >= 3 else torch.full((E, N), 0.08, dtype=torch.float32, device=dev)
    lat_f, dy_f = lat_err.to(dev, torch.float32).view(E, N), dist_y.to(dev, torch.float32).view(E, N)
    dw_f, dg_f = dist_w.to(dev, torch.float32).view(E, N), dist_g.to(dev, torch.float32).view(E, N)
    hold_b, wp_f = _as_en(holding_legally, E, N, dev, torch.bool), _as_en(wp_indices, E, N, dev, torch.float32)

    ep_raw = episode_length_buf.to(device=dev, dtype=torch.long)
    ep_len_e = ep_raw.view(E) if ep_raw.ndim == 1 else ep_raw.view(E, N).max(dim=1).values
    ep_len_en = ep_len_e.view(E, 1).expand(E, N) if ep_raw.ndim == 1 else ep_raw.view(E, N)
    just_reset = ep_len_en <= 1

    in_jct = in_four_way_junction(x, y)
    in_pass, lat_target, exempt_yellow, _, max_lat_pass, _, _, _ = _extract_overtake_state(overtake_out, marl_stage, E, N, dev)

    permeable_white = in_branch_permeable_gate(x, y, dg_f) & (~in_jct) & (~in_pass)
    hit_white = (~permeable_white) & (dw_f < BOUNDARY_CONTACT_WHITE_STRAIGHT)
    hit_yellow = (~exempt_yellow) & (dy_f < BOUNDARY_CONTACT_YELLOW_STRAIGHT)
    wrong_lane = (~in_jct) & (lat_f > -OFF_ROAD_SHOULDER_LAT_ERR) & (dw_f > 0.15) & (~exempt_yellow)

    max_lat_norm = torch.where(in_jct, torch.full_like(lat_f, MAX_LAT_ERR_FOUR_WAY_JCT), torch.full_like(lat_f, MAX_LAT_ERR_DEFAULT))
    corridor_ex = torch.clamp(-lat_f, min=0.0) + torch.clamp(lat_f - torch.clamp(lat_target, min=PASS_LAT_TARGET_M), min=0.0)
    off_track = torch.where(in_pass, (corridor_ex > 0.35) | (lat_f.abs() > max_lat_pass), lat_f.abs() > max_lat_norm)

    gf = ground_contact_force.to(device=dev, dtype=torch.float32)
    if gf.ndim > 2:
        gf = gf.reshape(E, N, -1).amax(dim=-1)
    ground_hit = (gf.view(E, N) > 50.0) & (ep_len_en > 20)
    height_violation = (z < -0.10) | (z > 3.50)

    for k, dt_t in (("timer", torch.long), ("ref_wp", torch.float32), ("cum_wp", torch.float32)):
        if k not in stagnation_state or stagnation_state[k].shape != (E, N) or stagnation_state[k].device != dev:
            stagnation_state[k] = (
                stagnation_state["snapshot"].to(dev, dt_t).clone()
                if (k == "ref_wp" and "snapshot" in stagnation_state and stagnation_state["snapshot"].shape == (E, N))
                else torch.zeros((E, N), dtype=dt_t, device=dev)
            )
    if "prev_wp" not in stagnation_state or stagnation_state["prev_wp"].shape != (E, N) or stagnation_state["prev_wp"].device != dev:
        stagnation_state["prev_wp"] = wp_f.clone()

    raw_delta = wp_f - stagnation_state["prev_wp"].to(dev, torch.float32)
    wp_step = torch.where(raw_delta.abs() > 50.0, torch.zeros_like(raw_delta), torch.clamp(raw_delta, -10.0, 10.0))
    cum_wp = torch.where(just_reset, torch.zeros((E, N), dtype=torch.float32, device=dev), stagnation_state["cum_wp"].to(dev, torch.float32) + wp_step)
    ref_wp = torch.where(just_reset, torch.zeros_like(cum_wp), stagnation_state["ref_wp"].to(dev, torch.float32))
    timer = torch.where(just_reset, torch.zeros((E, N), dtype=torch.long, device=dev), stagnation_state["timer"].to(dev, torch.long))

    freeze = hold_b | just_reset
    timer = torch.where(freeze, torch.zeros_like(timer), timer + 1)
    ref_wp = torch.where(freeze, cum_wp.clone(), ref_wp)
    check_now = (timer >= 100) & (~freeze)
    stagnated = ((cum_wp - ref_wp) < 25.0) & check_now
    stagnation_state["timer"] = torch.where(check_now, torch.zeros_like(timer), timer)
    stagnation_state["ref_wp"] = torch.where(check_now, cum_wp.clone(), ref_wp)
    stagnation_state["cum_wp"], stagnation_state["prev_wp"] = cum_wp, wp_f.clone()
    if "snapshot" in stagnation_state:
        stagnation_state["snapshot"] = stagnation_state["ref_wp"]

    solo_terminated = hit_white | hit_yellow | wrong_lane | off_track | height_violation | ground_hit | stagnated
    cp = collision_pairs.to(device=dev, dtype=torch.bool).view(E, N, N)
    inter_col = _as_en(inter_car_collision, E, N, dev, torch.bool)
    solo_non_col = solo_terminated | (inter_col & (~cp.any(dim=-1)))

    jct_entry = None
    if entry_steps is not None:
        es = entry_steps.to(device=dev, dtype=torch.long).view(E, N)
        jct_entry = torch.where(in_jct & (~just_reset), torch.where(es < 0, torch.full_like(es, int(current_step)), es), torch.full_like(es, -1))
        entry_steps.copy_(jct_entry)

    ep_timeout = ep_len_e >= int(max_episode_length)
    fault_res = attribute_collision_fault(
        collision_pairs=cp, edge_ids=edge_ids, s_m=s_m, lat_err=lat_f, speed=speeds, go_signal=go_signal,
        in_junction=in_jct, jct_entry_step=jct_entry, pass_window_active=in_pass,
        non_collision_terminated=solo_non_col, episode_timeout=ep_timeout,
    )
    return {
        "fault_terminated": fault_res["at_fault"], "innocent_truncated": fault_res["innocent_truncated"],
        "episode_timeout": ep_timeout, "env_reset_mask": fault_res["env_reset_mask"],
        "solo_terminated": solo_terminated, "hit_white": hit_white, "hit_yellow": hit_yellow, "stagnated": stagnated,
    }


def compute_marl_step_rewards(
    *, step_dt: float, marl_stage: int, raw_actions: torch.Tensor, wp_delta: torch.Tensor,
    lat_err: torch.Tensor, head_err: torch.Tensor, kappa: torch.Tensor, lookahead_kappa: torch.Tensor,
    speed: torch.Tensor, dist_y: torch.Tensor, dist_w: torch.Tensor, dist_g: torch.Tensor,
    pos_x: torch.Tensor, pos_y: torch.Tensor, turn_token: torch.Tensor, go_signal: torch.Tensor,
    just_exited: torch.Tensor, fleet_metrics: Dict[str, torch.Tensor], fault_terminated: torch.Tensor,
    holding_legally: torch.Tensor, stationary_timer: torch.Tensor, prev_pbrs_phi: torch.Tensor,
    unarbitrated_mask: torch.Tensor, overtake_out: Optional[Dict[str, torch.Tensor]] = None,
    cam_bearing_visible: Optional[torch.Tensor] = None,
) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
    """Compute vectorized `(E, N)` MARL rewards, updated PBRS potential, and updated stationary timer."""
    E, N = lat_err.shape[:2]
    dev, dt = lat_err.device, float(step_dt)

    acts = raw_actions.to(device=dev, dtype=torch.float32).view(E, N, -1)
    steer, drive = acts[..., 0], acts[..., 1]
    wp_d, lat_f = _as_en(wp_delta, E, N, dev, torch.float32), _as_en(lat_err, E, N, dev, torch.float32)
    head_f, kap_f = _as_en(head_err, E, N, dev, torch.float32), _as_en(kappa, E, N, dev, torch.float32)
    lk_kap_f, spd_f = _as_en(lookahead_kappa, E, N, dev, torch.float32), _as_en(speed, E, N, dev, torch.float32)
    dy_f, dw_f, dg_f = _as_en(dist_y, E, N, dev, torch.float32), _as_en(dist_w, E, N, dev, torch.float32), _as_en(dist_g, E, N, dev, torch.float32)
    px_f, py_f = _as_en(pos_x, E, N, dev, torch.float32), _as_en(pos_y, E, N, dev, torch.float32)
    tok_f, is_go = _as_en(turn_token, E, N, dev, torch.float32), _as_en(go_signal, E, N, dev, torch.float32) > 0.5
    exited_b, fault_b = _as_en(just_exited, E, N, dev, torch.bool), _as_en(fault_terminated, E, N, dev, torch.bool)
    hold_b, stat_tmr = _as_en(holding_legally, E, N, dev, torch.bool), _as_en(stationary_timer, E, N, dev, torch.long)
    prev_phi, unarb_b = _as_en(prev_pbrs_phi, E, N, dev, torch.float32), _as_en(unarbitrated_mask, E, N, dev, torch.bool)
    in_jct = in_four_way_junction(px_f, py_f)

    in_pass, lat_target, exempt_yellow, excl_idx, _, w_margin, linger_mask, overtake_bonus = _extract_overtake_state(
        overtake_out, marl_stage, E, N, dev
    )
    opp_in = _as_en(fleet_metrics["opp_in_lane"], E, N, dev, torch.bool)
    d_gap = _as_en(fleet_metrics.get("d_gap_lead", torch.full_like(spd_f, 3.0)), E, N, dev, torch.float32)
    v_lead = _as_en(fleet_metrics.get("v_lead", spd_f), E, N, dev, torch.float32)
    v_rel = _as_en(fleet_metrics.get("v_rel_lead", torch.zeros_like(spd_f)), E, N, dev, torch.float32)
    ttc = _as_en(fleet_metrics.get("ttc_lead", torch.full_like(spd_f, 10.0)), E, N, dev, torch.float32)
    rss_r = _as_en(fleet_metrics.get("rss_violation_ratio", torch.zeros_like(spd_f)), E, N, dev, torch.float32)

    lead_peer = fleet_metrics.get("lead_peer_idx", overtake_out.get("lead_peer_idx") if overtake_out else None)
    exclude_lead = in_pass & (excl_idx >= 0) & (_as_en(lead_peer, E, N, dev, torch.long) == excl_idx if lead_peer is not None else True)
    eff_opp = opp_in & (~exclude_lead)
    eff_d_gap = torch.where(exclude_lead, torch.full_like(d_gap, 3.0), d_gap)
    eff_v_rel = torch.where(exclude_lead, torch.zeros_like(v_rel), v_rel)
    eff_ttc = torch.where(exclude_lead, torch.full_like(ttc, 10.0), ttc)
    eff_rss = torch.where(exclude_lead, torch.zeros_like(rss_r), rss_r)

    # Stage 2 Pure-Camera visual yielding at unarbitrated junctions
    cam_vis = torch.ones((E, N), dtype=torch.bool, device=dev) if cam_bearing_visible is None else _as_en(cam_bearing_visible, E, N, dev, torch.bool)
    jct_prio = _as_en(fleet_metrics.get("jct_priority_rank_norm", fleet_metrics.get("jct_priority_rank", torch.zeros_like(spd_f))), E, N, dev, torch.float32)
    if "jct_conflict_ttc" in fleet_metrics:
        jct_ttc = _as_en(fleet_metrics["jct_conflict_ttc"], E, N, dev, torch.float32)
    else:
        jct_inv = _as_en(fleet_metrics.get("jct_conflict_ttc_inv", torch.zeros_like(spd_f)), E, N, dev, torch.float32)
        jct_ttc = torch.where(jct_inv > 1e-4, 1.0 / torch.clamp(jct_inv, min=1e-4), torch.full_like(jct_inv, 10.0))

    vis_yield = unarb_b & (~in_jct) & (dg_f <= 1.40) & (jct_prio > 0.5) & (jct_ttc < 2.2) & cam_vis
    vis_brake = vis_yield & (jct_ttc < 1.8)
    r_vis_ttc = torch.where(vis_yield, -200.0 * torch.square(torch.clamp((spd_f - 0.05) / 0.40, 0.0, 1.0)) * dt, torch.zeros_like(spd_f))
    vis_brk_ex = torch.clamp(drive - (-0.85), min=0.0)
    r_vis_brake = torch.where(vis_brake, (40.0 * torch.exp(-3.0 * vis_brk_ex) - 40.0 * vis_brk_ex) * dt, torch.zeros_like(spd_f))

    d_stop = 0.30 + 0.50 * torch.clamp(v_lead, min=0.0)
    v_lead_cap = torch.sqrt(torch.clamp(v_lead.pow(2) + 2.0 * 0.45 * torch.clamp(eff_d_gap - d_stop, min=0.0), min=0.0))
    is_yield_stop = (~is_go) | (eff_opp & (v_lead_cap < 0.15)) | vis_brake
    eff_lat = lat_f - lat_target
    vel_gate = torch.clamp(spd_f / 0.20, min=0.0, max=1.0)
    stop_gate = torch.where(~is_yield_stop, vel_gate, torch.exp(-5.0 * spd_f))

    r_prog = 50.0 * torch.where(is_go, torch.tanh(torch.clamp(wp_d, min=0.0)), torch.zeros_like(wp_d)) * dt
    is_inward = torch.where(kap_f < -1e-4, eff_lat < 0.0, eff_lat > 0.0)
    slack = torch.where(is_inward & (~in_pass), torch.clamp(kap_f.abs() * 0.05, 0.0, 0.03), torch.zeros_like(eff_lat))
    r_lat = -225.0 * torch.clamp(eff_lat.abs() - slack, min=0.0) * dt
    r_head = 80.0 * stop_gate * torch.clamp(torch.cos(head_f), min=0.0) * dt

    too_close_y = torch.where(exempt_yellow, torch.zeros_like(dy_f), torch.clamp(BOUNDARY_WARN_MARGIN - dy_f, min=0.0))
    perm_w = in_stop_bar(px_f, py_f, dg_f) & (~in_jct) & (~in_pass)
    too_close_w = torch.where(perm_w, torch.zeros_like(dw_f), torch.clamp(w_margin - dw_f, min=0.0))
    r_bound = -60.0 * (too_close_y * 160.0 + too_close_w * 160.0) * dt

    eff_hold = hold_b | vis_brake | (~is_go)
    next_stat_tmr = torch.where(eff_hold | (wp_d >= 0.30), torch.zeros_like(stat_tmr), stat_tmr + 1)
    stat_fire = (next_stat_tmr >= 10) & (~eff_hold)
    r_stat = torch.where(stat_fire, torch.full_like(spd_f, -80.0 * 5.0 * dt), torch.zeros_like(spd_f))
    next_stat_tmr = torch.where(stat_fire, torch.zeros_like(next_stat_tmr), next_stat_tmr)

    eff_kap = torch.maximum(kap_f.abs(), lk_kap_f.abs())
    min_b_spd = torch.where(in_pass, dw_f, torch.where(in_jct, dy_f, torch.minimum(dy_f, dw_f)))
    align_f = torch.clamp((min_b_spd - 0.145) / 0.035, 0.0, 1.0) * torch.clamp(1.0 - head_f.abs() / 0.20, 0.0, 1.0)
    tgt_spd = 0.35 + (torch.clamp(0.65 - eff_kap * 0.50, 0.35, 0.65) - 0.35) * align_f
    in_corner = in_jct | (eff_kap > 0.22)
    tgt_spd = torch.where(in_corner, torch.full_like(tgt_spd, 0.35), tgt_spd)
    tgt_spd = torch.where(eff_opp, torch.minimum(tgt_spd, v_lead_cap), tgt_spd)
    tgt_spd = torch.where(is_yield_stop, torch.zeros_like(tgt_spd), tgt_spd)
    overspeed = torch.where(
        is_yield_stop, torch.clamp(spd_f - 0.10, 0.0) * 4.0,
        torch.where(eff_opp, torch.clamp(spd_f - (v_lead_cap + 0.05), 0.0) * 4.0,
                    torch.where(in_corner, torch.clamp(spd_f - 0.40, 0.0) * 4.0, torch.clamp(spd_f - 0.65, 0.0) * 3.5)),
    )
    r_spd_raw = torch.exp(-3.5 * torch.abs(spd_f - tgt_spd)) - overspeed
    red_ex = torch.clamp(drive - (-0.95), min=0.0)
    r_spd_raw = torch.where(~is_yield_stop, r_spd_raw, r_spd_raw * torch.exp(-1.5 * red_ex) - 0.50 * red_ex)
    r_speed = 180.0 * r_spd_raw * torch.where(~is_yield_stop, vel_gate, torch.ones_like(vel_gate)) * dt

    c_diff = 2.0 * eff_lat.abs()
    non_flared = (~in_pass) & ((dy_f + dw_f) <= FLARED_LANE_WIDTH_THRESH) & (~in_jct) & (eff_lat.abs() < 0.20)
    lane_diff = torch.where(non_flared, torch.minimum(torch.abs(dy_f - dw_f), c_diff), c_diff)
    r_cent = 0.6 * torch.exp(-15.0 * lane_diff) + 0.4 * torch.exp(-4.0 * lane_diff)
    wrong_cent = (~in_jct) & (lat_f > 0.25) & (dw_f > 0.15) & (~exempt_yellow)
    r_cent = 120.0 * torch.where(wrong_cent, torch.full_like(r_cent, -1.0), r_cent) * stop_gate * dt

    delta_ff = torch.where(~is_yield_stop, torch.atan(0.33 * kap_f) / 0.68, torch.zeros_like(kap_f))
    tgt_steer = torch.clamp(delta_ff - 2.5 * eff_lat - 1.2 * head_f, -1.0, 1.0)
    steer_m = torch.exp(-12.0 * torch.square(steer - tgt_steer))
    base_cv = torch.where(eff_opp, torch.minimum(torch.full_like(spd_f, 0.35), v_lead_cap), torch.full_like(spd_f, 0.35))
    tgt_cv = torch.where(~is_yield_stop, base_cv, torch.zeros_like(spd_f))
    spd_m = torch.exp(-2.0 * torch.abs(spd_f - tgt_cv)) * torch.where(~is_yield_stop, torch.ones_like(spd_f), torch.exp(-2.0 * red_ex))
    in_exp_zone = in_jct | (kap_f.abs() > 0.15) | (lk_kap_f.abs() > 0.15)
    pass_guid = torch.exp(-3.0 * torch.square(steer - tgt_steer))
    act_guid = torch.where(is_yield_stop, steer_m * spd_m, torch.where(in_pass, pass_guid, torch.where(in_exp_zone, steer_m * spd_m, torch.exp(-25.0 * torch.square(steer - tgt_steer)))))
    exp_gate = torch.where(in_pass, torch.clamp(vel_gate, min=0.50), vel_gate)
    r_expert = 100.0 * act_guid * torch.where(~is_yield_stop, exp_gate, torch.ones_like(vel_gate)) * dt

    in_str_z = (~(in_exp_zone | (tok_f.abs() >= 0.1)) | is_yield_stop) & (~in_pass)
    r_zero_str = torch.where(in_str_z, -40.0 * torch.square(steer) * torch.exp(-torch.square(eff_lat / 0.04)) * dt, torch.zeros_like(steer))

    r_rss = torch.where(eff_opp, -150.0 * torch.square(torch.clamp(eff_rss, 0.0, 1.0)) * dt, torch.zeros_like(eff_rss))
    r_ttc = torch.where(eff_opp & (eff_v_rel > 0.05), -200.0 * torch.square(torch.clamp(1.0 - eff_ttc / 1.50, 0.0, 1.0)) * dt, torch.zeros_like(eff_ttc))
    phi_now = torch.where(fault_b, torch.zeros_like(eff_rss), torch.where(eff_opp, -20.0 * torch.clamp(eff_rss, 0.0, 1.0), torch.zeros_like(eff_rss)))
    r_pbrs = 0.99 * phi_now - prev_phi

    r_linger = torch.where(linger_mask, torch.full_like(spd_f, -25.0 * dt), torch.zeros_like(spd_f))
    launch_drive = torch.where(drive > 0.0, torch.clamp(drive, max=1.0) * pass_guid, torch.clamp(drive, min=-1.0))
    r_pass_launch = torch.where(in_pass & (spd_f < 0.25), 30.0 * launch_drive * dt, torch.zeros_like(spd_f))
    total = (
        r_prog + r_lat + r_head + r_bound + r_stat + r_speed + r_cent + r_expert + r_zero_str
        + r_rss + r_ttc + r_pbrs + r_vis_ttc + r_vis_brake + r_linger + r_pass_launch + overtake_bonus
        + 25.0 * exited_b.to(dtype=torch.float32) - TERMINATION_PENALTY_VAL * fault_b.to(dtype=torch.float32)
    )
    return torch.nan_to_num(total, nan=0.0, posinf=0.0, neginf=0.0), phi_now, next_stat_tmr


sys.modules.setdefault("mdp.marl_rewards", sys.modules[__name__])
sys.modules.setdefault("arcproLab.mdp.marl_rewards", sys.modules[__name__])
