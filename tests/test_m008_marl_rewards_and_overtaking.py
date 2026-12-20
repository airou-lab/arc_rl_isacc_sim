#!/usr/bin/env python3
"""Pure-CPU Contract Suite for Milestone M008 MARL Rewards, Fault Dones,
Stage 2 Pure-Camera Visual Yielding & Stage 3 Two-Phase Gated Overtaking.
"""

from __future__ import annotations

import ast
import os
import sys

import pytest
import torch

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARCPRO_LAB_DIR = os.path.join(ROOT_DIR, "arcproLab")
for _p in (ROOT_DIR, ARCPRO_LAB_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import mdp.marl_rewards as mr_alias  # noqa: E402
from arcproLab.mdp.marl_rewards import (  # noqa: E402
    OvertakeStateMachine,
    compute_marl_step_dones,
    compute_marl_step_rewards,
)
from arcproLab.mdp.track_graph import JUNCTION_55_CENTER  # noqa: E402

pytestmark = pytest.mark.cpu


def _make_clear_fleet(E: int, N: int) -> dict[str, torch.Tensor]:
    return {
        "opp_in_lane": torch.zeros((E, N), dtype=torch.bool),
        "d_gap_lead": torch.full((E, N), 3.0, dtype=torch.float32),
        "v_lead": torch.full((E, N), 0.55, dtype=torch.float32),
        "v_rel_lead": torch.zeros((E, N), dtype=torch.float32),
        "ttc_lead": torch.full((E, N), 10.0, dtype=torch.float32),
        "rss_violation_ratio": torch.zeros((E, N), dtype=torch.float32),
        "jct_priority_rank_norm": torch.zeros((E, N), dtype=torch.float32),
        "jct_conflict_ttc_inv": torch.zeros((E, N), dtype=torch.float32),
    }


def _step_fsm(
    sm: OvertakeStateMachine,
    *,
    marl_stage: int = 3,
    opp_in_lane: torch.Tensor | None = None,
    lead_peer_idx: torch.Tensor | None = None,
    d_gap_lead: torch.Tensor | None = None,
    v_lead: torch.Tensor | None = None,
    kappa: torch.Tensor | None = None,
    lookahead_kappa: torch.Tensor | None = None,
    dist_to_junction: torch.Tensor | None = None,
    in_stop_bar_app: torch.Tensor | None = None,
    go_signal: torch.Tensor | None = None,
    oncoming_clear_5m: torch.Tensor | None = None,
    oncoming_clear_3m: torch.Tensor | None = None,
    ego_s: torch.Tensor | None = None,
    peer_s: torch.Tensor | None = None,
    lat_err: torch.Tensor | None = None,
    dist_y: torch.Tensor | None = None,
) -> dict[str, torch.Tensor]:
    E, N = sm.num_envs, sm.num_agents
    return sm.step(
        marl_stage=marl_stage,
        opp_in_lane=torch.ones((E, N), dtype=torch.bool) if opp_in_lane is None else opp_in_lane,
        lead_peer_idx=torch.tensor([[1, -1, -1][:N]] * E, dtype=torch.long) if lead_peer_idx is None else lead_peer_idx,
        d_gap_lead=torch.full((E, N), 0.80, dtype=torch.float32) if d_gap_lead is None else d_gap_lead,
        v_lead=torch.full((E, N), 0.02, dtype=torch.float32) if v_lead is None else v_lead,
        kappa=torch.zeros((E, N), dtype=torch.float32) if kappa is None else kappa,
        lookahead_kappa=torch.zeros((E, N), dtype=torch.float32) if lookahead_kappa is None else lookahead_kappa,
        dist_to_junction=torch.full((E, N), 10.0, dtype=torch.float32) if dist_to_junction is None else dist_to_junction,
        in_stop_bar_app=torch.zeros((E, N), dtype=torch.bool) if in_stop_bar_app is None else in_stop_bar_app,
        go_signal=torch.ones((E, N), dtype=torch.float32) if go_signal is None else go_signal,
        oncoming_clear_5m=torch.ones((E, N), dtype=torch.bool) if oncoming_clear_5m is None else oncoming_clear_5m,
        oncoming_clear_3m=torch.ones((E, N), dtype=torch.bool) if oncoming_clear_3m is None else oncoming_clear_3m,
        ego_s=torch.full((E, N), 5.0, dtype=torch.float32) if ego_s is None else ego_s,
        peer_s=torch.full((E, N), 6.25, dtype=torch.float32) if peer_s is None else peer_s,
        lat_err=torch.zeros((E, N), dtype=torch.float32) if lat_err is None else lat_err,
        dist_y=torch.full((E, N), 0.21, dtype=torch.float32) if dist_y is None else dist_y,
    )


def _call_rewards(E: int, N: int, **overrides):
    fleet = overrides.pop("fleet_metrics", _make_clear_fleet(E, N))
    kwargs = dict(
        step_dt=0.02,
        marl_stage=2,
        raw_actions=torch.zeros((E, N, 2), dtype=torch.float32),
        wp_delta=torch.ones((E, N), dtype=torch.float32),
        lat_err=torch.zeros((E, N), dtype=torch.float32),
        head_err=torch.zeros((E, N), dtype=torch.float32),
        kappa=torch.zeros((E, N), dtype=torch.float32),
        lookahead_kappa=torch.zeros((E, N), dtype=torch.float32),
        speed=torch.full((E, N), 0.55, dtype=torch.float32),
        dist_y=torch.full((E, N), 0.21, dtype=torch.float32),
        dist_w=torch.full((E, N), 0.21, dtype=torch.float32),
        dist_g=torch.full((E, N), 10.0, dtype=torch.float32),
        pos_x=torch.zeros((E, N), dtype=torch.float32),
        pos_y=torch.zeros((E, N), dtype=torch.float32),
        turn_token=torch.zeros((E, N), dtype=torch.float32),
        go_signal=torch.ones((E, N), dtype=torch.float32),
        just_exited=torch.zeros((E, N), dtype=torch.bool),
        fleet_metrics=fleet,
        fault_terminated=torch.zeros((E, N), dtype=torch.bool),
        holding_legally=torch.zeros((E, N), dtype=torch.bool),
        stationary_timer=torch.zeros((E, N), dtype=torch.long),
        prev_pbrs_phi=torch.zeros((E, N), dtype=torch.float32),
        unarbitrated_mask=torch.zeros((E,), dtype=torch.bool),
        overtake_out=None,
        cam_bearing_visible=None,
    )
    kwargs.update(overrides)
    return compute_marl_step_rewards(**kwargs)


def _call_dones(E: int, N: int, **overrides):
    stag = overrides.pop("stagnation_state", {})
    kwargs = dict(
        marl_stage=2,
        obs_pos_local=torch.tensor([[[0.0, 0.0, 0.08]] * N] * E, dtype=torch.float32),
        obs_yaw_travel=torch.zeros((E, N), dtype=torch.float32),
        speeds=torch.full((E, N), 0.50, dtype=torch.float32),
        edge_ids=torch.zeros((E, N), dtype=torch.long),
        s_m=torch.full((E, N), 5.0, dtype=torch.float32),
        lat_err=torch.zeros((E, N), dtype=torch.float32),
        dist_y=torch.full((E, N), 0.21, dtype=torch.float32),
        dist_w=torch.full((E, N), 0.21, dtype=torch.float32),
        dist_g=torch.full((E, N), 10.0, dtype=torch.float32),
        go_signal=torch.ones((E, N), dtype=torch.float32),
        collision_pairs=torch.zeros((E, N, N), dtype=torch.bool),
        inter_car_collision=torch.zeros((E, N), dtype=torch.bool),
        ground_contact_force=torch.zeros((E, N), dtype=torch.float32),
        holding_legally=torch.zeros((E, N), dtype=torch.bool),
        wp_indices=torch.full((E, N), 100, dtype=torch.long),
        stagnation_state=stag,
        episode_length_buf=torch.full((E,), 50, dtype=torch.long),
        max_episode_length=1000,
        overtake_out=None,
        entry_steps=None,
        current_step=50,
    )
    kwargs.update(overrides)
    return compute_marl_step_dones(**kwargs), stag


def test_marl_rewards_pure_cpu_and_loc_budget():
    """Verify marl_rewards.py has zero sim imports, <450 LOC, and clean dual-import aliasing."""
    fpath = os.path.join(ARCPRO_LAB_DIR, "mdp", "marl_rewards.py")
    with open(fpath, "r") as f:
        src = f.read()
    tree = ast.parse(src, filename=fpath)
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                assert not alias.name.startswith(("isaaclab", "omni", "pxr"))
        elif isinstance(node, ast.ImportFrom) and node.module:
            assert not node.module.startswith(("isaaclab", "omni", "pxr"))
    n_lines = len(src.splitlines())
    assert n_lines < 450, f"marl_rewards.py exceeded 450 LOC budget: {n_lines}"
    assert mr_alias.OvertakeStateMachine is OvertakeStateMachine


def test_stage2_unarbitrated_visual_yielding_and_stagnation_freeze():
    """Verify holding_legally freezes stagnation/stationary timers and pure-camera visual yielding behavior."""
    E, N = 2, 3
    # 1. holding_legally freezes stagnation_state in dones AND stationary_timer in rewards
    stag = {
        "timer": torch.tensor([[99, 99, 99], [99, 99, 99]], dtype=torch.long),
        "ref_wp": torch.full((E, N), 100.0, dtype=torch.float32),
        "cum_wp": torch.full((E, N), 100.0, dtype=torch.float32),
    }
    hold_mask = torch.tensor([[True, False, True], [True, True, True]], dtype=torch.bool)
    dones, stag_out = _call_dones(
        E, N, stagnation_state=stag, holding_legally=hold_mask, episode_length_buf=torch.full((E,), 200)
    )
    assert dones["stagnated"][0].tolist() == [False, True, False]
    assert int(stag_out["timer"][0, 0].item()) == 0

    # Reset on episode_length_buf <= 1 clears cum_wp/timer cleanly
    dones_rst, stag_rst = _call_dones(
        E, N, stagnation_state=stag_out, holding_legally=torch.zeros((E, N), dtype=torch.bool),
        episode_length_buf=torch.tensor([1, 200], dtype=torch.long),
    )
    assert float(stag_rst["cum_wp"][0].abs().max().item()) == 0.0
    assert int(stag_rst["timer"][0].max().item()) == 0
    assert not bool(dones_rst["stagnated"][0].any().item())

    # Stationary timer freeze in rewards
    rew_hold, _, next_tmr = _call_rewards(
        E, N,
        wp_delta=torch.zeros((E, N)),
        speed=torch.zeros((E, N)),
        holding_legally=torch.tensor([[True, False, True], [True, True, True]]),
        stationary_timer=torch.full((E, N), 9, dtype=torch.long),
    )
    assert int(next_tmr[0, 0].item()) == 0
    assert int(next_tmr[0, 1].item()) == 0  # fired at 10 -> reset
    assert float(rew_hold[0, 0].item()) > float(rew_hold[0, 1].item()) + 7.5  # -8.0 stationary penalty on agent 1

    # 2. Blind-spot peer (cam_bearing_visible=False) incurs ZERO visual-yield penalty
    fleet_jct = _make_clear_fleet(1, 2)
    fleet_jct["jct_priority_rank_norm"] = torch.tensor([[1.0, 0.0]], dtype=torch.float32)
    fleet_jct["jct_conflict_ttc_inv"] = torch.tensor([[1.0 / 1.2, 0.0]], dtype=torch.float32)  # TTC = 1.2s < 1.8s
    rew_no_conflict, _, _ = _call_rewards(
        1, 2, dist_g=torch.full((1, 2), 0.80), speed=torch.full((1, 2), 0.55),
        unarbitrated_mask=torch.tensor([False]), fleet_metrics=fleet_jct,
    )
    rew_blind, _, _ = _call_rewards(
        1, 2, dist_g=torch.full((1, 2), 0.80), speed=torch.full((1, 2), 0.55),
        unarbitrated_mask=torch.tensor([True]), fleet_metrics=fleet_jct,
        cam_bearing_visible=torch.tensor([[False, True]], dtype=torch.bool),
    )
    assert torch.allclose(rew_blind[0, 0], rew_no_conflict[0, 0], atol=1e-6)

    # 3. Visible crossing peer (TTC < 1.8s) rewards braking (raw_drive <= -0.85) and penalizes overspeed
    rew_vis_overspeed, _, _ = _call_rewards(
        1, 2, dist_g=torch.full((1, 2), 0.80), speed=torch.full((1, 2), 0.55),
        raw_actions=torch.tensor([[[0.0, 0.50], [0.0, 0.50]]], dtype=torch.float32),
        unarbitrated_mask=torch.tensor([True]), fleet_metrics=fleet_jct,
        cam_bearing_visible=torch.tensor([[True, True]], dtype=torch.bool),
    )
    rew_vis_coast, _, _ = _call_rewards(
        1, 2, dist_g=torch.full((1, 2), 0.80), speed=torch.full((1, 2), 0.0),
        raw_actions=torch.tensor([[[0.0, 0.0], [0.0, 0.0]]], dtype=torch.float32),
        unarbitrated_mask=torch.tensor([True]), fleet_metrics=fleet_jct,
        cam_bearing_visible=torch.tensor([[True, True]], dtype=torch.bool),
    )
    rew_vis_brake, _, _ = _call_rewards(
        1, 2, dist_g=torch.full((1, 2), 0.80), speed=torch.full((1, 2), 0.0),
        raw_actions=torch.tensor([[[0.0, -0.95], [0.0, -0.95]]], dtype=torch.float32),
        unarbitrated_mask=torch.tensor([True]), fleet_metrics=fleet_jct,
        cam_bearing_visible=torch.tensor([[True, True]], dtype=torch.bool),
    )
    assert float(rew_vis_brake[0, 0].item()) > float(rew_vis_coast[0, 0].item()) > 0.0
    assert float(rew_vis_overspeed[0, 0].item()) < -5.0
    # Verify exact -200 * 1^2 * 0.02 = -4.00 overspeed component vs blind peer
    assert float(rew_blind[0, 0].item()) - float(rew_vis_overspeed[0, 0].item()) >= 4.0


def test_stage3_overtaking_fsm_bellman_and_safety_invariants():
    """Verify Stage 3 2-phase FSM trigger guards, passing reward parity, lethal white curb, merge, cooldown & linger."""
    E, N = 1, 3
    # Stage 2 must NEVER trigger overtake, and yellow / wrong_lane remain 100% lethal
    sm_s2 = OvertakeStateMachine(E, N, device="cpu")
    for _ in range(30):
        out_s2 = _step_fsm(sm_s2, marl_stage=2)
    assert int(out_s2["pass_phase"][0, 0].item()) == 0
    assert bool(out_s2["pass_allowed"][0, 0].item()) is False
    d_s2_yel, _ = _call_dones(E, N, marl_stage=2, dist_y=torch.tensor([[0.005, 0.21, 0.21]]))
    assert bool(d_s2_yel["hit_yellow"][0, 0].item()) is True

    # Stage 3: require 25 consecutive stalled steps before 0 -> 1 triggers
    sm = OvertakeStateMachine(E, N, device="cpu")
    for step_i in range(24):
        out = _step_fsm(sm, marl_stage=3)
        assert int(out["pass_phase"][0, 0].item()) == 0, f"Triggered prematurely at step {step_i}"
    # Oncoming within 5m blocks trigger even at step 25
    out_blk = _step_fsm(sm, marl_stage=3, oncoming_clear_5m=torch.zeros((E, N), dtype=torch.bool))
    assert int(out_blk["pass_phase"][0, 0].item()) == 0
    # Clear oncoming triggers 0 -> 1
    out_p1 = _step_fsm(sm, marl_stage=3)
    assert int(out_p1["pass_phase"][0, 0].item()) == 1
    assert bool(out_p1["exempt_yellow"][0, 0].item()) is True
    assert int(out_p1["exclude_peer_idx"][0, 0].item()) == 1
    assert float(out_p1["lat_target"][0, 0].item()) == pytest.approx(0.40)
    assert float(out_p1["max_lat_err"][0, 0].item()) == pytest.approx(0.68)
    assert float(out_p1["pass_corridor_clear"][0, 0].item()) == 1.0

    # Trigger step at lat_err=0.0 survives without off_track kill
    d_trig, _ = _call_dones(E, N, marl_stage=3, lat_err=torch.zeros((E, N)), overtake_out=out_p1)
    assert not bool(d_trig["solo_terminated"][0, 0].item())

    # Passing at lat_err = +0.40 m: ZERO hit_yellow / wrong_lane / max_lat_err kill & positive net reward
    fleet_pass = _make_clear_fleet(E, N)
    fleet_pass["opp_in_lane"][0, 0] = True
    fleet_pass["d_gap_lead"][0, 0] = 0.25
    fleet_pass["v_lead"][0, 0] = 0.02
    fleet_pass["v_rel_lead"][0, 0] = 0.53
    fleet_pass["ttc_lead"][0, 0] = 0.40
    fleet_pass["rss_violation_ratio"][0, 0] = 1.0
    fleet_pass["lead_peer_idx"] = torch.tensor([[1, -1, -1]], dtype=torch.long)

    d_pass, _ = _call_dones(
        E, N, marl_stage=3,
        lat_err=torch.tensor([[0.40, 0.0, 0.0]]),
        dist_y=torch.tensor([[0.002, 0.21, 0.21]]),
        dist_w=torch.tensor([[0.20, 0.21, 0.21]]),
        overtake_out=out_p1,
    )
    assert not bool(d_pass["hit_yellow"][0, 0].item())
    assert not bool(d_pass["hit_white"][0, 0].item())
    assert not bool(d_pass["solo_terminated"][0, 0].item())

    rew_pass, next_phi, _ = _call_rewards(
        E, N, marl_stage=3,
        lat_err=torch.tensor([[0.40, 0.0, 0.0]]),
        dist_y=torch.tensor([[0.002, 0.21, 0.21]]),
        dist_w=torch.tensor([[0.20, 0.21, 0.21]]),
        fleet_metrics=fleet_pass,
        overtake_out=out_p1,
    )
    assert float(rew_pass[0, 0].item()) > 5.0, f"Expected positive passing reward, got {rew_pass[0, 0].item()}"
    assert float(next_phi[0, 0].item()) == 0.0

    # Non-target lead peer (lead_peer_idx == 2 != exclude_peer_idx == 1) STILL incurs RSS/TTC penalty
    fleet_other = dict(fleet_pass)
    fleet_other["lead_peer_idx"] = torch.tensor([[2, -1, -1]], dtype=torch.long)
    rew_other, _, _ = _call_rewards(
        E, N, marl_stage=3, lat_err=torch.tensor([[0.40, 0.0, 0.0]]),
        dist_y=torch.tensor([[0.002, 0.21, 0.21]]), dist_w=torch.tensor([[0.20, 0.21, 0.21]]),
        fleet_metrics=fleet_other, overtake_out=out_p1,
    )
    assert float(rew_other[0, 0].item()) < float(rew_pass[0, 0].item()) - 5.0

    # Opposite white curb (dist_w < 0.015 m) remains 100% lethal during pass
    d_white, _ = _call_dones(
        E, N, marl_stage=3, lat_err=torch.tensor([[0.58, 0.0, 0.0]]),
        dist_y=torch.tensor([[0.15, 0.21, 0.21]]), dist_w=torch.tensor([[0.010, 0.21, 0.21]]),
        overtake_out=out_p1,
    )
    assert bool(d_white["hit_white"][0, 0].item()) is True
    assert bool(d_white["fault_terminated"][0, 0].item()) is True

    # Phase 1 -> 2 when ego_s > target_s + 0.65 (peer_s=6.25 -> ego_s=7.00 > 6.90)
    ego_ahead = torch.tensor([[7.00, 6.25, 0.0]], dtype=torch.float32)
    peer_s_vec = torch.tensor([[7.00, 6.25, 0.0]], dtype=torch.float32)
    out_p2 = _step_fsm(sm, marl_stage=3, ego_s=ego_ahead, peer_s=peer_s_vec, lat_err=torch.tensor([[0.40, 0.0, 0.0]]))
    assert int(out_p2["pass_phase"][0, 0].item()) == 2
    assert float(out_p2["lat_target"][0, 0].item()) == pytest.approx(0.40)

    # Zero instant-kill on s_ego > s_stalled + 0.65 during Phase 2 ramp & linger penalty ONLY after return_timer > 25
    d_merge, _ = _call_dones(
        E, N, marl_stage=3, lat_err=torch.tensor([[0.38, 0.0, 0.0]]), s_m=ego_ahead, overtake_out=out_p2
    )
    assert not bool(d_merge["solo_terminated"][0, 0].item())

    for t in range(1, 26):
        out_r = _step_fsm(sm, marl_stage=3, ego_s=ego_ahead, peer_s=peer_s_vec, lat_err=torch.tensor([[0.35, 0.0, 0.0]]))
        expected_lat = 0.40 * (1.0 - t / 25.0)
        assert float(out_r["lat_target"][0, 0].item()) == pytest.approx(expected_lat, abs=1e-5)
        assert bool(out_r["linger_penalty_mask"][0, 0].item()) is False

    # Step 26 (> 25) still at lat_err=0.35 -> linger_penalty_mask=True -> exact -0.50 pts/step delta
    out_linger = _step_fsm(sm, marl_stage=3, ego_s=ego_ahead, peer_s=peer_s_vec, lat_err=torch.tensor([[0.35, 0.0, 0.0]]))
    assert bool(out_linger["linger_penalty_mask"][0, 0].item()) is True
    d_linger, _ = _call_dones(E, N, marl_stage=3, lat_err=torch.tensor([[0.35, 0.0, 0.0]]), overtake_out=out_linger)
    assert not bool(d_linger["solo_terminated"][0, 0].item())
    out_nolinger = dict(out_linger)
    out_nolinger["linger_penalty_mask"] = torch.zeros((E, N), dtype=torch.bool)
    r_lin, _, _ = _call_rewards(E, N, marl_stage=3, lat_err=torch.tensor([[0.35, 0.0, 0.0]]), overtake_out=out_linger)
    r_nolin, _, _ = _call_rewards(E, N, marl_stage=3, lat_err=torch.tensor([[0.35, 0.0, 0.0]]), overtake_out=out_nolinger)
    assert float((r_lin[0, 0] - r_nolin[0, 0]).item()) == pytest.approx(-0.50, abs=1e-5)

    # 3 clean RHD steps complete 2 -> 0 and emit +25.0 overtake_complete_bonus
    for _ in range(2):
        out_c = _step_fsm(sm, marl_stage=3, ego_s=ego_ahead, peer_s=peer_s_vec, lat_err=torch.zeros((E, N)), dist_y=torch.full((E, N), 0.21))
        assert int(out_c["pass_phase"][0, 0].item()) == 2
        assert float(out_c["overtake_complete_bonus"][0, 0].item()) == 0.0
    out_done = _step_fsm(sm, marl_stage=3, ego_s=ego_ahead, peer_s=peer_s_vec, lat_err=torch.zeros((E, N)), dist_y=torch.full((E, N), 0.21))
    assert int(out_done["pass_phase"][0, 0].item()) == 0
    assert float(out_done["overtake_complete_bonus"][0, 0].item()) == pytest.approx(25.0)
    assert int(sm.pass_cooldown[0, 0].item()) == 250

    r_done, _, _ = _call_rewards(E, N, marl_stage=3, overtake_out=out_done)
    out_done_nobonus = dict(out_done)
    out_done_nobonus["overtake_complete_bonus"] = torch.zeros((E, N), dtype=torch.float32)
    r_done_0, _, _ = _call_rewards(E, N, marl_stage=3, overtake_out=out_done_nobonus)
    assert float((r_done[0, 0] - r_done_0[0, 0]).item()) == pytest.approx(25.0, abs=1e-4)

    # One-shot non-relatchable guard blocks same peer (even after 260 steps) AND blocks different peer during cooldown
    for _ in range(30):
        out_diff_cd = _step_fsm(sm, marl_stage=3, lead_peer_idx=torch.tensor([[2, -1, -1]], dtype=torch.long))
        assert int(out_diff_cd["pass_phase"][0, 0].item()) == 0
    for _ in range(240):
        out_same_after = _step_fsm(sm, marl_stage=3, lead_peer_idx=torch.tensor([[1, -1, -1]], dtype=torch.long))
        assert int(out_same_after["pass_phase"][0, 0].item()) == 0
    assert int(sm.pass_cooldown[0, 0].item()) == 0
    # After cooldown expires, a DIFFERENT peer (idx=2) IS allowed, and reset() clears same-peer latch
    out_diff_ok = _step_fsm(sm, marl_stage=3, lead_peer_idx=torch.tensor([[2, -1, -1]], dtype=torch.long))
    assert int(out_diff_ok["pass_phase"][0, 0].item()) == 1
    sm.reset()
    for _ in range(25):
        out_re = _step_fsm(sm, marl_stage=3, lead_peer_idx=torch.tensor([[1, -1, -1]], dtype=torch.long))
    assert int(out_re["pass_phase"][0, 0].item()) == 1


def test_fault_credit_assignment_3d_hills_and_timeout():
    """Verify -400 fault_terminated vs 0 innocent_truncated, 3D hill Z<=3.5m, ground grace, and timeout."""
    E, N = 1, 3
    col_pairs = torch.zeros((E, N, N), dtype=torch.bool)
    col_pairs[0, 0, 1] = True
    col_pairs[0, 1, 0] = True
    # Rear-end: agent 0 trails agent 1 (s=2.0 vs 2.45) -> 0 at-fault, 1 & 2 innocent_truncated
    dones, _ = _call_dones(
        E, N,
        s_m=torch.tensor([[2.0, 2.45, 8.0]]),
        speeds=torch.tensor([[0.60, 0.20, 0.50]]),
        collision_pairs=col_pairs,
        inter_car_collision=torch.tensor([[True, True, False]]),
    )
    assert dones["fault_terminated"][0].tolist() == [True, False, False]
    assert dones["innocent_truncated"][0].tolist() == [False, True, True]
    assert bool(dones["env_reset_mask"][0].item()) is True

    rew_crash, _, _ = _call_rewards(E, N, fault_terminated=dones["fault_terminated"])
    rew_safe, _, _ = _call_rewards(E, N, fault_terminated=torch.zeros((E, N), dtype=torch.bool))
    assert float((rew_crash[0, 0] - rew_safe[0, 0]).item()) == pytest.approx(-400.0, abs=1e-4)
    assert float((rew_crash[0, 1] - rew_safe[0, 1]).item()) == pytest.approx(0.0, abs=1e-5)
    assert float((rew_crash[0, 2] - rew_safe[0, 2]).item()) == pytest.approx(0.0, abs=1e-5)

    # OUTER 3D hills up to Z=2.50m..3.0m stay alive; Z<-0.10 or Z>3.50 terminate
    d_hill_ok, _ = _call_dones(E, N, obs_pos_local=torch.tensor([[[0.0, 0.0, 2.55]] * N]))
    d_hill_hi, _ = _call_dones(E, N, obs_pos_local=torch.tensor([[[0.0, 0.0, 3.60]] * N]))
    d_hill_lo, _ = _call_dones(E, N, obs_pos_local=torch.tensor([[[0.0, 0.0, -0.15]] * N]))
    assert not bool(d_hill_ok["solo_terminated"].any().item())
    assert bool(d_hill_hi["solo_terminated"].all().item())
    assert bool(d_hill_lo["solo_terminated"].all().item())

    # Ground contact grace: ep_len=15 ignores 100N, ep_len=25 kills
    d_g_grace, _ = _call_dones(E, N, ground_contact_force=torch.full((E, N), 100.0), episode_length_buf=torch.tensor([15]))
    d_g_kill, _ = _call_dones(E, N, ground_contact_force=torch.full((E, N), 100.0), episode_length_buf=torch.tensor([25]))
    assert not bool(d_g_grace["solo_terminated"].any().item())
    assert bool(d_g_kill["solo_terminated"].all().item())

    # Episode timeout + 4-way junction lateral envelope (0.55m) + N=1 parity
    cx55, cy55 = JUNCTION_55_CENTER
    d_jct_ok, _ = _call_dones(1, 1, obs_pos_local=torch.tensor([[[cx55, cy55, 0.08]]]), lat_err=torch.tensor([[0.50]]))
    d_jct_bad, _ = _call_dones(1, 1, obs_pos_local=torch.tensor([[[cx55, cy55, 0.08]]]), lat_err=torch.tensor([[0.58]]))
    d_to, _ = _call_dones(1, 1, episode_length_buf=torch.tensor([1000]), max_episode_length=1000)
    assert not bool(d_jct_ok["solo_terminated"].any().item())
    assert bool(d_jct_bad["solo_terminated"].all().item())
    assert bool(d_to["episode_timeout"][0].item()) is True
    assert bool(d_to["env_reset_mask"][0].item()) is True
    assert not bool(d_to["fault_terminated"].any().item())
    r_n1, _, _ = _call_rewards(1, 1, marl_stage=1)
    assert float(r_n1[0, 0].item()) > 0.0


def test_stage3_aborts_timeouts_stop_bar_and_junction_entry_steps():
    """Verify aborted passes allow safe retry, timer caps 320/120, pass_cmd, cold-start launch, C2/J55 & entry_steps."""
    from arcproLab.mdp.marl_rewards import PASS_ABORT_COOLDOWN_STEPS, PASS_MAX_STEPS_LEFT, PASS_MAX_STEPS_RETURN

    E, N = 1, 2
    sm = OvertakeStateMachine(E, N, device="cpu")
    for _ in range(25):
        out = _step_fsm(sm, marl_stage=3)
    assert int(out["pass_phase"][0, 0].item()) == 1
    assert float(out["pass_cmd"][0, 0].item()) == pytest.approx(1.0)

    # Cold-start launch shaping: at v=0 during PASS_LEFT, full throttle + left steer strictly beats braking
    r_launch, _, _ = _call_rewards(
        E, N, marl_stage=3, speed=torch.zeros((E, N)), wp_delta=torch.zeros((E, N)),
        raw_actions=torch.tensor([[[1.0, 1.0], [0.0, 0.0]]]), overtake_out=out,
    )
    r_park, _, _ = _call_rewards(
        E, N, marl_stage=3, speed=torch.zeros((E, N)), wp_delta=torch.zeros((E, N)),
        raw_actions=torch.tensor([[[0.0, -1.0], [0.0, 0.0]]]), overtake_out=out,
    )
    assert float(r_launch[0, 0].item()) > float(r_park[0, 0].item()) + 1.5

    # Oncoming within 3m aborts 1 -> 2 even before s > target_s + 0.65; return completes with 0.0 bonus and allows retry!
    out_ab = _step_fsm(sm, marl_stage=3, oncoming_clear_3m=torch.zeros((E, N), dtype=torch.bool))
    assert int(out_ab["pass_phase"][0, 0].item()) == 2
    assert float(out_ab["pass_cmd"][0, 0].item()) == pytest.approx(-1.0)
    assert float(out_ab["pass_corridor_clear"][0, 0].item()) == 0.0
    for _ in range(3):
        out_ab_ret = _step_fsm(sm, marl_stage=3, lat_err=torch.zeros((E, N)), dist_y=torch.full((E, N), 0.21))
    assert int(out_ab_ret["pass_phase"][0, 0].item()) == 0
    assert float(out_ab_ret["pass_cmd"][0, 0].item()) == pytest.approx(0.0)
    assert float(out_ab_ret["overtake_complete_bonus"][0, 0].item()) == 0.0
    assert bool(out_ab_ret["pass_used_for_lead"][0, 0].item()) is False
    assert int(sm.pass_cooldown[0, 0].item()) == PASS_ABORT_COOLDOWN_STEPS
    for _ in range(PASS_ABORT_COOLDOWN_STEPS + 1):
        out_retry = _step_fsm(sm, marl_stage=3)
    assert int(out_retry["pass_phase"][0, 0].item()) == 1

    # Phase 1 max_steps and Phase 2 max_steps caps (timeout burns peer so agent cannot park forever)
    sm.reset()
    for _ in range(25):
        _step_fsm(sm, marl_stage=3)
    for _ in range(1, PASS_MAX_STEPS_LEFT):
        out_t1 = _step_fsm(sm, marl_stage=3)
        assert int(out_t1["pass_phase"][0, 0].item()) == 1
    out_t1_cap = _step_fsm(sm, marl_stage=3)
    assert int(out_t1_cap["pass_phase"][0, 0].item()) == 2
    for _ in range(1, PASS_MAX_STEPS_RETURN):
        out_t2 = _step_fsm(sm, marl_stage=3, lat_err=torch.full((E, N), 0.30))
        assert int(out_t2["pass_phase"][0, 0].item()) == 2
    out_t2_cap = _step_fsm(sm, marl_stage=3, lat_err=torch.full((E, N), 0.30))
    assert int(out_t2_cap["pass_phase"][0, 0].item()) == 0
    assert float(out_t2_cap["overtake_complete_bonus"][0, 0].item()) == 0.0
    assert bool(out_t2_cap["pass_used_for_lead"][0, 0].item()) is True

    # Stop-bar white permeability: C2 stop-bar exempts white, J55 4-way junction remains 100% lethal
    cx55, cy55 = JUNCTION_55_CENTER
    d_c2_bar, _ = _call_dones(
        1, 1, obs_pos_local=torch.tensor([[[-5.50, -7.00, 0.08]]]),
        dist_g=torch.tensor([[0.30]]), dist_w=torch.tensor([[0.005]]),
    )
    d_j55_bar, _ = _call_dones(
        1, 1, obs_pos_local=torch.tensor([[[cx55, cy55, 0.08]]]),
        dist_g=torch.tensor([[0.30]]), dist_w=torch.tensor([[0.005]]),
    )
    assert not bool(d_c2_bar["hit_white"][0, 0].item())
    assert bool(d_j55_bar["hit_white"][0, 0].item()) is True

    # entry_steps tracking + late-entry fault attribution in J55
    entry = torch.full((1, 2), -1, dtype=torch.long)
    j_pos = torch.tensor([[[cx55, cy55, 0.08], [0.0, 0.0, 0.08]]], dtype=torch.float32)
    _call_dones(1, 2, obs_pos_local=j_pos, entry_steps=entry, current_step=10)
    assert entry[0].tolist() == [10, -1]
    j_pos_both = torch.tensor([[[cx55, cy55, 0.08], [cx55 + 0.2, cy55, 0.08]]], dtype=torch.float32)
    col_j = torch.tensor([[[False, True], [True, False]]], dtype=torch.bool)
    d_j_fault, _ = _call_dones(
        1, 2, obs_pos_local=j_pos_both, collision_pairs=col_j,
        inter_car_collision=torch.tensor([[True, True]]), entry_steps=entry, current_step=20,
    )
    assert entry[0].tolist() == [10, 20]
    assert d_j_fault["fault_terminated"][0].tolist() == [False, True]
    assert d_j_fault["innocent_truncated"][0].tolist() == [True, False]

    # DirectMARLEnv stagnation_state compatibility: {"snapshot", "timer"} + fractional float wp_indices
    stag_env = {"snapshot": torch.zeros((1, 2), dtype=torch.float32), "timer": torch.zeros((1, 2), dtype=torch.long)}
    cum = torch.zeros((1, 2), dtype=torch.float32)
    for step_k in range(1, 102):
        if step_k > 1:
            cum += torch.tensor([[0.55, 0.10]], dtype=torch.float32)
        d_roll, stag_env = _call_dones(
            1, 2, wp_indices=cum, stagnation_state=stag_env, episode_length_buf=torch.tensor([step_k])
        )
        if step_k < 101:
            assert not bool(d_roll["stagnated"].any().item())
        else:
            assert d_roll["stagnated"][0].tolist() == [False, True]


def test_stage3_odd_parity_pass_steering_and_gated_launch():
    """Verify steer-gated r_pass_launch blocks straight ramming and slot-0 odd-parity pass cue preserves equivariance."""
    import gymnasium as gym
    from agents.skrl_models import ARCProActor, synthesize_road_image
    from mdp.track_topology import ACTION_MIRROR_SIGNS, TELEMETRY_MIRROR_SIGNS

    E, N = 1, 2
    sm = OvertakeStateMachine(E, N, device="cpu")
    for _ in range(25):
        out = _step_fsm(sm, marl_stage=3)
    assert int(out["pass_phase"][0, 0].item()) == 1

    # Full left pull-out > partial left pull-out > straight ramming > sitting parked
    r_full, _, _ = _call_rewards(
        E, N, marl_stage=3, speed=torch.zeros((E, N)), wp_delta=torch.zeros((E, N)),
        raw_actions=torch.tensor([[[1.0, 1.0], [0.0, 0.0]]]), overtake_out=out,
    )
    r_partial, _, _ = _call_rewards(
        E, N, marl_stage=3, speed=torch.zeros((E, N)), wp_delta=torch.zeros((E, N)),
        raw_actions=torch.tensor([[[0.3, 1.0], [0.0, 0.0]]]), overtake_out=out,
    )
    r_ram, _, _ = _call_rewards(
        E, N, marl_stage=3, speed=torch.zeros((E, N)), wp_delta=torch.zeros((E, N)),
        raw_actions=torch.tensor([[[0.0, 1.0], [0.0, 0.0]]]), overtake_out=out,
    )
    r_park, _, _ = _call_rewards(
        E, N, marl_stage=3, speed=torch.zeros((E, N)), wp_delta=torch.zeros((E, N)),
        raw_actions=torch.tensor([[[0.0, -1.0], [0.0, 0.0]]]), overtake_out=out,
    )
    assert float(r_full[0, 0].item()) > float(r_partial[0, 0].item()) + 1.0
    assert float(r_partial[0, 0].item()) > float(r_ram[0, 0].item()) + 0.25
    assert float(r_ram[0, 0].item()) > float(r_park[0, 0].item()) + 0.50

    # Verify arcpro_marl_env keeps slot 0 pure turn_tokens (no -pass_cmd overwrite) while preserving <450 LOC
    env_path = os.path.join(ARCPRO_LAB_DIR, "arcpro_marl_env.py")
    with open(env_path, "r", encoding="utf-8") as fp:
        env_src = fp.read()
    assert "eff_turn_tokens" not in env_src
    assert "[turn_tokens, self._go_signal, pass_cmd," in env_src
    assert len(env_src.splitlines()) < 450
    assert TELEMETRY_MIRROR_SIGNS[2] == -1.0

    # Verify equivariant ARCProActor preserves exact mirror symmetry AND direct odd-parity steering on slot 2 alone
    torch.manual_seed(7)
    obs_space = gym.spaces.Box(low=-float("inf"), high=float("inf"), shape=(25132,))
    act_space = gym.spaces.Box(low=-1.0, high=1.0, shape=(2,))
    actor = ARCProActor(obs_space, act_space, device="cpu", equivariant=True, depth_bins=32)
    actor.eval()
    img_sym = synthesize_road_image("centered_sym", device="cpu")
    img_flip = torch.flip(img_sym, dims=[-1])
    tel_signs = torch.tensor(TELEMETRY_MIRROR_SIGNS, dtype=torch.float32)
    act_signs = torch.tensor(ACTION_MIRROR_SIGNS, dtype=torch.float32)
    depth_obs = torch.zeros((1, 32), dtype=torch.float32)
    depth_obs[:, 13:19] = 0.85

    with torch.no_grad():
        actor.policy_head[0].weight[:, 66].normal_(0.0, 0.5)
        actor.policy_head[-1].weight.mul_(10.0)
    tel_neutral = torch.zeros((1, 12), dtype=torch.float32)
    tel_neutral[0, 1] = 1.0  # go_signal=1, slot0=0, slot2=0 -> 0 steer on symmetric frame
    mu_neutral = actor.forward_from_image(img_sym, tel_neutral, depth_bins=depth_obs)
    assert abs(float(mu_neutral[0, 0].item())) < 1e-6

    tel_pass_left = tel_neutral.clone()
    tel_pass_left[0, 2] = 1.0  # odd-parity slot 2 = pass_cmd (+1 = PASS_LEFT) with slot 0 untouched
    tel_pass_right = tel_neutral.clone()
    tel_pass_right[0, 2] = -1.0  # odd-parity slot 2 = pass_cmd (-1 = PASS_RETURNING)
    mu_pl = actor.forward_from_image(img_sym, tel_pass_left, depth_bins=depth_obs)
    mu_pr = actor.forward_from_image(img_sym, tel_pass_right, depth_bins=depth_obs)
    mu_pl_mir = actor.forward_from_image(img_flip, tel_pass_left * tel_signs, depth_bins=torch.flip(depth_obs, dims=[-1]))
    assert abs(float(mu_pl[0, 0].item())) > 1e-3, "Odd-parity slot 2 (pass_cmd) must unlock direct steering authority"
    assert float(mu_pr[0, 0].item()) == pytest.approx(-float(mu_pl[0, 0].item()), abs=1e-5)
    assert float((mu_pl_mir - act_signs * mu_pl).abs().max().item()) < 1e-5
