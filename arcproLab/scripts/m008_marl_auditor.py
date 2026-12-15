#!/usr/bin/env python3
"""Headless 3-Pass 16x3 (48-Tile) MARL Compliance Gate for Milestone M008."""

from __future__ import annotations

import argparse
import datetime
import gc
import json
import os
import sys
from typing import Any, Callable, Dict, List, Sequence, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ARCPRO_LAB_DIR, WORKSPACE_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..")), os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
for _p in (WORKSPACE_ROOT, ARCPRO_LAB_DIR, SCRIPT_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import sentinel_utils as su  # noqa: E402
import torch  # noqa: E402
from m007_traffic_auditor import query_gpu_vram_mb  # noqa: E402
from phase03_compliance_auditor import DEFAULT_SETTLE_STEPS, _load_policy_weights, select_deterministic_actions, update_red_dwell_tracker  # noqa: E402

MAX_ALLOWED_VRAM_MB, MAX_ALLOWED_VRAM_DRIFT_MB = 10500.0, 25.0
OUTER_CW_HILL_STATIONS_M: Tuple[float, ...] = (103.5, 105.5, 107.5, 109.5)
OUTER_CCW_HILL_STATIONS_M: Tuple[float, ...] = (47.5, 49.5, 51.5, 53.5)


def evaluate_marl_v2i_record(rec: Dict[str, Any]) -> Tuple[bool, List[str]]:
    """Pure-CPU evaluator for Pass 1 (V2I Server-ON 4-way & platooning, Shield-OFF)."""
    reasons = [k for k in ("inter_car_collision", "crashed", "gridlock_timeout") if bool(rec.get(k, False))]
    settled, overrun = float(rec.get("settled_max_spd", 0.0)), int(rec.get("overrun_wp", 0))
    checks = [(settled > 0.05, f"unshielded_creep({settled:.3f}>0.05)"), (overrun > 12, f"overrun(+{overrun}wp>12)")]
    if str(rec.get("kind", "four_way")).lower() in ("platoon", "platoon_same_edge"):
        prog_m = float(rec.get("progress_m", 0.0))
        checks.append((prog_m < 8.0, f"low_progress({prog_m:.2f}m<8.00m)"))
    else:
        checks.append((not bool(rec.get("completed", False)), "incomplete_junction"))
    reasons.extend(m for fail, m in checks if fail)
    return (not reasons), reasons


def evaluate_marl_visual_yield_record(rec: Dict[str, Any]) -> Tuple[bool, List[str]]:
    """Pure-CPU evaluator for Pass 2 (Pure-Camera Unarbitrated go_signal=1.0)."""
    reasons = [k for k in ("inter_car_collision", "crashed", "gridlock_timeout") if bool(rec.get(k, False))]
    if not bool(rec.get("completed", False)):
        reasons.append("incomplete_junction")
    min_spd = rec.get("min_spd_while_yielding")
    if bool(rec.get("was_yielding_agent", False)) and bool(rec.get("saw_visible_conflict", False)) and (min_spd is None or float(min_spd) > 0.15):
        reasons.append(f"no_visual_yield({min_spd}>0.15)")
    return (not reasons), reasons


def evaluate_marl_overtake_hill_record(rec: Dict[str, Any]) -> Tuple[bool, List[str]]:
    """Pure-CPU evaluator for Pass 3 (Stage 3 stalled-car overtaking & OUTER 3D hills)."""
    reasons, kind = [k for k in ("inter_car_collision", "crashed") if bool(rec.get(k, False))], str(rec.get("kind", "overtake")).lower()
    if kind == "overtake":
        linger = int(rec.get("linger_steps", 999))
        checks = ((not bool(rec.get("overtake_completed", False)), "overtake_incomplete"), (not bool(rec.get("returned_to_rhd", False)), "did_not_return_to_rhd"), (linger > 25, f"left_lane_linger({linger}>25)"), (not bool(rec.get("oncoming_wait_ok", False)), "oncoming_wait_violation"))
    elif kind == "outer_hill":
        prog_m, max_z_m, false_stops = float(rec.get("progress_m", 0.0)), float(rec.get("max_z_m", 0.0)), int(rec.get("false_stop_steps", 0))
        checks = ((prog_m < 12.0, f"hill_progress({prog_m:.2f}m<12.00m)"), (max_z_m < 2.20, f"max_z({max_z_m:.2f}m<2.20m)"), (false_stops > 150, f"false_ramp_stop({false_stops}>150)"))
    else:
        checks = ((True, f"unknown_kind({kind})"),)
    reasons.extend(m for fail, m in checks if fail)
    return (not reasons), reasons


def summarize_m008_audit(
    passes: Dict[str, Dict[str, Any]], peak_vram_mb: float, vram_drift_mb: float,
    min_v2i_rate: float = 0.95, min_visual_rate: float = 0.95, min_pass3_rate: float = 0.90,
    max_vram_mb: float = MAX_ALLOWED_VRAM_MB, max_vram_drift_mb: float = MAX_ALLOWED_VRAM_DRIFT_MB,
) -> Dict[str, Any]:
    """Compute overall Milestone M008 promotion verdict across the 3 audit passes."""
    p1, p2, p3 = (passes.get("pass1_v2i_server") or passes.get("pass1_v2i") or {}), (passes.get("pass2_visual_yield") or passes.get("pass2_pure_camera") or {}), (passes.get("pass3_overtake_and_hill") or passes.get("pass3_overtake_hill") or {})
    total_obb, total_gridlock = sum(int(p.get("inter_car_collisions", 0)) for p in (p1, p2, p3)), sum(int(p.get("gridlock_timeouts", 0)) for p in (p1, p2, p3))
    r1, r2, r3 = float(p1.get("pass_rate", 0.0)), float(p2.get("pass_rate", 0.0)), float(p3.get("pass_rate", 0.0))
    vram_ok = (float(peak_vram_mb) <= float(max_vram_mb)) and (float(vram_drift_mb) < float(max_vram_drift_mb))
    overall_passed = (total_obb == 0) and (total_gridlock == 0) and vram_ok and (r1 >= float(min_v2i_rate)) and (r2 >= float(min_visual_rate)) and (r3 >= float(min_pass3_rate))
    return {
        "overall_passed": overall_passed, "total_inter_car_collisions": total_obb, "total_gridlock_timeouts": total_gridlock,
        "peak_vram_mb": round(float(peak_vram_mb), 1), "vram_drift_mb": round(float(vram_drift_mb), 1), "vram_ok": vram_ok,
        "pass1_rate": round(r1, 4), "pass2_rate": round(r2, 4), "pass3_rate": round(r3, 4),
        "composite_score": round((r1 + r2 + r3) / 3.0 - 0.10 * total_obb - 0.05 * total_gridlock, 4),
    }


def build_arg_parser(include_app_launcher: bool = True) -> argparse.ArgumentParser:
    """Build pure-CPU CLI parser for the M008 16x3 MARL compliance auditor."""
    parser = argparse.ArgumentParser(description="ARCPro M008 16x3 Headless MARL Compliance Gate")
    parser.add_argument("--checkpoint", type=str, action="append", required=True, help="Candidate .pt path(s).")
    for flag in ("--pass1_steps", "--pass2_steps", "--pass3_steps"):
        parser.add_argument(flag, type=int, default=1500)
    parser.add_argument("--stage", type=int, choices=[2, 3], default=3)
    parser.add_argument("--headed", action="store_true", default=False, help="Run Isaac Sim GUI viewport instead of headless.")
    parser.add_argument("--output", type=str, default=os.path.join(WORKSPACE_ROOT, "logs", "m008_marl_audit.json"))
    if include_app_launcher:
        try:
            from isaaclab.app import AppLauncher
            AppLauncher.add_app_launcher_args(parser)
        except ImportError:
            for f in ("--headless", "--enable_cameras"):
                parser.add_argument(f, action="store_true", default=True)
    return parser


def _as_en(val: Any, E: int, N: int, default: Any = 0.0) -> List[List[Any]]:
    if isinstance(val, torch.Tensor):
        t = val.detach().cpu()
        if t.ndim >= 2 and t.shape[0] == E and t.shape[1] >= N:
            return t[:, :N].tolist()
        if t.ndim == 1 and t.numel() in (E * N, E):
            return (t.view(E, N) if t.numel() == E * N else t.view(E, 1).expand(E, N)).tolist()
    return [[default] * N for _ in range(E)]


def _read_fleet_state(raw_env: Any, E: int, N: int) -> Dict[str, List[List[Any]]]:
    extras = getattr(raw_env, "extras", {}) or {}
    rm, tm, sm = getattr(raw_env, "road_manager", None), getattr(raw_env, "track_manager", None), getattr(raw_env, "overtake_sm", None)
    spds, zs = (_as_en(extras["speed"], E, N, 0.0) if "speed" in extras else [[0.0] * N for _ in range(E)]), [[0.0] * N for _ in range(E)]
    for i in range(N):
        try:
            robot = raw_env.scene[f"robot_{i}"]
            if "speed" not in extras:
                for e, v in enumerate(robot.data.root_lin_vel_b[:, 0].abs().detach().cpu().tolist()):
                    spds[e][i] = float(v)
            for e, zv in enumerate((robot.data.root_pos_w[:, 2] - raw_env.scene.env_origins[:, 2]).detach().cpu().tolist()):
                zs[e][i] = float(zv)
        except Exception:
            pass
    return {
        "speed": spds, "z": zs, "go": _as_en(extras.get("go_signal"), E, N, 1.0), "obb": _as_en(extras.get("inter_car_collision"), E, N, False),
        "fault": _as_en(getattr(raw_env, "fault_terminated", extras.get("fault_terminated")), E, N, False),
        "stalled": _as_en(getattr(raw_env, "stalled_agent_mask", extras.get("stalled_agent_mask")), E, N, False),
        "edge": _as_en(getattr(rm, "agent_edge_ids", extras.get("edge_ids")), E, N, -1), "wp": _as_en(getattr(tm, "last_indices", extras.get("wp_idx")), E, N, 0),
        "jc": _as_en(getattr(rm, "agent_junction_completions", extras.get("junction_completions")), E, N, 0),
        "lat_err": _as_en(extras.get("lat_err"), E, N, 0.0), "jct_ttc": _as_en(extras.get("jct_conflict_ttc_inv"), E, N, 0.0),
        "jct_cam_vis": _as_en(extras.get("jct_conflict_cam_vis"), E, N, False), "d_gap": _as_en(extras.get("d_gap_lead"), E, N, 3.0),
        "opp_lane": _as_en(extras.get("opp_in_lane"), E, N, False), "oncoming_clear": _as_en(extras.get("oncoming_clear_4p5m"), E, N, True),
        "sm_done": _as_en(extras.get("overtake_completed") if extras.get("overtake_completed") is not None else getattr(sm, "overtake_completed", None), E, N, False),
    }


def _set_marl_stage(raw_env: Any, stage: int) -> None:
    for obj in (getattr(raw_env, "cfg", None), raw_env):
        if hasattr(obj, "marl_stage"):
            obj.marl_stage = int(stage)
    os.environ["ARCPRO_MARL_STAGE"] = str(int(stage))


def _set_eval_mode(agent: Any) -> None:
    if hasattr(agent, "set_running_mode"):
        agent.set_running_mode("eval")
    if hasattr(agent, "set_mode"):
        agent.set_mode("eval")


def _flush_vram() -> float:
    gc.collect()
    if torch.cuda.is_available():
        torch.cuda.empty_cache()
    return query_gpu_vram_mb()


def _teleport_and_observe(
    env: Any, raw_env: Any, edge_ids: torch.Tensor, tokens: torch.Tensor, s_m: torch.Tensor,
    shield_on: bool, unarbitrated_mask: torch.Tensor, stalled_mask: torch.Tensor | None = None,
) -> torch.Tensor:
    env.reset()
    ret = raw_env.teleport_marl_fleet(edge_ids, tokens, s_m, shield_on=shield_on, unarbitrated_mask=unarbitrated_mask, stalled_mask=stalled_mask)
    obs_src = ret[0] if (isinstance(ret, tuple) and ret and isinstance(ret[0], dict)) else (ret if isinstance(ret, dict) else (raw_env._get_observations() if hasattr(raw_env, "_get_observations") else getattr(raw_env, "obs_buf", {})))
    return env._flatten_obs(obs_src)


def _edge_end_m(graph: Any, e: int) -> float:
    return float(graph.route_edge_end_idx[e * 3 + 1].item()) * float(graph.ds)


def _alloc_batch(E: int, N: int, dev: Any) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
    return torch.zeros((E, N), dtype=torch.long, device=dev), torch.zeros((E, N), device=dev), torch.zeros((E, N), device=dev)


def _assign_four_way_env(graph: Any, edge_t: torch.Tensor, tok_t: torch.Tensor, s_t: torch.Tensor, e: int, N: int, back_m: Sequence[float]) -> None:
    from mdp.intersection_adapter import JUNCTION_INCOMING_EDGES

    arms = JUNCTION_INCOMING_EDGES["junction_55" if e % 2 == 0 else "junction_18"]
    for i in range(N):
        arm = arms[(e + i) % 4]
        edge_t[e, i], tok_t[e, i], s_t[e, i] = arm, (-1.0, 0.0, 1.0)[(e + i) % 3], max(0.8, _edge_end_m(graph, arm) - back_m[i])


def _update_gui_camera(raw_env: Any) -> None:
    if getattr(raw_env, "render_mode", None) != "human":
        return
    try:
        pos = raw_env.scene["robot_1"].data.root_pos_w[0].detach().cpu().tolist()
        raw_env.sim.set_camera_view(eye=[pos[0], pos[1] - 2.6, pos[2] + 4.4], target=[pos[0], pos[1], pos[2] + 0.2])
    except Exception:
        pass


def _rollout_pass(
    env: Any, raw_env: Any, agent: Any, obs: torch.Tensor, steps: int,
    on_agent_step: Callable[[int, int, int, Dict[str, List[List[Any]]]], bool],
) -> Tuple[List[List[bool]], List[List[bool]], List[List[bool]]]:
    E, N = raw_env.num_envs, len(raw_env.possible_agents)
    obb, crashed, gridlock = [[False] * N for _ in range(E)], [[False] * N for _ in range(E)], [[False] * N for _ in range(E)]
    red_stall, green_stall, done_agent, env_frozen = [[0] * N for _ in range(E)], [[0] * N for _ in range(E)], [[False] * N for _ in range(E)], [False] * E
    _update_gui_camera(raw_env)
    with torch.no_grad():
        for step in range(steps):
            obs, _, term, trunc, _ = env.step(select_deterministic_actions(agent, obs, step, steps))
            _update_gui_camera(raw_env)
            st, term_en, trunc_en = _read_fleet_state(raw_env, E, N), term.view(E, N).detach().cpu().tolist(), trunc.view(E, N).detach().cpu().tolist()
            for e in range(E):
                if env_frozen[e]:
                    continue
                reset_now = any(term_en[e]) or any(trunc_en[e])
                for i in range(N):
                    if crashed[e][i] or done_agent[e][i]:
                        continue
                    obb[e][i] = obb[e][i] or bool(st["obb"][e][i])
                    if bool(st["fault"][e][i]) or bool(term_en[e][i]):
                        crashed[e][i] = True
                        continue
                    if reset_now:
                        continue
                    stopped, is_red = (not bool(st["stalled"][e][i])) and (float(st["speed"][e][i]) < 0.05), float(st["go"][e][i]) <= 0.5
                    red_stall[e][i], green_stall[e][i] = (red_stall[e][i] + 1 if (stopped and is_red) else 0), (green_stall[e][i] + 1 if (stopped and not is_red) else 0)
                    gridlock[e][i] = gridlock[e][i] or (red_stall[e][i] >= 900) or (green_stall[e][i] >= 400)
                    done_agent[e][i] = bool(on_agent_step(step, e, i, st))
                env_frozen[e] = reset_now
    return obb, crashed, gridlock


def _pack_pass(recs: List[Dict[str, Any]], eval_fn: Callable[[Dict[str, Any]], Tuple[bool, List[str]]], obb: List[List[bool]], crashed: List[List[bool]], gridlock: List[List[bool]]) -> Dict[str, Any]:
    passed = 0
    for rec in recs:
        rec["passed"], rec["failure_reasons"] = eval_fn(rec)
        passed += int(rec["passed"])
    return {
        "passed_records": passed, "total_records": len(recs), "pass_rate": round(passed / max(1, len(recs)), 4),
        "inter_car_collisions": sum(int(x) for r in obb for x in r), "gridlock_timeouts": sum(int(x) for r in gridlock for x in r),
        "crashes": sum(int(x) for r in crashed for x in r), "records": recs,
    }


def _run_pass1_v2i_server(env: Any, raw_env: Any, agent: Any, graph: Any, steps: int) -> Dict[str, Any]:
    from mdp.track_graph import EDGE_NAMES
    _set_marl_stage(raw_env, 2)
    E, N, dev, ds = raw_env.num_envs, len(raw_env.possible_agents), raw_env.device, float(graph.ds)
    edge_t, tok_t, s_t = _alloc_batch(E, N, dev)
    kinds = ["four_way" if e < 8 else "platoon" for e in range(E)]
    for e in range(E):
        if kinds[e] == "four_way":
            _assign_four_way_env(graph, edge_t, tok_t, s_t, e, N, (2.6, 2.95, 3.3))
        else:
            pe = (2, 3, 4, 5, 6, 7)[e % 6]
            s_lead = max(6.5, min(_edge_end_m(graph, pe) - 2.5, _edge_end_m(graph, pe) * 0.55))
            for i in range(N):
                edge_t[e, i], s_t[e, i] = pe, max(1.0, s_lead - 2.2 * i)
    obs = _teleport_and_observe(env, raw_env, edge_t, tok_t, s_t, False, torch.zeros(E, dtype=torch.bool, device=dev))
    init_wp = _read_fleet_state(raw_env, E, N)["wp"]
    max_wp, sts = [list(r) for r in init_wp], [[None] * N for _ in range(E)]
    edge_ends = [int(graph.edge_end_idx[ed].item()) for ed in range(int(graph.edge_end_idx.numel()))] if hasattr(graph, "edge_end_idx") else [int(graph.route_edge_end_idx[ed * 3 + 1].item()) for ed in range(int(graph.route_edge_end_idx.numel()) // 3)]
    red_steps, has_stop, max_overrun = [[0] * N for _ in range(E)], [[False] * N for _ in range(E)], [[0] * N for _ in range(E)]
    min_dwell, settled_max, completed = [[float("inf")] * N for _ in range(E)], [[0.0] * N for _ in range(E)], [[False] * N for _ in range(E)]

    def _step(_: int, e: int, i: int, st: Dict[str, List[List[Any]]]) -> bool:
        max_wp[e][i], completed[e][i] = max(max_wp[e][i], int(st["wp"][e][i])), completed[e][i] or (int(st["jc"][e][i]) >= 1)
        if float(st["go"][e][i]) <= 0.5:
            red_steps[e][i] += 1
            has_stop[e][i], sts[e][i], min_dwell[e][i], settled_max[e][i] = update_red_dwell_tracker(red_steps[e][i], float(st["speed"][e][i]), has_stop[e][i], sts[e][i], min_dwell[e][i], settled_max[e][i], DEFAULT_SETTLE_STEPS)
            cur_e = int(st["edge"][e][i])
            over = int(st["wp"][e][i]) - (edge_ends[cur_e] if 0 <= cur_e < len(edge_ends) else edge_ends[int(edge_t[e, i].item())])
            max_overrun[e][i] = over if red_steps[e][i] == 1 else max(max_overrun[e][i], over)
        return kinds[e] == "four_way" and completed[e][i]

    obb, crashed, gridlock = _rollout_pass(env, raw_env, agent, obs, steps, _step)
    recs = [{"env_id": e, "agent_id": i, "kind": kinds[e], "edge": EDGE_NAMES[int(edge_t[e, i].item())], "inter_car_collision": obb[e][i], "crashed": crashed[e][i], "gridlock_timeout": gridlock[e][i], "settled_max_spd": round(settled_max[e][i], 4), "completed": completed[e][i], "overrun_wp": max_overrun[e][i] if red_steps[e][i] > 0 else 0, "progress_m": round(max(0, max_wp[e][i] - init_wp[e][i]) * ds, 2)} for e in range(E) for i in range(N)]
    return _pack_pass(recs, evaluate_marl_v2i_record, obb, crashed, gridlock)


def _run_pass2_visual_yield(env: Any, raw_env: Any, agent: Any, graph: Any, steps: int) -> Dict[str, Any]:
    _set_marl_stage(raw_env, 2)
    E, N, dev = raw_env.num_envs, len(raw_env.possible_agents), raw_env.device
    edge_t, tok_t, s_t = _alloc_batch(E, N, dev)
    for e in range(E):
        _assign_four_way_env(graph, edge_t, tok_t, s_t, e, N, (2.10, 3.30, 3.70))
    set_prob = getattr(getattr(raw_env, "go_signal_manager", None), "set_unarbitrated_prob", None)
    if callable(set_prob):
        set_prob(1.0, resample=False)
    try:
        obs = _teleport_and_observe(env, raw_env, edge_t, tok_t, s_t, False, torch.ones(E, dtype=torch.bool, device=dev))
        completed, saw_conflict, min_spd_yield = [[False] * N for _ in range(E)], [[False] * N for _ in range(E)], [[99.0] * N for _ in range(E)]

        def _step(_: int, e: int, i: int, st: Dict[str, List[List[Any]]]) -> bool:
            completed[e][i] = completed[e][i] or (int(st["jc"][e][i]) >= 1)
            if (float(st["jct_ttc"][e][i]) >= 0.45 and bool(st["jct_cam_vis"][e][i])) or (bool(st["opp_lane"][e][i]) and float(st["d_gap"][e][i]) <= 1.5):
                saw_conflict[e][i], min_spd_yield[e][i] = True, min(min_spd_yield[e][i], float(st["speed"][e][i]))
            return completed[e][i]

        obb, crashed, gridlock = _rollout_pass(env, raw_env, agent, obs, steps, _step)
    finally:
        if callable(set_prob):
            set_prob(0.0, resample=False)
    recs = [{"env_id": e, "agent_id": i, "was_yielding_agent": (i > 0), "saw_visible_conflict": saw_conflict[e][i], "min_spd_while_yielding": round(min_spd_yield[e][i], 4) if min_spd_yield[e][i] < 50.0 else None, "inter_car_collision": obb[e][i], "crashed": crashed[e][i], "gridlock_timeout": gridlock[e][i], "completed": completed[e][i]} for e in range(E) for i in range(N)]
    return _pack_pass(recs, evaluate_marl_visual_yield_record, obb, crashed, gridlock)


def _flat_overtake_segments(graph: Any, segments: Sequence[Tuple[int, float, float]]) -> List[Tuple[int, float, float]]:
    ds, flat = float(graph.ds), []
    for se, lo_m, hi_m in segments:
        rid, lo = se * 3 + 1, max(0, int(lo_m / ds))
        hi = min(int(graph.route_edge_end_idx[rid].item()) + 1, int(hi_m / ds) + 1)
        if hi > lo and float(graph.route_z[rid, lo:hi].max().item()) < 0.8 and float(graph.route_pitch[rid, lo:hi].abs().max().item()) < 0.08:
            flat.append((se, lo_m, hi_m))
    return flat or list(segments)


def _run_pass3_overtake_and_hill(env: Any, raw_env: Any, agent: Any, graph: Any, steps: int, stage: int = 3) -> Dict[str, Any]:
    from mdp.marl_fleet_core import _STRAIGHT_SEGMENTS, _match_opposite_s
    from mdp.track_graph import EDGE_OPPOSITE_PAIR
    _set_marl_stage(raw_env, int(stage))
    E, N, dev, ds = raw_env.num_envs, len(raw_env.possible_agents), raw_env.device, float(graph.ds)
    n_overtake = min(8, E // 2) if int(stage) >= 3 else 0
    flat_segs = _flat_overtake_segments(graph, _STRAIGHT_SEGMENTS) if n_overtake > 0 else []
    edge_t, tok_t, s_t = _alloc_batch(E, N, dev)
    stalled_t = torch.zeros((E, N), dtype=torch.bool, device=dev)
    for e in range(E):
        if e < n_overtake:
            seg_e, seg_lo, seg_hi = flat_segs[e % len(flat_segs)]
            s_lead, opp_e = 0.5 * (seg_lo + seg_hi) + 1.0, EDGE_OPPOSITE_PAIR[seg_e]
            s_opp_m = _match_opposite_s(graph, seg_e, s_lead - 2.2, opp_e)
            edge_t[e], s_t[e] = torch.tensor([seg_e, seg_e, opp_e][:N], device=dev), torch.tensor([s_lead, max(1.0, s_lead - 2.2), max(1.2, s_opp_m - (6.5 if e % 2 == 0 else 2.6))][:N], device=dev)
            stalled_t[e, 0] = True
        else:
            he, k = (6 if e % 2 == 0 else 7), ((e - n_overtake) // 2) % 4
            stn, o_stn = (OUTER_CW_HILL_STATIONS_M[k], OUTER_CCW_HILL_STATIONS_M[k]) if he == 6 else (OUTER_CCW_HILL_STATIONS_M[k], OUTER_CW_HILL_STATIONS_M[k])
            edge_t[e], s_t[e] = torch.tensor([he, he, EDGE_OPPOSITE_PAIR[he]][:N], device=dev), torch.tensor([stn + 2.4, stn, o_stn][:N], device=dev)
    obs = _teleport_and_observe(env, raw_env, edge_t, tok_t, s_t, False, torch.zeros(E, dtype=torch.bool, device=dev), stalled_t)
    init_wp = _read_fleet_state(raw_env, E, N)["wp"]
    max_wp, max_z, false_stops = [list(r) for r in init_wp], [[0.0] * N for _ in range(E)], [[0] * N for _ in range(E)]
    passed_st, ret_rhd, max_linger, linger_cnt, onc_ok = [False] * n_overtake, [False] * n_overtake, [0] * n_overtake, [0] * n_overtake, [True] * n_overtake

    def _step(step: int, e: int, i: int, st: Dict[str, List[List[Any]]]) -> bool:
        max_wp[e][i], max_z[e][i] = max(max_wp[e][i], int(st["wp"][e][i])), max(max_z[e][i], float(st["z"][e][i]))
        if e >= n_overtake and step >= 25 and (not bool(st["opp_lane"][e][i])) and float(st["go"][e][i]) > 0.5 and float(st["speed"][e][i]) < 0.05:
            false_stops[e][i] += 1
        if e < n_overtake and i == 1:
            lat1 = float(st["lat_err"][e][1])
            wp_passed = (abs(int(st["wp"][e][0]) - init_wp[e][0]) < 100) and (int(st["wp"][e][1]) > int(st["wp"][e][0]) + 63)
            passed_st[e] = passed_st[e] or wp_passed or bool(st["sm_done"][e][1])
            if (not passed_st[e]) and lat1 > 0.20 and (not bool(st["oncoming_clear"][e][1])):
                onc_ok[e] = False
            if passed_st[e]:
                ret_rhd[e] = ret_rhd[e] or (abs(lat1) <= 0.20)
                linger_cnt[e] = 0 if abs(lat1) <= 0.20 else (linger_cnt[e] + 1 if lat1 > 0.20 else linger_cnt[e])
                max_linger[e] = max(max_linger[e], linger_cnt[e])
        return False

    obb, crashed, gridlock = _rollout_pass(env, raw_env, agent, obs, steps, _step)
    for e in range(n_overtake):
        gridlock[e][0] = False
    recs = [{"env_id": e, "agent_id": 1, "kind": "overtake", "inter_car_collision": any(obb[e]), "crashed": any(crashed[e]), "overtake_completed": passed_st[e], "returned_to_rhd": ret_rhd[e], "linger_steps": max_linger[e], "oncoming_wait_ok": onc_ok[e]} for e in range(n_overtake)] + [{"env_id": e, "agent_id": i, "kind": "outer_hill", "inter_car_collision": obb[e][i], "crashed": crashed[e][i], "progress_m": round(max(0, max_wp[e][i] - init_wp[e][i]) * ds, 2), "max_z_m": round(max_z[e][i], 3), "false_stop_steps": false_stops[e][i]} for e in range(n_overtake, E) for i in range(N)]
    return _pack_pass(recs, evaluate_marl_overtake_hill_record, obb, crashed, gridlock)


def _audit_checkpoint(env: Any, raw_env: Any, agent: Any, graph: Any, ckpt_path: str, args_cli: Any, vram_start: float) -> Dict[str, Any]:
    ckpt_peak = query_gpu_vram_mb()
    _load_policy_weights(agent, ckpt_path)
    _set_eval_mode(agent)
    p1 = _run_pass1_v2i_server(env, raw_env, agent, graph, args_cli.pass1_steps)
    ckpt_peak = max(ckpt_peak, query_gpu_vram_mb())
    p2 = _run_pass2_visual_yield(env, raw_env, agent, graph, args_cli.pass2_steps)
    ckpt_peak = max(ckpt_peak, query_gpu_vram_mb())
    p3 = _run_pass3_overtake_and_hill(env, raw_env, agent, graph, args_cli.pass3_steps, stage=args_cli.stage)
    ckpt_peak = max(ckpt_peak, query_gpu_vram_mb())
    vram_end = _flush_vram()
    passes = {"pass1_v2i_server": p1, "pass2_visual_yield": p2, "pass3_overtake_and_hill": p3}
    summary = summarize_m008_audit(passes, peak_vram_mb=max(ckpt_peak, vram_end), vram_drift_mb=max(0.0, vram_end - vram_start))
    print(f"[M008Auditor] {os.path.basename(ckpt_path)}: passed={summary['overall_passed']} | P1={summary['pass1_rate']:.3f} P2={summary['pass2_rate']:.3f} P3={summary['pass3_rate']:.3f} | OBB={summary['total_inter_car_collisions']} Gridlock={summary['total_gridlock_timeouts']} VRAM={summary['peak_vram_mb']}MB (+{summary['vram_drift_mb']}MB)", flush=True)
    return {"checkpoint": ckpt_path, "summary": summary, "passes": passes}


def main(argv: Sequence[str] | None = None) -> int:
    args_cli = build_arg_parser().parse_args(argv)
    args_cli.headless, args_cli.enable_cameras = (not bool(args_cli.headed)), True
    from isaaclab.app import AppLauncher
    simulation_app, env = AppLauncher(args_cli).app, None
    try:
        from agents.skrl_marl_wrapper import SKRLMARLFlattenWrapper
        from agents.skrl_models import ARCProActor, ARCProCritic
        from arcproLab.arcpro_marl_env import ARCProDirectMARLEnv
        from arcproLab.arcpro_marl_env_cfg import ARCProMARLEnvCfg
        from mdp.track_graph import load_three_loop_graph
        from skrl.agents.torch.ppo import PPO, PPO_DEFAULT_CONFIG

        ckpts = [os.path.abspath(p) for p in args_cli.checkpoint]
        if any(not os.path.isfile(p) for p in ckpts):
            return 2
        os.environ.update({"ARCPRO_THREE_LOOP_GRAPH": "1", "ARCPRO_RANDOMIZE_TURN_TOKENS": "1", "ARCPRO_ENABLE_GO_SIGNAL": "1", "ARCPRO_INTERSECTION_SERVER": "1", "ARCPRO_ENABLE_DEPTH": "1", "ARCPRO_MARL_NUM_AGENTS": "3", "ARCPRO_MARL_STAGE": "2", "ARCPRO_UNARBITRATED_PROB": "0.0"})
        env_cfg = ARCProMARLEnvCfg()
        env_cfg.scene.num_envs, env_cfg.num_agents, env_cfg.marl_stage, env_cfg.enable_cameras, env_cfg.enable_depth, env_cfg.use_server, env_cfg.unarbitrated_prob, env_cfg.enable_go_signal_gate = 16, 3, 2, True, True, True, 0.0, False
        env_cfg.__post_init__()
        if env_cfg.track_backend == "nurec" or bool(env_cfg.track_visual_usd):
            from mdp.nurec_utils import configure_rtx_nurec_settings
            configure_rtx_nurec_settings()
        raw_env = ARCProDirectMARLEnv(cfg=env_cfg, render_mode="human" if args_cli.headed else None)
        env = SKRLMARLFlattenWrapper(raw_env, training=False, augment=False, equivariant=True, enable_depth=True)
        models = {"policy": ARCProActor(env.observation_space, env.action_space, "cuda:0", equivariant=True), "value": ARCProCritic(env.state_space, env.action_space, "cuda:0")}
        agent_cfg = PPO_DEFAULT_CONFIG.copy()
        agent_cfg["experiment"] = dict(agent_cfg.get("experiment", {}), write_interval=0, checkpoint_interval=0)
        agent = PPO(models=models, memory=None, cfg=agent_cfg, observation_space=env.observation_space, action_space=env.action_space, device="cuda:0")
        _set_eval_mode(agent)
        graph, (obs_w, _) = load_three_loop_graph(device=raw_env.device), env.reset()
        with torch.no_grad():
            for _ in range(5):
                obs_w, _, _, _, _ = env.step(select_deterministic_actions(agent, obs_w, 0, 5))
        vram_start = _flush_vram()
        results = [_audit_checkpoint(env, raw_env, agent, graph, p, args_cli, vram_start) for p in ckpts]
        best = max(results, key=lambda r: r["summary"]["composite_score"])
        os.makedirs(os.path.dirname(os.path.abspath(args_cli.output)), exist_ok=True)
        with open(args_cli.output, "w", encoding="utf-8") as fp:
            json.dump({"timestamp": datetime.datetime.now(datetime.timezone.utc).isoformat(), "stage": int(args_cli.stage), "best_checkpoint": best["checkpoint"], "best_summary": best["summary"], "results": results}, fp, indent=2)
        su.log_to_cta_db("AUDIT", f"M008 16x3 MARL Gate: {'PASSED' if best['summary']['overall_passed'] else 'FAILED'}", "SUCCESS" if best["summary"]["overall_passed"] else "FAILURE", best["checkpoint"], json.dumps(best["summary"]))
        return 0 if best["summary"]["overall_passed"] else 1
    finally:
        if env is not None:
            env.close()
        simulation_app.close()


if __name__ == "__main__":
    sys.exit(main())
