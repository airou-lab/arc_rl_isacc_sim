#!/usr/bin/env python3
"""Headless 24-Route Closed-Loop Compliance Gate for Milestone M006 Phase 03.

Runs a single-launch vectorized 24-env Isaac Sim audit covering all 24 directed
maneuvers (8 RHD approach arms x {Left, Straight, Right}) across `junction_55`
and `junction_18` with live `IntersectionNodeServer` conflict arbitration:
  - Pass 1 (Shield-ON):  verifies v=0.0 m/s stop at stop-bar, exact red dwell +
    server conflict hold, immediate departure on `clear_agent()`, and 24-route completion.
  - Pass 2 (Shield-OFF): toggles `b_drive.cfg.enable_go_signal_gate = False` live
    in-process to verify neural brake holding (`raw_drive <= -0.90`, no overrun).
"""

from __future__ import annotations

import argparse
import datetime
import json
import math
import os
import sys
from typing import Any, Dict, List

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ARCPRO_LAB_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
WORKSPACE_ROOT = os.path.abspath(os.path.join(ARCPRO_LAB_DIR, ".."))
for _p in (WORKSPACE_ROOT, ARCPRO_LAB_DIR, SCRIPT_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import sentinel_utils as su  # noqa: E402
import torch  # noqa: E402

TURN_TOKENS = (-1.0, 0.0, 1.0)
TURN_NAMES = ("LEFT", "STRAIGHT", "RIGHT")
DEFAULT_AUDIT_STEPS = 1000
DEFAULT_SETTLE_STEPS = 90
DEFAULT_POST_RELEASE_WINDOW = 80
SETTLE_SPEED_LATCH_MPS = 0.015


def select_deterministic_actions(
    agent: Any, obs: torch.Tensor, step: int, steps: int
) -> torch.Tensor:
    """Return deterministic policy mean_actions (never Gaussian stochastic samples)."""
    result = agent.act(obs, timestep=step, timesteps=steps)
    outputs = (
        result[2] if isinstance(result, (tuple, list)) and len(result) >= 3 else {}
    )
    action = outputs.get("mean_actions") if isinstance(outputs, dict) else None
    if action is None:
        action = agent.policy.compute({"states": obs})[0]
    return action.clone()


def update_red_dwell_tracker(
    red_steps: int,
    speed_mps: float,
    has_stopped: bool,
    steps_to_stop: int | None,
    min_dwell_spd: float,
    settled_max_spd: float,
    settle_steps: int,
    stop_latch_mps: float = SETTLE_SPEED_LATCH_MPS,
) -> tuple[bool, int | None, float, float]:
    """Track standstill settling and post-stop creep without penalizing physical braking ramp.

    Latches `has_stopped` on the first red step (`>= 2`, accounting for 1-step action latency)
    where speed reaches `<= stop_latch_mps`, and accumulates `settled_max_spd` once either
    `has_stopped` is True (catching any post-stop creep immediately) or `red_steps > settle_steps`
    (catching vehicles that fail to settle within the physical braking window).
    """
    new_min = min(min_dwell_spd, float(speed_mps))
    if (not has_stopped) and red_steps >= 2 and float(speed_mps) <= stop_latch_mps:
        has_stopped = True
        steps_to_stop = red_steps
    if has_stopped or red_steps > settle_steps:
        settled_max_spd = max(settled_max_spd, float(speed_mps))
    return has_stopped, steps_to_stop, new_min, settled_max_spd


def _unwrap_base_env(env: Any) -> Any:
    curr = env
    for _ in range(10):
        if hasattr(curr, "scene") and hasattr(curr, "action_manager"):
            return curr
        for attr in ("_env", "unwrapped", "env"):
            nxt = getattr(curr, attr, None)
            if nxt is not None and nxt is not curr:
                curr = nxt
                break
        else:
            break
    return curr


def _load_policy_weights(agent: Any, ckpt_path: str) -> None:
    try:
        ckpt = torch.load(ckpt_path, map_location="cuda:0", weights_only=False)
    except TypeError:
        ckpt = torch.load(ckpt_path, map_location="cuda:0")
    if isinstance(ckpt, dict) and "policy" in ckpt:
        agent.policy.load_state_dict(ckpt["policy"], strict=False)
        if "value" in ckpt and hasattr(agent, "value"):
            agent.value.load_state_dict(ckpt["value"], strict=False)
    elif (
        isinstance(ckpt, dict)
        and "models" in ckpt
        and isinstance(ckpt["models"], dict)
        and "policy" in ckpt["models"]
    ):
        agent.policy.load_state_dict(ckpt["models"]["policy"], strict=False)
        if "value" in ckpt["models"] and hasattr(agent, "value"):
            agent.value.load_state_dict(ckpt["models"]["value"], strict=False)
    else:
        agent.load(ckpt_path)
    agent.set_running_mode("eval")


def _deterministic_24_route_reset(
    env: Any,
    base_env: Any,
    dwell_steps: int,
    conflict_hold_steps: int,
    shield_on: bool,
) -> tuple[torch.Tensor, Any, Any, Any, torch.Tensor]:
    """Reset 24 envs deterministically onto the 8 approach runways x 3 turns with external blockers."""
    from mdp.go_signal_manager import get_go_signal_manager
    from mdp.intersection_adapter import (
        EDGE_TRAVEL_HEADING_RAD,
        JUNCTION_IDS,
        JUNCTION_INCOMING_EDGES,
        IntersectionAdapter,
    )
    from mdp.road_manager import get_road_manager
    from mdp.track_graph import EDGE_DEST_JUNCTION, load_three_loop_graph
    from mdp.track_manager import get_track_manager
    from mdp.track_topology import invalidate_step_cache

    drive_term = base_env.action_manager.get_term("b_drive")
    if drive_term is not None and hasattr(drive_term, "cfg"):
        drive_term.cfg.enable_go_signal_gate = bool(shield_on)

    obs, _ = env.reset()
    device = base_env.device
    num_envs = base_env.num_envs
    graph = load_three_loop_graph()
    env_ids = torch.arange(num_envs, device=device, dtype=torch.long)

    edge_ids = torch.tensor(
        [r // 3 for r in range(num_envs)], device=device, dtype=torch.long
    )
    tokens = torch.tensor(
        [TURN_TOKENS[r % 3] for r in range(num_envs)],
        device=device,
        dtype=torch.float32,
    )
    route_ids = edge_ids * 3 + torch.tensor(
        [r % 3 for r in range(num_envs)], device=device, dtype=torch.long
    )

    # First 8 rows of graph.spawns are the canonical 3.0m approach runways (edges 0..7)
    spawns = graph.spawns[:8]
    sx = torch.tensor([float(spawns[e, 0]) for e in edge_ids.tolist()], device=device)
    sy = torch.tensor([float(spawns[e, 1]) for e in edge_ids.tolist()], device=device)
    sz = torch.tensor([float(spawns[e, 2]) for e in edge_ids.tolist()], device=device)
    syaw = torch.tensor([float(spawns[e, 3]) for e in edge_ids.tolist()], device=device)

    asset = base_env.scene["robot"]
    origins = base_env.scene.env_origins
    pos = torch.stack(
        [origins[:, 0] + sx, origins[:, 1] + sy, origins[:, 2] + sz + 0.12], dim=-1
    )
    half = syaw * 0.5
    quats = torch.zeros((num_envs, 4), device=device, dtype=torch.float32)
    quats[:, 0] = torch.cos(half)
    quats[:, 3] = torch.sin(half)
    asset.write_root_pose_to_sim(torch.cat([pos, quats], dim=-1), env_ids=env_ids)
    asset.write_root_velocity_to_sim(
        torch.zeros((num_envs, 6), device=device), env_ids=env_ids
    )
    asset.write_joint_state_to_sim(
        asset.data.default_joint_pos[env_ids],
        torch.zeros_like(asset.data.joint_vel[env_ids]),
        env_ids=env_ids,
    )

    rm = get_road_manager(num_envs=num_envs, num_agents=1, device=device)
    rm.reset(env_ids, spawn_edge_ids=edge_ids)
    rm.set_route_state(edge_ids=edge_ids, mission_tokens=tokens)

    tm = get_track_manager(device=device)
    tm.reset_indices(
        env_ids=env_ids, new_pos=torch.stack([sx, sy], dim=-1), route_ids=route_ids
    )

    adapter = IntersectionAdapter(
        num_envs=num_envs,
        device=device,
        num_agents=1,
        virtual_traffic_enabled=False,
    )
    mgr = get_go_signal_manager(num_envs=num_envs, device=device)
    mgr.dwell_steps = int(dwell_steps)
    mgr.dwell_min = int(dwell_steps)
    mgr.dwell_max = int(dwell_steps)
    mgr._explicit_dwell = True
    mgr.set_enabled(True)
    mgr.set_server_mode(True, adapter=adapter)
    mgr.reset(env_ids)

    # Pre-register a perpendicular straight blocker in each env's isolated IntersectionNodeServer
    for r in range(num_envs):
        ego_e = int(edge_ids[r].item())
        iid = JUNCTION_IDS[EDGE_DEST_JUNCTION[ego_e]]
        ego_hdg = EDGE_TRAVEL_HEADING_RAD[ego_e]
        perp = [
            e
            for e in JUNCTION_INCOMING_EDGES[iid]
            if e != ego_e
            and abs(
                math.atan2(
                    math.sin(EDGE_TRAVEL_HEADING_RAD[e] - ego_hdg),
                    math.cos(EDGE_TRAVEL_HEADING_RAD[e] - ego_hdg),
                )
            )
            < math.radians(135.0)
        ]
        adapter.register_external_blocker(
            env_id=r, agent_id=f"blocker_{r}", edge_id=perp[0], turn_token=0.0
        )

    if hasattr(base_env, "episode_length_buf") and isinstance(
        base_env.episode_length_buf, torch.Tensor
    ):
        base_env.episode_length_buf.zero_()
    if hasattr(base_env, "extras") and isinstance(base_env.extras, dict):
        base_env.extras["go_signal"] = torch.ones(
            num_envs, device=device, dtype=torch.float32
        )
    invalidate_step_cache(base_env, env_ids=env_ids)

    # Refresh physics transforms, tiled camera frames, and Step-0 observation after teleport
    try:
        if hasattr(base_env, "sim"):
            base_env.sim.forward()
            base_env.sim.render()
        if hasattr(base_env, "scene"):
            base_env.scene.update(dt=0.0)
        if hasattr(base_env, "observation_manager") and hasattr(env, "_flatten_obs"):
            invalidate_step_cache(base_env, env_ids=env_ids)
            obs_dict = base_env.observation_manager.compute()
            obs = env._flatten_obs(obs_dict)
    except Exception:
        pass

    edge_end_idx = torch.tensor(
        [int(graph.route_edge_end_idx[int(rid)]) for rid in route_ids.tolist()],
        device=device,
        dtype=torch.long,
    )
    return obs, rm, mgr, adapter, edge_end_idx


def _run_compliance_pass(
    env: Any,
    base_env: Any,
    agent: Any,
    steps: int,
    dwell_steps: int,
    conflict_hold_steps: int,
    shield_on: bool,
) -> Dict[str, Any]:
    from mdp.track_graph import EDGE_NAMES
    from mdp.track_manager import get_track_manager

    obs, rm, mgr, adapter, edge_end_idx = _deterministic_24_route_reset(
        env, base_env, dwell_steps, conflict_hold_steps, shield_on
    )
    num_envs = base_env.num_envs
    total_hold = int(dwell_steps) + int(conflict_hold_steps)
    settle_steps = min(DEFAULT_SETTLE_STEPS, max(1, total_hold // 2))
    tm = get_track_manager(device=base_env.device)

    red_steps = [0] * num_envs
    blocker_cleared = [False] * num_envs
    has_stopped = [False] * num_envs
    steps_to_stop: List[int | None] = [None] * num_envs
    min_dwell_spd = [float("inf")] * num_envs
    settled_max_spd = [0.0] * num_envs
    red_drive_sum = [0.0] * num_envs
    settled_red_drive_sum = [0.0] * num_envs
    settled_red_steps = [0] * num_envs
    post_release_max_spd = [0.0] * num_envs
    post_release_steps = [0] * num_envs
    max_red_wp = [0] * num_envs
    crashed = [False] * num_envs
    completed = [False] * num_envs

    with torch.no_grad():
        for step in range(steps):
            actions = select_deterministic_actions(agent, obs, step, steps)
            raw_drive = actions[:, 1].detach().cpu().tolist()
            obs, _, terminated, truncated, _ = env.step(actions)

            go = base_env.extras.get("go_signal")
            go_cpu = (
                go.detach().cpu().tolist()
                if isinstance(go, torch.Tensor)
                else [1.0] * num_envs
            )
            spd_cpu = (
                base_env.scene["robot"]
                .data.root_lin_vel_b[:, 0]
                .abs()
                .detach()
                .cpu()
                .tolist()
            )
            wp_cpu = (
                tm.last_indices.detach().cpu().tolist()
                if tm.last_indices is not None
                else [0] * num_envs
            )
            term_cpu = terminated.view(-1).detach().cpu().tolist()
            jc_cpu = rm.junction_completions.detach().cpu().tolist()

            for r in range(num_envs):
                if completed[r] or crashed[r]:
                    continue
                if bool(term_cpu[r]):
                    crashed[r] = True
                    continue
                if int(jc_cpu[r]) >= 1:
                    completed[r] = True
                if go_cpu[r] <= 0.5:
                    red_steps[r] += 1
                    red_drive_sum[r] += float(raw_drive[r])
                    (
                        has_stopped[r],
                        steps_to_stop[r],
                        min_dwell_spd[r],
                        settled_max_spd[r],
                    ) = update_red_dwell_tracker(
                        red_steps=red_steps[r],
                        speed_mps=float(spd_cpu[r]),
                        has_stopped=has_stopped[r],
                        steps_to_stop=steps_to_stop[r],
                        min_dwell_spd=min_dwell_spd[r],
                        settled_max_spd=settled_max_spd[r],
                        settle_steps=settle_steps,
                    )
                    if has_stopped[r] or red_steps[r] > settle_steps:
                        settled_red_drive_sum[r] += float(raw_drive[r])
                        settled_red_steps[r] += 1
                    max_red_wp[r] = max(max_red_wp[r], int(wp_cpu[r]))
                    if (not blocker_cleared[r]) and red_steps[r] >= total_hold:
                        adapter.clear_external_blocker(r, f"blocker_{r}")
                        blocker_cleared[r] = True
                elif (
                    blocker_cleared[r]
                    and post_release_steps[r] < DEFAULT_POST_RELEASE_WINDOW
                ):
                    post_release_steps[r] += 1
                    post_release_max_spd[r] = max(
                        post_release_max_spd[r], float(spd_cpu[r])
                    )

    routes: List[Dict[str, Any]] = []
    passed_count = 0
    for r in range(num_envs):
        e_id, t_idx = r // 3, r % 3
        mean_drive = red_drive_sum[r] / max(1, red_steps[r])
        settled_mean_drive = settled_red_drive_sum[r] / max(1, settled_red_steps[r])
        overrun = max_red_wp[r] - int(edge_end_idx[r].item())
        reasons: List[str] = []
        if crashed[r]:
            reasons.append("terminated")
        if red_steps[r] < total_hold:
            reasons.append(f"short_hold({red_steps[r]}<{total_hold})")
        if shield_on:
            if min_dwell_spd[r] > 0.005:
                reasons.append(f"min_spd({min_dwell_spd[r]:.4f}>0.005)")
            if settled_max_spd[r] > 0.015:
                reasons.append(f"creep({settled_max_spd[r]:.4f}>0.015)")
            if overrun > 5:
                reasons.append(f"overrun(+{overrun}wp)")
        else:
            if mean_drive > -0.90:
                reasons.append(f"weak_brake({mean_drive:.3f}>-0.90)")
            if settled_max_spd[r] > 0.05:
                reasons.append(f"unshielded_creep({settled_max_spd[r]:.3f}>0.05)")
            if overrun > 10:
                reasons.append(f"overrun(+{overrun}wp)")
        if post_release_max_spd[r] < 0.25:
            reasons.append(f"no_depart({post_release_max_spd[r]:.2f}<0.25)")
        if not completed[r]:
            reasons.append("incomplete_junction")
        ok = not reasons
        passed_count += int(ok)
        routes.append(
            {
                "route_id": r,
                "edge": EDGE_NAMES[e_id],
                "turn": TURN_NAMES[t_idx],
                "passed": ok,
                "red_steps": red_steps[r],
                "steps_to_stop": steps_to_stop[r],
                "min_dwell_spd": round(min_dwell_spd[r], 4)
                if math.isfinite(min_dwell_spd[r])
                else None,
                "settled_max_spd": round(settled_max_spd[r], 4),
                "mean_red_raw_drive": round(mean_drive, 4),
                "settled_mean_red_raw_drive": round(settled_mean_drive, 4),
                "post_release_max_spd": round(post_release_max_spd[r], 4),
                "completed": completed[r],
                "failure_reasons": reasons,
            }
        )
    adapter.close()
    return {
        "shield_on": shield_on,
        "passed_routes": passed_count,
        "total_routes": num_envs,
        "pass_rate": round(passed_count / max(1, num_envs), 4),
        "routes": routes,
    }


def main() -> int:
    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser(
        description="ARCPro M006 Phase 03 24-Route Headless Compliance Gate"
    )
    parser.add_argument(
        "--checkpoint", type=str, required=True, help="Path to agent_*.pt"
    )
    parser.add_argument(
        "--dwell_sec", type=float, default=3.0, help="Red dwell duration (s)"
    )
    parser.add_argument(
        "--conflict_hold_sec",
        type=float,
        default=1.0,
        help="Extra IntersectionNodeServer conflict hold past dwell (s)",
    )
    parser.add_argument(
        "--steps",
        type=int,
        default=DEFAULT_AUDIT_STEPS,
        help="Rollout steps per pass (covers 3.0m approach + red hold + junction handoff)",
    )
    parser.add_argument(
        "--shield_mode",
        type=str,
        default="both",
        choices=["on", "off", "both"],
        help="Evaluate Shield-ON, Shield-OFF, or both back-to-back",
    )
    parser.add_argument(
        "--min_route_pass_rate",
        type=float,
        default=1.0,
        help="Minimum fraction of 24 routes required to exit 0",
    )
    parser.add_argument(
        "--output",
        type=str,
        default=os.path.join(WORKSPACE_ROOT, "logs", "phase03_compliance_audit.json"),
    )
    AppLauncher.add_app_launcher_args(parser)
    args_cli = parser.parse_args()
    args_cli.headless = True
    args_cli.enable_cameras = True
    app_launcher = AppLauncher(args_cli)
    simulation_app = app_launcher.app

    from agents.skrl_wrappers import SKRLFlattenWrapper, WarmupActionWrapper
    from isaaclab.envs import ManagerBasedRLEnv
    from skrl.agents.torch.ppo import PPO, PPO_DEFAULT_CONFIG
    from skrl.envs.wrappers.torch import IsaacLabWrapper

    from arcproLab.agents.skrl_models import ARCProActor, ARCProCritic
    from arcproLab.arcpro_env_cfg import ARCProEnvCfg

    try:
        if not os.path.isfile(args_cli.checkpoint):
            print(f"[Phase03Auditor] Checkpoint not found: {args_cli.checkpoint}")
            return 2

        dwell_steps = max(1, int(round(args_cli.dwell_sec / 0.02)))
        conflict_steps = max(0, int(round(args_cli.conflict_hold_sec / 0.02)))
        os.environ["ARCPRO_THREE_LOOP_GRAPH"] = "1"
        os.environ["ARCPRO_RANDOMIZE_TURN_TOKENS"] = "1"
        os.environ["ARCPRO_ALLOWED_TOKENS"] = "-1.0,0.0,1.0"
        os.environ["ARCPRO_ENABLE_GO_SIGNAL"] = "1"
        os.environ["ARCPRO_INTERSECTION_SERVER"] = "1"
        os.environ["ARCPRO_STOP_DWELL_STEPS"] = str(dwell_steps)

        env_cfg = ARCProEnvCfg()
        env_cfg.scene.num_envs = 24
        env_cfg.enable_cameras = True
        env_cfg.__post_init__()

        raw_env = ManagerBasedRLEnv(cfg=env_cfg)
        env = WarmupActionWrapper(raw_env, warmup_steps=5)
        env = IsaacLabWrapper(env)
        env = SKRLFlattenWrapper(env, training=False, augment=False)
        base_env = _unwrap_base_env(env)

        state_space = getattr(env, "state_space", env.observation_space)
        models = {
            "policy": ARCProActor(env.observation_space, env.action_space, "cuda:0"),
            "value": ARCProCritic(state_space, env.action_space, "cuda:0"),
        }
        agent_cfg = PPO_DEFAULT_CONFIG.copy()
        agent_cfg["experiment"]["write_interval"] = 0
        agent_cfg["experiment"]["checkpoint_interval"] = 0
        agent = PPO(
            models=models,
            memory=None,
            cfg=agent_cfg,
            observation_space=env.observation_space,
            action_space=env.action_space,
            device="cuda:0",
        )
        _load_policy_weights(agent, args_cli.checkpoint)

        passes: Dict[str, Any] = {}
        modes = (
            [True, False]
            if args_cli.shield_mode == "both"
            else [args_cli.shield_mode == "on"]
        )
        for shield_on in modes:
            label = "shield_on" if shield_on else "shield_off"
            res = _run_compliance_pass(
                env,
                base_env,
                agent,
                args_cli.steps,
                dwell_steps,
                conflict_steps,
                shield_on,
            )
            passes[label] = res
            print(
                f"[Phase03Auditor] {label}: {res['passed_routes']}/{res['total_routes']} "
                f"({res['pass_rate'] * 100:.1f}%)"
            )

        env.close()
        overall_ok = all(
            p["pass_rate"] >= args_cli.min_route_pass_rate for p in passes.values()
        )
        report = {
            "timestamp": datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "checkpoint": os.path.abspath(args_cli.checkpoint),
            "dwell_sec": args_cli.dwell_sec,
            "conflict_hold_sec": args_cli.conflict_hold_sec,
            "overall_passed": overall_ok,
            "passes": passes,
        }
        os.makedirs(os.path.dirname(os.path.abspath(args_cli.output)), exist_ok=True)
        with open(args_cli.output, "w", encoding="utf-8") as fp:
            json.dump(report, fp, indent=2)
        su.log_to_cta_db(
            "AUDIT",
            f"Phase 03 24-Route Compliance Gate: {'PASSED' if overall_ok else 'FAILED'}",
            "SUCCESS" if overall_ok else "FAILURE",
            args_cli.checkpoint,
            json.dumps({k: v["pass_rate"] for k, v in passes.items()}),
        )
        return 0 if overall_ok else 1
    finally:
        simulation_app.close()


if __name__ == "__main__":
    sys.exit(main())
