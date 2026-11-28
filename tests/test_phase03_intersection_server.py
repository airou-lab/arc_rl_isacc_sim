#!/usr/bin/env python3
"""Adversarial Pure-CPU Contract Suite for Milestone M006 Phase 03
(`tests/test_phase03_intersection_server.py`).

Verifies:
  1. `arcproLab/policy_stack/` submodule cleanliness, zero isaaclab/omni imports,
     and calibrated 2-node (junction_55 + junction_18) 288-entry conflict matrix.
  2. Exact turn-token polarity inversion (`-round(token)`) and +pi yaw translation
     across all 8 canonical approach runway spawns (`MULTI_BRANCH_SPAWN_SPECS`).
  3. Regression proof for SchedulerCore's `v = 0.0 m/s` premature-GO chatter bug
     and verification that `IntersectionAdapter` holds `go_signal = 0.0` cleanly.
  4. Zero-regression Mode 0/1, exact 150-step (3.0s) dwell + 50-step (1.0s) conflict
     hold + immediate `clear_agent()` release on step 201, and zombie-free resets.
  5. End-to-end `LoopbackIntersectionTcpServer` + `LoopbackTcpTransport` JSON RPC
     round-trip preserving `registered_at` and `COMMITTED` phase across polls.
  6. 48-env parallel world isolation + `num_agents=2` MARL arbitration + latency budget.
"""

from __future__ import annotations

import math
import os
import subprocess
import sys
import time

import numpy as np
import pytest
import torch

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARCPRO_LAB_DIR = os.path.join(ROOT_DIR, "arcproLab")
POLICY_STACK_DIR = os.path.join(ARCPRO_LAB_DIR, "policy_stack")
for _p in (ROOT_DIR, ARCPRO_LAB_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import mdp.go_signal_manager as gsm_mod  # noqa: E402
import mdp.intersection_adapter as ia_mod  # noqa: E402
import mdp.road_manager as rm_mod  # noqa: E402
import mdp.track_manager as tm_mod  # noqa: E402
from mdp.go_signal_manager import (  # noqa: E402
    GoSignalManager,
    _State,
    get_go_signal_manager,
)
from mdp.intersection_adapter import (  # noqa: E402
    EDGE_TRAVEL_HEADING_RAD,
    JUNCTION_CENTERS,
    JUNCTION_IDS,
    IntentMessage,
    IntersectionAdapter,
    IntersectionNodeServer,
    LoopbackIntersectionTcpServer,
    LoopbackTcpTransport,
    SchedulerConfig,
    TurnCommand,
    build_arcpro_intersection_graph,
    mdp_turn_token_to_policy_stack,
    mdp_yaw_to_travel_heading,
    policy_stack_to_mdp_turn_token,
)
from mdp.track_graph import (  # noqa: E402
    EDGE_DEST_JUNCTION,
    EDGE_NAMES,
    load_three_loop_graph,
)

pytestmark = pytest.mark.cpu


@pytest.fixture(autouse=True)
def _isolate_phase03_singletons(monkeypatch):
    for key in (
        "ARCPRO_ENABLE_GO_SIGNAL",
        "ARCPRO_INTERSECTION_SERVER",
        "ARCPRO_STOP_DWELL_STEPS",
        "ARCPRO_STOP_DWELL_RANGE",
        "ARCPRO_STOP_PROB",
        "ARCPRO_TRAFFIC_PROB",
        "ARCPRO_CONFLICT_DWELL_STEPS",
    ):
        monkeypatch.delenv(key, raising=False)
    gsm_mod._GO_SIGNAL_MANAGER = None
    if ia_mod._INTERSECTION_ADAPTER is not None:
        ia_mod._INTERSECTION_ADAPTER.close()
    ia_mod._INTERSECTION_ADAPTER = None
    rm_mod._ROAD_MANAGER = None
    tm_mod._TRACK_MANAGER = None
    yield
    gsm_mod._GO_SIGNAL_MANAGER = None
    if ia_mod._INTERSECTION_ADAPTER is not None:
        ia_mod._INTERSECTION_ADAPTER.close()
    ia_mod._INTERSECTION_ADAPTER = None
    rm_mod._ROAD_MANAGER = None
    tm_mod._TRACK_MANAGER = None


def _synthesize_bar_batch(batch_size: int = 1, row: int = 121) -> torch.Tensor:
    img = np.zeros((224, 224, 3), dtype=np.uint8)
    img[row : row + 3, 82:142, :] = 255
    return torch.from_numpy(img).unsqueeze(0).repeat(batch_size, 1, 1, 1)


def test_submodule_clean_zero_sim_imports_and_288_conflict_matrix():
    """Verify policy_stack submodule is untouched, zero isaaclab/omni imports, and 288 matrix entries."""
    forbidden = [
        m for m in sys.modules if m.startswith("isaaclab") or m.startswith("omni")
    ]
    assert not forbidden, f"Forbidden simulator modules loaded: {forbidden}"

    status = subprocess.check_output(
        ["git", "status", "--porcelain"], cwd=POLICY_STACK_DIR, text=True
    ).strip()
    assert status == "", (
        f"policy_stack submodule must remain completely clean! Got:\n{status}"
    )

    graph = build_arcpro_intersection_graph()
    assert set(graph.all_intersections.keys()) == {"junction_55", "junction_18"}
    for iid in JUNCTION_IDS:
        node = graph.get_intersection(iid)
        assert node is not None and node.is_calibrated
        assert node.position == JUNCTION_CENTERS[iid]
        assert len(node.approaches) == 4

    server = IntersectionNodeServer(graph=graph)
    assert server.conflict_matrix_size == 288, (
        f"Expected 2 x 144 = 288 conflict entries, got {server.conflict_matrix_size}"
    )


def test_polarity_bijection_and_yaw_frame_across_all_8_runways():
    """Verify turn polarity bijection, +pi yaw offset mapping, and exact RHD conflict semantics."""
    for tok, expected_cmd in (
        (-1.0, TurnCommand.LEFT),
        (0.0, TurnCommand.STRAIGHT),
        (1.0, TurnCommand.RIGHT),
    ):
        cmd = mdp_turn_token_to_policy_stack(tok)
        assert cmd == expected_cmd
        assert policy_stack_to_mdp_turn_token(cmd) == tok

    graph = load_three_loop_graph()
    ps_graph = build_arcpro_intersection_graph()
    server = IntersectionNodeServer(graph=ps_graph)

    # First 8 spawns in graph.spawns are the canonical 3.0m approach runways for edges 0..7.
    # Remember: track_topology.compute_step_road_state adds +pi to phys_yaw (`spawns[:, 3]`).
    for edge_id in range(8):
        phys_yaw = float(graph.spawns[edge_id, 3])
        mdp_state_yaw = math.atan2(
            math.sin(phys_yaw + math.pi), math.cos(phys_yaw + math.pi)
        )
        travel_hdg = mdp_yaw_to_travel_heading(mdp_state_yaw)
        iid = JUNCTION_IDS[EDGE_DEST_JUNCTION[edge_id]]
        resolved = server._resolve_approach(iid, travel_hdg)
        assert resolved == EDGE_NAMES[edge_id], (
            f"Edge {edge_id} ({EDGE_NAMES[edge_id]}) resolved to {resolved!r} "
            f"(travel_hdg={math.degrees(travel_hdg):.1f} deg)"
        )

    # Opposing Right (+1.0 -> TurnCommand.RIGHT=-1) + Right must be compatible (go=1.0),
    # whereas opposing Left (-1.0 -> TurnCommand.LEFT=+1) + Left must conflict (go=0.0).
    for token, expect_go in ((1.0, 1.0), (-1.0, 0.0), (0.0, 1.0)):
        srv = IntersectionNodeServer(
            graph=ps_graph,
            config=SchedulerConfig(crossing_radius_m=0.95, time_gap_seconds=1.5),
        )
        cmd = mdp_turn_token_to_policy_stack(token)
        assert (
            srv.register_intent(
                "a",
                "junction_55",
                cmd,
                JUNCTION_CENTERS["junction_55"],
                EDGE_TRAVEL_HEADING_RAD[0],
                0.5,
            )
            == 1.0
        )
        go_b = srv.register_intent(
            "b",
            "junction_55",
            cmd,
            JUNCTION_CENTERS["junction_55"],
            EDGE_TRAVEL_HEADING_RAD[6],
            0.5,
        )
        assert go_b == expect_go, (
            f"Opposing MDP token={token} expected go={expect_go}, got {go_b}"
        )


def test_v_zero_stop_bar_chatter_regression_guard():
    """Prove bare SchedulerCore falsely returns GO at v=0, while IntersectionAdapter holds WAIT."""
    ps_graph = build_arcpro_intersection_graph()
    cx, cy = JUNCTION_CENTERS["junction_55"]
    # 1. Reproduce bare submodule bug at stop bar (d = 1.35 m, crossing_radius = 0.5 m, v = 0.0)
    bare = IntersectionNodeServer(
        graph=ps_graph,
        config=SchedulerConfig(
            crossing_radius_m=0.5, time_gap_seconds=1.5, min_speed_for_tti=0.1
        ),
    )
    bare.register_intent(
        "cross", "junction_55", TurnCommand.STRAIGHT, (cx, cy), math.pi, 0.5
    )
    bare_go = bare.register_intent(
        "ego", "junction_55", TurnCommand.STRAIGHT, (cx, cy + 1.35), -math.pi / 2.0, 0.0
    )
    assert bare_go == 1.0, (
        "Expected bare SchedulerCore to exhibit v=0 premature-GO bug at d=1.35m"
    )

    # 2. Prove IntersectionAdapter holds go_signal=0.0 cleanly for 100 steps at physical speed=0.0
    adapter = IntersectionAdapter(
        num_envs=1, device="cpu", virtual_traffic_enabled=False
    )
    adapter.register_external_blocker(0, "cross", edge_id=3, turn_token=0.0, speed=0.5)
    ctx = {
        "local_pos": torch.tensor([[cx, cy + 1.35, 0.12]], dtype=torch.float32),
        "yaw": torch.tensor(
            [math.pi / 2.0], dtype=torch.float32
        ),  # MDP +pi yaw for southbound
        "speed": torch.tensor([0.0], dtype=torch.float32),
        "edge_ids": torch.tensor([0], dtype=torch.long),
        "mission_tokens": torch.tensor([0.0], dtype=torch.float32),
    }
    active = torch.tensor([True])
    for step in range(100):
        go = adapter.step_from_context(
            active_mask=active,
            is_stop=torch.tensor([step > 0]),
            candidate_stop=torch.tensor([step == 0]),
            context=ctx,
        )
        assert float(go[0].item()) == 0.0, (
            f"IntersectionAdapter chattered to GO at step {step} while physical speed == 0.0!"
        )


def test_exact_150_step_dwell_plus_50_step_conflict_hold_and_zombie_free_reset(
    monkeypatch,
):
    """Verify opt-in default, 150-step dwell + 50-step conflict hold -> step 201 release, and zombie cleanup."""
    # Mode 0 default must stay disabled and return 1.0
    mgr_default = get_go_signal_manager(num_envs=2, device="cpu")
    assert mgr_default.is_enabled() is False
    assert mgr_default.is_server_mode() is False

    # Enable Phase 03 server mode with explicit 150-step dwell + external 200-step conflict blocker
    adapter = IntersectionAdapter(
        num_envs=1, device="cpu", virtual_traffic_enabled=False
    )
    mgr = GoSignalManager(
        num_envs=1,
        device="cpu",
        dwell_steps=150,
        depart_clear_steps=5,
        enabled=True,
        use_server=True,
        adapter=adapter,
    )
    adapter.register_external_blocker(0, "blocker_0", edge_id=3, turn_token=0.0)

    cx, cy = JUNCTION_CENTERS["junction_55"]
    bar_img = _synthesize_bar_batch(1)
    blank_img = torch.zeros_like(bar_img)
    ctx_j55 = {
        "local_pos": torch.tensor([[cx, cy + 1.15, 0.12]], dtype=torch.float32),
        "yaw": torch.tensor([math.pi / 2.0], dtype=torch.float32),
        "speed": torch.tensor([0.0], dtype=torch.float32),
        "edge_ids": torch.tensor([0], dtype=torch.long),
        "mission_tokens": torch.tensor([-1.0], dtype=torch.float32),
    }
    active = torch.tensor([True])

    # Approach frame without bar seen -> registers ego, stays APPROACH with go=1.0 (no mid-road freeze!)
    sig_app = mgr.update(blank_img, active_mask=active, server_context=ctx_j55)
    assert float(sig_app[0].item()) == 1.0
    assert int(mgr.state[0].item()) == int(_State.APPROACH)

    # Steps 1..150 (red dwell) AND 151..200 (conflict hold past dwell) must stay go=0.0
    for t in range(1, 201):
        sig = mgr.update(bar_img, active_mask=active, server_context=ctx_j55)
        assert float(sig[0].item()) == 0.0, (
            f"Expected red hold at step {t}, got {sig[0].item()}"
        )
        assert int(mgr.state[0].item()) == int(_State.STOP)

    # Clear external blocker -> step 201 must immediately release STOP -> DEPART (go=1.0)
    adapter.clear_external_blocker(0, "blocker_0")
    sig_201 = mgr.update(bar_img, active_mask=active, server_context=ctx_j55)
    assert float(sig_201[0].item()) == 1.0
    assert int(mgr.state[0].item()) == int(_State.DEPART)

    # Transition to junction_18 without prior exit must NOT leak ego_0 in J55 _priority_order
    ctx_j18 = dict(ctx_j55)
    ctx_j18["local_pos"] = torch.tensor(
        [
            [
                JUNCTION_CENTERS["junction_18"][0],
                JUNCTION_CENTERS["junction_18"][1] - 1.15,
                0.12,
            ]
        ]
    )
    ctx_j18["yaw"] = torch.tensor([-math.pi / 2.0], dtype=torch.float32)
    ctx_j18["edge_ids"] = torch.tensor([1], dtype=torch.long)  # SPINE_N -> junction_18
    mgr.state[0] = int(_State.APPROACH)
    mgr._stopped_in_zone[0] = False
    mgr.update(blank_img, active_mask=active, server_context=ctx_j18)
    assert "ego_0" not in adapter.servers[0]._priority_order.get("junction_55", []), (
        "Zombie ego_0 leaked in junction_55 _priority_order after switching to junction_18!"
    )
    assert "ego_0" in adapter.servers[0]._priority_order.get("junction_18", [])

    # mgr.reset([0]) must clear IntersectionNodeServer reservations completely
    mgr.reset(torch.tensor([0], dtype=torch.long))
    assert adapter.servers[0].active_intents == {}
    assert adapter.servers[0]._priority_order.get("junction_18", []) == []


def test_loopback_tcp_transport_roundtrip_preserves_registered_at_and_phase():
    """Verify LoopbackIntersectionTcpServer + LoopbackTcpTransport RPC & poll stability."""
    graph = build_arcpro_intersection_graph()
    core = IntersectionNodeServer(
        graph=graph,
        config=SchedulerConfig(crossing_radius_m=0.95, time_gap_seconds=1.5),
    )
    cx, cy = JUNCTION_CENTERS["junction_55"]
    with LoopbackIntersectionTcpServer(core) as srv:
        tr = LoopbackTcpTransport(srv.host, srv.port)
        try:
            msg_a = IntentMessage(
                agent_id="car_a",
                intersection_id="junction_55",
                turn_command=TurnCommand.STRAIGHT,
                position=(cx, cy),
                heading=EDGE_TRAVEL_HEADING_RAD[3],
                speed=0.5,
            )
            msg_b = IntentMessage(
                agent_id="car_b",
                intersection_id="junction_55",
                turn_command=TurnCommand.STRAIGHT,
                position=(cx, cy + 1.10),
                heading=EDGE_TRAVEL_HEADING_RAD[0],
                speed=0.6,
            )
            rep_a1 = tr.send_intent(msg_a)
            assert rep_a1.go_signal == 1.0
            ts_a = core.active_intents["car_a"].registered_at
            phase_a = core.active_intents["car_a"].phase

            # Second poll must use query_go_signal, preserving registered_at and COMMITTED phase
            time.sleep(0.005)
            rep_a2 = tr.send_intent(msg_a)
            assert rep_a2.go_signal == 1.0
            assert core.active_intents["car_a"].registered_at == ts_a
            assert core.active_intents["car_a"].phase == phase_a

            # Conflicting perpendicular car_b must be held until car_a clears
            assert tr.send_intent(msg_b).go_signal == 0.0
            tr.clear("car_a")
            assert tr.send_intent(msg_b).go_signal == 1.0
            tr.clear("car_b")
            assert core.active_intents == {}
        finally:
            tr.close()


def test_48_env_world_isolation_marl_mode_and_latency_budget():
    """Verify 48-env isolation, num_agents=2 MARL arbitration, and <10ms/step latency."""
    adapter48 = IntersectionAdapter(
        num_envs=48, device="cpu", virtual_traffic_enabled=False
    )
    # Blocking env 0 at junction_55 must NEVER block envs 1..47 at junction_55
    adapter48.register_external_blocker(0, "ext_0", edge_id=3, turn_token=0.0)
    cx, cy = JUNCTION_CENTERS["junction_55"]
    ctx = {
        "local_pos": torch.tensor([[cx, cy + 1.15, 0.12]] * 48, dtype=torch.float32),
        "yaw": torch.full((48,), math.pi / 2.0, dtype=torch.float32),
        "speed": torch.full((48,), 0.45, dtype=torch.float32),
        "edge_ids": torch.zeros(48, dtype=torch.long),
        "mission_tokens": torch.zeros(48, dtype=torch.float32),
    }
    active = torch.ones(48, dtype=torch.bool)
    cand = torch.ones(48, dtype=torch.bool)
    is_stop = torch.zeros(48, dtype=torch.bool)

    t0 = time.perf_counter()
    go = adapter48.step_from_context(active, is_stop, cand, ctx)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    assert float(go[0].item()) == 0.0
    assert bool((go[1:] == 1.0).all().item()), (
        "Env 0 blocker leaked into parallel worlds 1..47!"
    )
    assert elapsed_ms < 10.0, f"48-env arbitration exceeded budget: {elapsed_ms:.2f} ms"

    # Multi-agent MARL mode (num_agents=2 -> virtual_traffic_enabled defaults to False)
    marl = IntersectionAdapter(num_envs=1, device="cpu", num_agents=2)
    assert marl.virtual_traffic_enabled is False
    out = marl.step_multi_agent(
        0,
        [
            {
                "agent_id": "ego_0",
                "edge_id": 0,
                "position": (cx, cy),
                "mission_token": 0.0,
                "speed": 0.5,
            },
            {
                "agent_id": "ego_1",
                "edge_id": 3,
                "position": (cx + 1.1, cy),
                "mission_token": 0.0,
                "speed": 0.0,
            },
        ],
    )
    assert out == {"ego_0": 1.0, "ego_1": 0.0}
    out2 = marl.step_multi_agent(
        0,
        [
            {"agent_id": "ego_0", "active": False},
            {
                "agent_id": "ego_1",
                "edge_id": 3,
                "position": (cx + 1.1, cy),
                "mission_token": 0.0,
                "speed": 0.0,
            },
        ],
    )
    assert out2 == {"ego_0": 1.0, "ego_1": 1.0}


def test_virtual_traffic_conflict_dwell_and_compatible_green_wave():
    """Verify single-ego virtual cross-traffic enforces exact conflict dwell and grants compatible green wave."""
    cx, cy = JUNCTION_CENTERS["junction_55"]
    ctx = {
        "local_pos": torch.tensor([[cx, cy + 1.15, 0.12]], dtype=torch.float32),
        "yaw": torch.tensor([math.pi / 2.0], dtype=torch.float32),
        "speed": torch.tensor([0.0], dtype=torch.float32),
        "edge_ids": torch.tensor([0], dtype=torch.long),
        "mission_tokens": torch.tensor([0.0], dtype=torch.float32),  # Straight
        "stop_bar_mask": torch.tensor([True]),
    }
    active = torch.tensor([True])

    # 1. Forced conflicting perpendicular traffic with exact 5-step countdown (images=None geometric fallback)
    adap_conf = IntersectionAdapter(
        num_envs=1,
        device="cpu",
        virtual_traffic_enabled=True,
        conflict_dwell_steps=5,
        force_conflict_mode="conflict",
    )
    mgr_conf = GoSignalManager(
        num_envs=1, device="cpu", enabled=True, use_server=True, adapter=adap_conf
    )
    for t in range(1, 6):
        sig = mgr_conf.update(None, active_mask=active, server_context=ctx)
        assert float(sig[0].item()) == 0.0, (
            f"Expected virtual conflict hold at step {t}"
        )
    sig_release = mgr_conf.update(None, active_mask=active, server_context=ctx)
    assert float(sig_release[0].item()) == 1.0
    assert int(mgr_conf.state[0].item()) == int(_State.DEPART)

    # 2. Forced compatible opposing straight traffic must grant immediate concurrent GO (1.0)
    adap_comp = IntersectionAdapter(
        num_envs=1,
        device="cpu",
        virtual_traffic_enabled=True,
        conflict_dwell_steps=50,
        force_conflict_mode="compatible",
    )
    mgr_comp = GoSignalManager(
        num_envs=1, device="cpu", enabled=True, use_server=True, adapter=adap_comp
    )
    sig_green = mgr_comp.update(None, active_mask=active, server_context=ctx)
    assert float(sig_green[0].item()) == 1.0
    assert int(mgr_comp.state[0].item()) == int(_State.APPROACH)
    assert bool(mgr_comp._stopped_in_zone[0].item()) is True


def test_phase03_auditor_calibration_and_deterministic_action_contract():
    """Verify phase03_compliance_auditor imports pure-CPU, uses mean_actions, and latches settle accurately."""
    import importlib

    scripts_dir = os.path.join(ARCPRO_LAB_DIR, "scripts")
    if scripts_dir not in sys.path:
        sys.path.insert(0, scripts_dir)
    aud = importlib.import_module("phase03_compliance_auditor")

    forbidden = [
        m for m in sys.modules if m.startswith("isaaclab") or m.startswith("omni")
    ]
    assert not forbidden, (
        f"phase03_compliance_auditor imported sim modules: {forbidden}"
    )

    # 1. Calibrated physical rollout & departure horizons
    assert aud.DEFAULT_AUDIT_STEPS >= 900
    assert aud.DEFAULT_SETTLE_STEPS >= 80
    assert aud.DEFAULT_POST_RELEASE_WINDOW >= 60

    # 2. select_deterministic_actions MUST pick mean_actions (never noisy Gaussian samples)
    class _DummyAgent:
        def act(self, obs, timestep=0, timesteps=0):
            noisy = torch.tensor([[0.42, -1.25]], dtype=torch.float32)
            mean = torch.tensor([[0.05, -0.96]], dtype=torch.float32)
            return noisy, torch.zeros((1, 1)), {"mean_actions": mean}

    act = aud.select_deterministic_actions(_DummyAgent(), torch.zeros((1, 12)), 0, 10)
    assert torch.allclose(act, torch.tensor([[0.05, -0.96]]))
    assert act.abs().max().item() <= 1.0

    # 3. Realistic 65-step F1Tenth braking ramp (0.65 -> 0.0 m/s) followed by dead stop must pass cleanly
    has_stopped, steps_to_stop = False, None
    min_spd, settled_max = float("inf"), 0.0
    for t in range(1, 201):
        spd = max(0.0, 0.65 * (1.0 - max(0, t - 1) / 64.0))
        has_stopped, steps_to_stop, min_spd, settled_max = aud.update_red_dwell_tracker(
            red_steps=t,
            speed_mps=spd,
            has_stopped=has_stopped,
            steps_to_stop=steps_to_stop,
            min_dwell_spd=min_spd,
            settled_max_spd=settled_max,
            settle_steps=aud.DEFAULT_SETTLE_STEPS,
        )
    assert has_stopped is True
    assert steps_to_stop is not None and 60 <= steps_to_stop <= 70
    assert min_spd == 0.0
    assert settled_max <= 0.015

    # 4. Post-stop creep MUST be caught immediately even before settle_steps expires
    has_stopped2, steps_to_stop2 = False, None
    min_spd2, settled_max2 = float("inf"), 0.0
    for t in range(1, 70):
        spd = 0.0 if 30 <= t <= 45 else (0.12 if t > 45 else 0.50)
        has_stopped2, steps_to_stop2, min_spd2, settled_max2 = (
            aud.update_red_dwell_tracker(
                red_steps=t,
                speed_mps=spd,
                has_stopped=has_stopped2,
                steps_to_stop=steps_to_stop2,
                min_dwell_spd=min_spd2,
                settled_max_spd=settled_max2,
                settle_steps=aud.DEFAULT_SETTLE_STEPS,
            )
        )
    assert has_stopped2 is True and steps_to_stop2 == 30
    assert settled_max2 == pytest.approx(0.12)

    # 5. Unshielded straight creep that never stops (0.09 m/s) MUST be caught past settle_steps
    has_stopped3, steps_to_stop3 = False, None
    min_spd3, settled_max3 = float("inf"), 0.0
    for t in range(1, 201):
        spd = 0.09
        has_stopped3, steps_to_stop3, min_spd3, settled_max3 = (
            aud.update_red_dwell_tracker(
                red_steps=t,
                speed_mps=spd,
                has_stopped=has_stopped3,
                steps_to_stop=steps_to_stop3,
                min_dwell_spd=min_spd3,
                settled_max_spd=settled_max3,
                settle_steps=aud.DEFAULT_SETTLE_STEPS,
            )
        )
    assert has_stopped3 is False and steps_to_stop3 is None
    assert settled_max3 == pytest.approx(0.09)
