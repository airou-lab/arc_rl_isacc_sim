#!/usr/bin/env python3
"""Pure-CPU Contract Suite for Milestone M008 Phase 01:
GoSignalManager(E, N), Unarbitrated Mode, Conflict-Free Multi-Ego Spawner,
All-Pairs OBB/Frenet/24D Critic Core & Kinematic Fault Credit Assignment.
"""

from __future__ import annotations

import ast
import math
import os
import sys

import numpy as np
import pytest
import torch

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARCPRO_LAB_DIR = os.path.join(ROOT_DIR, "arcproLab")
for _p in (ROOT_DIR, ARCPRO_LAB_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import mdp.go_signal_manager as gsm_mod  # noqa: E402
import mdp.intersection_adapter as ia_mod  # noqa: E402
from arcproLab.mdp.go_signal_manager import (  # noqa: E402
    GoSignalManager,
    _State,
    get_go_signal_manager,
)
from arcproLab.mdp.intersection_adapter import (  # noqa: E402
    JUNCTION_CENTERS,
    IntersectionAdapter,
)
from arcproLab.mdp.marl_fleet_core import (  # noqa: E402
    MARL_CRITIC_DIM,
    MARL_CRITIC_EXTRA_DIM,
    MARL_CRITIC_EXTRA_MIRROR_SIGNS,
    MARL_CRITIC_EXTRA_NAMES,
    attribute_collision_fault,
    build_marl_critic_state,
    compute_marl_fleet_metrics,
    sample_conflict_free_marl_spawns,
)
from arcproLab.mdp.track_graph import (  # noqa: E402
    EDGE_OPPOSITE_PAIR,
    ThreeLoopGraph,
    load_three_loop_graph,
    sample_route_pose_3d,
)
from arcproLab.mdp.track_topology import (  # noqa: E402
    CRITIC_TRAFFIC_MIRROR_SIGNS,
    in_four_way_junction,
)

pytestmark = pytest.mark.cpu


@pytest.fixture(autouse=True)
def _isolate_m008_singletons(monkeypatch):
    for key in (
        "ARCPRO_ENABLE_GO_SIGNAL",
        "ARCPRO_INTERSECTION_SERVER",
        "ARCPRO_STOP_DWELL_STEPS",
        "ARCPRO_STOP_DWELL_RANGE",
        "ARCPRO_STOP_PROB",
        "ARCPRO_UNARBITRATED_PROB",
    ):
        monkeypatch.delenv(key, raising=False)
    gsm_mod._GO_SIGNAL_MANAGER = None
    if ia_mod._INTERSECTION_ADAPTER is not None:
        ia_mod._INTERSECTION_ADAPTER.close()
    ia_mod._INTERSECTION_ADAPTER = None
    yield
    gsm_mod._GO_SIGNAL_MANAGER = None
    if ia_mod._INTERSECTION_ADAPTER is not None:
        ia_mod._INTERSECTION_ADAPTER.close()
    ia_mod._INTERSECTION_ADAPTER = None


def _bar_frame(row: int = 121) -> torch.Tensor:
    img = np.zeros((224, 224, 3), dtype=np.uint8)
    img[row : row + 3, 82:142, :] = 255
    return torch.from_numpy(img)


def test_m008_phase01_pure_cpu_and_loc_budget():
    """Verify go_signal_manager.py and marl_fleet_core.py have zero sim imports and <450 LOC."""
    for fname in ("go_signal_manager.py", "marl_fleet_core.py"):
        fpath = os.path.join(ARCPRO_LAB_DIR, "mdp", fname)
        with open(fpath, "r") as f:
            src = f.read()
        tree = ast.parse(src, filename=fpath)
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    assert not alias.name.startswith(("isaaclab", "omni", "pxr"))
            elif isinstance(node, ast.ImportFrom) and node.module:
                assert not node.module.startswith(("isaaclab", "omni", "pxr"))
        if fname == "marl_fleet_core.py":
            n_lines = len(src.splitlines())
            assert n_lines < 450, f"marl_fleet_core.py exceeded 450 LOC budget: {n_lines}"


def test_go_signal_manager_n1_parity_and_n3_arbitration(monkeypatch):
    """Verify GoSignalManager(E, 1) 1D parity, GoSignalManager(E, 3) masked vision & live J55/J18 V2I + unarbitrated."""
    # 1. N=1 bit-exact parity & 1D tensor shapes
    mgr1_a = GoSignalManager(num_envs=4, device="cpu", enabled=True, stop_prob=0.75, dwell_range=(10, 30))
    mgr1_b = GoSignalManager(num_envs=4, device="cpu", enabled=True, stop_prob=0.75, dwell_range=(10, 30), num_agents=1)
    assert mgr1_a.state.shape == (4,)
    assert mgr1_b.state.shape == (4,)
    assert mgr1_b.go_signal.shape == (4,)

    imgs_1 = _bar_frame().unsqueeze(0).repeat(4, 1, 1, 1)
    clear_1 = torch.zeros_like(imgs_1)
    torch.manual_seed(123)
    out_a = [mgr1_a.update(imgs_1 if t < 3 else clear_1, active_mask=torch.ones(4, dtype=torch.bool)).clone() for t in range(6)]
    torch.manual_seed(123)
    out_b = [mgr1_b.update(imgs_1 if t < 3 else clear_1, active_mask=torch.ones(4, dtype=torch.bool)).clone() for t in range(6)]
    for ta, tb in zip(out_a, out_b):
        assert torch.equal(ta, tb)

    # 2. Singleton recreation on num_agents change
    monkeypatch.setenv("ARCPRO_ENABLE_GO_SIGNAL", "1")
    monkeypatch.setenv("ARCPRO_INTERSECTION_SERVER", "1")
    s1 = get_go_signal_manager(num_envs=2, device="cpu", num_agents=1)
    assert s1.state.shape == (2,)
    s3 = get_go_signal_manager(num_envs=2, device="cpu", num_agents=3)
    assert s3.state.shape == (2, 3)
    assert s3.go_signal.shape == (2, 3)

    # 3. N=3 masked vision detection (accepts (E, N, H, W, 3) and (E*N, H, W, 3))
    mgr_vis = GoSignalManager(num_envs=2, num_agents=3, device="cpu", dwell_steps=4, depart_clear_steps=2, enabled=True, stop_prob=1.0)
    detect_calls = []
    orig_detect = mgr_vis.detector.detect

    def _spy_detect(ctx):
        detect_calls.append(1)
        return orig_detect(ctx)

    mgr_vis.detector.detect = _spy_detect
    bar_en = _bar_frame().view(1, 1, 224, 224, 3).repeat(2, 3, 1, 1, 1)
    mask_selective = torch.tensor([[True, False, True], [False, True, False]], dtype=torch.bool)
    sig_5d = mgr_vis.update(bar_en, active_mask=mask_selective)
    assert len(detect_calls) == 3  # strictly 3 True slots in needs_vision!
    assert sig_5d.shape == (2, 3)
    assert torch.equal(sig_5d < 0.5, mask_selective)

    # Next step: STOP slots must NOT invoke detector; passing (E*N, H, W, 3) works cleanly
    detect_calls.clear()
    sig_4d = mgr_vis.update(bar_en.view(6, 224, 224, 3), active_mask=mask_selective)
    assert len(detect_calls) == 0
    assert torch.equal(sig_4d < 0.5, mask_selective)

    # 4. N=3 live IntersectionAdapter arbitration + unarbitrated_mask + reset cleanup
    cx55, cy55 = JUNCTION_CENTERS["junction_55"]
    mgr_srv = GoSignalManager(
        num_envs=2,
        num_agents=3,
        device="cpu",
        dwell_steps=1,
        depart_clear_steps=2,
        enabled=True,
        use_server=True,
        unarbitrated_prob=0.0,
    )
    mgr_srv.set_unarbitrated_mask(torch.tensor([False, True]))
    # Env 0: ego_0 (SPINE_S->J55), ego_1 (EAST_CW->J55, perp), ego_2 (WEST_CCW->J55, perp)
    # Env 1: unarbitrated (Pure-Camera mode -> holds go_signal[1, :] = 1.0 even with identical conflicts)
    ctx_srv = {
        "local_pos": torch.tensor(
            [
                [[cx55, cy55 + 1.15, 0.08], [cx55 + 1.15, cy55, 0.08], [cx55 - 1.15, cy55, 0.08]],
                [[cx55, cy55 + 1.15, 0.08], [cx55 + 1.15, cy55, 0.08], [cx55 - 1.15, cy55, 0.08]],
            ],
            dtype=torch.float32,
        ),
        "edge_ids": torch.tensor([[0, 3, 5], [0, 3, 5]], dtype=torch.long),
        "mission_tokens": torch.zeros((2, 3), dtype=torch.float32),
        "speed": torch.full((2, 3), 0.45, dtype=torch.float32),
        "stop_bar_mask": torch.ones((2, 3), dtype=torch.bool),
    }
    active_all = torch.ones((2, 3), dtype=torch.bool)
    go0 = mgr_srv.update_multi_agent(None, active_mask=active_all, server_context=ctx_srv)
    assert mgr_srv.adapter.virtual_traffic_enabled is False
    # Env 0: ego_0 gets GO (1.0), perpendicular ego_1 & ego_2 get RED (0.0)
    assert go0[0].tolist() == [1.0, 0.0, 0.0]
    # Env 1 (unarbitrated): ALL 3 agents hold go_signal == 1.0 continuously!
    assert go0[1].tolist() == [1.0, 1.0, 1.0]
    assert mgr_srv.adapter.servers[1].active_intents == {}

    # Ego_0 exits junction -> ego_1 becomes head and releases (ego_2 still conflicts with ego_1 or compatible? 3 & 5 are opposing straight -> BOTH compatible!)
    ctx_exit = dict(ctx_srv)
    ctx_exit["just_exited"] = torch.tensor([[True, False, False], [False, False, False]], dtype=torch.bool)
    go1 = mgr_srv.update_multi_agent(None, active_mask=active_all, server_context=ctx_exit)
    assert go1[0, 1].item() == 1.0
    assert int(mgr_srv.state[0, 1].item()) == int(_State.DEPART)
    assert go1[1].tolist() == [1.0, 1.0, 1.0]

    # Reset Env 0 -> zero leaked active_intents or _priority_order entries
    mgr_srv.reset(torch.tensor([0], dtype=torch.long))
    assert mgr_srv.adapter.servers[0].active_intents == {}
    for q in mgr_srv.adapter.servers[0]._priority_order.values():
        assert q == []

    # ARCPRO_UNARBITRATED_PROB=1.0 on reset samples all True
    monkeypatch.setenv("ARCPRO_UNARBITRATED_PROB", "1.0")
    mgr_srv.set_unarbitrated_prob(None)
    mgr_srv.reset(torch.tensor([0, 1], dtype=torch.long))
    assert bool(mgr_srv.unarbitrated_mask.all().item()) is True


def test_sample_conflict_free_marl_spawns_stages_1_to_3():
    """Verify E=64 N=2 & N=3 spawns across Stages 1..3 satisfy separation, junction exclusion, 3D hills & stalled mix."""
    graph = load_three_loop_graph(device="cpu")
    for stage in (1, 2, 3):
        for n_agents in (2, 3):
            gen = torch.Generator(device="cpu").manual_seed(100 + stage * 10 + n_agents)
            spawns = sample_conflict_free_marl_spawns(
                graph=graph, num_envs=64, num_agents=n_agents, stage=stage, generator=gen, device="cpu"
            )
            pos = spawns["pos_local"]
            quat = spawns["quat_wxyz"]
            edges = spawns["edge_ids"]
            s_m = spawns["s_m"]
            stalled = spawns["is_stalled_lead"]

            assert pos.shape == (64, n_agents, 3)
            assert quat.shape == (64, n_agents, 4)
            assert torch.isfinite(pos).all() and torch.isfinite(quat).all()
            assert torch.allclose(torch.norm(quat, dim=-1), torch.ones((64, n_agents)), atol=1e-4)

            # Hard invariant 1: zero spawns inside 4-way junctions
            in_j = in_four_way_junction(pos[..., 0].reshape(-1), pos[..., 1].reshape(-1))
            assert not bool(in_j.any().item()), f"Stage {stage} N={n_agents} spawned inside 4-way junction!"

            # Hard invariant 2 & 3: pairwise Euclidean >= 0.85m & same-lane |Delta s| >= 1.80m
            for e in range(64):
                for i in range(n_agents):
                    for j in range(i + 1, n_agents):
                        d_eu = float(torch.norm(pos[e, i, :2] - pos[e, j, :2]).item())
                        assert d_eu >= 0.85 - 1e-5, f"Euclidean sep violation {d_eu:.3f}m"
                        if int(edges[e, i].item()) == int(edges[e, j].item()):
                            ds_ij = abs(float(s_m[e, i].item()) - float(s_m[e, j].item()))
                            assert ds_ij >= 1.80 - 1e-5, f"Same-lane ds violation {ds_ij:.3f}m"

            if stage < 3:
                assert not bool(stalled.any().item())
            else:
                assert bool(stalled.any().item()), "Expected Stage 3 stalled_lead_straight spawns"
                # Stalled leads must sit on straight segments (|kappa| < 0.15)
                rids = spawns["route_ids"][stalled]
                wps = torch.clamp((s_m[stalled] / graph.ds).long(), min=0)
                kappas = graph.route_curvatures[rids, wps].abs()
                assert bool((kappas < 0.15).all().item())

            # Verify OUTER 3D hill spawns appear and produce valid z > 0.5m
            outer_mask = (edges == 6) | (edges == 7)
            assert bool(outer_mask.any().item()), f"Expected OUTER spawns in Stage {stage} N={n_agents}"
            assert float(pos[outer_mask, 2].max().item()) > 0.50

    # Verify N=4 general support and all 4 scenario classes present in Stage 3
    gen4 = torch.Generator(device="cpu").manual_seed(999)
    sp4 = sample_conflict_free_marl_spawns(graph=graph, num_envs=80, num_agents=4, stage=3, generator=gen4)
    assert sp4["pos_local"].shape == (80, 4, 3)
    assert set(sp4["scenario_ids"].tolist()) == {0, 1, 2, 3}


def test_compute_marl_fleet_metrics_24d_critic_and_mirror_parity():
    """Verify OBB collisions, adjacent-lane rejection, 2nd peer, J55 crossing TTC, Stage 3 pass & mirror signs."""
    graph = load_three_loop_graph(device="cpu")
    assert MARL_CRITIC_EXTRA_DIM == 6
    assert MARL_CRITIC_DIM == 24
    assert len(MARL_CRITIC_EXTRA_NAMES) == 6
    assert MARL_CRITIC_EXTRA_MIRROR_SIGNS == (1.0, 1.0, -1.0, 1.0, 1.0, 1.0)

    # Clear-road default 24D Critic state
    base_12 = torch.zeros((2, 3, 12), dtype=torch.float32)
    c_clear = build_marl_critic_state(base_12, None)
    assert c_clear.shape == (2, 3, 24) and c_clear.dtype == torch.float32
    assert float(c_clear[0, 0, 13].item()) == 1.0  # d_gap_lead_norm
    assert float(c_clear[0, 0, 18].item()) == 1.0  # peer2_d_gap_norm
    assert float(c_clear[..., 12].abs().max().item()) == 0.0
    assert float(c_clear[..., 19:].abs().max().item()) == 0.0

    # Setup 2 envs x 3 agents on SPINE_S (edge 0, rid=1):
    # Env 0:
    #   Agent 0 at s=3.0m (ego)
    #   Agent 1 at s=4.1m in SAME lane (slow lead v=0.05 -> d_gap ~ 0.65m <= 1.40 -> stalled!)
    #   Agent 2 at s=4.5m in ADJACENT oncoming lane (+0.41m left, opp_edge=1) -> NOT opp_in_lane, BLOCKS Stage 3 pass (< 4.5m)!
    # Env 1:
    #   Agent 0 at s=3.0m
    #   Agent 1 at s=3.45m in SAME lane -> nose-to-tail OBB collision! (0.45m < 2*0.24=0.48m)
    #   Agent 2 at s=8.2m in ADJACENT oncoming lane (> 4.5m away) -> 2nd peer populated, oncoming clear!
    rid0 = 1
    s_pts = torch.tensor([[3.0, 4.1, 4.5], [3.0, 3.45, 8.2]], dtype=torch.float32)
    pos, _, yaw = sample_route_pose_3d(graph, torch.full((2, 3), rid0, dtype=torch.long), s_pts)
    left_v = torch.stack([-torch.sin(yaw[:, 2]), torch.cos(yaw[:, 2])], dim=-1)
    pos[:, 2, :2] = pos[:, 2, :2] + 0.41 * left_v
    yaw[:, 2] = yaw[:, 2] + math.pi

    spd = torch.tensor([[0.55, 0.05, 0.40], [0.55, 0.05, 0.40]], dtype=torch.float32)
    rids = torch.tensor([[1, 1, 4], [1, 1, 4]], dtype=torch.long)

    m_s2 = compute_marl_fleet_metrics(graph, pos, yaw, spd, rids, stage=2)
    assert bool(m_s2["opp_in_lane"][0, 0].item()) is True
    assert bool(m_s2["inter_car_collision"][0, 0].item()) is False  # adjacent 0.41m not collision
    assert m_s2["collision_pairs"][1, 0, 1].item() is True and m_s2["collision_pairs"][1, 1, 0].item() is True
    assert m_s2["inter_car_collision"][1].tolist() == [True, True, False]
    assert bool(m_s2["pass_allowed"][0, 0].item()) is False
    assert bool(m_s2["pass_allowed"][1, 0].item()) is False  # forbidden in Stage 2!

    # Adjacent oncoming car at 0.41m ALONE (no same-lane lead) must NOT flag opp_in_lane
    m_adj_only = compute_marl_fleet_metrics(
        graph,
        pos[0:1, [0, 2], :],
        yaw[0:1, [0, 2]],
        spd[0:1, [0, 2]],
        rids[0:1, [0, 2]],
        stage=3,
    )
    assert bool(m_adj_only["opp_in_lane"][0, 0].item()) is False
    assert bool(m_adj_only["inter_car_collision"][0, 0].item()) is False

    # Stage 3: Env 0 has oncoming at 1.5m (< 4.5m -> blocked), Env 1 has oncoming at 5.2m (>= 4.5m -> clear!)
    m_s3 = compute_marl_fleet_metrics(graph, pos, yaw, spd, rids, stage=3)
    assert bool(m_s3["oncoming_clear_4p5m"][0, 0].item()) is False
    assert bool(m_s3["pass_allowed"][0, 0].item()) is False
    assert float(m_s3["pass_corridor_clear"][0, 0].item()) == 0.0
    assert bool(m_s3["oncoming_clear_4p5m"][1, 0].item()) is True
    assert bool(m_s3["pass_allowed"][1, 0].item()) is True
    assert float(m_s3["pass_corridor_clear"][1, 0].item()) == 1.0
    # 2nd-closest peer populated accurately for Env 0 Agent 0 (Agent 2 at ~1.56m)
    assert 0.10 < float(m_s3["peer2_d_gap_norm"][0, 0].item()) < 0.50
    assert float(m_s3["peer2_lat_signed"][0, 0].item()) > 0.25

    # Oncoming peer 2.5m BEHIND ego (s=1.0 vs ego s=3.5) must NOT falsely block oncoming_clear_4p5m
    pos_b, _, yaw_b = sample_route_pose_3d(graph, torch.full((1, 3), rid0, dtype=torch.long), torch.tensor([[3.5, 4.6, 1.0]]))
    left_vb = torch.stack([-torch.sin(yaw_b[:, 2]), torch.cos(yaw_b[:, 2])], dim=-1)
    pos_b[:, 2, :2] = pos_b[:, 2, :2] + 0.41 * left_vb
    yaw_b[:, 2] = yaw_b[:, 2] + math.pi
    m_behind = compute_marl_fleet_metrics(graph, pos_b, yaw_b, spd[0:1], rids[0:1], stage=3)
    assert bool(m_behind["oncoming_clear_4p5m"][0, 0].item()) is True
    assert bool(m_behind["pass_allowed"][0, 0].item()) is True

    critic_24 = build_marl_critic_state(base_12, m_s3)
    assert critic_24.shape == (2, 3, 24)
    assert torch.isfinite(critic_24).all()
    assert float(critic_24[1, 0, 23].item()) == 1.0

    # 4-way junction priority rank & crossing TTC_inv
    cx, cy = JUNCTION_CENTERS["junction_55"]
    j_pos = torch.tensor([[[cx, cy + 0.9, 0.08], [cx + 1.2, cy, 0.08], [cx - 2.4, cy, 0.08]]], dtype=torch.float32)
    j_yaw = torch.tensor([[-math.pi / 2.0, math.pi, 0.0]], dtype=torch.float32)
    j_spd = torch.tensor([[0.60, 0.60, 0.30]], dtype=torch.float32)
    j_rids = torch.tensor([[1, 10, 16]], dtype=torch.long)
    m_jct = compute_marl_fleet_metrics(graph, j_pos, j_yaw, j_spd, j_rids, stage=2)
    assert float(m_jct["jct_priority_rank_norm"][0, 0].item()) == 0.0
    assert float(m_jct["jct_priority_rank_norm"][0, 2].item()) == 1.0
    assert float(m_jct["jct_conflict_ttc_inv"][0, 0].item()) > 0.20

    # Exact L/R mirror sign parity on synthetic straight Eastbound graph
    # Build minimal synthetic 2-route straight Eastbound graph centered on y=0
    n_pts = 200
    ds = 0.05
    xs = torch.arange(n_pts, dtype=torch.float32) * ds
    wps = torch.zeros((24, n_pts, 3), dtype=torch.float32)
    wps[:, :, 0] = xs.unsqueeze(0)
    wps[:, :, 2] = math.pi  # wp_yaw=pi -> forward +X travel heading (0 rad)
    arrays = {
        "ds": np.array([ds], dtype=np.float32),
        "route_waypoints": wps.numpy(),
        "route_curvatures": np.zeros((24, n_pts), dtype=np.float32),
        "route_z": np.zeros((24, n_pts), dtype=np.float32),
        "route_pitch": np.zeros((24, n_pts), dtype=np.float32),
        "route_lengths": np.full(24, n_pts, dtype=np.int64),
        "route_edge_end_idx": np.full(24, n_pts - 1, dtype=np.int64),
        "route_connector_end_idx": np.full(24, n_pts - 1, dtype=np.int64),
        "route_handoff_idx": np.full(24, n_pts - 1, dtype=np.int64),
        "route_next_edge": np.zeros(24, dtype=np.int64),
        "spawns": np.zeros((1, 6), dtype=np.float32),
    }
    sym_g = ThreeLoopGraph(arrays, device="cpu")
    p_orig = torch.tensor([[[1.0, 0.0, 0.08], [2.1, 0.12, 0.08], [6.2, -0.35, 0.08]]], dtype=torch.float32)
    y_orig = torch.tensor([[0.0, 0.0, 0.10]], dtype=torch.float32)
    s_orig = torch.tensor([[0.60, 0.10, 0.45]], dtype=torch.float32)
    r_sym = torch.zeros((1, 3), dtype=torch.long)

    p_mir = p_orig.clone()
    p_mir[..., 1] = -p_mir[..., 1]
    y_mir = -y_orig

    mo = compute_marl_fleet_metrics(sym_g, p_orig, y_orig, s_orig, r_sym, stage=3)
    mm = compute_marl_fleet_metrics(sym_g, p_mir, y_mir, s_orig, r_sym, stage=3)
    co = build_marl_critic_state(torch.zeros((1, 3, 12)), mo)
    cm = build_marl_critic_state(torch.zeros((1, 3, 12)), mm)

    expected_signs = torch.tensor(
        list(CRITIC_TRAFFIC_MIRROR_SIGNS) + list(MARL_CRITIC_EXTRA_MIRROR_SIGNS),
        dtype=torch.float32,
    )
    assert abs(float(mo["nearest_opp_lat_signed"][0, 0].item())) > 0.05
    assert abs(float(mo["peer2_lat_signed"][0, 0].item())) > 0.10
    assert float(mo["pass_corridor_clear"][0, 0].item()) == 1.0
    assert torch.allclose(cm[0, 0, 12:], co[0, 0, 12:] * expected_signs, atol=1e-5)


def test_attribute_collision_fault_all_kinematic_scenarios():
    """Verify deterministic kinematic fault credit assignment across rear-end, wrong-lane, junction & boundary crashes."""
    # Batch E=8 envs x N=3 agents covering all fault cases cleanly:
    # e=0: Rear-end (0 trails 1: s=[2.0, 2.45], v=[0.6, 0.2]) -> 0 at-fault, 1 & 2 innocent_truncated
    # e=1: Rear-end with reversing lead (0 trails 1: s=[2.0, 2.45], v=[0.6, -0.10]) -> 0 & 1 at-fault, 2 innocent_truncated
    # e=2: Wrong-lane head-on (1 intrudes lat_err=+0.35 > +0.20 onto 0 lat_err=0.0, even during pass_window) -> 1 at-fault, 0 & 2 innocent
    # e=3: 4-way junction red-light runner (0 has go=1.0, 1 has go=0.0) -> 1 at-fault, 0 & 2 innocent_truncated
    # e=4: 4-way junction late-entry (0 entered step 10, 1 entered step 20 > 10+5) -> 1 at-fault, 0 & 2 innocent_truncated
    # e=5: 4-way junction simultaneous/ambiguous (0 step 10, 1 step 13 <= 10+5) -> BOTH 0 & 1 at-fault, 2 innocent
    # e=6: Non-collision boundary crash (agent 2 hit yellow wall) -> 2 at-fault, 0 & 1 innocent_truncated
    # e=7: Pure episode timeout (no collisions, no boundary crashes) -> all at-fault=False, innocent=False, env_reset=True
    E, N = 8, 3
    col_pairs = torch.zeros((E, N, N), dtype=torch.bool)
    for e in range(6):
        col_pairs[e, 0, 1] = True
        col_pairs[e, 1, 0] = True

    edge_ids = torch.zeros((E, N), dtype=torch.long)
    edge_ids[2, 1] = 1
    edge_ids[3:6, 1] = 3

    s_m = torch.full((E, N), 5.0, dtype=torch.float32)
    s_m[0, 0], s_m[0, 1] = 2.00, 2.45
    s_m[1, 0], s_m[1, 1] = 2.00, 2.45

    lat_err = torch.zeros((E, N), dtype=torch.float32)
    lat_err[2, 1] = 0.35  # > +0.20 wrong-lane intruder

    speed = torch.full((E, N), 0.45, dtype=torch.float32)
    speed[0, 1] = 0.20
    speed[1, 1] = -0.10  # reversing lead!

    go_sig = torch.ones((E, N), dtype=torch.float32)
    go_sig[3, 1] = 0.0  # red-light runner!

    in_jct = torch.zeros((E, N), dtype=torch.bool)
    in_jct[3:6, 0:2] = True

    entry_step = torch.full((E, N), -1, dtype=torch.long)
    entry_step[4, 0], entry_step[4, 1] = 10, 20
    entry_step[5, 0], entry_step[5, 1] = 10, 13

    pass_win = torch.zeros((E, N), dtype=torch.bool)
    pass_win[2, 1] = True

    non_col_term = torch.zeros((E, N), dtype=torch.bool)
    non_col_term[6, 2] = True

    ep_timeout = torch.zeros(E, dtype=torch.bool)
    ep_timeout[7] = True

    res = attribute_collision_fault(
        collision_pairs=col_pairs,
        edge_ids=edge_ids,
        s_m=s_m,
        lat_err=lat_err,
        speed=speed,
        go_signal=go_sig,
        in_junction=in_jct,
        jct_entry_step=entry_step,
        pass_window_active=pass_win,
        non_collision_terminated=non_col_term,
        episode_timeout=ep_timeout,
    )

    af = res["at_fault"].tolist()
    it = res["innocent_truncated"].tolist()
    rm = res["env_reset_mask"].tolist()

    assert af[0] == [True, False, False] and it[0] == [False, True, True]
    assert af[1] == [True, True, False] and it[1] == [False, False, True]
    assert af[2] == [False, True, False] and it[2] == [True, False, True]
    assert af[3] == [False, True, False] and it[3] == [True, False, True]
    assert af[4] == [False, True, False] and it[4] == [True, False, True]
    assert af[5] == [True, True, False] and it[5] == [False, False, True]
    assert af[6] == [False, False, True] and it[6] == [True, True, False]
    assert af[7] == [False, False, False] and it[7] == [False, False, False]
    assert rm == [True] * 8
