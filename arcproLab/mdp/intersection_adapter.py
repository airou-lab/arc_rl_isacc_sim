"""Pure-CPU Dual-Intersection Node Server Adapter for Milestone M006 Phase 03.

Bridges `arcproLab/policy_stack/agent/intersection_node_server.py` into ARCPro's
8-edge, 2-intersection (junction_55 + junction_18) RHD road graph with zero edits
to the `arcproLab/policy_stack/` git submodule and zero `isaaclab`/`omni` imports.
"""

from __future__ import annotations

import json
import math
import os
import random
import socket
import socketserver
import sys
import threading
from typing import Any, Dict, List, Optional, Sequence, Tuple

import torch

_POLICY_STACK_DIR = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "policy_stack")
)
if _POLICY_STACK_DIR not in sys.path:
    sys.path.insert(0, _POLICY_STACK_DIR)

from agent.intersection_graph import (  # noqa: E402
    ApproachInfo,
    ExitOption,
    IntersectionGraph,
    IntersectionNode,
    TurnCommand,
)
from agent.intersection_node_server import IntersectionNodeServer  # noqa: E402
from agent.scheduler_core import SchedulerConfig  # noqa: E402
from agent.scheduler_transport import (  # noqa: E402
    ClearanceReply,
    IntentMessage,
    SchedulerTransport,
)

try:
    from mdp.track_graph import (
        EDGE_DEST_JUNCTION,
        EDGE_NAMES,
        EDGE_TRANSITIONS,
        JUNCTION_18_CENTER,
        JUNCTION_55_CENTER,
    )
except ImportError:
    from arcproLab.mdp.track_graph import (
        EDGE_DEST_JUNCTION,
        EDGE_NAMES,
        EDGE_TRANSITIONS,
        JUNCTION_18_CENTER,
        JUNCTION_55_CENTER,
    )

JUNCTION_IDS: Tuple[str, str] = ("junction_55", "junction_18")
JUNCTION_CENTERS: Dict[str, Tuple[float, float]] = {
    "junction_55": JUNCTION_55_CENTER,
    "junction_18": JUNCTION_18_CENTER,
}
EDGE_TRAVEL_HEADING_RAD: Tuple[float, ...] = (
    -math.pi / 2.0,  # 0: SPINE_S   -> junction_55
    math.pi / 2.0,  # 1: SPINE_N   -> junction_18
    math.pi,  # 2: EAST_CCW  -> junction_18
    math.pi,  # 3: EAST_CW   -> junction_55
    0.0,  # 4: WEST_CW   -> junction_18
    0.0,  # 5: WEST_CCW  -> junction_55
    math.pi / 2.0,  # 6: OUTER_CW  -> junction_55
    -math.pi / 2.0,  # 7: OUTER_CCW -> junction_18
)
JUNCTION_INCOMING_EDGES: Dict[str, Tuple[int, ...]] = {
    "junction_55": (0, 3, 5, 6),
    "junction_18": (7, 2, 4, 1),
}


def mdp_turn_token_to_policy_stack(turn_token: float) -> int:
    """Map MDP turn_token (-1=L, 0=S, +1=R) to policy_stack TurnCommand (+1=L, 0=S, -1=R)."""
    if turn_token < -0.5:
        return int(TurnCommand.LEFT)
    if turn_token > 0.5:
        return int(TurnCommand.RIGHT)
    return int(TurnCommand.STRAIGHT)


def policy_stack_to_mdp_turn_token(turn_cmd: int) -> float:
    """Map policy_stack TurnCommand (+1=L, 0=S, -1=R) to MDP turn_token (-1=L, 0=S, +1=R)."""
    if int(turn_cmd) == int(TurnCommand.LEFT):
        return -1.0
    if int(turn_cmd) == int(TurnCommand.RIGHT):
        return 1.0
    return 0.0


def mdp_yaw_to_travel_heading(mdp_yaw: float) -> float:
    """Convert MDP +pi rearward-root yaw to world forward travel heading in [-pi, pi]."""
    return math.atan2(-math.sin(mdp_yaw), -math.cos(mdp_yaw))


def _angle_diff(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


def build_arcpro_intersection_graph(radius: float = 1.50) -> IntersectionGraph:
    """Build calibrated 2-node (junction_55 + junction_18) IntersectionGraph from track_graph."""
    nodes: Dict[str, IntersectionNode] = {}
    for iid in JUNCTION_IDS:
        approaches: Dict[str, ApproachInfo] = {}
        for eid in JUNCTION_INCOMING_EDGES[iid]:
            l_e, s_e, r_e = EDGE_TRANSITIONS[eid]
            approaches[EDGE_NAMES[eid]] = ApproachInfo(
                road_id=EDGE_NAMES[eid],
                heading_rad=EDGE_TRAVEL_HEADING_RAD[eid],
                exits={
                    TurnCommand.LEFT: ExitOption(TurnCommand.LEFT, EDGE_NAMES[l_e]),
                    TurnCommand.STRAIGHT: ExitOption(
                        TurnCommand.STRAIGHT, EDGE_NAMES[s_e]
                    ),
                    TurnCommand.RIGHT: ExitOption(TurnCommand.RIGHT, EDGE_NAMES[r_e]),
                },
            )
        nodes[iid] = IntersectionNode(
            node_id=iid,
            approaches=approaches,
            position=JUNCTION_CENTERS[iid],
            radius=float(radius),
        )
    return IntersectionGraph(intersections=nodes)


class _ThreadedTcpServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


class LoopbackIntersectionTcpServer:
    """Stdlib loopback TCP JSON-line server wrapping IntersectionNodeServer."""

    def __init__(
        self, core: IntersectionNodeServer, host: str = "127.0.0.1", port: int = 0
    ):
        self.core = core
        self._lock = threading.Lock()
        owner = self

        class _Handler(socketserver.StreamRequestHandler):
            def handle(self) -> None:
                self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                for raw in self.rfile:
                    if not raw:
                        break
                    resp = owner._dispatch(json.loads(raw.decode("utf-8")))
                    self.wfile.write((json.dumps(resp) + "\n").encode("utf-8"))
                    self.wfile.flush()

        self._tcp = _ThreadedTcpServer((host, port), _Handler)
        self.host, self.port = self._tcp.server_address
        self._thread = threading.Thread(
            target=self._tcp.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True
        )
        self._thread.start()

    def _dispatch(self, req: Dict[str, Any]) -> Dict[str, Any]:
        op = req.get("op")
        with self._lock:
            if op in ("register", "query"):
                fn = (
                    self.core.register_intent
                    if op == "register"
                    else self.core.query_go_signal
                )
                p = req["position"]
                go = fn(
                    str(req["agent_id"]),
                    str(req["intersection_id"]),
                    int(req["turn_command"]),
                    (float(p[0]), float(p[1])),
                    float(req["heading"]),
                    float(req["speed"]),
                )
                return {"go_signal": float(go)}
            if op == "clear":
                self.core.clear_agent(str(req["agent_id"]))
                return {"ok": True}
            if op == "tick":
                self.core.tick()
                return {"ok": True}
            return {"error": f"unknown op: {op}"}

    def close(self) -> None:
        self._tcp.shutdown()
        self._tcp.server_close()
        self._thread.join(timeout=1.0)

    def __enter__(self) -> "LoopbackIntersectionTcpServer":
        return self

    def __exit__(self, *_: Any) -> None:
        self.close()


class LoopbackTcpTransport(SchedulerTransport):
    """SchedulerTransport client over 127.0.0.1 TCP preserving register vs query semantics."""

    def __init__(self, host: str, port: int, timeout_s: float = 2.0):
        self._sock = socket.create_connection((host, port), timeout=timeout_s)
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._rfile = self._sock.makefile("r", encoding="utf-8")
        self._wfile = self._sock.makefile("w", encoding="utf-8")
        self._registered: Dict[str, str] = {}

    def _rpc(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        self._wfile.write(json.dumps(payload) + "\n")
        self._wfile.flush()
        line = self._rfile.readline()
        if not line:
            raise ConnectionError("LoopbackIntersectionTcpServer closed connection")
        return json.loads(line)

    def _msg_rpc(self, op: str, msg: IntentMessage) -> ClearanceReply:
        resp = self._rpc(
            {
                "op": op,
                "agent_id": msg.agent_id,
                "intersection_id": msg.intersection_id,
                "turn_command": int(msg.turn_command),
                "position": [float(msg.position[0]), float(msg.position[1])],
                "heading": float(msg.heading),
                "speed": float(msg.speed),
            }
        )
        return ClearanceReply(go_signal=float(resp.get("go_signal", 1.0)))

    def register_intent(self, msg: IntentMessage) -> ClearanceReply:
        prev = self._registered.get(msg.agent_id)
        if prev is not None and prev != msg.intersection_id:
            self.clear(msg.agent_id)
        rep = self._msg_rpc("register", msg)
        self._registered[msg.agent_id] = msg.intersection_id
        return rep

    def query_intent(self, msg: IntentMessage) -> ClearanceReply:
        if self._registered.get(msg.agent_id) != msg.intersection_id:
            return self.register_intent(msg)
        return self._msg_rpc("query", msg)

    def send_intent(self, msg: IntentMessage) -> ClearanceReply:
        return self.query_intent(msg)

    def clear(self, agent_id: str) -> None:
        self._registered.pop(agent_id, None)
        self._rpc({"op": "clear", "agent_id": agent_id})

    def tick(self) -> None:
        self._rpc({"op": "tick"})

    def close(self) -> None:
        for obj in (self._wfile, self._rfile, self._sock):
            try:
                obj.close()
            except Exception:
                pass


def _ctx_list(ctx: Dict[str, Any], key: str, cols: Optional[int] = None) -> Any:
    val = ctx.get(key)
    if not isinstance(val, torch.Tensor):
        return None
    return (val[:, :cols] if cols is not None else val).detach().cpu().tolist()


class IntersectionAdapter:
    """Vectorized (num_envs, num_agents) pure-CPU arbiter over isolated per-env servers."""

    def __init__(
        self,
        num_envs: int,
        device: str = "cpu",
        num_agents: int = 1,
        config: Optional[SchedulerConfig] = None,
        virtual_traffic_enabled: Optional[bool] = None,
        conflict_prob: Optional[float] = None,
        conflict_dwell_steps: Optional[int] = None,
        conflict_dwell_range: Tuple[int, int] = (40, 150),
        force_conflict_mode: Optional[str] = None,
        nominal_approach_speed: float = 0.60,
        use_tcp: bool = False,
        seed: Optional[int] = None,
    ):
        self.num_envs = int(num_envs)
        self.device = device
        self.num_agents = int(num_agents)
        self.config = config or SchedulerConfig(
            time_gap_seconds=1.5,
            intent_timeout=15.0,
            min_speed_for_tti=0.1,
            crossing_radius_m=0.95,
        )
        self.graph = build_arcpro_intersection_graph()
        self.nominal_approach_speed = float(max(0.25, nominal_approach_speed))
        self.virtual_traffic_enabled = (
            bool(virtual_traffic_enabled)
            if virtual_traffic_enabled is not None
            else (self.num_agents == 1)
        )
        raw_p = os.environ.get("ARCPRO_TRAFFIC_PROB", "").strip()
        p_def = float(raw_p) if raw_p else 0.75
        self.conflict_prob = max(
            0.0, min(1.0, float(conflict_prob) if conflict_prob is not None else p_def)
        )
        raw_d = os.environ.get("ARCPRO_CONFLICT_DWELL_STEPS", "").strip()
        if conflict_dwell_steps is not None:
            self.conflict_dwell_min = self.conflict_dwell_max = int(
                conflict_dwell_steps
            )
        elif raw_d.isdigit():
            self.conflict_dwell_min = self.conflict_dwell_max = int(raw_d)
        else:
            self.conflict_dwell_min = int(conflict_dwell_range[0])
            self.conflict_dwell_max = int(max(conflict_dwell_range))
        self.force_conflict_mode = force_conflict_mode
        self._rng = random.Random(seed)

        proto = IntersectionNodeServer(graph=self.graph, config=self.config)
        self._servers: List[IntersectionNodeServer] = [proto]
        for _ in range(1, self.num_envs):
            srv = IntersectionNodeServer.__new__(IntersectionNodeServer)
            super(IntersectionNodeServer, srv).__init__(
                config=self.config, graph=self.graph
            )
            srv._approach_for_agent = {}
            srv._conflict_matrix = proto._conflict_matrix
            self._servers.append(srv)

        self._tcp_servers: List[LoopbackIntersectionTcpServer] = []
        self._transports: List[Optional[LoopbackTcpTransport]] = [None] * self.num_envs
        if use_tcp:
            for e in range(self.num_envs):
                tcp = LoopbackIntersectionTcpServer(self._servers[e])
                self._tcp_servers.append(tcp)
                self._transports[e] = LoopbackTcpTransport(tcp.host, tcp.port)

        self._prev_active = torch.zeros(self.num_envs, dtype=torch.bool, device=device)
        self._active_junction: List[List[Optional[str]]] = [
            [None] * self.num_agents for _ in range(self.num_envs)
        ]
        self._agent_active_junction: List[Dict[str, Optional[str]]] = [
            {} for _ in range(self.num_envs)
        ]
        self._virtual_blockers: List[List[Dict[str, Any]]] = [
            [] for _ in range(self.num_envs)
        ]
        self._external_blockers: List[Dict[str, str]] = [
            {} for _ in range(self.num_envs)
        ]
        self.last_server_go = torch.ones(
            self.num_envs, dtype=torch.float32, device=device
        )

    @property
    def servers(self) -> List[IntersectionNodeServer]:
        return self._servers

    def _call_core(self, env_id: int, register: bool, msg: IntentMessage) -> float:
        tr = self._transports[env_id]
        if tr is not None:
            fn = tr.register_intent if register else tr.query_intent
            return float(fn(msg).go_signal)
        srv = self._servers[env_id]
        fn = srv.register_intent if register else srv.query_go_signal
        return float(
            fn(
                msg.agent_id,
                msg.intersection_id,
                msg.turn_command,
                msg.position,
                msg.heading,
                msg.speed,
            )
        )

    def _clear_agent(self, env_id: int, agent_id: str) -> None:
        tr = self._transports[env_id]
        if tr is not None:
            tr.clear(agent_id)
        else:
            self._servers[env_id].clear_agent(agent_id)

    def register_external_blocker(
        self,
        env_id: int,
        agent_id: str,
        edge_id: int,
        turn_token: float = 0.0,
        position: Optional[Tuple[float, float]] = None,
        speed: float = 0.45,
    ) -> float:
        """Register an explicit higher-priority vehicle (e.g., compliance audit hold)."""
        iid = JUNCTION_IDS[EDGE_DEST_JUNCTION[int(edge_id)]]
        prev = self._external_blockers[env_id].get(agent_id)
        if prev is not None and prev != iid:
            self._clear_agent(env_id, agent_id)
        pos = position if position is not None else JUNCTION_CENTERS[iid]
        msg = IntentMessage(
            agent_id,
            iid,
            mdp_turn_token_to_policy_stack(turn_token),
            (float(pos[0]), float(pos[1])),
            EDGE_TRAVEL_HEADING_RAD[int(edge_id)],
            float(max(speed, 0.25)),
        )
        self._external_blockers[env_id][agent_id] = iid
        return self._call_core(env_id, True, msg)

    def clear_external_blocker(self, env_id: int, agent_id: str) -> None:
        """Release an explicitly registered blocker so waiting vehicles can depart."""
        self._external_blockers[env_id].pop(agent_id, None)
        self._clear_agent(env_id, agent_id)

    def _clear_env_ego_and_virtual(self, env_id: int) -> None:
        for a in range(self.num_agents):
            if self._active_junction[env_id][a] is not None:
                self._clear_agent(env_id, f"ego_{a}")
                self._active_junction[env_id][a] = None
        for aid in list(self._agent_active_junction[env_id]):
            self._clear_agent(env_id, aid)
        self._agent_active_junction[env_id].clear()
        for vb in self._virtual_blockers[env_id]:
            self._clear_agent(env_id, vb["agent_id"])
        self._virtual_blockers[env_id].clear()

    def reset(self, env_ids: Sequence[int] | torch.Tensor) -> None:
        """Clear all ego, virtual, and external reservations for reset environments."""
        ids = (
            env_ids.detach().cpu().tolist()
            if isinstance(env_ids, torch.Tensor)
            else list(env_ids)
        )
        for ei in (int(e) for e in ids):
            self._clear_env_ego_and_virtual(ei)
            for ext_id in list(self._external_blockers[ei]):
                self._clear_agent(ei, ext_id)
            self._external_blockers[ei].clear()
            self._prev_active[ei] = False
            self.last_server_go[ei] = 1.0

    def _maybe_spawn_virtual_blocker(
        self, env_id: int, iid: str, ego_edge_id: int, ego_turn_cmd: int
    ) -> None:
        if not self.virtual_traffic_enabled or self._external_blockers[env_id]:
            return
        if (
            self.force_conflict_mode is None
            and self._rng.random() >= self.conflict_prob
        ):
            return
        ego_hdg = EDGE_TRAVEL_HEADING_RAD[ego_edge_id]
        others = [e for e in JUNCTION_INCOMING_EDGES[iid] if e != ego_edge_id]
        perp = [
            e
            for e in others
            if abs(_angle_diff(EDGE_TRAVEL_HEADING_RAD[e], ego_hdg))
            < math.radians(135.0)
        ]
        opp = [e for e in others if e not in perp]
        if self.force_conflict_mode == "conflict":
            v_edge, v_turn = perp[0], int(TurnCommand.STRAIGHT)
        elif self.force_conflict_mode == "compatible":
            v_edge = opp[0]
            v_turn = (
                int(TurnCommand.RIGHT)
                if ego_turn_cmd == int(TurnCommand.RIGHT)
                else int(TurnCommand.STRAIGHT)
            )
        else:
            v_edge, v_turn = (
                self._rng.choice(others),
                self._rng.choice(TurnCommand.all()),
            )
        lo, hi = self.conflict_dwell_min, self.conflict_dwell_max
        dwell = lo if hi <= lo else self._rng.randint(lo, hi)
        vid = f"virt_{env_id}_0"
        self._call_core(
            env_id,
            True,
            IntentMessage(
                vid,
                iid,
                v_turn,
                JUNCTION_CENTERS[iid],
                EDGE_TRAVEL_HEADING_RAD[v_edge],
                0.45,
            ),
        )
        self._virtual_blockers[env_id].append(
            {"agent_id": vid, "iid": iid, "remaining_steps": dwell}
        )

    def _resolve_junction_and_edge(
        self, pos_xy: Tuple[float, float], edge_id: Optional[int]
    ) -> Tuple[str, int]:
        if edge_id is not None and 0 <= edge_id < len(EDGE_DEST_JUNCTION):
            return JUNCTION_IDS[EDGE_DEST_JUNCTION[edge_id]], int(edge_id)
        node = self.graph.nearest_intersection(pos_xy[0], pos_xy[1])
        iid = node.node_id if node is not None else JUNCTION_IDS[0]
        return iid, JUNCTION_INCOMING_EDGES[iid][0]

    def step_from_context(
        self,
        active_mask: Optional[torch.Tensor],
        is_stop: torch.Tensor,
        candidate_stop: torch.Tensor,
        context: Optional[Dict[str, Any]] = None,
    ) -> torch.Tensor:
        """Advance per-env IntersectionNodeServer state and return server go_signal (N,)."""
        ctx = context or {}
        dev, n = self.device, self.num_envs
        active_t = (
            torch.ones(n, dtype=torch.bool, device=dev)
            if active_mask is None
            else active_mask.to(device=dev, dtype=torch.bool).view(n)
        )
        is_stop_t = is_stop.to(device=dev, dtype=torch.bool).view(n)
        cand_t = candidate_stop.to(device=dev, dtype=torch.bool).view(n)
        ex_raw = ctx.get("just_exited")
        exited_t = (
            ex_raw.to(device=dev, dtype=torch.bool).view(n)
            if isinstance(ex_raw, torch.Tensor)
            else torch.zeros(n, dtype=torch.bool, device=dev)
        )
        needs_work = active_t | self._prev_active | is_stop_t | exited_t
        out_go = torch.ones(n, dtype=torch.float32, device=dev)
        if not bool(needs_work.any().item()):
            self.last_server_go = out_go
            return out_go

        work_ids = torch.nonzero(needs_work, as_tuple=False).view(-1).cpu().tolist()
        active_cpu = active_t.cpu().tolist()
        prev_cpu = self._prev_active.cpu().tolist()
        stop_cpu = is_stop_t.cpu().tolist()
        cand_cpu = cand_t.cpu().tolist()
        exit_cpu = exited_t.cpu().tolist()
        pos_cpu = _ctx_list(ctx, "local_pos", cols=2)
        yaw_cpu = _ctx_list(ctx, "yaw")
        spd_cpu = _ctx_list(ctx, "speed")
        edge_cpu = _ctx_list(ctx, "edge_ids")
        tok_cpu = _ctx_list(ctx, "mission_tokens")

        go_vals: List[float] = []
        for e in work_ids:
            if (not active_cpu[e]) or exit_cpu[e]:
                self._clear_env_ego_and_virtual(e)
                go_vals.append(1.0)
                continue
            pos_xy = (
                (float(pos_cpu[e][0]), float(pos_cpu[e][1]))
                if pos_cpu is not None
                else JUNCTION_55_CENTER
            )
            e_opt = int(edge_cpu[e]) if edge_cpu is not None else None
            iid, r_edge = self._resolve_junction_and_edge(pos_xy, e_opt)
            hdg = (
                mdp_yaw_to_travel_heading(float(yaw_cpu[e]))
                if yaw_cpu is not None
                else EDGE_TRAVEL_HEADING_RAD[r_edge]
            )
            t_cmd = mdp_turn_token_to_policy_stack(
                float(tok_cpu[e]) if tok_cpu is not None else -1.0
            )
            spd = max(
                abs(float(spd_cpu[e])) if spd_cpu is not None else 0.0,
                self.nominal_approach_speed,
            )
            msg = IntentMessage("ego_0", iid, t_cmd, pos_xy, hdg, spd)

            prev_iid = self._active_junction[e][0]
            if prev_iid is not None and prev_iid != iid:
                self._clear_env_ego_and_virtual(e)
                prev_iid = None
            if (not prev_cpu[e]) or prev_iid is None:
                self._maybe_spawn_virtual_blocker(e, iid, r_edge, t_cmd)
                self._call_core(e, True, msg)
                self._active_junction[e][0] = iid

            if stop_cpu[e] and self._virtual_blockers[e]:
                kept: List[Dict[str, Any]] = []
                for vb in self._virtual_blockers[e]:
                    vb["remaining_steps"] -= 1
                    if vb["remaining_steps"] <= 0:
                        self._clear_agent(e, vb["agent_id"])
                    else:
                        kept.append(vb)
                self._virtual_blockers[e] = kept

            go_vals.append(
                self._call_core(e, False, msg) if (cand_cpu[e] or stop_cpu[e]) else 1.0
            )

        out_go[torch.tensor(work_ids, dtype=torch.long, device=dev)] = torch.tensor(
            go_vals, dtype=torch.float32, device=dev
        )
        self._prev_active = active_t & (~exited_t)
        self.last_server_go = out_go
        return out_go

    def step_multi_agent(
        self, env_id: int, agent_states: Sequence[Dict[str, Any]]
    ) -> Dict[str, float]:
        """Arbitrate N physical ego/opponent agents inside one shared world (M007/M008 API)."""
        results: Dict[str, float] = {}
        env_map = self._agent_active_junction[env_id]
        for idx, st in enumerate(agent_states):
            aid = str(st.get("agent_id", f"ego_{idx}"))
            if not bool(st.get("active", True)):
                if env_map.get(aid) is not None:
                    self._clear_agent(env_id, aid)
                    env_map.pop(aid, None)
                if idx < self.num_agents and self._active_junction[env_id][idx]:
                    if aid == f"ego_{idx}":
                        self._active_junction[env_id][idx] = None
                results[aid] = 1.0
                continue
            pos_xy = (float(st["position"][0]), float(st["position"][1]))
            iid, r_edge = self._resolve_junction_and_edge(pos_xy, st.get("edge_id"))
            hdg = (
                mdp_yaw_to_travel_heading(float(st["yaw"]))
                if "yaw" in st
                else EDGE_TRAVEL_HEADING_RAD[r_edge]
            )
            msg = IntentMessage(
                aid,
                iid,
                mdp_turn_token_to_policy_stack(float(st.get("mission_token", 0.0))),
                pos_xy,
                hdg,
                max(abs(float(st.get("speed", 0.0))), self.nominal_approach_speed),
            )
            prev_iid = env_map.get(aid)
            if prev_iid is not None and prev_iid != iid:
                self._clear_agent(env_id, aid)
                env_map.pop(aid, None)
                prev_iid = None
            results[aid] = self._call_core(env_id, prev_iid is None, msg)
            if prev_iid is None:
                env_map[aid] = iid
                if idx < self.num_agents and aid == f"ego_{idx}":
                    self._active_junction[env_id][idx] = iid
        return results

    def close(self) -> None:
        for tr in self._transports:
            if tr is not None:
                tr.close()
        self._transports = [None] * self.num_envs
        for tcp in self._tcp_servers:
            tcp.close()
        self._tcp_servers.clear()


_INTERSECTION_ADAPTER: Optional[IntersectionAdapter] = None


def get_intersection_adapter(
    num_envs: int, device: str = "cpu", num_agents: int = 1
) -> IntersectionAdapter:
    """Lazy singleton matching TrackManager / GoSignalManager lifecycle."""
    global _INTERSECTION_ADAPTER
    if (
        _INTERSECTION_ADAPTER is None
        or _INTERSECTION_ADAPTER.num_envs != num_envs
        or _INTERSECTION_ADAPTER.num_agents != num_agents
        or str(_INTERSECTION_ADAPTER.device) != str(device)
    ):
        if _INTERSECTION_ADAPTER is not None:
            _INTERSECTION_ADAPTER.close()
        _INTERSECTION_ADAPTER = IntersectionAdapter(
            num_envs=num_envs, device=device, num_agents=num_agents
        )
    return _INTERSECTION_ADAPTER


sys.modules.setdefault("mdp.intersection_adapter", sys.modules[__name__])
sys.modules.setdefault("arcproLab.mdp.intersection_adapter", sys.modules[__name__])
