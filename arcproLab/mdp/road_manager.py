# Copyright (c) 2022-2024, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

import os
from typing import Optional, Tuple

import torch

try:
    from mdp.track_topology import (
        in_any_corner,
        in_bend_turn,
        in_junction_18_box,
        in_junction_55_box,
        in_multi_branch_intersection,
    )
except ImportError:
    from arcproLab.mdp.track_topology import (
        in_any_corner,
        in_bend_turn,
        in_junction_18_box,
        in_junction_55_box,
        in_multi_branch_intersection,
    )


def _parse_allowed_tokens_env() -> list[float]:
    raw = os.environ.get("ARCPRO_ALLOWED_TOKENS", "").strip()
    if not raw:
        return [-1.0, 0.0, 1.0]
    parsed: list[float] = []
    for tok in raw.split(","):
        tok = tok.strip()
        if not tok:
            continue
        try:
            v = float(tok)
            if v in (-1.0, 0.0, 1.0):
                parsed.append(v)
        except ValueError:
            continue
    return parsed if parsed else [-1.0, 0.0, 1.0]


class RoadManager:
    """
    Vectorized Road Manager for Multi-Agent & Multi-Branch Intersection Navigation.
    Replaces the singleton RoadGraph to support independent per-environment agent state
    and command-conditioned turn tokens (`-1.0 = LEFT`, `0.0 = STRAIGHT`, `+1.0 = RIGHT`).

    State Shape: (num_envs, num_agents)
    """

    CRUISING = 0
    DECIDING = 1
    COMMITTED = 2

    def __init__(self, num_envs: int, num_agents: int, device: str = "cuda:0"):
        self.device = device
        self.num_envs = num_envs
        self.num_agents = num_agents

        # Turn Tokens: -1.0 = LEFT, 0.0 = STRAIGHT, +1.0 = RIGHT
        self.turn_tokens = torch.zeros((num_envs, num_agents), device=self.device)
        self.go_signals = torch.ones((num_envs, num_agents), device=self.device)

        # Multi-branch & turn-token randomization state (Gate 3 + Phase 01b 3-Loop Graph)
        self.randomize_turn_tokens: bool = os.environ.get(
            "ARCPRO_RANDOMIZE_TURN_TOKENS", "0"
        ).strip() in ("1", "true", "True")
        self.multi_branch_enabled: bool = self.randomize_turn_tokens or (
            os.environ.get("ARCPRO_MULTI_BRANCH", "0").strip() in ("1", "true", "True")
        )
        graph_env = os.environ.get("ARCPRO_THREE_LOOP_GRAPH", "").strip()
        if graph_env in ("0", "false", "False"):
            self.graph_mode: bool = False
        elif graph_env in ("1", "true", "True"):
            self.graph_mode = True
            self.multi_branch_enabled = True
        else:
            # Auto-enable full 3-loop graph when live ARCPRO_RANDOMIZE_TURN_TOKENS=1 is set
            self.graph_mode = bool(self.randomize_turn_tokens)

        self.allowed_tokens = torch.tensor(
            _parse_allowed_tokens_env(), device=self.device, dtype=torch.float32
        )
        self.mission_tokens = torch.full(
            (num_envs, num_agents), -1.0, device=self.device, dtype=torch.float32
        )
        self.active_branch_ids = torch.zeros(
            num_envs, device=self.device, dtype=torch.long
        )
        self.current_edge_ids = torch.zeros(
            num_envs, device=self.device, dtype=torch.long
        )
        self.active_route_ids = torch.zeros(
            num_envs, device=self.device, dtype=torch.long
        )
        self.junction_completions = torch.zeros(
            num_envs, device=self.device, dtype=torch.long
        )
        self.fsm_state = torch.zeros(num_envs, device=self.device, dtype=torch.long)
        self.exit_correct = torch.zeros(
            num_envs, device=self.device, dtype=torch.float32
        )
        self.just_exited = torch.zeros(num_envs, device=self.device, dtype=torch.bool)
        self._in_inter_prev = torch.zeros(
            num_envs, device=self.device, dtype=torch.bool
        )
        self._branch_latched = torch.zeros(
            num_envs, device=self.device, dtype=torch.bool
        )

        # Initialize missions
        self.randomize_missions(
            torch.ones(num_envs, dtype=torch.bool, device=self.device)
        )

        # Gate discovery
        self.gates_pos = None
        self.gates_intent = None
        self.initialized = False

    def _initialize_gates(self):
        if "omni.usd" not in _sys.modules:
            self.initialized = True
            return
        try:
            import omni.usd
            from pxr import Usd, UsdGeom

            stage = omni.usd.get_context().get_stage()
            if not stage:
                self.initialized = True
                return
        except ImportError:
            self.initialized = True
            return

        gate_positions = []
        gate_intents = []

        for prim in stage.Traverse():
            if "laneGate" in prim.GetName():
                xform = UsdGeom.Xformable(prim)
                world_transform = xform.ComputeLocalToWorldTransform(
                    Usd.TimeCode.Default()
                )
                pos = world_transform.ExtractTranslation()

                intent = 0.0
                attr = prim.GetAttribute("SignalTurnRelation")
                if attr.IsValid():
                    val = attr.Get()
                    if isinstance(val, str):
                        if val == "Left":
                            intent = -1.0
                        elif val == "Right":
                            intent = 1.0
                        else:
                            intent = 0.0
                    else:
                        intent = float(val)

                gate_positions.append([pos[0], pos[1]])
                gate_intents.append(intent)

        if gate_positions:
            self.gates_pos = torch.tensor(
                gate_positions, device=self.device, dtype=torch.float32
            )
            self.gates_intent = torch.tensor(
                gate_intents, device=self.device, dtype=torch.float32
            )
            print(f"[RoadManager] Discovered {len(gate_positions)} navigation gates.")

        self.initialized = True

    @staticmethod
    def _tokens_to_branch_ids(tokens_1d: torch.Tensor) -> torch.Tensor:
        """Map 1D turn_token tensor {-1.0, 0.0, +1.0} to branch_id {0, 1, 2}."""
        return torch.where(
            tokens_1d < -0.5,
            torch.zeros_like(tokens_1d, dtype=torch.long),
            torch.where(
                tokens_1d > 0.5,
                torch.full_like(tokens_1d, 2, dtype=torch.long),
                torch.ones_like(tokens_1d, dtype=torch.long),
            ),
        )

    def set_randomization(
        self,
        enabled: bool = True,
        allowed_tokens: list[float] | torch.Tensor | None = None,
    ) -> None:
        """Enable or disable multi-branch turn-token randomization and configure curriculum token pool."""
        self.randomize_turn_tokens = bool(enabled)
        self.multi_branch_enabled = bool(enabled)
        if not enabled:
            self.graph_mode = False
        if allowed_tokens is not None:
            if isinstance(allowed_tokens, torch.Tensor):
                self.allowed_tokens = allowed_tokens.to(
                    device=self.device, dtype=torch.float32
                ).view(-1)
            else:
                self.allowed_tokens = torch.tensor(
                    list(allowed_tokens), device=self.device, dtype=torch.float32
                ).view(-1)
        all_mask = torch.ones(self.num_envs, dtype=torch.bool, device=self.device)
        if enabled:
            self.randomize_missions(all_mask)
        else:
            self.mission_tokens[:] = -1.0
            self.active_branch_ids[:] = 0
            self.current_edge_ids[:] = 0
            self.active_route_ids[:] = 0
            self.junction_completions[:] = 0
            self.fsm_state[:] = self.CRUISING
            self._branch_latched[:] = False
            self._in_inter_prev[:] = False
            self.exit_correct[:] = 0.0
            self.just_exited[:] = False

    def set_graph_mode(
        self,
        enabled: bool = True,
        allowed_tokens: list[float] | torch.Tensor | None = None,
    ) -> None:
        """Enable or disable full 3-loop continuous directed graph routing across J55 & J18."""
        self.graph_mode = bool(enabled)
        self.set_randomization(enabled=enabled, allowed_tokens=allowed_tokens)
        if enabled:
            self.active_route_ids = self.current_edge_ids * 3 + self.active_branch_ids

    def is_graph_mode_active(self) -> bool:
        """Return True if full 3-loop continuous directed road graph routing is enabled."""
        env_raw = os.environ.get("ARCPRO_THREE_LOOP_GRAPH", "").strip()
        if env_raw in ("0", "false", "False"):
            return False
        if env_raw in ("1", "true", "True"):
            return True
        return bool(self.graph_mode)

    def get_active_route_ids(self) -> torch.Tensor:
        """Return per-environment active 3-loop route IDs (0..23: edge*3 + branch) of shape (num_envs,)."""
        return self.active_route_ids

    def get_current_edge_ids(self) -> torch.Tensor:
        """Return per-environment current directed road edge IDs (0..7) of shape (num_envs,)."""
        return self.current_edge_ids

    def set_route_state(
        self,
        edge_ids: torch.Tensor | int,
        mission_tokens: torch.Tensor | float | int,
        env_ids: torch.Tensor | None = None,
    ) -> None:
        """Deterministically assign directed road edge IDs (0..7) and turn tokens {-1, 0, +1} in graph mode."""
        self.graph_mode = True
        self.multi_branch_enabled = True
        if not isinstance(edge_ids, torch.Tensor):
            e_t = torch.full(
                (self.num_envs,), int(edge_ids), device=self.device, dtype=torch.long
            )
        else:
            e_t = edge_ids.to(device=self.device, dtype=torch.long).view(-1)
            if e_t.shape[0] == 1 and self.num_envs > 1:
                e_t = e_t.expand(self.num_envs)
        e_t = torch.clamp(e_t, min=0, max=7)

        if not isinstance(mission_tokens, torch.Tensor):
            m_t = torch.full(
                (self.num_envs, self.num_agents),
                float(mission_tokens),
                device=self.device,
                dtype=torch.float32,
            )
        else:
            m_t = mission_tokens.to(device=self.device, dtype=torch.float32)
            if m_t.ndim == 0:
                m_t = m_t.view(1, 1).expand(self.num_envs, self.num_agents)
            elif m_t.ndim == 1:
                m_t = m_t.unsqueeze(1).expand(-1, self.num_agents)

        b_t = self._tokens_to_branch_ids(m_t[:, 0])
        if env_ids is None:
            self.current_edge_ids = e_t.clone()
            self.mission_tokens = m_t.clone()
            self.active_branch_ids = b_t.clone()
            self.active_route_ids = (
                self.current_edge_ids * 3 + self.active_branch_ids
            ).clone()
        else:
            self.current_edge_ids[env_ids] = (
                e_t[env_ids] if e_t.shape[0] == self.num_envs else e_t
            )
            self.mission_tokens[env_ids] = (
                m_t[env_ids] if m_t.shape[0] == self.num_envs else m_t
            )
            self.active_branch_ids[env_ids] = self._tokens_to_branch_ids(
                self.mission_tokens[env_ids, 0]
            )
            self.active_route_ids[env_ids] = (
                self.current_edge_ids[env_ids] * 3 + self.active_branch_ids[env_ids]
            )

    def set_mission_tokens(
        self,
        tokens: torch.Tensor | float | int,
        env_ids: torch.Tensor | None = None,
        latch_branch_immediately: bool = True,
    ) -> None:
        """Assign explicit intersection turn tokens {-1.0, 0.0, +1.0} and enable multi-branch routing."""
        self.multi_branch_enabled = True
        if not isinstance(tokens, torch.Tensor):
            t_val = float(tokens)
            t_tensor = torch.full(
                (self.num_envs, self.num_agents),
                t_val,
                device=self.device,
                dtype=torch.float32,
            )
        else:
            t_tensor = tokens.to(device=self.device, dtype=torch.float32)
            if t_tensor.ndim == 0:
                t_tensor = t_tensor.view(1, 1).expand(self.num_envs, self.num_agents)
            elif t_tensor.ndim == 1:
                t_tensor = t_tensor.unsqueeze(1).expand(-1, self.num_agents)

        if env_ids is None:
            self.mission_tokens = t_tensor.clone()
            if latch_branch_immediately:
                self.active_branch_ids = self._tokens_to_branch_ids(
                    self.mission_tokens[:, 0]
                )
                self._branch_latched[:] = True
                if self.graph_mode:
                    self.active_route_ids = (
                        self.current_edge_ids * 3 + self.active_branch_ids
                    )
        else:
            if t_tensor.shape[0] == self.num_envs:
                self.mission_tokens[env_ids] = t_tensor[env_ids]
            else:
                self.mission_tokens[env_ids] = t_tensor
            if latch_branch_immediately:
                self.active_branch_ids[env_ids] = self._tokens_to_branch_ids(
                    self.mission_tokens[env_ids, 0]
                )
                self._branch_latched[env_ids] = True
                if self.graph_mode:
                    self.active_route_ids[env_ids] = (
                        self.current_edge_ids[env_ids] * 3
                        + self.active_branch_ids[env_ids]
                    )

    def is_multi_branch_active(self) -> bool:
        """Return True if multi-branch intersection routing or turn-token randomization is enabled."""
        env_flag = (
            os.environ.get("ARCPRO_RANDOMIZE_TURN_TOKENS", "0").strip()
            in (
                "1",
                "true",
                "True",
            )
            or os.environ.get("ARCPRO_MULTI_BRANCH", "0").strip()
            in (
                "1",
                "true",
                "True",
            )
            or os.environ.get("ARCPRO_THREE_LOOP_GRAPH", "0").strip()
            in (
                "1",
                "true",
                "True",
            )
        )
        return bool(
            self.multi_branch_enabled
            or self.randomize_turn_tokens
            or self.graph_mode
            or env_flag
        )

    def get_active_branch_ids(self) -> torch.Tensor:
        """Return per-environment active branch IDs (0=Left, 1=Straight, 2=Right) of shape (num_envs,)."""
        return self.active_branch_ids

    def randomize_missions(self, env_mask: torch.Tensor):
        """Initialize or randomize per-environment intersection mission tokens.

        In default M005 single-loop mode (`randomize_turn_tokens=False`), initializes
        `turn_tokens` to 0.0 (lane follow) and `mission_tokens` to -1.0 (left loop).
        When `randomize_turn_tokens=True`, samples uniformly from `self.allowed_tokens`
        `{-1.0, 0.0, +1.0}` (or respects `ARCPRO_FORCE_TURN_TOKEN` if set).
        """
        mask_bool = env_mask.to(device=self.device, dtype=torch.bool).view(-1)
        mask_expanded = mask_bool.unsqueeze(1).expand(-1, self.num_agents)
        self.turn_tokens = torch.where(
            mask_expanded, torch.zeros_like(self.turn_tokens), self.turn_tokens
        )

        forced_env = os.environ.get("ARCPRO_FORCE_TURN_TOKEN", None)
        if forced_env is not None and forced_env.strip() != "":
            try:
                forced_val = float(forced_env.strip())
                self.multi_branch_enabled = True
                sampled = torch.full_like(self.mission_tokens, forced_val)
            except ValueError:
                sampled = torch.full_like(self.mission_tokens, -1.0)
        elif self.randomize_turn_tokens or (
            os.environ.get("ARCPRO_RANDOMIZE_TURN_TOKENS", "0").strip()
            in ("1", "true", "True")
        ):
            self.randomize_turn_tokens = True
            self.multi_branch_enabled = True
            n_pool = int(self.allowed_tokens.numel())
            rand_idx = torch.randint(
                0,
                max(1, n_pool),
                (self.num_envs, self.num_agents),
                device=self.device,
            )
            sampled = self.allowed_tokens[rand_idx]
        else:
            sampled = torch.full_like(self.mission_tokens, -1.0)

        self.mission_tokens = torch.where(mask_expanded, sampled, self.mission_tokens)
        if self.is_multi_branch_active():
            new_b = self._tokens_to_branch_ids(self.mission_tokens[:, 0])
            self.active_branch_ids = torch.where(
                mask_bool, new_b, self.active_branch_ids
            )
            new_r = self.current_edge_ids * 3 + self.active_branch_ids
            self.active_route_ids = torch.where(mask_bool, new_r, self.active_route_ids)
        else:
            self.active_branch_ids = torch.where(
                mask_bool,
                torch.zeros_like(self.active_branch_ids),
                self.active_branch_ids,
            )
            self.active_route_ids = torch.where(
                mask_bool,
                torch.zeros_like(self.active_route_ids),
                self.active_route_ids,
            )

    def reset(
        self,
        env_ids: torch.Tensor | None = None,
        spawn_edge_ids: torch.Tensor | None = None,
    ) -> None:
        """Reset per-environment intersection FSM state and re-sample mission tokens on episode reset."""
        if env_ids is None:
            mask = torch.ones(self.num_envs, dtype=torch.bool, device=self.device)
        else:
            mask = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
            mask[env_ids] = True

        self.fsm_state = torch.where(
            mask, torch.zeros_like(self.fsm_state), self.fsm_state
        )
        self.exit_correct = torch.where(
            mask, torch.zeros_like(self.exit_correct), self.exit_correct
        )
        self.just_exited = torch.where(
            mask, torch.zeros_like(self.just_exited), self.just_exited
        )
        self._in_inter_prev = torch.where(
            mask, torch.zeros_like(self._in_inter_prev), self._in_inter_prev
        )
        self._branch_latched = torch.where(
            mask, torch.zeros_like(self._branch_latched), self._branch_latched
        )
        self.junction_completions = torch.where(
            mask, torch.zeros_like(self.junction_completions), self.junction_completions
        )
        if spawn_edge_ids is not None:
            se = torch.clamp(
                spawn_edge_ids.to(device=self.device, dtype=torch.long).view(-1),
                min=0,
                max=7,
            )
            if env_ids is None:
                self.current_edge_ids = (
                    se.expand(self.num_envs).clone() if se.shape[0] == 1 else se.clone()
                )
            else:
                self.current_edge_ids[env_ids] = (
                    se[env_ids] if se.shape[0] == self.num_envs else se
                )
        else:
            self.current_edge_ids = torch.where(
                mask, torch.zeros_like(self.current_edge_ids), self.current_edge_ids
            )
        self.randomize_missions(mask)

    def _update_graph_mode(
        self, local_pos: torch.Tensor, go_signal: torch.Tensor | None = None
    ) -> None:
        """Continuous 3-Loop Graph FSM across J55 & J18 (8 directed edges, 24 C1 routes)."""
        try:
            from mdp.track_manager import get_track_manager
        except ImportError:
            from arcproLab.mdp.track_manager import get_track_manager

        tm = get_track_manager(device=self.device)
        graph = tm.ensure_graph_loaded()

        x = local_pos[:, 0]
        y = local_pos[:, 1]
        handoff_mask = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        wp_idx = tm.last_indices
        tm_routes = tm.last_route_ids

        # 1. Detect clean intersection exit & advance to outgoing directed edge
        if (
            wp_idx is not None
            and wp_idx.shape[0] == self.num_envs
            and tm_routes is not None
            and tm_routes.shape[0] == self.num_envs
        ):
            aligned = tm_routes == self.active_route_ids
            handoff_thresh = graph.route_handoff_idx[self.active_route_ids]
            r_max = graph.route_lengths[self.active_route_ids] - 1
            safe_wp_idx = torch.minimum(torch.clamp(wp_idx, min=0), r_max)
            closest_wp = graph.route_waypoints[self.active_route_ids, safe_wp_idx]
            wp_to_robot = local_pos[:, :2] - closest_wp[:, :2]
            wp_yaw = closest_wp[:, 2]
            normal_x, normal_y = torch.sin(wp_yaw), -torch.cos(wp_yaw)
            lat_err = wp_to_robot[:, 0] * normal_x + wp_to_robot[:, 1] * normal_y
            handoff_mask = (
                aligned & (wp_idx >= handoff_thresh) & (torch.abs(lat_err) <= 0.25)
            )

        if handoff_mask.any():
            next_edges = graph.route_next_edge[self.active_route_ids]
            self.current_edge_ids = torch.where(
                handoff_mask, next_edges, self.current_edge_ids
            )
            self.junction_completions = self.junction_completions + handoff_mask.long()
            self.just_exited = handoff_mask
            self.exit_correct = torch.where(
                handoff_mask,
                torch.ones_like(self.exit_correct),
                torch.zeros_like(self.exit_correct),
            )
            # Sample fresh turn_token for the NEXT intersection along the newly entered edge
            self.randomize_missions(handoff_mask)
            self.fsm_state = torch.where(
                handoff_mask,
                torch.full_like(self.fsm_state, self.CRUISING),
                self.fsm_state,
            )
        else:
            self.just_exited[:] = False
            self.exit_correct[:] = 0.0

        # 2. Emit turn_token ONLY in the destination intersection's tight pre-turn + traversal window
        # (Never fire 2m early inside a straight double-yellow chute or while exiting the origin junction!)
        in_jct_box = in_junction_55_box(x, y) | in_junction_18_box(x, y)
        if (
            wp_idx is not None
            and wp_idx.shape[0] == self.num_envs
            and tm_routes is not None
            and tm_routes.shape[0] == self.num_envs
        ):
            aligned_now = (tm_routes == self.active_route_ids) & (~handoff_mask)
            edge_end = graph.route_edge_end_idx[self.active_route_ids]
            conn_end = graph.route_connector_end_idx[self.active_route_ids]
            is_right_branch = self.active_branch_ids == 2
            if (
                go_signal is not None
                and isinstance(go_signal, torch.Tensor)
                and go_signal.numel() == self.num_envs
            ):
                is_red_hold = (
                    go_signal.to(device=self.device, dtype=torch.float32).view(-1)
                    <= 0.5
                )
            else:
                is_red_hold = torch.zeros(
                    self.num_envs, dtype=torch.bool, device=self.device
                )
            pre_turn_lead = torch.where(
                is_right_branch | is_red_hold,
                torch.full_like(edge_end, 65),
                torch.full_like(edge_end, 45),
            )
            near_dest_jct = (
                aligned_now
                & (wp_idx >= (edge_end - pre_turn_lead))
                & (wp_idx <= (conn_end + 15))
            )
            fallback_box = (~aligned_now) & (~handoff_mask) & in_jct_box
            in_inter_cmd = near_dest_jct | fallback_box
        else:
            in_inter_cmd = in_jct_box & (~handoff_mask)

        self.fsm_state = torch.where(
            in_inter_cmd,
            torch.full_like(self.fsm_state, self.COMMITTED),
            torch.full_like(self.fsm_state, self.CRUISING),
        )
        cmd_expanded = in_inter_cmd.unsqueeze(1).expand(-1, self.num_agents)
        self.turn_tokens = torch.where(
            cmd_expanded,
            self.mission_tokens,
            torch.zeros_like(self.mission_tokens),
        )
        self._in_inter_prev = in_inter_cmd.clone()

    def update(self, env):
        """Update internal navigation state and active branch/route routing based on track topology zones."""
        if not self.initialized:
            self._initialize_gates()

        try:
            robot = env.scene["robot"]
            env_origins = env.scene.env_origins
            local_pos = robot.data.root_pos_w[:, :2] - env_origins[:, :2]

            if self.is_graph_mode_active():
                go_sig = (
                    env.extras.get("go_signal")
                    if hasattr(env, "extras") and isinstance(env.extras, dict)
                    else None
                )
                self._update_graph_mode(local_pos, go_signal=go_sig)
            elif not self.is_multi_branch_active():
                tokens = torch.zeros(
                    (self.num_envs, self.num_agents), device=self.device
                )
                is_turning = in_any_corner(local_pos[:, 0:1], local_pos[:, 1:2])
                tokens = torch.where(is_turning, torch.full_like(tokens, -1.0), tokens)
                self.turn_tokens = tokens
                self.active_branch_ids[:] = 0
                self.just_exited[:] = False
            else:
                x = local_pos[:, 0]
                y = local_pos[:, 1]
                in_inter = in_multi_branch_intersection(x, y)
                in_non_inter_corner = in_bend_turn(x, y) & (~in_inter)

                entering = in_inter & (~self._in_inter_prev)
                exiting = (~in_inter) & self._in_inter_prev

                # Transition CRUISING -> COMMITTED on intersection entry and latch branch
                self.fsm_state = torch.where(
                    entering,
                    torch.full_like(self.fsm_state, self.COMMITTED),
                    self.fsm_state,
                )
                mission_b = self._tokens_to_branch_ids(self.mission_tokens[:, 0])
                self.active_branch_ids = torch.where(
                    entering | in_inter | self._branch_latched,
                    mission_b,
                    self.active_branch_ids,
                )
                self._branch_latched = self._branch_latched | entering | in_inter

                # Evaluate exit completion on intersection exit
                self.just_exited = exiting
                if exiting.any():
                    self.fsm_state = torch.where(
                        exiting,
                        torch.full_like(self.fsm_state, self.CRUISING),
                        self.fsm_state,
                    )
                    self.exit_correct = torch.where(
                        exiting,
                        torch.ones_like(self.exit_correct),
                        self.exit_correct,
                    )

                # Emit turn_token: mission_tokens inside intersection zones, -1.0 in non-intersection bend, 0.0 on straights
                inter_expanded = in_inter.unsqueeze(1).expand(-1, self.num_agents)
                bend_expanded = in_non_inter_corner.unsqueeze(1).expand(
                    -1, self.num_agents
                )
                tokens = torch.where(
                    inter_expanded,
                    self.mission_tokens,
                    torch.where(
                        bend_expanded,
                        torch.full_like(self.mission_tokens, -1.0),
                        torch.zeros_like(self.mission_tokens),
                    ),
                )
                self.turn_tokens = tokens
                self._in_inter_prev = in_inter.clone()
        except Exception:
            self.turn_tokens = torch.zeros(
                (self.num_envs, self.num_agents), device=self.device
            )

        self.go_signals[:] = 1.0

    def reset_multi_agent(
        self,
        env_ids: Optional[torch.Tensor],
        spawn_edge_ids_en: torch.Tensor,
        mission_tokens_en: Optional[torch.Tensor] = None,
    ) -> None:
        """Vectorized `(num_envs, num_agents)` reset for M007/M008 multi-agent 3-loop routing."""
        E, N = self.num_envs, self.num_agents
        if not hasattr(self, "agent_edge_ids") or self.agent_edge_ids.shape != (E, N):
            self.agent_edge_ids = torch.zeros((E, N), dtype=torch.long, device=self.device)
            self.agent_branch_ids = torch.zeros((E, N), dtype=torch.long, device=self.device)
            self.agent_route_ids = torch.zeros((E, N), dtype=torch.long, device=self.device)
            self.agent_junction_completions = torch.zeros(
                (E, N), dtype=torch.long, device=self.device
            )
            self.agent_just_exited = torch.zeros(
                (E, N), dtype=torch.bool, device=self.device
            )
        ids = (
            torch.arange(E, device=self.device, dtype=torch.long)
            if env_ids is None
            else env_ids.to(device=self.device, dtype=torch.long).view(-1)
        )
        se = spawn_edge_ids_en.to(device=self.device, dtype=torch.long).clamp(0, 7)
        self.agent_edge_ids[ids] = se[ids] if se.shape[0] == E else se
        if mission_tokens_en is not None:
            mt = mission_tokens_en.to(device=self.device, dtype=torch.float32)
            self.mission_tokens[ids] = mt[ids] if mt.shape[0] == E else mt
        else:
            idx = torch.randint(
                0, self.allowed_tokens.numel(), (ids.numel(), N), device=self.device
            )
            self.mission_tokens[ids] = self.allowed_tokens[idx]
        self.agent_branch_ids[ids] = self._tokens_to_branch_ids(
            self.mission_tokens[ids].reshape(-1)
        ).view(-1, N)
        self.agent_route_ids[ids] = (
            self.agent_edge_ids[ids] * 3 + self.agent_branch_ids[ids]
        )
        self.agent_junction_completions[ids] = 0
        self.agent_just_exited[ids] = False
        self.turn_tokens[ids] = 0.0
        self.go_signals[ids] = 1.0
        if N == 1:
            self.current_edge_ids[ids] = self.agent_edge_ids[ids, 0]
            self.active_branch_ids[ids] = self.agent_branch_ids[ids, 0]
            self.active_route_ids[ids] = self.agent_route_ids[ids, 0]
            self.junction_completions[ids] = 0
            self.just_exited[ids] = False

    def update_multi_agent(
        self,
        local_pos_en2: torch.Tensor,
        wp_idx_en: torch.Tensor,
        go_signals_en: Optional[torch.Tensor] = None,
    ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """Vectorized `(num_envs, num_agents)` 3-loop graph FSM step for M007/M008 MARL.

        Returns `(turn_tokens_en, agent_route_ids_en, agent_just_exited_en)`.
        """
        try:
            from mdp.track_graph import load_three_loop_graph
        except ImportError:
            from arcproLab.mdp.track_graph import load_three_loop_graph

        E, N = self.num_envs, self.num_agents
        if not hasattr(self, "agent_edge_ids") or self.agent_edge_ids.shape != (E, N):
            self.reset_multi_agent(
                None, torch.zeros((E, N), dtype=torch.long, device=self.device)
            )

        graph = load_three_loop_graph(device=self.device)
        pos_f = local_pos_en2.to(device=self.device, dtype=torch.float32).view(E, N, 2)
        wp_f = wp_idx_en.to(device=self.device, dtype=torch.long).view(E, N)
        rids = self.agent_route_ids.clamp(0, graph.route_waypoints.shape[0] - 1)

        handoff_thresh = graph.route_handoff_idx[rids]
        r_max = graph.route_lengths[rids] - 1
        safe_wp = torch.minimum(torch.clamp(wp_f, min=0), r_max)
        closest = graph.route_waypoints[rids, safe_wp]  # (E, N, 3)
        delta_xy = pos_f - closest[..., :2]
        wp_yaw = closest[..., 2]
        lat_err = delta_xy[..., 0] * torch.sin(wp_yaw) - delta_xy[..., 1] * torch.cos(
            wp_yaw
        )
        handoff = (wp_f >= handoff_thresh) & (lat_err.abs() <= 0.25)

        if bool(handoff.any().item()):
            next_e = graph.route_next_edge[rids]
            self.agent_edge_ids = torch.where(handoff, next_e, self.agent_edge_ids)
            self.agent_junction_completions = (
                self.agent_junction_completions + handoff.long()
            )
            rand_idx = torch.randint(
                0, self.allowed_tokens.numel(), (E, N), device=self.device
            )
            fresh_tok = self.allowed_tokens[rand_idx]
            self.mission_tokens = torch.where(handoff, fresh_tok, self.mission_tokens)
            self.agent_branch_ids = self._tokens_to_branch_ids(
                self.mission_tokens.reshape(-1)
            ).view(E, N)
            self.agent_route_ids = self.agent_edge_ids * 3 + self.agent_branch_ids
        self.agent_just_exited = handoff

        rids_now = self.agent_route_ids.clamp(0, graph.route_waypoints.shape[0] - 1)
        edge_end = graph.route_edge_end_idx[rids_now]
        conn_end = graph.route_connector_end_idx[rids_now]
        is_right = self.agent_branch_ids == 2
        if go_signals_en is not None:
            is_red = go_signals_en.to(device=self.device, dtype=torch.float32).view(E, N) <= 0.5
            self.go_signals = go_signals_en.to(device=self.device, dtype=torch.float32).view(E, N)
        else:
            is_red = torch.zeros((E, N), dtype=torch.bool, device=self.device)
        pre_lead = torch.where(
            is_right | is_red, torch.full_like(edge_end, 65), torch.full_like(edge_end, 45)
        )
        in_cmd = (
            (~handoff)
            & (wp_f >= (edge_end - pre_lead))
            & (wp_f <= (conn_end + 15))
        )
        self.turn_tokens = torch.where(
            in_cmd, self.mission_tokens, torch.zeros_like(self.mission_tokens)
        )
        if N == 1:
            self.current_edge_ids = self.agent_edge_ids[:, 0]
            self.active_branch_ids = self.agent_branch_ids[:, 0]
            self.active_route_ids = self.agent_route_ids[:, 0]
            self.junction_completions = self.agent_junction_completions[:, 0]
            self.just_exited = self.agent_just_exited[:, 0]
        return self.turn_tokens, self.agent_route_ids, self.agent_just_exited

    def get_nav_commands(self):
        """Returns (turn_tokens, go_signals) as tensors of shape (B, N)."""
        return self.turn_tokens, self.go_signals


_ROAD_MANAGER = None


def get_road_manager(num_envs: int = 1, num_agents: int = 1, device: str = "cuda:0"):
    global _ROAD_MANAGER
    if (
        _ROAD_MANAGER is None
        or _ROAD_MANAGER.num_envs != num_envs
        or _ROAD_MANAGER.num_agents != num_agents
        or str(_ROAD_MANAGER.device) != str(device)
    ):
        _ROAD_MANAGER = RoadManager(num_envs, num_agents, device=device)
    return _ROAD_MANAGER


import sys as _sys  # noqa: E402

_sys.modules.setdefault("mdp.road_manager", _sys.modules[__name__])
_sys.modules.setdefault("arcproLab.mdp.road_manager", _sys.modules[__name__])
