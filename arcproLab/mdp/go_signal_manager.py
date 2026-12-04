"""Go-signal manager — per-env stop-bar state machine.

Runs the VisualStopLineDetector on each env's camera frame every step and
maintains a 3-state FSM per env:

    APPROACH:
        Normal driving. go_signal = 1.
        Transition: bar detected with distance < stop_distance_threshold
            → STOP, set go_signal = 0, reset dwell_counter.

    STOP:
        Dwelling at the bar. go_signal = 0 (action gate forces brake).
        Transition: dwell_counter reaches dwell_steps
            → DEPART, set go_signal = 1.

    DEPART:
        Driving through the intersection. go_signal = 1.
        We do NOT immediately go back to APPROACH because the just-crossed
        bar would re-trigger STOP. Wait until detector reports no bar for
        `depart_clear_steps` consecutive steps, then return to APPROACH.

The go_signal is published to `env.extras["go_signal"]` (shape (N,),
float32, 0.0/1.0). The telemetry observation reads it into slot 1; the
action term reads it to gate throttle (T3.3).

The detector itself is privileged from a *sim* standpoint (it sees the
sim render) but represents the deployment-realistic perception path:
exactly the same module will run on the real D435i camera stream. So
unlike lat_err/head_err (oracle geometric truth, PVP-masked from the
policy), go_signal IS shown to the policy — the deploy stack will
synthesize it the same way.
"""

from __future__ import annotations

import enum
import math
import os
import sys
from typing import Any, Dict, Optional

import torch

_POLICY_STACK_DIR = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "policy_stack")
)
if _POLICY_STACK_DIR not in sys.path:
    sys.path.insert(0, _POLICY_STACK_DIR)

try:
    from arcproLab.policy_stack.agent.stop_line_detector import (
        StopLineDetectionContext,
        StopLineDetectorConfig,
        VisualStopLineDetector,
    )
except ImportError:
    from policy_stack.agent.stop_line_detector import (
        StopLineDetectionContext,
        StopLineDetectorConfig,
        VisualStopLineDetector,
    )


def _parse_enable_go_signal_env() -> bool:
    """Return True iff ARCPRO_ENABLE_GO_SIGNAL is set to a truthy value."""
    return os.environ.get("ARCPRO_ENABLE_GO_SIGNAL", "0").strip().lower() in (
        "1",
        "true",
        "yes",
        "on",
    )


def _parse_intersection_server_env() -> bool:
    """Return True iff ARCPRO_INTERSECTION_SERVER is set to a truthy value (Phase 03)."""
    return os.environ.get("ARCPRO_INTERSECTION_SERVER", "0").strip().lower() in (
        "1",
        "true",
        "yes",
        "on",
    )


def _parse_dwell_range_env(
    default_min: int = 40, default_max: int = 150
) -> tuple[int, int]:
    """Parse ARCPRO_STOP_DWELL_RANGE ('min,max') or single ARCPRO_STOP_DWELL_STEPS."""
    raw_single = os.environ.get("ARCPRO_STOP_DWELL_STEPS", "").strip()
    if raw_single:
        try:
            val = int(raw_single)
            if val > 0:
                return (val, val)
        except ValueError:
            pass
    raw_range = os.environ.get("ARCPRO_STOP_DWELL_RANGE", "").strip()
    if raw_range:
        sep = "," if "," in raw_range else "-"
        parts = [p.strip() for p in raw_range.split(sep) if p.strip()]
        if len(parts) == 2:
            try:
                lo, hi = int(parts[0]), int(parts[1])
                if lo > 0 and hi >= lo:
                    return (lo, hi)
            except ValueError:
                pass
    return (default_min, default_max)


def _parse_stop_prob_env(default: float = 0.75) -> float:
    """Parse ARCPRO_STOP_PROB in [0.0, 1.0] (default 0.75: 75% red stop, 25% green wave)."""
    raw = os.environ.get("ARCPRO_STOP_PROB", "").strip()
    if raw:
        try:
            val = float(raw)
            return max(0.0, min(1.0, val))
        except ValueError:
            pass
    return default


def _parse_unarbitrated_prob_env(default: float = 0.0) -> float:
    """Parse ARCPRO_UNARBITRATED_PROB in [0.0, 1.0] (default 0.0: 100% V2I server/stop-bar arbitrated)."""
    raw = os.environ.get("ARCPRO_UNARBITRATED_PROB", "").strip()
    if raw:
        try:
            val = float(raw)
            return max(0.0, min(1.0, val))
        except ValueError:
            pass
    return default


def default_arcpro_detector_config() -> StopLineDetectorConfig:
    """Calibrated StopLineDetectorConfig matching ARCProSceneCfg.tiled_camera (115 deg HFOV, 15 deg pitch)."""
    return StopLineDetectorConfig(
        img_width=224,
        img_height=224,
        horizontal_aperture=6.06,
        focal_length=1.93,
        camera_height_m=0.18,
        camera_pitch_rad=2.0
        * math.atan2(0.1305, 0.9914),  # 0.261759 rad (15.0 deg downward)
        roi_top_ratio=0.45,  # row 100 (below horizon row 92.9; covers d_cam in [0.06m, 1.80m])
        white_threshold=200,
        min_line_width_px=32,  # 0.407m lane spans 35.4px at d=0.80m, 54.8px at d=0.50m, 60.3px at d=0.45m
        max_line_thickness_px=40,  # 4.4cm bar spans 2.4px at d=0.45m up to 37.9px at d=0.08m
        min_fraction=0.15,  # 33.6px / 224px (0.407m lane is 0.158 of width at d=0.80m, 0.269 at d=0.45m)
        min_confidence=0.3,
    )


class _State(enum.IntEnum):
    APPROACH = 0
    STOP = 1
    DEPART = 2


def _extract_ctx_en(
    ctx: Dict[str, Any],
    key: str,
    num_envs: int,
    num_agents: int,
    cols: Optional[int] = None,
) -> Any:
    """Extract a (E, N, ...) or (E*N, ...) context tensor as nested Python lists on CPU."""
    val = ctx.get(key)
    if not isinstance(val, torch.Tensor):
        return None
    t = val.detach().cpu()
    if cols is not None:
        if t.ndim == 3:
            t = t[:, :, :cols]
        elif t.ndim == 2 and t.shape[0] == num_envs * num_agents:
            t = t[:, :cols].view(num_envs, num_agents, cols)
        elif t.ndim == 2 and t.shape[0] == num_envs:
            t = t[:, :cols].unsqueeze(1).expand(num_envs, num_agents, cols)
    else:
        if t.ndim == 1 and t.numel() == num_envs * num_agents:
            t = t.view(num_envs, num_agents)
        elif t.ndim == 1 and t.numel() == num_envs:
            t = t.view(num_envs, 1).expand(num_envs, num_agents)
    return t.tolist()


class GoSignalManager:
    """Per-env (or per-env x N-agent) stop-bar FSM driven by VisualStopLineDetector and optional IntersectionAdapter."""

    def __init__(
        self,
        num_envs: int,
        device: str,
        detector_config: Optional[StopLineDetectorConfig] = None,
        stop_distance_threshold: float = 0.45,
        dwell_steps: Optional[int] = None,
        dwell_range: Optional[tuple[int, int]] = None,
        stop_prob: Optional[float] = None,
        depart_clear_steps: int = 15,
        enabled: Optional[bool] = None,
        use_server: Optional[bool] = None,
        adapter: Optional[Any] = None,
        num_agents: int = 1,
        unarbitrated_prob: Optional[float] = None,
    ):
        self.num_envs = int(num_envs)
        self.num_agents = int(num_agents)
        if self.num_agents < 1:
            raise ValueError(f"num_agents must be >= 1, got {num_agents}")
        self.device = device
        detector_config = detector_config or default_arcpro_detector_config()
        self.detector = VisualStopLineDetector(detector_config)
        self.stop_distance_threshold = stop_distance_threshold
        self._explicit_dwell: bool = (dwell_steps is not None) or bool(
            os.environ.get("ARCPRO_STOP_DWELL_STEPS", "").strip()
        )
        if dwell_steps is not None:
            self.dwell_steps = int(dwell_steps)
            self.dwell_min = self.dwell_steps
            self.dwell_max = self.dwell_steps
            self.stop_prob = float(stop_prob) if stop_prob is not None else 1.0
        else:
            d_min, d_max = (
                dwell_range
                if dwell_range is not None
                else _parse_dwell_range_env(40, 150)
            )
            self.dwell_min = int(d_min)
            self.dwell_max = int(max(d_min, d_max))
            self.dwell_steps = self.dwell_min
            self.stop_prob = (
                float(stop_prob)
                if stop_prob is not None
                else _parse_stop_prob_env(0.75)
            )
        self.depart_clear_steps = depart_clear_steps
        self._explicit_enabled: Optional[bool] = enabled
        self._enabled: bool = bool(enabled) if enabled is not None else True
        self._explicit_use_server: Optional[bool] = use_server
        self._use_server: bool = (
            bool(use_server) if use_server is not None else (adapter is not None)
        )
        self.adapter: Optional[Any] = adapter
        if self.num_agents > 1 and self.adapter is not None:
            self.adapter.virtual_traffic_enabled = False

        self._explicit_unarbitrated_prob: Optional[float] = (
            max(0.0, min(1.0, float(unarbitrated_prob)))
            if unarbitrated_prob is not None
            else None
        )
        self.unarbitrated_prob: float = (
            self._explicit_unarbitrated_prob
            if self._explicit_unarbitrated_prob is not None
            else _parse_unarbitrated_prob_env(0.0)
        )

        state_shape = (
            (self.num_envs,)
            if self.num_agents == 1
            else (self.num_envs, self.num_agents)
        )
        self.state = torch.zeros(state_shape, dtype=torch.long, device=device)
        self.dwell_counter = torch.zeros(state_shape, dtype=torch.long, device=device)
        self.target_dwell_steps = torch.full(
            state_shape, self.dwell_steps, dtype=torch.long, device=device
        )
        self.depart_clear_counter = torch.zeros(
            state_shape, dtype=torch.long, device=device
        )
        self.last_distance = torch.full(
            state_shape, float("nan"), dtype=torch.float32, device=device
        )
        self.last_detected = torch.zeros(state_shape, dtype=torch.bool, device=device)
        self._stopped_in_zone = torch.zeros(state_shape, dtype=torch.bool, device=device)
        self.go_signal = torch.ones(state_shape, dtype=torch.float32, device=device)
        self._server_prev_active = torch.zeros(
            state_shape, dtype=torch.bool, device=device
        )
        self.unarbitrated_mask = torch.zeros(
            self.num_envs, dtype=torch.bool, device=device
        )
        if self.unarbitrated_prob > 0.0:
            self._sample_unarbitrated_mask(
                torch.arange(self.num_envs, dtype=torch.long, device=device)
            )

    def _sample_unarbitrated_mask(self, env_ids: torch.Tensor) -> None:
        if env_ids.numel() == 0:
            return
        if self.unarbitrated_prob <= 0.0:
            self.unarbitrated_mask[env_ids] = False
        elif self.unarbitrated_prob >= 1.0:
            self.unarbitrated_mask[env_ids] = True
        else:
            self.unarbitrated_mask[env_ids] = (
                torch.rand(env_ids.numel(), device=self.device)
                < self.unarbitrated_prob
            )

    def set_unarbitrated_prob(
        self, prob: Optional[float], resample: bool = False
    ) -> None:
        """Set per-episode unarbitrated mode probability (Pure-Camera mode, go_signal=1.0)."""
        self._explicit_unarbitrated_prob = (
            max(0.0, min(1.0, float(prob))) if prob is not None else None
        )
        self.unarbitrated_prob = (
            self._explicit_unarbitrated_prob
            if self._explicit_unarbitrated_prob is not None
            else _parse_unarbitrated_prob_env(0.0)
        )
        if resample:
            self._sample_unarbitrated_mask(
                torch.arange(self.num_envs, dtype=torch.long, device=self.device)
            )

    def set_unarbitrated_mask(self, mask: torch.Tensor) -> None:
        """Explicitly set per-env unarbitrated mask (num_envs,) and force go_signal=1.0 for those envs."""
        m = mask.to(device=self.device, dtype=torch.bool).view(self.num_envs)
        self.unarbitrated_mask = m
        if bool(m.any().item()):
            if self.num_agents == 1:
                self.go_signal = torch.where(
                    m, torch.ones_like(self.go_signal), self.go_signal
                )
            else:
                m_en = m.unsqueeze(1).expand(self.num_envs, self.num_agents)
                self.go_signal = torch.where(
                    m_en, torch.ones_like(self.go_signal), self.go_signal
                )

    def is_enabled(self) -> bool:
        """Return True when the visual stop-line FSM or Phase 03 server arbiter is active."""
        if self._explicit_enabled is not None:
            return self._enabled
        return self._enabled or self._use_server

    def is_server_mode(self) -> bool:
        """Return True when Phase 03 IntersectionAdapter closed-loop arbitration is active."""
        return self.is_enabled() and self._use_server

    def set_server_mode(
        self, enabled: Optional[bool], adapter: Optional[Any] = None
    ) -> None:
        """Enable/disable Phase 03 IntersectionAdapter composition (None syncs from env)."""
        self._explicit_use_server = enabled
        self._use_server = (
            bool(enabled) if enabled is not None else _parse_intersection_server_env()
        )
        if adapter is not None:
            self.adapter = adapter
            if self.num_agents > 1:
                self.adapter.virtual_traffic_enabled = False

    def _get_or_create_adapter(self) -> Any:
        if self.adapter is None:
            try:
                from mdp.intersection_adapter import get_intersection_adapter
            except ImportError:
                from arcproLab.mdp.intersection_adapter import get_intersection_adapter
            self.adapter = get_intersection_adapter(
                num_envs=self.num_envs,
                device=self.device,
                num_agents=self.num_agents,
            )
        if self.num_agents > 1:
            self.adapter.virtual_traffic_enabled = False
        return self.adapter

    def set_enabled(self, enabled: Optional[bool]) -> None:
        """Explicitly enable/disable the FSM (or pass None to sync from env vars)."""
        self._explicit_enabled = enabled
        self._enabled = (
            bool(enabled) if enabled is not None else _parse_enable_go_signal_env()
        )
        if enabled is None and self._explicit_use_server is None:
            self._use_server = _parse_intersection_server_env()
        if not self.is_enabled():
            self.state.fill_(int(_State.APPROACH))
            self.dwell_counter.zero_()
            self.target_dwell_steps.fill_(self.dwell_steps)
            self.depart_clear_counter.zero_()
            self.last_distance.fill_(float("nan"))
            self.last_detected.fill_(False)
            self._stopped_in_zone.fill_(False)
            self._server_prev_active.fill_(False)
            self.go_signal.fill_(1.0)
            if self.adapter is not None:
                self.adapter.reset(range(self.num_envs))

    def reset(self, env_ids: Any) -> None:
        """Zero out FSM state, resample unarbitrated_mask, and clear server reservations for env_ids."""
        if env_ids is None:
            ids = torch.arange(self.num_envs, dtype=torch.long, device=self.device)
        elif isinstance(env_ids, torch.Tensor):
            ids = env_ids.to(device=self.device, dtype=torch.long).view(-1)
        else:
            ids = torch.tensor(list(env_ids), dtype=torch.long, device=self.device)
        if ids.numel() == 0:
            return
        self.state[ids] = int(_State.APPROACH)
        self.dwell_counter[ids] = 0
        self.target_dwell_steps[ids] = self.dwell_steps
        self.depart_clear_counter[ids] = 0
        self.last_distance[ids] = float("nan")
        self.last_detected[ids] = False
        self._stopped_in_zone[ids] = False
        self._server_prev_active[ids] = False
        self.go_signal[ids] = 1.0
        self._sample_unarbitrated_mask(ids)
        if self.adapter is not None:
            self.adapter.reset(ids)

    def _run_detector_masked(
        self,
        images: torch.Tensor,
        needs_vision: torch.Tensor,
        detected_t: torch.Tensor,
        dist_t: torch.Tensor,
    ) -> None:
        """Run VisualStopLineDetector strictly on elements where needs_vision is True."""
        active_coords = torch.nonzero(needs_vision, as_tuple=False)
        if active_coords.shape[0] == 0:
            return
        if needs_vision.ndim == 1:
            idx = active_coords[:, 0]
            imgs_cpu = images[idx].detach().cpu().numpy()
        else:
            e_idx = active_coords[:, 0]
            a_idx = active_coords[:, 1]
            imgs_en = (
                images.view(self.num_envs, self.num_agents, *images.shape[1:])
                if images.ndim == 4
                else images
            )
            imgs_cpu = imgs_en[e_idx, a_idx].detach().cpu().numpy()

        det_list = []
        dist_list = []
        for k in range(imgs_cpu.shape[0]):
            result = self.detector.detect(
                StopLineDetectionContext(image=imgs_cpu[k], active=True)
            )
            det_list.append(bool(result.detected))
            dist_list.append(float(result.distance_m))
        det_vals = torch.tensor(det_list, dtype=torch.bool, device=self.device)
        dist_vals = torch.tensor(dist_list, dtype=torch.float32, device=self.device)
        if needs_vision.ndim == 1:
            idx = active_coords[:, 0]
            detected_t[idx] = det_vals
            dist_t[idx] = dist_vals
        else:
            e_idx = active_coords[:, 0]
            a_idx = active_coords[:, 1]
            detected_t[e_idx, a_idx] = det_vals
            dist_t[e_idx, a_idx] = dist_vals

    def _sample_trigger_stop(
        self,
        candidate_stop: torch.Tensor,
        unarb_mask: Optional[torch.Tensor] = None,
    ) -> torch.Tensor:
        if self.stop_prob >= 1.0:
            trig = candidate_stop
        elif self.stop_prob <= 0.0:
            trig = torch.zeros_like(candidate_stop)
        else:
            rand_u = torch.rand(candidate_stop.shape, device=self.device)
            trig = candidate_stop & (rand_u < self.stop_prob)
        return trig & (~unarb_mask) if unarb_mask is not None else trig

    def _apply_fsm_transitions(
        self,
        is_stop: torch.Tensor,
        is_depart: torch.Tensor,
        detected_t: torch.Tensor,
        dist_t: torch.Tensor,
        trigger_stop: torch.Tensor,
        server_mode: bool,
        server_go: Optional[torch.Tensor],
        unarb_mask: Optional[torch.Tensor] = None,
    ) -> torch.Tensor:
        if bool(trigger_stop.any().item()):
            if server_mode and not self._explicit_dwell:
                sampled_dwell = torch.ones_like(self.target_dwell_steps)
            elif self.dwell_max > self.dwell_min:
                sampled_dwell = torch.randint(
                    self.dwell_min,
                    self.dwell_max + 1,
                    self.target_dwell_steps.shape,
                    dtype=torch.long,
                    device=self.device,
                )
            else:
                sampled_dwell = torch.full_like(self.target_dwell_steps, self.dwell_min)
            self.target_dwell_steps = torch.where(
                trigger_stop, sampled_dwell, self.target_dwell_steps
            )

        next_dwell = self.dwell_counter + 1
        finish_stop = is_stop & (next_dwell >= self.target_dwell_steps)
        if server_go is not None:
            finish_stop = finish_stop & (server_go >= 0.5)
        stay_stop = is_stop & (~finish_stop)

        next_clear = torch.where(
            detected_t,
            torch.zeros_like(self.depart_clear_counter),
            self.depart_clear_counter + 1,
        )
        finish_depart = (
            is_depart & (~detected_t) & (next_clear >= self.depart_clear_steps)
        )

        new_state = self.state.clone()
        new_state = torch.where(
            trigger_stop, torch.full_like(new_state, int(_State.STOP)), new_state
        )
        new_state = torch.where(
            finish_stop, torch.full_like(new_state, int(_State.DEPART)), new_state
        )
        new_state = torch.where(
            finish_depart, torch.full_like(new_state, int(_State.APPROACH)), new_state
        )
        self.state = new_state

        self.dwell_counter = torch.where(
            trigger_stop,
            torch.zeros_like(self.dwell_counter),
            torch.where(is_stop, next_dwell, self.dwell_counter),
        )
        self.depart_clear_counter = torch.where(
            finish_stop,
            torch.zeros_like(self.depart_clear_counter),
            torch.where(
                is_depart,
                torch.where(finish_depart, torch.zeros_like(next_clear), next_clear),
                self.depart_clear_counter,
            ),
        )

        is_red = trigger_stop | stay_stop
        self.go_signal = torch.where(
            is_red,
            torch.zeros_like(self.go_signal),
            torch.ones_like(self.go_signal),
        )
        if unarb_mask is not None and bool(unarb_mask.any().item()):
            self.state = torch.where(
                unarb_mask,
                torch.full_like(self.state, int(_State.APPROACH)),
                self.state,
            )
            self.dwell_counter = torch.where(
                unarb_mask, torch.zeros_like(self.dwell_counter), self.dwell_counter
            )
            self.depart_clear_counter = torch.where(
                unarb_mask,
                torch.zeros_like(self.depart_clear_counter),
                self.depart_clear_counter,
            )
            self._stopped_in_zone = self._stopped_in_zone & (~unarb_mask)
            self.go_signal = torch.where(
                unarb_mask, torch.ones_like(self.go_signal), self.go_signal
            )

        self.last_distance = dist_t
        self.last_detected = detected_t
        return self.go_signal

    def update(
        self,
        images: Optional[torch.Tensor],
        active_mask: Optional[torch.Tensor] = None,
        server_context: Optional[Dict[str, Any]] = None,
    ) -> torch.Tensor:
        """Run detector + vectorized FSM step (dispatches to update_multi_agent when num_agents > 1)."""
        if self.num_agents > 1:
            return self.update_multi_agent(
                images=images, active_mask=active_mask, server_context=server_context
            )

        server_mode = self.is_server_mode()
        if not self.is_enabled() or (images is None and not server_mode):
            return self.go_signal

        if active_mask is not None:
            active_mask = active_mask.to(device=self.device, dtype=torch.bool).view(
                self.num_envs
            )
            self._stopped_in_zone = self._stopped_in_zone & active_mask
            effective_active = active_mask & (~self._stopped_in_zone)
        else:
            effective_active = torch.ones(
                self.num_envs, dtype=torch.bool, device=self.device
            )

        has_unarb = bool(self.unarbitrated_mask.any().item())
        if has_unarb:
            effective_active = effective_active & (~self.unarbitrated_mask)

        is_approach = self.state == int(_State.APPROACH)
        is_stop = self.state == int(_State.STOP)
        is_depart = self.state == int(_State.DEPART)

        needs_vision = effective_active & (is_approach | is_depart)
        detected_t = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        dist_t = torch.full(
            (self.num_envs,), float("nan"), dtype=torch.float32, device=self.device
        )

        if images is not None and bool(needs_vision.any().item()):
            self._run_detector_masked(images, needs_vision, detected_t, dist_t)
        elif images is None and server_mode and server_context is not None:
            sb_mask = server_context.get("stop_bar_mask")
            if isinstance(sb_mask, torch.Tensor):
                detected_t = (
                    sb_mask.to(device=self.device, dtype=torch.bool).view(self.num_envs)
                    & effective_active
                )
                dist_t = torch.where(detected_t, torch.full_like(dist_t, 0.25), dist_t)

        candidate_stop = (
            is_approach
            & effective_active
            & detected_t
            & (dist_t < self.stop_distance_threshold)
        )

        if server_mode:
            adapter = self._get_or_create_adapter()
            srv_active = (
                active_mask & (~self.unarbitrated_mask)
                if active_mask is not None
                else (~self.unarbitrated_mask)
                if has_unarb
                else active_mask
            )
            server_go = adapter.step_from_context(
                active_mask=srv_active,
                is_stop=is_stop,
                candidate_stop=candidate_stop,
                context=server_context,
            )
            trigger_stop = candidate_stop & (server_go < 0.5)
        else:
            server_go = None
            trigger_stop = self._sample_trigger_stop(
                candidate_stop, self.unarbitrated_mask if has_unarb else None
            )

        if active_mask is not None:
            # Latch _stopped_in_zone on candidate_stop (both red stop AND green wave pass-through)
            # so a green-wave pass-through does not re-roll or re-trigger on the next frame.
            self._stopped_in_zone = (
                self._stopped_in_zone | candidate_stop
            ) & active_mask

        return self._apply_fsm_transitions(
            is_stop=is_stop,
            is_depart=is_depart,
            detected_t=detected_t,
            dist_t=dist_t,
            trigger_stop=trigger_stop,
            server_mode=server_mode,
            server_go=server_go,
            unarb_mask=self.unarbitrated_mask if has_unarb else None,
        )

    def update_multi_agent(
        self,
        images: Optional[torch.Tensor] = None,
        active_mask: Optional[torch.Tensor] = None,
        server_context: Optional[Dict[str, Any]] = None,
    ) -> torch.Tensor:
        """Run multi-agent (E, N) detector + FSM + live IntersectionAdapter.step_multi_agent()."""
        E, N = self.num_envs, self.num_agents
        server_mode = self.is_server_mode()
        unarb_e = self.unarbitrated_mask
        unarb_en = unarb_e.unsqueeze(1).expand(E, N)

        if not self.is_enabled() or (images is None and not server_mode):
            if bool(unarb_e.any().item()):
                self.go_signal = torch.where(
                    unarb_en, torch.ones_like(self.go_signal), self.go_signal
                )
            return self.go_signal

        if active_mask is not None:
            active_t = active_mask.to(device=self.device, dtype=torch.bool).view(E, N)
            self._stopped_in_zone = self._stopped_in_zone & active_t & (~unarb_en)
            effective_active = active_t & (~self._stopped_in_zone) & (~unarb_en)
        else:
            active_t = torch.ones((E, N), dtype=torch.bool, device=self.device)
            effective_active = ~unarb_en

        is_approach = self.state == int(_State.APPROACH)
        is_stop = self.state == int(_State.STOP)
        is_depart = self.state == int(_State.DEPART)

        needs_vision = effective_active & (is_approach | is_depart)
        detected_t = torch.zeros((E, N), dtype=torch.bool, device=self.device)
        dist_t = torch.full((E, N), float("nan"), dtype=torch.float32, device=self.device)

        if images is not None and bool(needs_vision.any().item()):
            if images.ndim == 4 and images.shape[0] != E * N:
                raise ValueError(
                    f"Expected 4D images batch {E * N} (= E*N), got {images.shape[0]}"
                )
            self._run_detector_masked(images, needs_vision, detected_t, dist_t)
        elif images is None and server_mode:
            sb_mask = (
                server_context.get("stop_bar_mask")
                if server_context is not None
                else None
            )
            if isinstance(sb_mask, torch.Tensor):
                detected_t = (
                    sb_mask.to(device=self.device, dtype=torch.bool).view(E, N)
                    & effective_active
                )
            else:
                detected_t = effective_active & is_approach
            dist_t = torch.where(detected_t, torch.full_like(dist_t, 0.25), dist_t)

        candidate_stop = (
            is_approach
            & effective_active
            & detected_t
            & (dist_t < self.stop_distance_threshold)
        )

        if server_mode:
            adapter = self._get_or_create_adapter()
            ctx = server_context or {}
            srv_act_raw = ctx.get("server_active_mask")
            server_active_t = (
                srv_act_raw.to(device=self.device, dtype=torch.bool).view(E, N)
                if isinstance(srv_act_raw, torch.Tensor)
                else active_t
            )
            ex_raw = ctx.get("just_exited")
            exited_t = (
                ex_raw.to(device=self.device, dtype=torch.bool).view(E, N)
                if isinstance(ex_raw, torch.Tensor)
                else torch.zeros((E, N), dtype=torch.bool, device=self.device)
            )
            clear_unarb = unarb_e & self._server_prev_active.any(dim=1)
            if bool(clear_unarb.any().item()):
                adapter.reset(torch.nonzero(clear_unarb, as_tuple=False).view(-1))
                self._server_prev_active[clear_unarb] = False

            env_needs_server = (~unarb_e) & (
                server_active_t.any(dim=1)
                | self._server_prev_active.any(dim=1)
                | is_stop.any(dim=1)
                | exited_t.any(dim=1)
            )
            server_go = torch.ones((E, N), dtype=torch.float32, device=self.device)

            if bool(env_needs_server.any().item()):
                work_envs = (
                    torch.nonzero(env_needs_server, as_tuple=False)
                    .view(-1)
                    .cpu()
                    .tolist()
                )
                srv_act_cpu = (server_active_t | is_stop).cpu().tolist()
                exit_cpu = exited_t.cpu().tolist()
                pos_cpu = _extract_ctx_en(ctx, "local_pos", E, N, cols=2)
                yaw_cpu = _extract_ctx_en(ctx, "yaw", E, N)
                spd_cpu = _extract_ctx_en(ctx, "speed", E, N)
                edge_cpu = _extract_ctx_en(ctx, "edge_ids", E, N)
                tok_cpu = _extract_ctx_en(ctx, "mission_tokens", E, N)
                aids_opt = ctx.get("agent_ids")

                for e in work_envs:
                    agent_states = []
                    aids_e = []
                    for i in range(N):
                        aid = (
                            str(aids_opt[e][i])
                            if aids_opt is not None
                            else f"ego_{i}"
                        )
                        aids_e.append(aid)
                        is_act = bool(srv_act_cpu[e][i]) and not bool(exit_cpu[e][i])
                        if not is_act:
                            agent_states.append({"agent_id": aid, "active": False})
                            continue
                        pos_xy = (
                            (float(pos_cpu[e][i][0]), float(pos_cpu[e][i][1]))
                            if pos_cpu is not None
                            else (-15.9710, -6.8750)
                        )
                        st: Dict[str, Any] = {
                            "agent_id": aid,
                            "active": True,
                            "position": pos_xy,
                            "mission_token": (
                                float(tok_cpu[e][i]) if tok_cpu is not None else 0.0
                            ),
                            "speed": (
                                float(spd_cpu[e][i]) if spd_cpu is not None else 0.0
                            ),
                        }
                        if edge_cpu is not None:
                            st["edge_id"] = int(edge_cpu[e][i])
                        if yaw_cpu is not None:
                            st["yaw"] = float(yaw_cpu[e][i])
                        agent_states.append(st)

                    go_map = adapter.step_multi_agent(env_id=e, agent_states=agent_states)
                    for i, aid in enumerate(aids_e):
                        server_go[e, i] = float(go_map.get(aid, 1.0))

            self._server_prev_active = (
                (server_active_t | is_stop) & (~exited_t) & (~unarb_en)
            )
            trigger_stop = candidate_stop & (server_go < 0.5) & (~unarb_en)
        else:
            server_go = None
            trigger_stop = self._sample_trigger_stop(candidate_stop, unarb_en)

        if active_mask is not None:
            self._stopped_in_zone = (
                (self._stopped_in_zone | candidate_stop) & active_t & (~unarb_en)
            )

        return self._apply_fsm_transitions(
            is_stop=is_stop,
            is_depart=is_depart,
            detected_t=detected_t,
            dist_t=dist_t,
            trigger_stop=trigger_stop,
            server_mode=server_mode,
            server_go=server_go,
            unarb_mask=unarb_en,
        )


# Singleton accessor — same pattern as TrackManager.
_GO_SIGNAL_MANAGER: Optional[GoSignalManager] = None


def get_go_signal_manager(
    num_envs: int,
    device: str,
    num_agents: int = 1,
    unarbitrated_prob: Optional[float] = None,
) -> GoSignalManager:
    """Lazy singleton; recreated if num_envs, num_agents, or device changes between calls."""
    global _GO_SIGNAL_MANAGER
    n_agents = max(1, int(num_agents))
    if (
        _GO_SIGNAL_MANAGER is None
        or _GO_SIGNAL_MANAGER.num_envs != num_envs
        or _GO_SIGNAL_MANAGER.num_agents != n_agents
        or str(_GO_SIGNAL_MANAGER.device) != str(device)
    ):
        _GO_SIGNAL_MANAGER = GoSignalManager(
            num_envs=num_envs,
            device=device,
            num_agents=n_agents,
            unarbitrated_prob=unarbitrated_prob,
        )
        _GO_SIGNAL_MANAGER.set_enabled(None)
    elif _GO_SIGNAL_MANAGER._explicit_enabled is None:
        _GO_SIGNAL_MANAGER._enabled = _parse_enable_go_signal_env()
        if _GO_SIGNAL_MANAGER._explicit_use_server is None:
            _GO_SIGNAL_MANAGER._use_server = _parse_intersection_server_env()
        if unarbitrated_prob is not None:
            _GO_SIGNAL_MANAGER.set_unarbitrated_prob(unarbitrated_prob)
        elif _GO_SIGNAL_MANAGER._explicit_unarbitrated_prob is None:
            _GO_SIGNAL_MANAGER.unarbitrated_prob = _parse_unarbitrated_prob_env(0.0)
        if not _GO_SIGNAL_MANAGER.is_enabled():
            _GO_SIGNAL_MANAGER.set_enabled(None)
    return _GO_SIGNAL_MANAGER


import sys as _sys  # noqa: E402

_sys.modules.setdefault("mdp.go_signal_manager", _sys.modules[__name__])
_sys.modules.setdefault("arcproLab.mdp.go_signal_manager", _sys.modules[__name__])
