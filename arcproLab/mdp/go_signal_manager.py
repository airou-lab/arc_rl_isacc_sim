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


class GoSignalManager:
    """Per-env stop-bar FSM driven by VisualStopLineDetector and optional IntersectionAdapter."""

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
    ):
        self.num_envs = num_envs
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

        self.state = torch.zeros(num_envs, dtype=torch.long, device=device)
        self.dwell_counter = torch.zeros(num_envs, dtype=torch.long, device=device)
        self.target_dwell_steps = torch.full(
            (num_envs,), self.dwell_steps, dtype=torch.long, device=device
        )
        self.depart_clear_counter = torch.zeros(
            num_envs, dtype=torch.long, device=device
        )
        self.last_distance = torch.full(
            (num_envs,), float("nan"), dtype=torch.float32, device=device
        )
        self.last_detected = torch.zeros(num_envs, dtype=torch.bool, device=device)
        self._stopped_in_zone = torch.zeros(num_envs, dtype=torch.bool, device=device)
        self.go_signal = torch.ones(num_envs, dtype=torch.float32, device=device)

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

    def _get_or_create_adapter(self) -> Any:
        if self.adapter is None:
            try:
                from mdp.intersection_adapter import get_intersection_adapter
            except ImportError:
                from arcproLab.mdp.intersection_adapter import get_intersection_adapter
            self.adapter = get_intersection_adapter(
                num_envs=self.num_envs, device=self.device
            )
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
            self.go_signal.fill_(1.0)
            if self.adapter is not None:
                self.adapter.reset(range(self.num_envs))

    def reset(self, env_ids: torch.Tensor) -> None:
        """Zero out FSM state and clear server reservations for the given env_ids."""
        self.state[env_ids] = int(_State.APPROACH)
        self.dwell_counter[env_ids] = 0
        self.target_dwell_steps[env_ids] = self.dwell_steps
        self.depart_clear_counter[env_ids] = 0
        self.last_distance[env_ids] = float("nan")
        self.last_detected[env_ids] = False
        self._stopped_in_zone[env_ids] = False
        self.go_signal[env_ids] = 1.0
        if self.adapter is not None:
            self.adapter.reset(env_ids)

    def update(
        self,
        images: Optional[torch.Tensor],
        active_mask: Optional[torch.Tensor] = None,
        server_context: Optional[Dict[str, Any]] = None,
    ) -> torch.Tensor:
        """Run detector + vectorized FSM step (and optional Phase 03 server arbiter)."""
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

        is_approach = self.state == int(_State.APPROACH)
        is_stop = self.state == int(_State.STOP)
        is_depart = self.state == int(_State.DEPART)

        needs_vision = effective_active & (is_approach | is_depart)
        detected_t = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        dist_t = torch.full(
            (self.num_envs,), float("nan"), dtype=torch.float32, device=self.device
        )

        if images is not None and bool(needs_vision.any().item()):
            active_indices = torch.nonzero(needs_vision, as_tuple=False).view(-1)
            imgs_cpu = images[active_indices].detach().cpu().numpy()
            det_list = []
            dist_list = []
            for k in range(imgs_cpu.shape[0]):
                result = self.detector.detect(
                    StopLineDetectionContext(image=imgs_cpu[k], active=True)
                )
                det_list.append(bool(result.detected))
                dist_list.append(float(result.distance_m))
            detected_t[active_indices] = torch.tensor(
                det_list, dtype=torch.bool, device=self.device
            )
            dist_t[active_indices] = torch.tensor(
                dist_list, dtype=torch.float32, device=self.device
            )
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
            server_go = adapter.step_from_context(
                active_mask=active_mask,
                is_stop=is_stop,
                candidate_stop=candidate_stop,
                context=server_context,
            )
            trigger_stop = candidate_stop & (server_go < 0.5)
        elif self.stop_prob >= 1.0:
            server_go = None
            trigger_stop = candidate_stop
        elif self.stop_prob <= 0.0:
            server_go = None
            trigger_stop = torch.zeros_like(candidate_stop)
        else:
            server_go = None
            rand_u = torch.rand(self.num_envs, device=self.device)
            trigger_stop = candidate_stop & (rand_u < self.stop_prob)

        if active_mask is not None:
            # Latch _stopped_in_zone on candidate_stop (both red stop AND green wave pass-through)
            # so a green-wave pass-through does not re-roll or re-trigger on the next frame.
            self._stopped_in_zone = (
                self._stopped_in_zone | candidate_stop
            ) & active_mask

        if bool(trigger_stop.any().item()):
            if server_mode and not self._explicit_dwell:
                sampled_dwell = torch.ones_like(self.target_dwell_steps)
            elif self.dwell_max > self.dwell_min:
                sampled_dwell = torch.randint(
                    self.dwell_min,
                    self.dwell_max + 1,
                    (self.num_envs,),
                    dtype=torch.long,
                    device=self.device,
                )
            else:
                sampled_dwell = torch.full_like(self.target_dwell_steps, self.dwell_min)
            self.target_dwell_steps = torch.where(
                trigger_stop, sampled_dwell, self.target_dwell_steps
            )

        # STOP transitions
        next_dwell = self.dwell_counter + 1
        finish_stop = is_stop & (next_dwell >= self.target_dwell_steps)
        if server_go is not None:
            finish_stop = finish_stop & (server_go >= 0.5)
        stay_stop = is_stop & (~finish_stop)

        # DEPART transitions
        next_clear = torch.where(
            detected_t,
            torch.zeros_like(self.depart_clear_counter),
            self.depart_clear_counter + 1,
        )
        finish_depart = (
            is_depart & (~detected_t) & (next_clear >= self.depart_clear_steps)
        )

        # Apply state updates atomically
        new_state = self.state.clone()
        new_state = torch.where(
            trigger_stop,
            torch.full_like(new_state, int(_State.STOP)),
            new_state,
        )
        new_state = torch.where(
            finish_stop,
            torch.full_like(new_state, int(_State.DEPART)),
            new_state,
        )
        new_state = torch.where(
            finish_depart,
            torch.full_like(new_state, int(_State.APPROACH)),
            new_state,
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
                torch.where(
                    finish_depart,
                    torch.zeros_like(next_clear),
                    next_clear,
                ),
                self.depart_clear_counter,
            ),
        )

        is_red = trigger_stop | stay_stop
        self.go_signal = torch.where(
            is_red,
            torch.zeros_like(self.go_signal),
            torch.ones_like(self.go_signal),
        )

        self.last_distance = dist_t
        self.last_detected = detected_t
        return self.go_signal


# Singleton accessor — same pattern as TrackManager.
_GO_SIGNAL_MANAGER: Optional[GoSignalManager] = None


def get_go_signal_manager(num_envs: int, device: str) -> GoSignalManager:
    """Lazy singleton; recreated if num_envs changes between calls."""
    global _GO_SIGNAL_MANAGER
    if (
        _GO_SIGNAL_MANAGER is None
        or _GO_SIGNAL_MANAGER.num_envs != num_envs
        or str(_GO_SIGNAL_MANAGER.device) != str(device)
    ):
        _GO_SIGNAL_MANAGER = GoSignalManager(num_envs=num_envs, device=device)
        _GO_SIGNAL_MANAGER.set_enabled(None)
    elif _GO_SIGNAL_MANAGER._explicit_enabled is None:
        _GO_SIGNAL_MANAGER._enabled = _parse_enable_go_signal_env()
        if _GO_SIGNAL_MANAGER._explicit_use_server is None:
            _GO_SIGNAL_MANAGER._use_server = _parse_intersection_server_env()
        if not _GO_SIGNAL_MANAGER.is_enabled():
            _GO_SIGNAL_MANAGER.set_enabled(None)
    return _GO_SIGNAL_MANAGER


import sys as _sys  # noqa: E402

_sys.modules.setdefault("mdp.go_signal_manager", _sys.modules[__name__])
_sys.modules.setdefault("arcproLab.mdp.go_signal_manager", _sys.modules[__name__])
