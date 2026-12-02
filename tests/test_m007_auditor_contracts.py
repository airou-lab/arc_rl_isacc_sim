"""Pure-CPU contract tests for Milestone M007 Phase 05 traffic compliance auditor."""

from __future__ import annotations

import os
import sys

import pytest

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SCRIPTS_DIR = os.path.join(ROOT_DIR, "arcproLab", "scripts")
for _p in (ROOT_DIR, os.path.join(ROOT_DIR, "arcproLab"), SCRIPTS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import m007_traffic_auditor as m007_aud  # noqa: E402

pytestmark = pytest.mark.cpu


def test_pass1_stage_c_route_evaluator_catches_obb_and_weak_brake():
    good = {
        "inter_car_collision": False,
        "crashed": False,
        "red_steps": 95,
        "min_dwell_spd": 0.0,
        "settled_max_spd": 0.01,
        "mean_red_raw_drive": -0.96,
        "overrun_wp": 2,
        "post_release_max_spd": 0.55,
        "completed": True,
    }
    ok, reasons = m007_aud.evaluate_route_stage_c_record(
        good, shield_on=False, min_hold_steps=90
    )
    assert ok and reasons == []

    bad = dict(good, inter_car_collision=True, mean_red_raw_drive=-0.50)
    ok_bad, reasons_bad = m007_aud.evaluate_route_stage_c_record(
        bad, shield_on=False, min_hold_steps=90
    )
    assert not ok_bad
    assert "inter_car_collision" in reasons_bad
    assert any(r.startswith("weak_brake") for r in reasons_bad)


def test_pass2_lead_queue_evaluator_enforces_zero_collision_and_stagnation_freeze():
    good_static = {
        "kind": "static_hazard",
        "inter_car_collision": False,
        "stagnated": False,
        "crashed": False,
        "progress_m": 4.2,
        "saw_opp_in_lane": True,
        "min_spd_while_blocked": 0.04,
    }
    ok, reasons = m007_aud.evaluate_lead_queue_record(good_static)
    assert ok and reasons == []

    bad_stag = dict(good_static, stagnated=True, progress_m=0.8)
    ok_bad, reasons_bad = m007_aud.evaluate_lead_queue_record(bad_stag)
    assert not ok_bad
    assert "stagnation_reset" in reasons_bad
    assert any(r.startswith("low_progress") for r in reasons_bad)


def test_pass3_outer_hill_evaluator_catches_false_ramp_stops():
    good_hill = {
        "inter_car_collision": False,
        "crashed": False,
        "progress_m": 24.5,
        "false_stop_steps": 0,
    }
    ok, reasons = m007_aud.evaluate_outer_hill_record(good_hill)
    assert ok and reasons == []

    bad_hill = dict(good_hill, progress_m=5.0, false_stop_steps=400)
    ok_bad, reasons_bad = m007_aud.evaluate_outer_hill_record(bad_hill)
    assert not ok_bad
    assert any(r.startswith("hill_progress") for r in reasons_bad)
    assert any(r.startswith("false_ramp_stop") for r in reasons_bad)


def test_summarize_m007_audit_enforces_zero_obb_and_vram_ceiling():
    passes = {
        "pass1_24route_stage_c": {"pass_rate": 1.0, "inter_car_collisions": 0},
        "pass2_lead_queue_and_idm": {"pass_rate": 1.0, "inter_car_collisions": 0},
        "pass3_outer_3d_hill_oncoming": {"pass_rate": 1.0, "inter_car_collisions": 0},
    }
    s_ok = m007_aud.summarize_m007_audit(passes, peak_vram_mb=7200.0, vram_drift_mb=4.0)
    assert s_ok["overall_passed"] is True
    assert s_ok["vram_ok"] is True
    assert s_ok["composite_score"] == 1.0

    # Any single OBB collision or VRAM > 10.5 GB must fail the gate
    passes_obb = dict(
        passes,
        pass2_lead_queue_and_idm={"pass_rate": 0.96, "inter_car_collisions": 1},
    )
    s_obb = m007_aud.summarize_m007_audit(
        passes_obb, peak_vram_mb=7200.0, vram_drift_mb=4.0
    )
    assert s_obb["overall_passed"] is False

    s_vram = m007_aud.summarize_m007_audit(
        passes, peak_vram_mb=11200.0, vram_drift_mb=4.0
    )
    assert s_vram["overall_passed"] is False
    assert s_vram["vram_ok"] is False
