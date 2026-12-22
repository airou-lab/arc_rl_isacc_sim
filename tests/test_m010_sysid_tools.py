"""Pure-CPU Contract & Synthetic Plant Recovery Tests for M010 Real-Car SysID Tools."""

from __future__ import annotations

import ast
import json
import math
import os
import sys

import numpy as np
import pytest

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SCRIPTS_DIR = os.path.join(ROOT_DIR, "arcproLab", "scripts")
for _p in (ROOT_DIR, SCRIPTS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import fit_sysid_physics as sysid_fit

from arcpro_perception_bridge import (
    StepTestConfig,
    SysIdLogRecorder,
    generate_step_test_command,
    load_sysid_csv,
    total_protocol_duration_s,
)
from arcpro_perception_bridge import sysid_step_logger as sysid_log

pytestmark = pytest.mark.cpu

FORBIDDEN_TOP_LEVEL_IMPORTS = {"isaaclab", "omni", "pxr", "carb", "scipy", "rclpy"}


def _assert_clean_top_level_imports(path: str, max_loc: int) -> None:
    with open(path, "r", encoding="utf-8") as fp:
        src = fp.read()
    assert len(src.splitlines()) < max_loc, f"{os.path.basename(path)} exceeded {max_loc} LOC"
    tree = ast.parse(src, filename=path)
    for node in tree.body:
        if isinstance(node, ast.Import):
            for alias in node.names:
                assert alias.name.split(".")[0] not in FORBIDDEN_TOP_LEVEL_IMPORTS
        elif isinstance(node, ast.ImportFrom) and node.module:
            assert node.module.split(".")[0] not in FORBIDDEN_TOP_LEVEL_IMPORTS


def _simulate_f1tenth_plant(
    csv_path: str,
    cfg: StepTestConfig,
    *,
    linear_damping: float = 0.45,
    throttle_gain: float = 0.92,
    tau_v: float = 0.35,
    delay_s: float = 0.04,
    steer_gain: float = 0.84,
    steer_trim: float = 0.025,
    tau_steer: float = 0.10,
    brake_decel: float = 7.85,
) -> None:
    """Simulate a ground-truth first-order F1Tenth car executing `cfg` and write via `SysIdLogRecorder`."""
    dt = 1.0 / float(cfg.rate_hz)
    delay_ticks = max(0, round(delay_s / dt))
    total_s = total_protocol_duration_s(cfg)
    n_steps = round(total_s / dt)

    cmd_hist: list[tuple[float, float, bool]] = [(0.0, 0.0, False)] * (delay_ticks + 1)
    v = 0.0
    delta = steer_trim

    with SysIdLogRecorder(csv_path, cfg) as rec:
        for k in range(n_steps):
            t = k * dt
            cmd = generate_step_test_command(t, cfg)
            cmd_hist.append((cmd.cmd_speed_mps, cmd.cmd_steer_rad, cmd.coast_neutral))
            d_spd, d_str, d_coast = cmd_hist[-(delay_ticks + 1)]

            if d_coast or math.isnan(d_spd):
                v = max(0.0, v * math.exp(-linear_damping * dt))
            elif d_spd <= 1e-4 and v > 0.0:
                v = max(0.0, v - brake_decel * dt)
            else:
                v_tgt = throttle_gain * d_spd
                v = v + (v_tgt - v) * (1.0 - math.exp(-dt / tau_v))

            delta_tgt = steer_gain * d_str + steer_trim
            delta = delta + (delta_tgt - delta) * (1.0 - math.exp(-dt / tau_steer))
            yaw_rate = (v / cfg.wheelbase_m) * math.tan(delta) if abs(v) > 1e-4 else 0.0

            rec.log_sample(
                t_sec=t,
                phase=cmd.phase,
                cmd_speed_mps=cmd.cmd_speed_mps,
                cmd_steer_rad=cmd.cmd_steer_rad,
                meas_speed_mps=v,
                meas_yaw_rate_rad_s=yaw_rate,
            )


def test_sysid_module_hygiene_and_safety_bounds(tmp_path):
    """Verify pure-CPU import hygiene, LOC budgets, command safety clamping, E-stop & CSV round-trip."""
    _assert_clean_top_level_imports(
        os.path.join(ROOT_DIR, "arcpro_perception_bridge", "sysid_step_logger.py"), 450
    )
    _assert_clean_top_level_imports(
        os.path.join(SCRIPTS_DIR, "fit_sysid_physics.py"), 450
    )

    cfg = StepTestConfig(
        protocol="all",
        step_speed_mps=5.0,  # exceeds max_speed_mps -> must clamp
        step_steer_rad=1.5,  # exceeds max_steer_rad -> must clamp
        max_speed_mps=1.10,
        max_steer_rad=0.40,
    )
    saw_coast = False
    for t in np.linspace(0.0, total_protocol_duration_s(cfg) - 0.01, 200):
        cmd = generate_step_test_command(float(t), cfg)
        if cmd.coast_neutral:
            saw_coast = True
            assert math.isnan(cmd.cmd_speed_mps)
        else:
            assert abs(cmd.cmd_speed_mps) <= cfg.max_speed_mps + 1e-6
        assert abs(cmd.cmd_steer_rad) <= cfg.max_steer_rad + 1e-6
    assert saw_coast

    # E-stop must immediately zero commands and mark test done
    est = generate_step_test_command(1.0, cfg, e_stop=True)
    assert est.done is True
    assert est.cmd_speed_mps == 0.0
    assert est.cmd_steer_rad == 0.0
    assert est.phase == "e_stop"

    # Past-end command marks done & stopped
    fin = generate_step_test_command(total_protocol_duration_s(cfg) + 1.0, cfg)
    assert fin.done is True
    assert fin.cmd_speed_mps == 0.0

    # CLI parsers parse cleanly without ROS 2 or Isaac Sim
    log_args = sysid_log.build_arg_parser().parse_args(["--protocol", "coast_down", "--passive"])
    assert log_args.protocol == "coast_down"
    assert log_args.passive is True
    fit_args = sysid_fit.build_arg_parser().parse_args(["--input", "a.csv", "b.csv", "--output", "out.json"])
    assert fit_args.input == ["a.csv", "b.csv"]

    # CSV + meta.json round-trip
    csv_path = str(tmp_path / "roundtrip.csv")
    with SysIdLogRecorder(csv_path, cfg) as rec:
        rec.log_sample(t_sec=0.0, phase="coast_down", cmd_speed_mps=float("nan"), cmd_steer_rad=0.0, meas_speed_mps=0.75, meas_yaw_rate_rad_s=0.0)
    rows, meta = load_sysid_csv(csv_path)
    assert len(rows) == 1
    assert math.isnan(rows[0]["cmd_speed_mps"])
    assert meta["config"]["max_speed_mps"] == pytest.approx(1.10)


def test_sysid_fitter_recovers_ground_truth_plant_and_leaves_missing_phases_null(tmp_path):
    """Verify synthetic F1Tenth plant parameters are accurately recovered and absent phases stay None."""
    cfg_all = StepTestConfig(protocol="all", step_speed_mps=0.90, steer_test_speed_mps=0.65, step_steer_rad=0.30, vehicle_mass_kg=4.092)
    csv_all = str(tmp_path / "full_sysid.csv")
    _simulate_f1tenth_plant(
        csv_all,
        cfg_all,
        linear_damping=0.45,
        throttle_gain=0.92,
        tau_v=0.35,
        delay_s=0.04,
        steer_gain=0.84,
        steer_trim=0.025,
        tau_steer=0.10,
        brake_decel=7.85,
    )

    out_json = str(tmp_path / "fitted.json")
    assert sysid_fit.main(["--input", csv_all, "--output", out_json]) == 0
    with open(out_json, "r", encoding="utf-8") as fp:
        report = json.load(fp)

    assert report["missing_phases"] == []
    fm = report["fitted_metrics"]
    assert fm["coast_down"]["linear_damping_s_inv"] == pytest.approx(0.45, abs=0.03)
    assert fm["coast_down"]["r2"] > 0.99
    assert fm["throttle_step"]["throttle_gain"] == pytest.approx(0.92, abs=0.03)
    assert fm["throttle_step"]["tau_v_s"] == pytest.approx(0.35, abs=0.04)
    assert fm["throttle_step"]["delay_s"] == pytest.approx(0.04, abs=0.025)
    assert fm["steer_step"]["steer_gain"] == pytest.approx(0.84, abs=0.03)
    assert fm["steer_step"]["steer_trim_rad"] == pytest.approx(0.025, abs=0.005)
    assert fm["steer_step"]["tau_steer_s"] == pytest.approx(0.10, abs=0.03)
    assert fm["brake_step"]["sustained_decel_mps2"] == pytest.approx(7.85, abs=0.40)
    assert fm["brake_step"]["tire_friction_lower_bound"] == pytest.approx(0.80, abs=0.05)

    # Recommended IndoorSim2RealConfig bounds center cleanly on measured values
    dr = report["recommended_indoor_dr"]
    assert dr["steer_gain_range"][0] < 0.84 < dr["steer_gain_range"][1]
    assert dr["steer_trim_range"][0] < 0.025 < dr["steer_trim_range"][1]
    assert dr["throttle_gain_range"][0] < 0.92 < dr["throttle_gain_range"][1]
    assert dr["max_delay_steps"] in (2, 3, 4)
    assert dr["tire_static_friction"] >= 0.80

    # Partial log (coast_down only) must leave unmeasured phases strictly None (never fabricate)
    cfg_coast = StepTestConfig(protocol="coast_down", step_speed_mps=0.80)
    csv_coast = str(tmp_path / "coast_only.csv")
    _simulate_f1tenth_plant(csv_coast, cfg_coast, linear_damping=0.32)
    rows_c, meta_c = load_sysid_csv(csv_coast)
    rep_c = sysid_fit.fit_sysid_dataset(rows_c, meta_c)
    assert rep_c["fitted_metrics"]["coast_down"]["linear_damping_s_inv"] == pytest.approx(0.32, abs=0.03)
    assert rep_c["fitted_metrics"]["throttle_step"] is None
    assert rep_c["fitted_metrics"]["steer_step"] is None
    assert rep_c["fitted_metrics"]["brake_step"] is None
    assert rep_c["recommended_robot_cfg"]["steering_stiffness"] is None
    assert rep_c["recommended_indoor_dr"]["steer_gain_range"] is None
    assert set(rep_c["missing_phases"]) == {"throttle_step", "steer_step", "brake_step"}
