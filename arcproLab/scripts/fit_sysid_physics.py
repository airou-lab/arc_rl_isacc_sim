#!/usr/bin/env python3
"""Offline Pure-CPU Physics System-ID Fitter for Physical F1Tenth Step-Test Logs (M010).

Fits real-car motor, steering servo, coast-down drag, control latency, and braking grip
from CSV logs recorded by `arcpro_perception_bridge/sysid_step_logger.py`, and emits
calibrated starting recommendations for `arcpro_robot_cfg.py` and `IndoorSim2RealConfig`.

Zero `isaaclab`, `omni`, `pxr`, `carb`, or `scipy` imports — strictly pure-CPU NumPy.
Missing test phases are reported as `None` (never fabricated).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from collections.abc import Sequence
from typing import Any

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
if ROOT_DIR not in sys.path:
    sys.path.insert(0, ROOT_DIR)

from arcpro_perception_bridge.sysid_step_logger import load_sysid_csv

GRAVITY_MPS2: float = 9.81
CONTROL_DT_S: float = 0.02
KNUCKLE_EFF_INERTIA_KG_M2: float = 0.004


def _r2_and_rmse(y_true: np.ndarray, y_pred: np.ndarray) -> tuple[float, float]:
    err = y_true - y_pred
    rmse = float(np.sqrt(np.mean(err ** 2))) if y_true.size > 0 else 0.0
    ss_tot = float(np.sum((y_true - float(np.mean(y_true))) ** 2)) if y_true.size > 1 else 0.0
    r2 = 1.0 - float(np.sum(err ** 2)) / ss_tot if ss_tot > 1e-12 else 1.0
    return round(r2, 4), round(rmse, 5)


def _extract_contiguous_segments(mask: np.ndarray, min_len: int = 5) -> list[tuple[int, int]]:
    segs: list[tuple[int, int]] = []
    start: int | None = None
    for idx, flag in enumerate(mask.tolist()):
        if flag and start is None:
            start = idx
        elif (not flag) and start is not None:
            if idx - start >= min_len:
                segs.append((start, idx))
            start = None
    if start is not None and (len(mask) - start) >= min_len:
        segs.append((start, len(mask)))
    return segs


def _fit_first_order_step(
    dt_rel: np.ndarray,
    y_meas: np.ndarray,
    y0: float,
    y_ss: float,
    *,
    tau_bounds: tuple[float, float] = (0.015, 2.0),
    max_delay_s: float = 0.16,
) -> tuple[float, float, float, float]:
    """Grid-refine `(delay_s, tau_s, r2, rmse)` for `y(t) = y0 + (y_ss - y0) * (1 - exp(-max(0, t - delay) / tau))`."""
    span = y_ss - y0
    if dt_rel.size < 4 or abs(span) < 1e-4:
        return 0.0, float(tau_bounds[0]), 0.0, 0.0

    best_err = float("inf")
    best_delay, best_tau = 0.0, 0.20
    coarse_delays = np.linspace(0.0, max_delay_s, 17)
    coarse_taus = np.geomspace(tau_bounds[0], tau_bounds[1], 45)
    for d in coarse_delays:
        u = np.maximum(0.0, dt_rel - d)
        for tau in coarse_taus:
            pred = y0 + span * (1.0 - np.exp(-u / tau))
            mse = float(np.mean((y_meas - pred) ** 2))
            if mse < best_err:
                best_err, best_delay, best_tau = mse, float(d), float(tau)

    # Local fine refinement around best coarse pair
    d_lo, d_hi = max(0.0, best_delay - 0.015), min(max_delay_s, best_delay + 0.015)
    t_lo, t_hi = max(tau_bounds[0], best_tau * 0.70), min(tau_bounds[1], best_tau * 1.35)
    for d in np.linspace(d_lo, d_hi, 16):
        u = np.maximum(0.0, dt_rel - d)
        for tau in np.linspace(t_lo, t_hi, 32):
            pred = y0 + span * (1.0 - np.exp(-u / tau))
            mse = float(np.mean((y_meas - pred) ** 2))
            if mse < best_err:
                best_err, best_delay, best_tau = mse, float(d), float(tau)

    pred_best = y0 + span * (1.0 - np.exp(-np.maximum(0.0, dt_rel - best_delay) / best_tau))
    r2, rmse = _r2_and_rmse(y_meas, pred_best)
    return round(best_delay, 4), round(best_tau, 4), r2, rmse


def fit_coast_down(rows: Sequence[dict[str, Any]]) -> dict[str, Any] | None:
    """Fit PhysX `linear_damping` [1/s] and rolling resistance from `coast_down` segment."""
    phases = np.array([r["phase"] for r in rows])
    segs = _extract_contiguous_segments(phases == "coast_down", min_len=8)
    if not segs:
        return None
    s0, s1 = max(segs, key=lambda ab: ab[1] - ab[0])
    t = np.array([rows[i]["t_sec"] for i in range(s0, s1)], dtype=np.float64)
    v = np.abs(np.array([rows[i]["meas_speed_mps"] for i in range(s0, s1)], dtype=np.float64))

    # Trim initial 1-tick transition and stop tail (v < 0.08 m/s) where static friction dominates
    valid = v >= 0.08
    if int(np.sum(valid)) < 6:
        return None
    first_valid = int(np.argmax(valid))
    after_first = np.where(~valid[first_valid:])[0]
    end_idx = first_valid + int(after_first[0]) if after_first.size > 0 else len(v)
    t_seg, v_seg = t[first_valid:end_idx], v[first_valid:end_idx]
    if t_seg.size < 6 or float(t_seg[-1] - t_seg[0]) < 0.15:
        return None

    dt_rel = t_seg - t_seg[0]
    log_v = np.log(np.maximum(v_seg, 1e-4))
    slope, intercept = np.polyfit(dt_rel, log_v, 1)
    linear_damping = max(0.0, -float(slope))
    v0_fit = float(np.exp(intercept))
    v_pred = v0_fit * np.exp(-linear_damping * dt_rel)
    r2, rmse = _r2_and_rmse(v_seg, v_pred)

    dv_dt = np.gradient(v_seg, dt_rel)
    c_rr = max(0.0, float(-np.mean(dv_dt)) / GRAVITY_MPS2)
    return {
        "linear_damping_s_inv": round(linear_damping, 4),
        "rolling_resistance_coeff": round(c_rr, 4),
        "v0_mps": round(v0_fit, 4),
        "r2": r2,
        "rmse_mps": rmse,
        "num_samples": int(t_seg.size),
    }


def fit_throttle_step(
    rows: Sequence[dict[str, Any]],
    *,
    mass_kg: float = 4.092,
    wheel_radius_m: float = 0.05,
) -> dict[str, Any] | None:
    """Fit steady-state `throttle_gain`, delay, time constant `tau_v`, and motor effort/damping."""
    phases = np.array([r["phase"] for r in rows])
    segs = _extract_contiguous_segments(phases == "throttle_step", min_len=8)
    if not segs:
        return None
    s0, s1 = max(segs, key=lambda ab: ab[1] - ab[0])
    t = np.array([rows[i]["t_sec"] for i in range(s0, s1)], dtype=np.float64)
    cmd = np.array([rows[i]["cmd_speed_mps"] for i in range(s0, s1)], dtype=np.float64)
    v = np.array([rows[i]["meas_speed_mps"] for i in range(s0, s1)], dtype=np.float64)
    finite = np.isfinite(cmd) & np.isfinite(v)
    t, cmd, v = t[finite], cmd[finite], v[finite]
    if t.size < 8:
        return None

    cmd_step = float(np.median(cmd))
    if abs(cmd_step) < 0.05:
        return None
    v0 = float(rows[max(0, s0 - 1)]["meas_speed_mps"]) if s0 > 0 else float(v[0])
    tail_n = max(3, round(0.25 * v.size))
    v_ss = float(np.median(v[-tail_n:]))
    dt_rel = t - t[0]
    delay_s, tau_v_s, r2, rmse = _fit_first_order_step(dt_rel, v, v0, v_ss)

    throttle_gain = v_ss / cmd_step
    peak_accel = abs(v_ss - v0) / max(tau_v_s, 1e-3)
    effort_per_wheel = (float(mass_kg) * peak_accel * float(wheel_radius_m)) / 4.0
    drive_damping = (float(mass_kg) * (float(wheel_radius_m) ** 2)) / max(4.0 * tau_v_s, 1e-4)
    return {
        "cmd_speed_mps": round(cmd_step, 4),
        "steady_state_speed_mps": round(v_ss, 4),
        "throttle_gain": round(throttle_gain, 4),
        "delay_s": delay_s,
        "tau_v_s": tau_v_s,
        "peak_accel_mps2": round(peak_accel, 4),
        "effort_limit_sim_per_wheel": round(effort_per_wheel, 4),
        "drive_damping_est": round(drive_damping, 4),
        "r2": r2,
        "rmse_mps": rmse,
        "num_samples": int(t.size),
    }


def _reconstruct_steer_angle(rows: Sequence[dict[str, Any]], wheelbase_m: float) -> np.ndarray:
    """Use direct `meas_steer_rad` when logged, else kinematic `atan(yaw_rate * L / v)`."""
    out = np.full((len(rows),), np.nan, dtype=np.float64)
    for idx, r in enumerate(rows):
        ms = float(r.get("meas_steer_rad", float("nan")))
        if math.isfinite(ms):
            out[idx] = ms
        else:
            v = float(r["meas_speed_mps"])
            wz = float(r["meas_yaw_rate_rad_s"])
            if math.isfinite(v) and math.isfinite(wz) and abs(v) >= 0.15:
                out[idx] = math.atan((wz * float(wheelbase_m)) / v)
    return out


def fit_steer_step(
    rows: Sequence[dict[str, Any]],
    *,
    wheelbase_m: float = 0.33,
) -> dict[str, Any] | None:
    """Fit steady-state `steer_gain`, `steer_trim_rad`, servo `delay_s`/`tau_steer_s`, and peak lat accel."""
    steer_phases = {"steer_center_0", "steer_step_pos", "steer_center_1", "steer_step_neg", "steer_center_2"}
    mask = np.array([r["phase"] in steer_phases for r in rows], dtype=bool)
    if int(np.sum(mask)) < 12:
        return None

    delta_eff = _reconstruct_steer_angle(rows, wheelbase_m)
    cmd_vals: list[float] = []
    meas_vals: list[float] = []
    step_delays: list[float] = []
    step_taus: list[float] = []
    step_r2s: list[float] = []
    step_rmses: list[float] = []
    peak_rates: list[float] = []
    max_lat_accel = 0.0

    phases = np.array([r["phase"] for r in rows])
    for pname in ("steer_center_0", "steer_step_pos", "steer_center_1", "steer_step_neg", "steer_center_2"):
        for s0, s1 in _extract_contiguous_segments(phases == pname, min_len=5):
            t_seg = np.array([rows[i]["t_sec"] for i in range(s0, s1)], dtype=np.float64)
            c_seg = np.array([rows[i]["cmd_steer_rad"] for i in range(s0, s1)], dtype=np.float64)
            d_seg = delta_eff[s0:s1]
            v_seg = np.array([rows[i]["meas_speed_mps"] for i in range(s0, s1)], dtype=np.float64)
            w_seg = np.array([rows[i]["meas_yaw_rate_rad_s"] for i in range(s0, s1)], dtype=np.float64)
            valid = np.isfinite(c_seg) & np.isfinite(d_seg)
            if int(np.sum(valid)) < 4:
                continue
            t_v, c_v, d_v = t_seg[valid], c_seg[valid], d_seg[valid]
            max_lat_accel = max(max_lat_accel, float(np.max(np.abs(v_seg[valid] * w_seg[valid]))))
            tail_n = max(3, round(0.40 * d_v.size))
            d_ss = float(np.median(d_v[-tail_n:]))
            cmd_vals.append(float(np.median(c_v[-tail_n:])))
            meas_vals.append(d_ss)

            if pname in ("steer_step_pos", "steer_step_neg") and d_v.size >= 8:
                d0 = float(delta_eff[s0 - 1]) if (s0 > 0 and math.isfinite(float(delta_eff[s0 - 1]))) else float(d_v[0])
                dly, tau, r2, rmse = _fit_first_order_step(
                    t_v - t_v[0], d_v, d0, d_ss, tau_bounds=(0.015, 0.80), max_delay_s=0.14
                )
                step_delays.append(dly)
                step_taus.append(tau)
                step_r2s.append(r2)
                step_rmses.append(rmse)
                if t_v.size >= 3:
                    rates = np.abs(np.gradient(d_v, t_v - t_v[0]))
                    peak_rates.append(float(np.percentile(rates, 95)))

    if len(cmd_vals) < 2 or float(np.std(cmd_vals)) < 1e-4:
        return None
    gain, trim = np.polyfit(np.array(cmd_vals, dtype=np.float64), np.array(meas_vals, dtype=np.float64), 1)
    tau_steer = float(np.median(step_taus)) if step_taus else None
    delay_s = float(np.median(step_delays)) if step_delays else None
    omega_n = (1.0 / max(tau_steer, 0.02)) if tau_steer is not None else None
    stiff_est = round(KNUCKLE_EFF_INERTIA_KG_M2 * (omega_n ** 2), 3) if omega_n is not None else None
    damp_est = round(2.0 * 0.95 * KNUCKLE_EFF_INERTIA_KG_M2 * omega_n, 4) if omega_n is not None else None
    return {
        "steer_gain": round(float(gain), 4),
        "steer_trim_rad": round(float(trim), 5),
        "delay_s": round(delay_s, 4) if delay_s is not None else None,
        "tau_steer_s": round(tau_steer, 4) if tau_steer is not None else None,
        "peak_steer_rate_rad_s": round(float(max(peak_rates)), 3) if peak_rates else None,
        "max_lat_accel_mps2": round(max_lat_accel, 4),
        "steer_stiffness_est": stiff_est,
        "steer_damping_est": damp_est,
        "r2": round(float(np.mean(step_r2s)), 4) if step_r2s else None,
        "rmse_rad": round(float(np.mean(step_rmses)), 5) if step_rmses else None,
        "num_plateaus": len(cmd_vals),
    }


def fit_brake_step(rows: Sequence[dict[str, Any]]) -> dict[str, Any] | None:
    """Fit sustained braking deceleration and physical tire friction lower bound from `brake_step`."""
    phases = np.array([r["phase"] for r in rows])
    segs = _extract_contiguous_segments(phases == "brake_step", min_len=6)
    if not segs:
        return None
    s0, s1 = max(segs, key=lambda ab: ab[1] - ab[0])
    t = np.array([rows[i]["t_sec"] for i in range(s0, s1)], dtype=np.float64)
    v = np.abs(np.array([rows[i]["meas_speed_mps"] for i in range(s0, s1)], dtype=np.float64))
    if t.size < 6 or float(np.max(v)) < 0.25:
        return None

    # Active deceleration window: between 85% and 15% of initial braking speed
    v_start = float(v[0])
    if v_start < 0.25:
        v_start = float(np.max(v[: min(5, v.size)]))
    active = (v <= 0.90 * v_start) & (v >= max(0.10, 0.15 * v_start))
    idx = np.where(active)[0]
    if idx.size >= 4:
        slope, _ = np.polyfit(t[idx] - t[idx[0]], v[idx], 1)
        decel = max(0.0, -float(slope))
    else:
        dv_dt = np.gradient(v, t - t[0])
        decel = max(0.0, float(np.percentile(-dv_dt, 85)))
    mu_min = decel / GRAVITY_MPS2
    return {
        "v_init_mps": round(v_start, 4),
        "sustained_decel_mps2": round(decel, 4),
        "tire_friction_lower_bound": round(mu_min, 4),
        "num_samples": int(idx.size if idx.size >= 4 else t.size),
    }


def fit_sysid_dataset(
    rows: Sequence[dict[str, Any]],
    meta: dict[str, Any] | None = None,
    *,
    mass_kg: float | None = None,
    wheelbase_m: float | None = None,
    wheel_radius_m: float | None = None,
) -> dict[str, Any]:
    """Run all applicable phase estimators on recorded rows and produce IsaacLab / DR calibration."""
    cfg_meta = (meta or {}).get("config", {}) if isinstance(meta, dict) else {}
    m_kg = float(mass_kg if mass_kg is not None else cfg_meta.get("vehicle_mass_kg", 4.092))
    L_m = float(wheelbase_m if wheelbase_m is not None else cfg_meta.get("wheelbase_m", 0.33))
    r_m = float(wheel_radius_m if wheel_radius_m is not None else cfg_meta.get("wheel_radius_m", 0.05))

    coast = fit_coast_down(rows)
    throt = fit_throttle_step(rows, mass_kg=m_kg, wheel_radius_m=r_m)
    steer = fit_steer_step(rows, wheelbase_m=L_m)
    brake = fit_brake_step(rows)

    delays = [x for x in (throt["delay_s"] if throt else None, steer["delay_s"] if steer else None) if x is not None]
    mean_delay_s = round(float(np.mean(delays)), 4) if delays else None
    max_delay_steps = int(math.ceil(mean_delay_s / CONTROL_DT_S) + 1) if mean_delay_s is not None else None

    mu_candidates = [
        brake["tire_friction_lower_bound"] if brake else None,
        (steer["max_lat_accel_mps2"] / GRAVITY_MPS2) if (steer and steer["max_lat_accel_mps2"] > 0.0) else None,
    ]
    mu_vals = [float(x) for x in mu_candidates if x is not None and x > 0.0]
    mu_static_rec = round(max(0.45, min(2.0, max(mu_vals) * 1.15)), 3) if mu_vals else None

    robot_rec = {
        "vehicle_mass_kg": round(m_kg, 4),
        "linear_damping": coast["linear_damping_s_inv"] if coast else None,
        "throttle_effort_limit_sim": throt["effort_limit_sim_per_wheel"] if throt else None,
        "throttle_damping": throt["drive_damping_est"] if throt else None,
        "steering_stiffness": steer["steer_stiffness_est"] if steer else None,
        "steering_damping": steer["steer_damping_est"] if steer else None,
    }

    dr_rec: dict[str, Any] = {
        "steer_gain_range": (
            [round(max(0.40, steer["steer_gain"] * 0.88), 3), round(min(1.25, steer["steer_gain"] * 1.12), 3)]
            if steer else None
        ),
        "steer_trim_range": (
            [round(steer["steer_trim_rad"] - 0.025, 4), round(steer["steer_trim_rad"] + 0.025, 4)]
            if steer else None
        ),
        "throttle_gain_range": (
            [round(max(0.50, throt["throttle_gain"] * 0.90), 3), round(min(1.25, throt["throttle_gain"] * 1.10), 3)]
            if throt else None
        ),
        "control_delay_s": mean_delay_s,
        "max_delay_steps": max_delay_steps,
        "tire_static_friction": mu_static_rec,
        "tire_dynamic_friction": round(mu_static_rec * 0.85, 3) if mu_static_rec is not None else None,
    }

    missing = [k for k, v in (("coast_down", coast), ("throttle_step", throt), ("steer_step", steer), ("brake_step", brake)) if v is None]
    return {
        "vehicle": {"mass_kg": m_kg, "wheelbase_m": L_m, "wheel_radius_m": r_m, "surface": cfg_meta.get("surface", "unknown")},
        "fitted_metrics": {"coast_down": coast, "throttle_step": throt, "steer_step": steer, "brake_step": brake},
        "recommended_robot_cfg": robot_rec,
        "recommended_indoor_dr": dr_rec,
        "missing_phases": missing,
    }


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Fit IsaacLab & IndoorSim2RealConfig physics from F1Tenth step-test CSV logs.")
    p.add_argument("--input", type=str, nargs="+", required=True, help="One or more step-test CSV files.")
    p.add_argument("--output", type=str, default="logs/sysid/fitted_physics.json", help="Output JSON report path.")
    p.add_argument("--mass", type=float, default=None, help="Override vehicle mass [kg].")
    p.add_argument("--wheelbase", type=float, default=None, help="Override wheelbase [m].")
    p.add_argument("--wheel_radius", type=float, default=None, help="Override wheel radius [m].")
    return p


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    all_rows: list[dict[str, Any]] = []
    merged_meta: dict[str, Any] = {}
    t_offset = 0.0
    for path in args.input:
        rows, meta = load_sysid_csv(path)
        if meta and not merged_meta:
            merged_meta = meta
        if rows:
            t_min = rows[0]["t_sec"]
            for r in rows:
                shifted = dict(r)
                shifted["t_sec"] = (r["t_sec"] - t_min) + t_offset
                all_rows.append(shifted)
            t_offset = all_rows[-1]["t_sec"] + 1.0

    report = fit_sysid_dataset(
        all_rows, merged_meta, mass_kg=args.mass, wheelbase_m=args.wheelbase, wheel_radius_m=args.wheel_radius
    )
    out_path = os.path.abspath(args.output)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as fp:
        json.dump(report, fp, indent=2)

    print(f"[SysIdFitter] Processed {len(all_rows)} samples across {len(args.input)} file(s) -> {out_path}")
    print(f"  recommended_robot_cfg: {json.dumps(report['recommended_robot_cfg'])}")
    print(f"  recommended_indoor_dr: {json.dumps(report['recommended_indoor_dr'])}")
    if report["missing_phases"]:
        print(f"  missing_phases (left null): {report['missing_phases']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
