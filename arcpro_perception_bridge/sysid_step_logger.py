#!/usr/bin/env python3
"""Safe Open-Loop Step-Test Runner & ROS 2 Telemetry Logger for F1Tenth System ID (M010).

Runs bounded indoor step tests (`throttle_step`, `coast_down`, `steer_step`, `brake_step`,
or `all`) — or passive human-driven logging (`--passive`) — and writes timestamped CSV +
`.meta.json` logs consumable by `arcproLab/scripts/fit_sysid_physics.py`.

Gracefully importable on pure-CPU dev hosts without ROS 2 (`rclpy`) installed.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import time
from collections.abc import Sequence
from dataclasses import asdict, dataclass
from typing import Any

try:
    import rclpy
    from ackermann_msgs.msg import (
        AckermannDriveStamped,  # type: ignore[import-not-found]
    )
    from nav_msgs.msg import Odometry  # type: ignore[import-not-found]
    from rclpy.node import Node as _RclpyNode
    from rclpy.qos import QoSPresetProfiles
    from sensor_msgs.msg import Imu  # type: ignore[import-not-found]
    from std_msgs.msg import Bool  # type: ignore[import-not-found]

    ROS2_SYSID_AVAILABLE = True
except ImportError:
    rclpy = None  # type: ignore[assignment]
    AckermannDriveStamped = None  # type: ignore[assignment]
    Odometry = None  # type: ignore[assignment]
    _RclpyNode = object  # type: ignore[misc,assignment]
    QoSPresetProfiles = None  # type: ignore[assignment]
    Imu = None  # type: ignore[assignment]
    Bool = None  # type: ignore[assignment]
    ROS2_SYSID_AVAILABLE = False


SYSID_CSV_COLUMNS: tuple[str, ...] = (
    "t_sec",
    "phase",
    "cmd_speed_mps",
    "cmd_steer_rad",
    "meas_speed_mps",
    "meas_yaw_rate_rad_s",
    "meas_steer_rad",
    "battery_v",
)

SYSID_PROTOCOLS: tuple[str, ...] = ("throttle_step", "coast_down", "steer_step", "brake_step", "all")

ROS2_SYSID_TOPICS: dict[str, str] = {
    "drive": "/drive",
    "odom": "/odom",
    "imu": "/imu/data",
    "e_stop": "/arcpro/e_stop",
}


@dataclass(frozen=True)
class StepTestConfig:
    """Safe indoor physical limits and phase durations for open-loop F1Tenth step tests."""

    protocol: str = "all"
    step_speed_mps: float = 0.80
    steer_test_speed_mps: float = 0.60
    step_steer_rad: float = 0.30
    max_speed_mps: float = 1.20
    max_steer_rad: float = 0.45
    baseline_s: float = 0.50
    throttle_hold_s: float = 1.50
    ramp_s: float = 1.00
    coast_hold_s: float = 2.00
    steer_hold_s: float = 1.20
    steer_center_s: float = 0.60
    brake_hold_s: float = 1.20
    pause_s: float = 1.00
    rate_hz: float = 50.0
    vehicle_mass_kg: float = 4.092  # 3.342 chassis + 4*0.15 wheels + 2*0.075 knuckles
    wheelbase_m: float = 0.33
    wheel_radius_m: float = 0.05
    surface: str = "indoor_carpet"


@dataclass(frozen=True)
class StepTestCommand:
    """Single-tick open-loop maneuver command with free-coast & completion flags."""

    phase: str
    cmd_speed_mps: float
    cmd_steer_rad: float
    coast_neutral: bool = False
    done: bool = False


def _build_phase_schedule(cfg: StepTestConfig) -> list[tuple[float, str, float, float, bool]]:
    """Build deterministic `(duration_s, phase, speed_mps, steer_rad, coast_neutral)` schedule."""
    proto = str(cfg.protocol).strip().lower()
    if proto not in SYSID_PROTOCOLS:
        raise ValueError(f"Unknown sysid protocol '{cfg.protocol}'; expected one of {SYSID_PROTOCOLS}")

    v_step = max(0.0, min(float(cfg.step_speed_mps), float(cfg.max_speed_mps)))
    v_str = max(0.0, min(float(cfg.steer_test_speed_mps), float(cfg.max_speed_mps)))
    d_step = max(0.0, min(abs(float(cfg.step_steer_rad)), float(cfg.max_steer_rad)))

    blocks: dict[str, list[tuple[float, str, float, float, bool]]] = {
        "throttle_step": [
            (cfg.baseline_s, "throttle_baseline", 0.0, 0.0, False),
            (cfg.throttle_hold_s, "throttle_step", v_step, 0.0, False),
            (cfg.pause_s, "throttle_stop", 0.0, 0.0, False),
        ],
        "coast_down": [
            (cfg.baseline_s, "coast_baseline", 0.0, 0.0, False),
            (cfg.ramp_s, "coast_ramp", v_step, 0.0, False),
            (cfg.coast_hold_s, "coast_down", float("nan"), 0.0, True),
            (cfg.pause_s, "coast_rest", 0.0, 0.0, False),
        ],
        "steer_step": [
            (cfg.baseline_s, "steer_baseline", 0.0, 0.0, False),
            (cfg.steer_center_s, "steer_center_0", v_str, 0.0, False),
            (cfg.steer_hold_s, "steer_step_pos", v_str, d_step, False),
            (cfg.steer_center_s, "steer_center_1", v_str, 0.0, False),
            (cfg.steer_hold_s, "steer_step_neg", v_str, -d_step, False),
            (cfg.steer_center_s, "steer_center_2", v_str, 0.0, False),
            (cfg.pause_s, "steer_stop", 0.0, 0.0, False),
        ],
        "brake_step": [
            (cfg.baseline_s, "brake_baseline", 0.0, 0.0, False),
            (cfg.ramp_s, "brake_ramp", v_step, 0.0, False),
            (cfg.brake_hold_s, "brake_step", 0.0, 0.0, False),
        ],
    }
    if proto == "all":
        seq: list[tuple[float, str, float, float, bool]] = []
        for name in ("throttle_step", "coast_down", "steer_step", "brake_step"):
            seq.extend(blocks[name])
        return seq
    return list(blocks[proto])


def total_protocol_duration_s(cfg: StepTestConfig) -> float:
    """Return total duration [s] of the configured step-test protocol."""
    return float(sum(max(0.0, float(dur)) for dur, *_ in _build_phase_schedule(cfg)))


def generate_step_test_command(t_sec: float, cfg: StepTestConfig, *, e_stop: bool = False) -> StepTestCommand:
    """Evaluate safe bounded step-test command at elapsed time `t_sec` [s]."""
    if e_stop or not math.isfinite(float(t_sec)) or float(t_sec) < 0.0:
        return StepTestCommand("e_stop" if e_stop else "idle", 0.0, 0.0, coast_neutral=False, done=bool(e_stop))

    elapsed = float(t_sec)
    acc = 0.0
    for dur, phase, spd, steer, coast in _build_phase_schedule(cfg):
        acc += max(0.0, float(dur))
        if elapsed < acc:
            safe_spd = float("nan") if coast else max(-cfg.max_speed_mps, min(cfg.max_speed_mps, float(spd)))
            safe_str = max(-cfg.max_steer_rad, min(cfg.max_steer_rad, float(steer)))
            return StepTestCommand(phase, safe_spd, safe_str, coast_neutral=coast, done=False)
    return StepTestCommand("done", 0.0, 0.0, coast_neutral=False, done=True)


class SysIdLogRecorder:
    """Pure-Python CSV + `.meta.json` recorder and reader for physical F1Tenth step-test logs."""

    def __init__(self, csv_path: str, cfg: StepTestConfig | None = None) -> None:
        self.csv_path = os.path.abspath(csv_path)
        self.meta_path = os.path.splitext(self.csv_path)[0] + ".meta.json"
        self.cfg = cfg if cfg is not None else StepTestConfig()
        self.row_count = 0
        self._fp: Any = None
        self._writer: Any = None

    def open(self) -> SysIdLogRecorder:
        os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
        self._fp = open(self.csv_path, "w", encoding="utf-8", newline="")  # noqa: SIM115
        self._writer = csv.DictWriter(self._fp, fieldnames=list(SYSID_CSV_COLUMNS))
        self._writer.writeheader()
        self._fp.flush()
        with open(self.meta_path, "w", encoding="utf-8") as mfp:
            json.dump({"columns": list(SYSID_CSV_COLUMNS), "config": asdict(self.cfg)}, mfp, indent=2)
        return self

    def log_sample(
        self,
        *,
        t_sec: float,
        phase: str,
        cmd_speed_mps: float,
        cmd_steer_rad: float,
        meas_speed_mps: float,
        meas_yaw_rate_rad_s: float,
        meas_steer_rad: float = float("nan"),
        battery_v: float = float("nan"),
    ) -> None:
        if self._writer is None:
            raise RuntimeError("SysIdLogRecorder must be opened before calling log_sample().")
        self._writer.writerow({
            "t_sec": f"{float(t_sec):.6f}",
            "phase": str(phase),
            "cmd_speed_mps": "nan" if math.isnan(float(cmd_speed_mps)) else f"{float(cmd_speed_mps):.6f}",
            "cmd_steer_rad": "nan" if math.isnan(float(cmd_steer_rad)) else f"{float(cmd_steer_rad):.6f}",
            "meas_speed_mps": f"{float(meas_speed_mps):.6f}",
            "meas_yaw_rate_rad_s": f"{float(meas_yaw_rate_rad_s):.6f}",
            "meas_steer_rad": "nan" if math.isnan(float(meas_steer_rad)) else f"{float(meas_steer_rad):.6f}",
            "battery_v": "nan" if math.isnan(float(battery_v)) else f"{float(battery_v):.4f}",
        })
        self.row_count += 1
        if self.row_count % 25 == 0 and self._fp is not None:
            self._fp.flush()

    def close(self) -> None:
        if self._fp is not None:
            self._fp.flush()
            self._fp.close()
            self._fp = None
            self._writer = None

    def __enter__(self) -> SysIdLogRecorder:  # noqa: PYI034
        return self.open()

    def __exit__(self, *_: object) -> None:
        self.close()


def load_sysid_csv(csv_path: str) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Read a `SysIdLogRecorder` CSV file and optional sibling `.meta.json`."""
    rows: list[dict[str, Any]] = []
    with open(csv_path, "r", encoding="utf-8", newline="") as fp:
        for raw in csv.DictReader(fp):
            rows.append({
                "t_sec": float(raw["t_sec"]),
                "phase": str(raw["phase"]).strip(),
                "cmd_speed_mps": float(raw["cmd_speed_mps"]),
                "cmd_steer_rad": float(raw["cmd_steer_rad"]),
                "meas_speed_mps": float(raw["meas_speed_mps"]),
                "meas_yaw_rate_rad_s": float(raw["meas_yaw_rate_rad_s"]),
                "meas_steer_rad": float(raw.get("meas_steer_rad", "nan") or "nan"),
                "battery_v": float(raw.get("battery_v", "nan") or "nan"),
            })
    meta_path = os.path.splitext(os.path.abspath(csv_path))[0] + ".meta.json"
    meta: dict[str, Any] = {}
    if os.path.isfile(meta_path):
        with open(meta_path, "r", encoding="utf-8") as mfp:
            meta = json.load(mfp)
    return rows, meta


class SysIdRos2Node(_RclpyNode):  # type: ignore[misc]
    """Live ROS 2 node executing safe open-loop step tests (or passive logging) at 50 Hz."""

    def __init__(
        self,
        recorder: SysIdLogRecorder,
        cfg: StepTestConfig,
        *,
        passive: bool = False,
        topics: dict[str, str] | None = None,
    ) -> None:
        if not ROS2_SYSID_AVAILABLE:
            raise RuntimeError("ROS 2 (`rclpy` + `ackermann_msgs` + `nav_msgs` + `sensor_msgs`) is required.")
        super().__init__("arcpro_sysid_step_logger")
        self.recorder = recorder
        self.cfg = cfg
        self.passive = bool(passive)
        t = dict(ROS2_SYSID_TOPICS)
        if topics:
            t.update(topics)
        qos = QoSPresetProfiles.SENSOR_DATA.value
        self._t0: float | None = None
        self._speed = 0.0
        self._yaw_rate = 0.0
        self._has_imu_yaw = False
        self._e_stop = False
        self._passive_cmd_spd = 0.0
        self._passive_cmd_str = 0.0
        self.finished = False

        self.create_subscription(Odometry, t["odom"], self._on_odom, qos)
        self.create_subscription(Imu, t["imu"], self._on_imu, qos)
        self.create_subscription(Bool, t["e_stop"], self._on_estop, 10)
        if self.passive:
            self.drive_pub = None
            self.create_subscription(AckermannDriveStamped, t["drive"], self._on_passive_drive, 10)
        else:
            self.drive_pub = self.create_publisher(AckermannDriveStamped, t["drive"], 10)
        self.create_timer(1.0 / max(float(cfg.rate_hz), 1.0), self._on_tick)

    def _on_odom(self, msg: Any) -> None:
        self._speed = float(msg.twist.twist.linear.x)
        if not self._has_imu_yaw:
            self._yaw_rate = float(msg.twist.twist.angular.z)

    def _on_imu(self, msg: Any) -> None:
        self._yaw_rate = float(msg.angular_velocity.z)
        self._has_imu_yaw = True

    def _on_estop(self, msg: Any) -> None:
        self._e_stop = bool(msg.data)

    def _on_passive_drive(self, msg: Any) -> None:
        self._passive_cmd_spd = float(msg.drive.speed)
        self._passive_cmd_str = float(msg.drive.steering_angle)

    def publish_stop(self) -> None:
        if self.drive_pub is not None:
            msg = AckermannDriveStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.drive.speed = 0.0
            msg.drive.steering_angle = 0.0
            self.drive_pub.publish(msg)

    def _on_tick(self) -> None:
        now = time.monotonic()
        if self._t0 is None:
            self._t0 = now
        elapsed = now - self._t0
        if self.passive:
            self.recorder.log_sample(
                t_sec=elapsed, phase="passive", cmd_speed_mps=self._passive_cmd_spd,
                cmd_steer_rad=self._passive_cmd_str, meas_speed_mps=self._speed, meas_yaw_rate_rad_s=self._yaw_rate,
            )
            return
        cmd = generate_step_test_command(elapsed, self.cfg, e_stop=self._e_stop)
        self.recorder.log_sample(
            t_sec=elapsed, phase=cmd.phase, cmd_speed_mps=cmd.cmd_speed_mps,
            cmd_steer_rad=cmd.cmd_steer_rad, meas_speed_mps=self._speed, meas_yaw_rate_rad_s=self._yaw_rate,
        )
        if cmd.done:
            self.publish_stop()
            self.finished = True
            return
        if (not cmd.coast_neutral) and self.drive_pub is not None:
            out = AckermannDriveStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = "base_link"
            out.drive.speed = float(cmd.cmd_speed_mps)
            out.drive.steering_angle = float(cmd.cmd_steer_rad)
            self.drive_pub.publish(out)


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="ARCPro F1Tenth Step-Test Runner & ROS 2 Telemetry Logger.")
    p.add_argument("--protocol", type=str, choices=list(SYSID_PROTOCOLS), default="all")
    p.add_argument("--output", type=str, default="logs/sysid/step_test.csv")
    p.add_argument("--step_speed", type=float, default=0.80, help="Throttle/coast/brake step speed [m/s].")
    p.add_argument("--steer_speed", type=float, default=0.60, help="Forward speed during steering step [m/s].")
    p.add_argument("--step_steer", type=float, default=0.30, help="Steering step magnitude [rad].")
    p.add_argument("--max_speed", type=float, default=1.20, help="Hard safety speed cap [m/s].")
    p.add_argument("--max_steer", type=float, default=0.45, help="Hard safety steer cap [rad].")
    p.add_argument("--mass", type=float, default=4.092, help="Measured physical car mass [kg].")
    p.add_argument("--surface", type=str, default="indoor_carpet")
    p.add_argument("--rate_hz", type=float, default=50.0)
    p.add_argument("--passive", action="store_true", default=False, help="Log manual /drive + /odom without publishing.")
    return p


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    cfg = StepTestConfig(
        protocol=args.protocol, step_speed_mps=args.step_speed, steer_test_speed_mps=args.steer_speed,
        step_steer_rad=args.step_steer, max_speed_mps=args.max_speed, max_steer_rad=args.max_steer,
        rate_hz=args.rate_hz, vehicle_mass_kg=args.mass, surface=args.surface,
    )
    if not ROS2_SYSID_AVAILABLE:
        raise RuntimeError("ROS 2 (`rclpy` + `ackermann_msgs`) is required on the physical car to run SysIdRos2Node.")
    rclpy.init()
    with SysIdLogRecorder(args.output, cfg) as rec:
        node = SysIdRos2Node(rec, cfg, passive=args.passive)
        try:
            while rclpy.ok() and not node.finished:
                rclpy.spin_once(node, timeout_sec=0.05)
        except KeyboardInterrupt:
            pass
        finally:
            node.publish_stop()
            node.destroy_node()
            rclpy.shutdown()
    print(f"[SysIdLogger] Wrote {rec.row_count} samples -> {rec.csv_path} (+ {rec.meta_path})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
