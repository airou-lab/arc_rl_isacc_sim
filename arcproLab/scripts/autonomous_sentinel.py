#!/usr/bin/env python3
"""Autonomous Self-Healing Sentinel for ARCPro Reinforcement Learning."""

import argparse
import logging
import math
import os
import subprocess
import sys
import time
from dataclasses import asdict
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ARCPRO_LAB_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
for _p in (SCRIPT_DIR, ARCPRO_LAB_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import sentinel_utils as su  # noqa: E402
from sentinel_utils import (  # noqa: E402
    START_SCRIPT,
    WORKSPACE_ROOT,
    load_state,
    save_state,
)


def __getattr__(name: str) -> Any:
    """Re-export all sentinel_utils symbols for backwards compatibility."""
    return getattr(su, name)


class AutonomousSentinel:
    """Core sentinel coordinator running diagnostic checks and interventions."""

    def __init__(
        self,
        logger: logging.Logger,
        dry_run: bool = False,
        log_dir: Optional[str] = None,
        log_file: Optional[str] = None,
    ):
        self.logger = logger
        self.dry_run = dry_run
        self.log_dir = log_dir
        self.log_file = log_file
        if log_dir:
            os.environ["ARCPRO_LOG_DIR"] = os.path.abspath(log_dir)
        if log_file:
            os.environ["ARCPRO_LOG_FILE"] = os.path.abspath(log_file)
        self.state = load_state()

    def _is_marl_mode(self) -> bool:
        """Return True when M008 multi-agent MARL training mode is active."""
        return os.environ.get("ARCPRO_MARL_NUM_AGENTS", "").strip() in ("2", "3")

    def _is_multi_branch_mode(self) -> bool:
        """Return True when M006/M008 randomized turn-token / 3-loop graph mode is active."""
        if self._is_marl_mode():
            return True
        for key in ("ARCPRO_THREE_LOOP_GRAPH", "ARCPRO_RANDOMIZE_TURN_TOKENS"):
            if os.environ.get(key, "").strip().lower() in ("1", "true", "yes"):
                return True
        return False

    def _build_start_cmd(self, resume_ckpt: str = "") -> List[str]:
        """Build start_tmux_training.sh restart command preserving M006/M007/M008 flags."""
        cmd = ["bash", START_SCRIPT]
        if self._is_marl_mode():
            n_agents = os.environ.get("ARCPRO_MARL_NUM_AGENTS", "2").strip()
            stage = os.environ.get("ARCPRO_MARL_STAGE", "1").strip()
            unarb = os.environ.get("ARCPRO_UNARBITRATED_PROB", "").strip()
            cmd.extend(["--marl", "--num_agents", n_agents, "--marl_stage", stage])
            if unarb:
                cmd.extend(["--unarbitrated_prob", unarb])
        else:
            if self._is_multi_branch_mode():
                allowed = os.environ.get("ARCPRO_ALLOWED_TOKENS", "-1.0,0.0,1.0").strip()
                cmd.extend(
                    ["--multi_branch", "--allowed_tokens", allowed or "-1.0,0.0,1.0"]
                )
            if os.environ.get("ARCPRO_ENABLE_GO_SIGNAL", "0").strip().lower() in (
                "1",
                "true",
                "yes",
            ):
                cmd.append("--enable_go_signal")
            if os.environ.get("ARCPRO_INTERSECTION_SERVER", "0").strip().lower() in (
                "1",
                "true",
                "yes",
            ):
                cmd.append("--intersection_server")
            if os.environ.get("ARCPRO_ENABLE_DEPTH", "0").strip().lower() in (
                "1",
                "true",
                "yes",
            ):
                cmd.append("--enable_depth")
            traffic_stage = os.environ.get("ARCPRO_TRAFFIC_STAGE", "0").strip()
            if traffic_stage in ("1", "2", "3"):
                cmd.extend(["--traffic_stage", traffic_stage])
        reset_log_std = os.environ.get("ARCPRO_RESET_LOG_STD", "").strip()
        if reset_log_std:
            cmd.extend(["--reset_log_std", reset_log_std])
        if resume_ckpt:
            cmd.extend(["--resume", resume_ckpt])
        elif self._is_multi_branch_mode():
            ws_ckpt = os.environ.get("ARCPRO_WARM_START_CKPT", "").strip()
            existing = su.get_current_run_checkpoint(log_dir=self.log_dir)
            if not existing and ws_ckpt and os.path.isfile(ws_ckpt):
                cmd.extend(["--warm_start", ws_ckpt])
        return cmd

    def _apply_curriculum_stage(self, updates: Dict[str, Any]) -> None:
        """Apply valid 5-sector curriculum weight/lookahead updates if not in dry-run/multi-branch mode."""
        if self.dry_run or self._is_multi_branch_mode():
            return
        try:
            from mdp.curriculum_config import update_curriculum_config

            update_curriculum_config(updates)
        except Exception as e:
            self.logger.error(f"Failed to update curriculum config: {e}")

    def _spawn_detached_training(self, cmd: List[str], wait_s: float = 0.0) -> None:
        """Spawn start_tmux_training.sh in a detached session."""
        if self.dry_run or not cmd:
            return
        env = {k: v for k, v in os.environ.items() if k != "TMUX"}
        env["RUNNING_DETACHED"] = "1"
        self.logger.info(f"Spawning detached restart process: {' '.join(cmd)}")
        dn = subprocess.DEVNULL
        kw = dict(
            cwd=WORKSPACE_ROOT, env=env, start_new_session=True, stdout=dn, stderr=dn
        )
        subprocess.Popen(cmd, **kw)
        if wait_s > 0.0:
            time.sleep(wait_s)

    def _resolve_restart_checkpoint(self, ckpt_path: str = "") -> str:
        """Resolve and optionally debias checkpoint before restarting training."""
        target = ckpt_path or su.get_current_run_checkpoint(log_dir=self.log_dir)
        if not target or not os.path.isfile(target) or self.dry_run:
            return target
        probe = su.probe_checkpoint_bias(target)
        if probe and abs(float(probe.get("mu_neutral_steer", 0.0))) > 0.05:
            debiased_ckpt_path = su.debias_checkpoint_file(target)
            self.logger.info(
                f"Applied zero-mean straightaway debiasing: {debiased_ckpt_path}"
            )
            return debiased_ckpt_path
        return target

    def run_health_check(self) -> Tuple[bool, List[str], Dict[str, Any]]:
        """Evaluate all 5 diagnostic sentinels against latest telemetry."""
        proc = su.check_process_status(log_file=self.log_file)
        batches = su.parse_recent_metrics(max_lines=300, log_file=self.log_file)
        sents: Dict[str, Any] = {}
        n_b = len(batches)
        diagnostics = {
            "process": asdict(proc),
            "batches_count": n_b,
            "sentinels": sents,
        }
        failures: List[str] = []

        # Sentinel 5: Process Hang & VRAM Exhaustion Sentinel
        if load_state().get("is_auditing", False):
            msg = "Audit in progress: training intentionally suspended"
            sents["sentinel_5_process_hang"] = {"triggered": False, "reasons": [msg]}
            return True, [], diagnostics

        s5: List[str] = []
        if not proc.tmux_active:
            s5.append("tmux session 'training' is dead")
        if not proc.python_active:
            s5.append("train_skrl.py / train_marl.py process not detected")
        if not proc.log_fresh and proc.log_age_seconds > 180.0:
            s5.append(f"training log is stale ({proc.log_age_seconds:.1f}s > 180s)")
        if proc.gpu.vram_used_mb > 11500.0:
            s5.append(f"GPU VRAM exhaustion ({proc.gpu.vram_used_mb}MB > 11.5GB)")

        sents["sentinel_5_process_hang"] = {"triggered": bool(s5), "reasons": s5}
        if s5:
            failures.append(f"PROCESS_HANG: {'; '.join(s5)}")
            return False, failures, diagnostics
        if not batches:
            sents["status"] = "Awaiting initial batches"
            return True, [], diagnostics

        win = batches[-10:]
        last = batches[-1]
        spd = sum(b.speed for b in win) / len(win)
        avg_len = sum(b.ep_len for b in win) / len(win)
        max_len = max(b.len_max for b in win)
        rew = sum(b.rew for b in win) / len(win)
        max_rew = max(b.rew_max for b in win)
        wps_climbing = len(win) >= 2 and (win[-1].wps_cum > win[0].wps_cum)

        diagnostics["metrics"] = dict(
            latest_step=last.step,
            avg_speed=round(spd, 3),
            avg_ep_len=round(avg_len, 1),
            max_len_seen=max_len,
            avg_rew=round(rew, 1),
            max_rew_seen=round(max_rew, 1),
            wps_cum=last.wps_cum,
            wp_step=last.wp_step,
        )
        if last.step == self.state.get("last_seen_step", -1):
            return True, [], diagnostics

        # Sentinel 1: Crawling Trap Sentinel
        s1 = False
        if spd < 0.25 and avg_len >= 150.0:
            self.state["crawling_consecutive_count"] += 1
            s1 = self.state["crawling_consecutive_count"] >= 5
        else:
            c1 = self.state["crawling_consecutive_count"] - 1
            self.state["crawling_consecutive_count"] = max(0, c1)
        c1 = self.state["crawling_consecutive_count"]
        sents["sentinel_1_crawling"] = {
            "triggered": s1,
            "consecutive": c1,
            "avg_speed": spd,
        }
        if s1:
            failures.append(f"CRAWLING_TRAP: avg_speed={spd:.2f} m/s (< 0.25)")

        multi_branch = self._is_multi_branch_mode()

        # Sentinel 2: Corner 1 Apex Cliff / Understeer Lockup Sentinel (M005 single-loop only)
        s2 = False
        if multi_branch:
            sents["sentinel_2_apex_cliff"] = {
                "triggered": False,
                "skipped": "multi_branch_mode",
            }
        else:
            start_step = self.state.get("apex_cliff_eval_start_step", 0)
            if start_step == 0 or last.step < 300000:
                self.state["apex_cliff_eval_start_step"] = last.step
                self.state["step_window_max_len"] = max_len
            else:
                prev_max = self.state.get("step_window_max_len", 0)
                self.state["step_window_max_len"] = max(prev_max, max_len)
                if (last.step - start_step) >= 50000:
                    window_max = self.state["step_window_max_len"]
                    if window_max <= 300 and not (window_max == 0 and wps_climbing):
                        s2 = True
                    else:
                        self.state["apex_cliff_trigger_count"] = 0
                    self.state["apex_cliff_eval_start_step"] = last.step
                    self.state["step_window_max_len"] = max_len

            w_max = self.state.get("step_window_max_len", 0)
            ds = last.step - self.state.get("apex_cliff_eval_start_step", last.step)
            sents["sentinel_2_apex_cliff"] = dict(
                triggered=s2, window_max_len=w_max, step_delta=ds
            )
            if s2:
                failures.append(
                    f"CORNER1_APEX_CLIFF: max(Len)={w_max} <= 300 in 50k steps"
                )

        # Sentinel 3: Outer Shoulder Wall-Hugging Sentinel (M005 single-loop only)
        s3 = False
        if multi_branch:
            sents["sentinel_3_wall_hugging"] = {
                "triggered": False,
                "skipped": "multi_branch_mode",
            }
        else:
            if (
                last.step >= 100000
                and avg_len < 110.0
                and max_len < 300
                and spd >= 0.50
                and rew < 600.0
            ):
                self.state["wall_hugging_consecutive_count"] += 1
                s3 = self.state["wall_hugging_consecutive_count"] >= 15
            else:
                c3 = self.state["wall_hugging_consecutive_count"] - 1
                self.state["wall_hugging_consecutive_count"] = max(0, c3)
            c3 = self.state["wall_hugging_consecutive_count"]
            sents["sentinel_3_wall_hugging"] = {"triggered": s3, "consecutive": c3}
            if s3:
                failures.append(
                    f"WALL_HUGGING: ep_len={avg_len:.1f} < 110, max={max_len}"
                )

        # Sentinel 4: Policy Collapse & Divergence Sentinel
        s4 = False
        if math.isnan(rew) or math.isnan(avg_len):
            s4 = True
            failures.append("POLICY_COLLAPSE: Numerical NaN detected in telemetry")
        elif last.step >= 100000 and n_b >= 20 and rew < -500.0 and avg_len < 120.0:
            self.state["collapse_consecutive_count"] += 1
            if self.state["collapse_consecutive_count"] >= 10:
                s4 = True
                failures.append(f"POLICY_COLLAPSE: rew={rew:.1f}, len={avg_len:.1f}")
        else:
            c4 = self.state["collapse_consecutive_count"] - 1
            self.state["collapse_consecutive_count"] = max(0, c4)

        c4 = self.state["collapse_consecutive_count"]
        sents["sentinel_4_policy_collapse"] = {
            "triggered": s4,
            "consecutive": c4,
            "avg_rew": rew,
        }
        self.state["last_seen_step"] = last.step
        save_state(self.state)
        return len(failures) == 0, failures, diagnostics

    def execute_self_healing(
        self, failure_type: str, diagnostics: Dict[str, Any], force: bool = False
    ) -> bool:
        """Execute automated self-healing action matching the failure mode."""
        elapsed = time.time() - self.state.get("last_intervention_time", 0.0)
        is_hang = "PROCESS_HANG" in failure_type
        if not force and not is_hang and elapsed < su.DEFAULT_COOLDOWN_SEC:
            rem = su.DEFAULT_COOLDOWN_SEC - elapsed
            self.logger.warning(f"Cooldown active ({rem:.1f}s left). Skipping.")
            return False

        self.logger.critical(f"Executing self-healing intervention for: {failure_type}")
        summary, touched, restart_cmd = "", [], []
        f_up = failure_type.upper()

        if "PROCESS_HANG" in f_up or "HANG" in f_up:
            summary = (
                "Killed hanging processes and restarted via start_tmux_training.sh"
            )
            if not self.dry_run:
                subprocess.run("pkill -9 -f '[i]saac-sim|[t]rain_skrl.py'", shell=True)
                time.sleep(5)
            restart_cmd = self._build_start_cmd()
        elif "CRAWLING" in f_up:
            if self._is_multi_branch_mode():
                summary = "Crawling detected in multi-branch mode: restarting training cleanly"
            else:
                w = [0.30, 0.20, 0.20, 0.20, 0.10]
                summary = "Rebalanced sector_weights=[0.30, 0.20, 0.20, 0.20, 0.10] and lookahead_distance=1.2"
                touched.append(su.CURRICULUM_CFG_PATH)
                self._apply_curriculum_stage(
                    {"sector_weights": w, "lookahead_distance": 1.2}
                )
            restart_cmd = self._build_start_cmd()
        elif "CORNER1" in f_up or "APEX_CLIFF" in f_up or "CLIFF" in f_up:
            trigs = self.state.get("apex_cliff_trigger_count", 0) + 1
            self.state["apex_cliff_trigger_count"] = trigs
            if trigs == 1:
                summary = "Curriculum boost (Attempt 1): Sector 2 weight set to 70%"
                touched.append(su.CURRICULUM_CFG_PATH)
                w = [0.10, 0.70, 0.05, 0.10, 0.05]
                self._apply_curriculum_stage({"sector_weights": w})
            else:
                summary = f"Persistent Apex Cliff (Attempt {trigs}): Warm-restarting"
                self.state["apex_cliff_trigger_count"] = 0
                debiased_ckpt_path = self._resolve_restart_checkpoint()
                restart_cmd = self._build_start_cmd(debiased_ckpt_path)
        elif "WALL_HUGGING" in f_up or "HUGGING" in f_up:
            summary = "Wall-hugging detected: Warm-restarting training cleanly"
            debiased_ckpt_path = self._resolve_restart_checkpoint()
            restart_cmd = self._build_start_cmd(debiased_ckpt_path)
        elif "COLLAPSE" in f_up or "DIVERGENCE" in f_up:
            summary = "Policy Collapse detected: Warm-restarting training cleanly"
            debiased_ckpt_path = self._resolve_restart_checkpoint()
            restart_cmd = self._build_start_cmd(debiased_ckpt_path)

        su.write_diagnosis_file(failure_type, summary, diagnostics, self.dry_run)

        cnt = self.state.get("interventions_count", 0) + 1
        self.state["last_intervention_time"] = time.time()
        self.state["last_intervention_type"] = failure_type
        self.state["interventions_count"] = cnt
        self.state["crawling_consecutive_count"] = 0
        self.state["collapse_consecutive_count"] = 0
        self.state["wall_hugging_consecutive_count"] = 0
        save_state(self.state)

        if not self.dry_run:
            desc = f"Self-Healing: {failure_type}"
            su.log_to_cta_db("FIX", desc, "SUCCESS", ";".join(touched), summary)
        self.logger.info("Self-healing intervention successfully executed and logged.")
        self._spawn_detached_training(restart_cmd)
        return True

    def audit_checkpoint(
        self,
        ckpt_path: str,
        auto_heal: bool = True,
        steps: int = 150,
        debias: bool = True,
    ) -> Tuple[bool, Dict[str, Any]]:
        """Run headless regression audit across 5 sectors for a checkpoint."""
        if not os.path.isfile(ckpt_path):
            self.logger.error(f"Checkpoint not found for audit: {ckpt_path}")
            return False, {}

        debiased_ckpt_path = (
            su.debias_checkpoint_file(ckpt_path) if debias else ckpt_path
        )
        ckpt_key = su.format_checkpoint_key(debiased_ckpt_path)
        self.logger.info(f"🎯 Initiating Checkpoint Regression Audit for: {ckpt_key}")
        self.state["is_auditing"] = True
        save_state(self.state)

        proc = su.check_process_status(log_file=self.log_file)
        if proc.python_active or proc.tmux_active:
            self.logger.info("Stopping active training session to free GPU VRAM...")
            try:
                cmd_stop = ["tmux", "send-keys", "-t", "training:0.0", "C-c"]
                subprocess.run(cmd_stop, capture_output=True)
                time.sleep(10)
            except Exception:
                pass
            subprocess.run(
                "pkill -9 -f '[t]rain_skrl.py'", shell=True, capture_output=True
            )
            time.sleep(5)

        gs = su.query_gpu_stats()
        self.logger.info(f"VRAM free: {gs.vram_used_mb:.0f}/{gs.vram_total_mb:.0f} MB")

        auditor = f"{WORKSPACE_ROOT}/arcproLab/scripts/checkpoint_auditor.py"
        sh_path = "/home/arika/IsaacLab/isaaclab.sh"
        cmd = [
            sh_path,
            "-p",
            auditor,
            "--checkpoint",
            debiased_ckpt_path,
            "--steps",
            str(steps),
        ]
        if auto_heal and not self._is_multi_branch_mode():
            cmd.append("--auto_heal")

        self.logger.info(f"Executing auditor: {' '.join(cmd)}")
        passed, audit_output = False, ""
        try:
            env = {**os.environ, "TERM": "xterm"}
            kw = dict(
                cwd=WORKSPACE_ROOT, env=env, capture_output=True, text=True, timeout=400
            )
            res = subprocess.run(cmd, **kw)
            audit_output = res.stdout + "\n" + res.stderr
            if res.stdout:
                self.logger.info(res.stdout)
            if res.stderr and res.returncode != 0:
                self.logger.warning(res.stderr)
            passed = res.returncode == 0
            if passed:
                self.logger.info(f"✅ Checkpoint {ckpt_key} PASSED all sector audits!")
            else:
                self.logger.warning(f"⚠️ Checkpoint {ckpt_key} FAILED sector audits.")
        except subprocess.TimeoutExpired:
            self.logger.error(f"Audit timed out after 400s for {ckpt_key}")
        except Exception as e:
            self.logger.error(f"Audit failed with exception: {e}")

        audited = self.state.setdefault("audited_checkpoints", [])
        if ckpt_key not in audited:
            audited.append(ckpt_key)
        self.state["is_auditing"] = False
        save_state(self.state)

        self._spawn_detached_training(
            self._build_start_cmd(debiased_ckpt_path), wait_s=25.0
        )
        return passed, {
            "output": audit_output,
            "debiased_ckpt_path": debiased_ckpt_path,
        }

    def check_and_audit_new_checkpoints(self) -> bool:
        """Check for new unaudited agent_*.pt checkpoints on active git branch."""
        log_subdir = su.get_active_log_subdir(log_dir=self.log_dir)
        if not os.path.isdir(log_subdir):
            return False

        audited = set(self.state.get("audited_checkpoints", []))
        candidates: List[Tuple[float, str, str]] = []
        now = time.time()

        for root, _, files in os.walk(log_subdir):
            if "corrupted" in root:
                continue
            for f in files:
                if f.startswith("agent_") and f.endswith(".pt"):
                    ckpt_path = Path(root) / f
                    p_dir = ckpt_path.parent
                    run_dir = p_dir.parent if p_dir.name == "checkpoints" else p_dir
                    ckpt_key = f"{run_dir.name}/{ckpt_path.name}"
                    try:
                        mtime = ckpt_path.stat().st_mtime
                        if (now - mtime) >= 20.0 and ckpt_key not in audited:
                            candidates.append((mtime, str(ckpt_path), ckpt_key))
                    except Exception:
                        pass

        if not candidates:
            return False

        candidates.sort(key=lambda x: x[0], reverse=True)
        _, target_ckpt, target_key = candidates[0]
        self.logger.info(f"Found new unaudited checkpoint: {target_key}")

        audited_list = self.state.setdefault("audited_checkpoints", [])
        for _, _, old_key in candidates[1:]:
            if old_key not in audited_list:
                audited_list.append(old_key)
        su.process_checkpoint_probe_and_tuning(
            target_ckpt,
            target_key,
            self.logger,
            tune_curriculum=not self._is_multi_branch_mode(),
        )
        audited_list.append(target_key)
        save_state(self.state)
        return True


def run_daemon(sentinel: AutonomousSentinel, interval_sec: float = 15.0) -> None:
    """Run persistent monitoring loop."""
    sentinel.logger.info(f"Sentinel Daemon Active (interval={interval_sec}s)")
    cycle = 0
    try:
        while True:
            ok, failures, diag = sentinel.run_health_check()
            if not ok:
                sentinel.logger.warning(f"Unhealthy condition detected: {failures}")
                sentinel.execute_self_healing(failures[0], diag)
            elif diag.get("metrics"):
                m = diag["metrics"]
                vram = diag["process"]["gpu"]["vram_used_mb"]
                sentinel.logger.info(
                    f"Health OK | Step: {m['latest_step']} | "
                    f"Len: {m['avg_ep_len']:.1f} (max {m['max_len_seen']}) | "
                    f"Rew: {m['avg_rew']:.1f} | Spd: {m['avg_speed']:.2f} | VRAM: {vram:.0f}MB"
                )
            else:
                sentinel.logger.info("Health OK (Awaiting fresh rollouts)...")

            cycle += 1
            if cycle % 2 == 0:
                sentinel.check_and_audit_new_checkpoints()
            time.sleep(interval_sec)
    except KeyboardInterrupt:
        sentinel.logger.info("Autonomous Sentinel Daemon terminated by user.")


def main() -> None:
    p = argparse.ArgumentParser(description="ARCPro Autonomous Self-Healing Sentinel")
    p.add_argument("--daemon", action="store_true", help="Run daemon monitoring loop")
    p.add_argument("--check", action="store_true", help="Run single health check")
    p.add_argument("--status", action="store_true", help="Print sentinel status")
    p.add_argument("--dry-run", action="store_true", help="Evaluate without acting")
    p.add_argument("--interval", type=float, default=15.0, help="Daemon poll seconds")
    p.add_argument("--log-dir", type=str, default=None, help="Explicit SKRL log subdir")
    p.add_argument("--log-file", type=str, default=None, help="Explicit log file path")
    t_opts = (
        "crawling",
        "apex_cliff",
        "wall_hugging",
        "policy_collapse",
        "process_hang",
    )
    p.add_argument("--trigger", type=str, choices=t_opts, help="Manual trigger")
    p.add_argument("--force", action="store_true", help="Bypass intervention cooldown")
    p.add_argument("--audit", type=str, default="", help="Audit checkpoint path")
    p.add_argument("--audit-latest", action="store_true", help="Audit latest ckpt")
    p.add_argument("--probe", type=str, default="", help="Probe checkpoint path on CPU")
    p.add_argument(
        "--probe-latest", action="store_true", help="Probe latest ckpt on CPU"
    )
    p.add_argument("--verbose", action="store_true", help="Enable debug logging")
    args = p.parse_args()

    logger = su.setup_logger(verbose=args.verbose)
    sentinel = AutonomousSentinel(
        logger=logger,
        dry_run=args.dry_run,
        log_dir=args.log_dir,
        log_file=args.log_file,
    )

    if args.probe or args.probe_latest:
        target = args.probe or su.get_current_run_checkpoint(log_dir=args.log_dir)
        if not target:
            logger.error("No checkpoint found to probe.")
            sys.exit(1)
        res = su.process_checkpoint_probe_and_tuning(
            target, su.format_checkpoint_key(target), logger
        )
        sys.exit(0 if res else 1)
    if args.audit or args.audit_latest:
        target = args.audit or su.get_current_run_checkpoint(log_dir=args.log_dir)
        if not target:
            logger.error("No checkpoint found to audit.")
            sys.exit(1)
        logger.info(f"Manual regression audit requested for checkpoint: {target}")
        passed, _ = sentinel.audit_checkpoint(target, auto_heal=True)
        sys.exit(0 if passed else 1)

    if args.trigger:
        logger.info(f"Manual trigger requested for sentinel: {args.trigger}")
        _, _, diag = sentinel.run_health_check()
        tag = f"MANUAL_TRIGGER_{args.trigger.upper()}"
        sentinel.execute_self_healing(tag, diag, force=args.force)
        sys.exit(0)
    if args.status:
        sys.exit(su.print_status(sentinel))
    if args.daemon:
        run_daemon(sentinel, interval_sec=args.interval)
    else:
        ok, failures, diag = sentinel.run_health_check()
        if ok:
            m = diag.get("metrics", {})
            logger.info(
                f"✅ Sentinel Check PASSED (Step {m.get('latest_step', 'N/A')} | "
                f"Len {m.get('avg_ep_len', 'N/A')} | Rew {m.get('avg_rew', 'N/A')} | "
                f"Spd {m.get('avg_speed', 'N/A')} m/s)"
            )
            sys.exit(0)
        logger.warning(f"❌ Sentinel Check FAILED: {failures}")
        if not args.dry_run:
            sentinel.execute_self_healing(failures[0], diag)
        sys.exit(1)


if __name__ == "__main__":
    main()
