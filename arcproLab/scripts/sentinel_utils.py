#!/usr/bin/env python3
"""Shared telemetry, process probe, checkpoint discovery, and state utilities."""

import datetime
import json
import logging
import os
import re
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional

WORKSPACE_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../.."))
LOG_FILE = os.environ.get("ARCPRO_LOG_FILE", f"{WORKSPACE_ROOT}/logs/skrl_phase1.log")
SENTINEL_LOG = f"{WORKSPACE_ROOT}/logs/sentinel.log"
SENTINEL_EVENTS_LOG = f"{WORKSPACE_ROOT}/logs/sentinel_events.jsonl"
DIAGNOSIS_FILE = f"{WORKSPACE_ROOT}/logs/SENTINEL_DIAGNOSIS.md"
STATE_FILE = f"{WORKSPACE_ROOT}/logs/sentinel_state.json"
CURRICULUM_CFG_PATH = f"{WORKSPACE_ROOT}/arcproLab/mdp/curriculum_sectors.json"
START_SCRIPT = f"{WORKSPACE_ROOT}/start_tmux_training.sh"
DEFAULT_COOLDOWN_SEC = 300.0
VENV_PYTHON = f"{WORKSPACE_ROOT}/venv/bin/python"
PROBE_SCRIPT = f"{WORKSPACE_ROOT}/arcproLab/scripts/checkpoint_probe.py"
DEBIAS_SCRIPT = f"{WORKSPACE_ROOT}/arcproLab/scripts/debias_checkpoint.py"
PROBE_LOG_PATH = f"{WORKSPACE_ROOT}/logs/checkpoint_probes.jsonl"


@dataclass
class MetricBatch:
    step: int
    rew: float
    rew_max: float
    ep_len: int
    len_max: int
    speed: float
    wps_cum: int
    wp_step: float
    raw_timestamp: float = 0.0


@dataclass
class GPUStats:
    vram_used_mb: float = 0.0
    vram_total_mb: float = 0.0
    gpu_util_pct: float = 0.0


@dataclass
class ProcessStatus:
    tmux_active: bool
    python_active: bool
    log_exists: bool
    log_fresh: bool
    log_age_seconds: float
    gpu: GPUStats


@dataclass
class SelfHealingAction:
    action_type: str
    summary: str
    restart_cmd: Optional[List[str]] = None
    curriculum_updates: Optional[Dict[str, Any]] = None
    new_curriculum_stage: Optional[int] = None


def get_active_branch() -> str:
    """Detect active git branch, falling back cleanly if git is unavailable."""
    try:
        cmd = ["git", "rev-parse", "--abbrev-ref", "HEAD"]
        out = subprocess.check_output(cmd, cwd=WORKSPACE_ROOT, text=True, timeout=3)
        return out.strip()
    except Exception:
        return "rollback/clean-baseline"


def _latest_dir_mtime(d: str) -> float:
    """Return the latest checkpoint or run directory mtime inside d (0.0 if none)."""
    latest = 0.0
    try:
        for root, _, files in os.walk(d):
            if "corrupted" in root:
                continue
            for f in files:
                if (
                    f.startswith("agent_") and f.endswith(".pt")
                ) or f == "best_agent.pt":
                    latest = max(latest, os.path.getmtime(os.path.join(root, f)))
        if latest == 0.0:
            for entry in os.scandir(d):
                latest = max(latest, entry.stat().st_mtime)
    except Exception:
        pass
    return latest


def get_active_log_subdir(
    branch: Optional[str] = None, log_dir: Optional[str] = None
) -> str:
    """Resolve the active SKRL log subdirectory for the active git branch.

    Never falls back to stale legacy directories when on a feature/experiment branch.
    Supports explicit `log_dir` or `ARCPRO_LOG_DIR` environment override, and resolves
    `_m006_3loop` multi-branch directories by env vars or most recent checkpoint mtime.
    """
    override = log_dir or os.environ.get("ARCPRO_LOG_DIR", "")
    if override:
        return os.path.abspath(override)
    tag = (branch or get_active_branch()).replace("/", "_")
    prefix = "ppo_skrl_"
    logs_dir = os.path.join(WORKSPACE_ROOT, "logs")
    branch_dir = os.path.join(logs_dir, f"{prefix}{tag}")
    m006_dir = os.path.join(logs_dir, f"{prefix}{tag}_m006_3loop")
    m008_dir = os.path.join(logs_dir, f"{prefix}{tag}_m008_marl")
    is_marl = os.environ.get("ARCPRO_MARL_NUM_AGENTS", "").strip() in ("2", "3")
    if is_marl:
        return m008_dir
    is_multi_branch = any(
        os.environ.get(k, "").strip().lower() in ("1", "true", "yes")
        for k in ("ARCPRO_THREE_LOOP_GRAPH", "ARCPRO_RANDOMIZE_TURN_TOKENS")
    )
    if is_multi_branch and os.path.isdir(m006_dir):
        return m006_dir
    if os.path.isdir(m006_dir) and os.path.isdir(branch_dir):
        if _latest_dir_mtime(m006_dir) > _latest_dir_mtime(branch_dir):
            return m006_dir
        return branch_dir
    if os.path.isdir(m006_dir):
        return m006_dir
    if os.path.isdir(branch_dir):
        return branch_dir
    skrl_dir = os.path.join(logs_dir, "skrl", "arcpro_car")
    if os.path.isdir(skrl_dir):
        return skrl_dir
    return m006_dir if is_multi_branch else branch_dir


def format_checkpoint_key(ckpt_path: str) -> str:
    """Return 'run_dir_name/ckpt_filename' to prevent cross-run name collisions."""
    p = Path(ckpt_path)
    run_dir = p.parent.parent if p.parent.name == "checkpoints" else p.parent
    return f"{run_dir.name}/{p.name}"


def get_current_run_checkpoint(log_dir: Optional[str] = None) -> str:
    """Find latest step checkpoint (or best_agent.pt fallback) in active run."""
    log_subdir = get_active_log_subdir(log_dir=log_dir)
    if not os.path.isdir(log_subdir):
        return ""
    best_ckpts, agent_ckpts = [], []
    for root, _, files in os.walk(log_subdir):
        if "corrupted" in root:
            continue
        for f in files:
            p = os.path.join(root, f)
            if f == "best_agent.pt":
                best_ckpts.append((os.path.getmtime(p), p))
            elif f.startswith("agent_") and f.endswith(".pt"):
                agent_ckpts.append((os.path.getmtime(p), p))
    if agent_ckpts:
        return sorted(agent_ckpts)[-1][1]
    return sorted(best_ckpts)[-1][1] if best_ckpts else ""


def setup_logger(verbose: bool = False) -> logging.Logger:
    """Setup dual console and file logging for Autonomous Sentinel."""
    lvl = logging.DEBUG if verbose else logging.INFO
    logger = logging.getLogger("autonomous_sentinel")
    logger.setLevel(lvl)
    logger.handlers.clear()
    os.makedirs(os.path.dirname(SENTINEL_LOG), exist_ok=True)
    fh = logging.FileHandler(SENTINEL_LOG)
    fh.setLevel(logging.DEBUG)
    fh.setFormatter(logging.Formatter("[%(asctime)s] [%(levelname)s] %(message)s"))
    logger.addHandler(fh)
    ch = logging.StreamHandler(sys.stdout)
    ch.setLevel(lvl)
    ch.setFormatter(logging.Formatter("[Sentinel] %(message)s"))
    logger.addHandler(ch)
    return logger


def load_state() -> Dict[str, Any]:
    """Load persistent sentinel state from JSON."""
    state: Dict[str, Any] = {
        "last_intervention_time": 0.0,
        "last_intervention_type": None,
        "interventions_count": 0,
        "crawling_consecutive_count": 0,
        "collapse_consecutive_count": 0,
        "wall_hugging_consecutive_count": 0,
        "last_seen_step": 0,
        "step_window_max_len": 0,
        "apex_cliff_eval_start_step": 0,
        "apex_cliff_trigger_count": 0,
        "audited_checkpoints": [],
    }
    if os.path.exists(STATE_FILE):
        try:
            with open(STATE_FILE, "r") as f:
                loaded = json.load(f)
                loaded.pop("step_window_start", None)
                state.update(loaded)
        except Exception:
            pass
    state.setdefault("audited_checkpoints", [])
    return state


def save_state(state: Dict[str, Any]) -> None:
    """Atomically save persistent sentinel state to JSON."""
    os.makedirs(os.path.dirname(STATE_FILE), exist_ok=True)
    tmp_path = STATE_FILE + ".tmp"
    with open(tmp_path, "w") as f:
        json.dump(state, f, indent=2)
    os.replace(tmp_path, STATE_FILE)


def query_gpu_stats() -> GPUStats:
    """Query nvidia-smi safely for GPU memory and utilization."""
    try:
        q = "--query-gpu=memory.used,memory.total,utilization.gpu"
        cmd = ["nvidia-smi", q, "--format=csv,nounits,noheader"]
        res = subprocess.check_output(cmd, timeout=3).decode("utf-8").strip()
        parts = [p.strip() for p in res.split(",")]
        if len(parts) >= 3:
            return GPUStats(float(parts[0]), float(parts[1]), float(parts[2]))
    except Exception:
        pass
    return GPUStats()


def check_process_status(
    max_stale_seconds: float = 180.0, log_file: Optional[str] = None
) -> ProcessStatus:
    """Check tmux session, process execution, and log freshness."""
    target_log = log_file or os.environ.get("ARCPRO_LOG_FILE", LOG_FILE)
    tmux_ok, py_ok = False, False
    try:
        cmd = ["tmux", "has-session", "-t", "training"]
        tmux_ok = subprocess.run(cmd, capture_output=True).returncode == 0
    except Exception:
        pass
    try:
        cmd = ["pgrep", "-f", "[t]rain_(skrl|marl).py"]
        py_ok = subprocess.run(cmd, capture_output=True).returncode == 0
    except Exception:
        pass
    log_exists = os.path.exists(target_log)
    log_age, log_fresh = 999999.0, False
    if log_exists:
        try:
            log_age = time.time() - os.path.getmtime(target_log)
            log_fresh = log_age <= max_stale_seconds
        except Exception:
            pass
    return ProcessStatus(
        tmux_ok, py_ok, log_exists, log_fresh, log_age, query_gpu_stats()
    )


_METRIC_PATTERN = re.compile(
    r"Step\s+(\d+)\s*\([^)]*\)\s*\|\s*Rew:\s*([-\d\.]+)\s*(?:\(max\s*([-\d\.]+)\))?\s*\|\s*"
    r"Len:\s*(\d+)\s*(?:\(max\s*(\d+)\))?\s*\|\s*Spd:\s*([-\d\.]+)\s*\|\s*WPs_cum:\s*(\d+)\s*\|\s*WPΔ_rew:\s*([-\d\.]+)"
)


def parse_recent_metrics(
    max_lines: int = 300, log_file: Optional[str] = None
) -> List[MetricBatch]:
    """Parse telemetry batches from the tail of the active training log."""
    target_log = log_file or os.environ.get("ARCPRO_LOG_FILE", LOG_FILE)
    if not os.path.exists(target_log):
        return []
    try:
        raw = subprocess.check_output(
            ["tail", "-n", str(max_lines), target_log], timeout=5
        )
        text = raw.decode("utf-8", errors="replace")
    except Exception:
        return []
    batches: List[MetricBatch] = []
    now = time.time()
    for line in text.splitlines():
        m = _METRIC_PATTERN.search(line)
        if m:
            rew, ep_len = float(m.group(2)), int(m.group(4))
            rmax = float(m.group(3)) if m.group(3) else rew
            lmax = int(m.group(5)) if m.group(5) else ep_len
            batches.append(
                MetricBatch(
                    int(m.group(1)),
                    rew,
                    rmax,
                    ep_len,
                    lmax,
                    float(m.group(6)),
                    int(m.group(7)),
                    float(m.group(8)),
                    now,
                )
            )
    return batches


def log_sentinel_event(
    action_type: str,
    description: str,
    status: str = "SUCCESS",
    files_touched: str = "",
    output_summary: str = "",
    milestone: str = "M006",
    phase: str = "01",
    task: str = "Autonomous Sentinel Self-Healing",
) -> None:
    """Append sentinel intervention/audit event to SENTINEL_EVENTS_LOG (never ClearSet DB)."""
    try:
        os.makedirs(os.path.dirname(SENTINEL_EVENTS_LOG), exist_ok=True)
        record = {
            "session_id": f"sentinel_{int(time.time())}",
            "timestamp": datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "milestone": milestone,
            "phase": phase,
            "task": task,
            "action_type": action_type,
            "description": description,
            "status": status,
            "files_touched": files_touched,
            "output_summary": output_summary,
        }
        with open(SENTINEL_EVENTS_LOG, "a", encoding="utf-8") as f:
            f.write(json.dumps(record) + "\n")
    except Exception as e:
        print(f"[Sentinel] Failed to log sentinel event: {e}", file=sys.stderr)


log_to_cta_db = (
    log_sentinel_event  # Backwards-compatible alias for sentinel/auditor callers
)


def write_diagnosis_file(
    failure_type: str, summary: str, diagnostics: Dict[str, Any], dry_run: bool = False
) -> None:
    """Write markdown diagnosis file upon self-healing intervention."""
    try:
        ts = datetime.datetime.now(datetime.timezone.utc).isoformat()
        with open(DIAGNOSIS_FILE, "w") as f:
            f.write(
                f"# SENTINEL SELF-HEALING DIAGNOSIS\n\n**Timestamp**: {ts}\n\n"
                f"**Failure Detected**: `{failure_type}`\n\n"
                f"**Action Taken**: {summary}\n\n**Dry Run**: {dry_run}\n\n"
                f"```json\n{json.dumps(diagnostics, indent=2)}\n```\n"
            )
    except Exception as e:
        print(f"[Sentinel] Failed to write diagnosis file: {e}", file=sys.stderr)


def print_status(sentinel: Any) -> int:
    """Print human-readable status summary and return exit code."""
    is_healthy, failures, diagnostics = sentinel.run_health_check()
    health_str = "✅ HEALTHY" if is_healthy else "❌ UNHEALTHY"
    print(f"\n=== AUTONOMOUS SENTINEL STATUS ===\nOverall Health: {health_str}")
    for f in failures:
        print(f"  - {f}")
    if diagnostics.get("metrics"):
        print("\nRolling Metrics (Last 10 Batches):")
        for k, v in diagnostics["metrics"].items():
            print(f"  {k}: {v}")
    proc = diagnostics.get("process", {})
    gpu = proc.get("gpu", {})
    tmux_s = "Running" if proc.get("tmux_active") else "Dead"
    py_s = "Active" if proc.get("python_active") else "Inactive"
    v_used, v_tot = gpu.get("vram_used_mb", 0), gpu.get("vram_total_mb", 0)
    print(
        f"\nProcess & GPU Status:\n  tmux session 'training': {tmux_s}\n"
        f"  Python process: {py_s}\n  Log age: {proc.get('log_age_seconds', 0):.1f}s\n"
        f"  GPU VRAM: {v_used:.0f} / {v_tot:.0f} MB ({gpu.get('gpu_util_pct', 0)}% util)\n\n"
        f"Last Intervention: {sentinel.state.get('last_intervention_type')} "
        f"at {sentinel.state.get('last_intervention_time')}\n"
        f"Total Interventions: {sentinel.state.get('interventions_count', 0)}\n"
        f"Audited Checkpoints: {sentinel.state.get('audited_checkpoints', [])}"
    )
    return 0 if is_healthy else 1


def probe_checkpoint_bias(ckpt_path: str) -> Optional[Dict[str, Any]]:
    """Instant CPU evaluation of policy steering bias and braking (~0.1s execution)."""
    if not os.path.isfile(ckpt_path):
        return None
    isaac_py = os.path.expanduser("~/IsaacLab/_isaac_sim/python.sh")
    py_bin = (
        VENV_PYTHON
        if os.path.exists(VENV_PYTHON)
        else (isaac_py if os.path.exists(isaac_py) else sys.executable)
    )
    cmd = [py_bin, PROBE_SCRIPT, ckpt_path, "--equivariant", "--json"]
    clean_env = {k: v for k, v in os.environ.items() if not k.startswith("PYTHON")}
    try:
        res = subprocess.run(
            cmd, capture_output=True, text=True, timeout=15, env=clean_env
        )
        if res.returncode == 0 and res.stdout.strip():
            metrics = json.loads(res.stdout.strip())
            os.makedirs(os.path.dirname(PROBE_LOG_PATH), exist_ok=True)
            with open(PROBE_LOG_PATH, "a") as f:
                f.write(json.dumps(metrics) + "\n")
            return metrics
        elif res.stderr:
            print(f"[Sentinel] Probe stderr: {res.stderr.strip()}", file=sys.stderr)
    except Exception as e:
        print(f"[Sentinel] Probe error on {ckpt_path}: {e}", file=sys.stderr)
    return None


def debias_checkpoint_file(ckpt_path: str, out_path: Optional[str] = None) -> str:
    """Run debias_checkpoint on ckpt_path and return the debiased checkpoint path."""
    if not os.path.isfile(ckpt_path):
        return ckpt_path
    try:
        from debias_checkpoint import debias_checkpoint

        debiased_ckpt_path = debias_checkpoint(ckpt_path, out_path=out_path)
        if debiased_ckpt_path and os.path.isfile(debiased_ckpt_path):
            return debiased_ckpt_path
    except Exception as e:
        print(f"[Sentinel] Debias error on {ckpt_path}: {e}", file=sys.stderr)
    return ckpt_path


def auto_tune_curriculum_bias(bias_metrics: Dict[str, Any]) -> Dict[str, Any]:
    """Dynamically adjust 5-sector curriculum weights based on probed policy bias."""
    bias = bias_metrics.get("mu_neutral_steer", 0.0)
    if bias > 0.08:
        new_weights = [0.30, 0.20, 0.20, 0.20, 0.10]
        reason = f"High left bias ({bias:+.4f} > 0.08): 50% straights immersion"
    elif bias > 0.04:
        new_weights = [0.25, 0.20, 0.20, 0.25, 0.10]
        reason = f"Moderate left bias ({bias:+.4f} > 0.04): 45% straights immersion"
    elif bias > 0.02:
        new_weights = [0.25, 0.20, 0.20, 0.20, 0.15]
        reason = f"Low left bias ({bias:+.4f} > 0.02): 45% straights centering"
    elif bias < -0.04:
        new_weights = [0.20, 0.35, 0.10, 0.25, 0.10]
        reason = f"Right bias ({bias:+.4f} < -0.04): Corner immersion"
    else:
        new_weights = [0.20, 0.20, 0.20, 0.20, 0.20]
        reason = f"Neutrality achieved ({bias:+.4f}): Uniform 20% distribution"

    curr_weights = [0.20, 0.20, 0.20, 0.20, 0.20]
    if os.path.exists(CURRICULUM_CFG_PATH):
        try:
            with open(CURRICULUM_CFG_PATH, "r") as f:
                cfg = json.load(f)
                curr_weights = cfg.get("sector_weights", curr_weights)
        except Exception:
            pass

    tuned = [round(w, 2) for w in curr_weights] != [round(w, 2) for w in new_weights]
    if tuned:
        try:
            sys.path.insert(
                0, os.path.abspath(os.path.join(WORKSPACE_ROOT, "arcproLab"))
            )
            from mdp.curriculum_config import update_curriculum_config

            update_curriculum_config({"sector_weights": new_weights})
            desc = f"Curriculum dynamic bias tune: {reason}"
            log_to_cta_db(
                "TUNE", desc, "SUCCESS", CURRICULUM_CFG_PATH, str(new_weights)
            )
        except Exception as e:
            print(f"[Sentinel] Failed to update curriculum: {e}", file=sys.stderr)

    return {
        "old_weights": curr_weights,
        "new_weights": new_weights,
        "tuned": tuned,
        "reason": reason,
        "bias": bias,
    }


def process_checkpoint_probe_and_tuning(
    ckpt_path: str,
    ckpt_key: str,
    logger: logging.Logger,
    auto_debias: bool = False,
    tune_curriculum: bool = True,
) -> Optional[Dict[str, Any]]:
    """Probe checkpoint, log telemetry, and optionally apply M005 curriculum tuning."""
    logger.info(f"🎯 Probing checkpoint weights (CPU): {ckpt_key}")
    res = probe_checkpoint_bias(ckpt_path)
    if not res:
        logger.warning(f"Failed to probe checkpoint: {ckpt_key}")
        return None

    bias = res["mu_neutral_steer"]
    t_steer = res["mu_turn_steer"]
    r_steer = res.get("mu_right_turn_steer", 0.0)
    d_steer = res["delta_turn_steer"]
    brake = res["mu_turn_throt"]
    stop_throt = res.get("mu_stop_throt", None)
    sig = res["sigma_steer"]
    status_tag = "🏆 TARGET MET" if res["is_neutral"] else "⚠️ ACTIVE BIAS"
    stop_str = f" | Stop Throt: {stop_throt:+.4f}" if stop_throt is not None else ""
    logger.info(
        f"[Probe] {ckpt_key} | Neutral Steer: {bias:+.4f} ({status_tag}) | "
        f"Turn Steer L/R: {t_steer:+.4f}/{r_steer:+.4f} (Δ={d_steer:+.4f}) | "
        f"Pre-Brake: {brake:+.4f}{stop_str} | σ_steer: {sig:.4f}"
    )

    if auto_debias and abs(bias) > 0.05:
        debiased_ckpt_path = debias_checkpoint_file(ckpt_path)
        res["debiased_ckpt_path"] = debiased_ckpt_path
        logger.info(f"[Sentinel] Generated debiased checkpoint: {debiased_ckpt_path}")

    if tune_curriculum:
        tuning = auto_tune_curriculum_bias(res)
        if tuning and tuning.get("tuned"):
            logger.info(
                f"[Sentinel] 🔄 Dynamic Curriculum Tuned: {tuning['reason']} -> {tuning['new_weights']}"
            )
    if res["is_neutral"]:
        logger.info(
            f"🏆 Checkpoint {ckpt_key} has achieved straightaway neutrality (|bias| <= 0.02)! "
            "Policy is ready for full-lap autonomous driving in debug.sh!"
        )
    return res
