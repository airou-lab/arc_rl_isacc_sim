"""Pure-CPU Contract Suite for Agent Docs, Telemetry Parity, MDP `env.extras` Ordering,
Sentinel Log Isolation, and Search Exclusions (`tests/test_agent_doc_contracts.py`).
"""

from __future__ import annotations

import ast
import json
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest

ROOT_DIR = Path(__file__).resolve().parent.parent
ARCPRO_LAB_DIR = ROOT_DIR / "arcproLab"
SCRIPTS_DIR = ARCPRO_LAB_DIR / "scripts"
for _p in (str(ROOT_DIR), str(ARCPRO_LAB_DIR), str(SCRIPTS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from mdp.track_topology import (
    ACTOR_MASKED_TELEMETRY_INDICES,
    TELEMETRY_DIM,
    TELEMETRY_NAMES,
)

pytestmark = pytest.mark.cpu


def _extract_extras_keys(py_path: Path) -> tuple[set[str], set[str]]:
    """AST-extract literal `env.extras` keys written vs. read in a Python file."""
    tree = ast.parse(py_path.read_text(encoding="utf-8"), filename=str(py_path))
    writes: set[str] = set()
    reads: set[str] = set()

    def _is_extras_attr(node: ast.AST) -> bool:
        return isinstance(node, ast.Attribute) and node.attr == "extras"

    def _const_str(node: ast.AST) -> str | None:
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            return node.value
        return None

    for node in ast.walk(tree):
        if isinstance(node, ast.Subscript) and _is_extras_attr(node.value):
            key = _const_str(node.slice)
            if key is not None:
                if isinstance(node.ctx, ast.Store):
                    writes.add(key)
                elif isinstance(node.ctx, ast.Load):
                    reads.add(key)
        elif (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute)
            and _is_extras_attr(node.func.value)
            and node.args
        ):
            key = _const_str(node.args[0])
            if key is None:
                continue
            if node.func.attr == "get":
                reads.add(key)
            elif node.func.attr == "setdefault":
                writes.add(key)
                reads.add(key)
            elif node.func.attr == "pop":
                reads.add(key)
    return writes, reads


def test_rl_deep_audit_skill_matches_track_topology_telemetry_contract():
    """Verify `.agents/skills/rl-deep-audit/SKILL.md` matches live telemetry & masking constants."""
    skill_path = ROOT_DIR / ".agents" / "skills" / "rl-deep-audit" / "SKILL.md"
    assert skill_path.is_file(), f"Missing skill file: {skill_path}"
    text = skill_path.read_text(encoding="utf-8")

    # Parse Section 1 markdown table rows (allowing leading indentation):
    # | `0` | `64` | `turn_token` | Actor + Critic | ... |
    row_re = re.compile(
        r"^\s*\|\s*`(\d+)`\s*\|\s*`(\d+)`\s*\|\s*`([^`]+)`\s*\|\s*([^|]+?)\s*\|",
        re.MULTILINE,
    )
    rows = row_re.findall(text)
    assert len(rows) == TELEMETRY_DIM, (
        f"Expected {TELEMETRY_DIM} telemetry rows in SKILL.md, found {len(rows)}"
    )

    parsed_names = []
    parsed_critic_only = []
    for slot_s, head_s, feat_name, consumer in rows:
        slot = int(slot_s)
        head_idx = int(head_s)
        assert head_idx == 64 + slot, (
            f"SKILL.md slot {slot} has actor head idx {head_idx}, expected {64 + slot}"
        )
        parsed_names.append((slot, feat_name.strip()))
        if "critic only" in consumer.lower():
            parsed_critic_only.append(slot)

    parsed_names.sort(key=lambda item: item[0])
    assert [idx for idx, _ in parsed_names] == list(range(TELEMETRY_DIM))
    assert tuple(name for _, name in parsed_names) == TELEMETRY_NAMES, (
        f"SKILL.md telemetry names drifted from track_topology.TELEMETRY_NAMES: "
        f"{tuple(name for _, name in parsed_names)} != {TELEMETRY_NAMES}"
    )
    assert tuple(sorted(parsed_critic_only)) == tuple(
        sorted(ACTOR_MASKED_TELEMETRY_INDICES)
    ), (
        f"SKILL.md Critic-ONLY slots {tuple(sorted(parsed_critic_only))} != "
        f"ACTOR_MASKED_TELEMETRY_INDICES {ACTOR_MASKED_TELEMETRY_INDICES}"
    )

    # Also verify VISUAL_FEATURE_DIM constant mentioned in SKILL.md matches skrl_models.py
    skrl_models_src = (ARCPRO_LAB_DIR / "agents" / "skrl_models.py").read_text(
        encoding="utf-8"
    )
    m_dim = re.search(r"^VISUAL_FEATURE_DIM\s*=\s*(\d+)", skrl_models_src, re.MULTILINE)
    assert m_dim is not None, "Could not locate VISUAL_FEATURE_DIM in skrl_models.py"
    visual_dim = int(m_dim.group(1))
    assert f"VISUAL_FEATURE_DIM = {visual_dim}" in text, (
        f"SKILL.md must reference VISUAL_FEATURE_DIM = {visual_dim}"
    )
    assert 'ckpt["value"]' in text, (
        'SKILL.md Gate 6 must reference SKRL checkpoint key ckpt["value"]'
    )
    assert 'ckpt["critic"]' not in text, (
        'SKILL.md must not reference non-existent ckpt["critic"] key'
    )


def test_rewards_never_depend_on_observations_only_extras():
    """Enforce IsaacLab execution order: rewards.py cannot consume keys written ONLY by observations.py."""
    mdp_dir = ARCPRO_LAB_DIR / "mdp"
    topo_w, _ = _extract_extras_keys(mdp_dir / "track_topology.py")
    term_w, _ = _extract_extras_keys(mdp_dir / "terminations.py")
    events_w, _ = _extract_extras_keys(mdp_dir / "events.py")
    rew_w, rew_r = _extract_extras_keys(mdp_dir / "rewards.py")
    obs_w, _ = _extract_extras_keys(mdp_dir / "observations.py")

    pre_reward_producers = topo_w | term_w | events_w | rew_w
    obs_only_keys = obs_w - pre_reward_producers
    illegal_reads = rew_r & obs_only_keys
    assert not illegal_reads, (
        f"rewards.py reads env.extras keys produced ONLY in observations.py (1-step stale!): "
        f"{sorted(illegal_reads)}"
    )

    # Core spatial road-state keys read by rewards.py must be produced before RewardManager
    required_pre_reward = {
        "lat_err",
        "head_err",
        "kappa",
        "dist_y",
        "dist_w",
        "dist_g",
        "lookahead_kappa",
        "turn_token",
        "go_signal",
    }
    missing = required_pre_reward - (topo_w | term_w)
    assert not missing, (
        f"Required pre-reward spatial keys missing from track_topology/terminations: {sorted(missing)}"
    )


def test_sentinel_logging_writes_jsonl_not_clearset_db(tmp_path, monkeypatch):
    """Verify sentinel event logging writes JSONL and never opens ClearSet `.cs/cs_turns.db`."""
    import sentinel_utils as su

    events_file = tmp_path / "sentinel_events.jsonl"
    monkeypatch.setattr(su, "SENTINEL_EVENTS_LOG", str(events_file))

    assert not hasattr(su, "CTA_DB_PATH"), (
        "sentinel_utils should not keep legacy CTA_DB_PATH SQLite coupling"
    )
    su.log_to_cta_db(
        "FIX",
        "Self-Healing: TEST_EVENT",
        "SUCCESS",
        "curriculum_sectors.json",
        "dry verification",
    )

    assert events_file.is_file()
    lines = events_file.read_text(encoding="utf-8").strip().splitlines()
    assert len(lines) == 1
    rec = json.loads(lines[0])
    assert rec["action_type"] == "FIX"
    assert rec["description"] == "Self-Healing: TEST_EVENT"
    assert rec["status"] == "SUCCESS"


def test_ignore_and_reward_history_hygiene():
    """Verify root `.ignore` excludes bulk dirs/binaries and reward history has unique issue numbers."""
    ignore_path = ROOT_DIR / ".ignore"
    assert ignore_path.is_file(), (
        "Root .ignore file is required for clean ripgrep searches"
    )
    ignore_lines = {
        line.strip()
        for line in ignore_path.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.strip().startswith("#")
    }
    required_ignores = {
        "venv/",
        "archive/",
        "logs/",
        "runs/",
        "openStreetUSD/",
        "arcpro-rl-course/",
        ".cs/",
        "*.npz",
        "*.bak",
        "*.pt",
        "*.pth",
        "*.db",
    }
    missing_ignores = required_ignores - ignore_lines
    assert not missing_ignores, (
        f"Root .ignore missing required exclusions: {sorted(missing_ignores)}"
    )

    history_path = ROOT_DIR / ".planning" / "reward_tuning_history.md"
    assert history_path.is_file()
    history_text = history_path.read_text(encoding="utf-8")
    issue_nums = re.findall(r"^###\s+Issue\s+(\d+)\b", history_text, re.MULTILINE)
    assert len(issue_nums) == len(set(issue_nums)), (
        f"Duplicate Issue headers found in reward_tuning_history.md: {issue_nums}"
    )


def test_start_tmux_training_cli_flag_parsing_and_phase02_doc_contracts(tmp_path):
    """Verify start_tmux_training.sh parses Stage 2 + Phase 02 flags without clobbering EXPLICIT_CKPT,
    rejects unknown -* flags before tmux kill-session, and AGENTS.md / M006-02-SPEC.md exist.
    """
    spec_01b = ROOT_DIR / ".planning" / "phases" / "M006-01B-SPEC.md"
    spec_02 = ROOT_DIR / ".planning" / "phases" / "M006-02-SPEC.md"
    spec_03 = ROOT_DIR / ".planning" / "phases" / "M006-03-SPEC.md"
    assert spec_01b.is_file(), f"Missing spec file: {spec_01b}"
    assert spec_02.is_file(), f"Missing spec file: {spec_02}"
    assert spec_03.is_file(), f"Missing spec file: {spec_03}"

    agents_md = (ROOT_DIR / "AGENTS.md").read_text(encoding="utf-8")
    assert "M006-01B-SPEC.md" in agents_md, "AGENTS.md must reference M006-01B-SPEC.md"
    assert "M006-02-SPEC.md" in agents_md, "AGENTS.md must reference M006-02-SPEC.md"
    assert "M006-03-SPEC.md" in agents_md, "AGENTS.md must reference M006-03-SPEC.md"

    launcher = ROOT_DIR / "start_tmux_training.sh"
    assert launcher.is_file()

    # Create hermetic stub binaries for tmux and pkill so real sessions are never touched
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir(parents=True, exist_ok=True)
    tmux_log = tmp_path / "tmux_calls.log"
    tmux_stub = bin_dir / "tmux"
    tmux_stub.write_text(
        f'#!/bin/bash\necho "$@" >> "{tmux_log}"\nexit 0\n',
        encoding="utf-8",
    )
    tmux_stub.chmod(0o755)

    pkill_stub = bin_dir / "pkill"
    pkill_stub.write_text("#!/bin/bash\nexit 0\n", encoding="utf-8")
    pkill_stub.chmod(0o755)

    env = dict(os.environ)
    env.pop("TMUX", None)
    env["PATH"] = f"{bin_dir}:{env.get('PATH', '')}"

    # 1. Unknown -* flag must fail with exit code 1 BEFORE calling tmux kill-session
    bad_res = subprocess.run(
        ["bash", str(launcher), "--unknown-flag"],
        cwd=str(tmp_path),
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    assert bad_res.returncode != 0
    assert "Unknown option '--unknown-flag'" in bad_res.stderr
    assert not tmux_log.exists(), (
        "start_tmux_training.sh must reject unknown flags before invoking tmux kill-session!"
    )

    # 2. Combined Stage 2 + resume + reset_log_std + enable_go_signal + phase3 must preserve flags
    ok_res = subprocess.run(
        [
            "bash",
            str(launcher),
            "--stage2",
            "--resume",
            "/tmp/fake.pt",
            "--reset_log_std",
            "-0.5",
            "--phase3",
        ],
        cwd=str(tmp_path),
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    assert ok_res.returncode == 0, f"Launcher failed: {ok_res.stderr}"
    assert tmux_log.is_file()
    recorded = tmux_log.read_text(encoding="utf-8")
    assert "--resume /tmp/fake.pt" in recorded
    assert "--reset_log_std -0.5" in recorded
    assert "--log_suffix m006_3loop" in recorded
    assert 'ARCPRO_ALLOWED_TOKENS="-1.0,0.0,1.0"' in recorded
    assert "ARCPRO_ENABLE_GO_SIGNAL=1" in recorded
    assert "ARCPRO_INTERSECTION_SERVER=1" in recorded


def test_policy_stack_imported_only_by_allowed_mdp_adapters():
    """Enforce AGENTS.md contract: outside policy_stack/ and tests/, only go_signal_manager & intersection_adapter import policy_stack."""
    allowed = {
        (ARCPRO_LAB_DIR / "mdp" / "go_signal_manager.py").resolve(),
        (ARCPRO_LAB_DIR / "mdp" / "intersection_adapter.py").resolve(),
    }
    policy_stack_root = (ARCPRO_LAB_DIR / "policy_stack").resolve()
    violations: list[str] = []
    for py_path in ARCPRO_LAB_DIR.rglob("*.py"):
        resolved = py_path.resolve()
        if policy_stack_root in resolved.parents or resolved in allowed:
            continue
        tree = ast.parse(resolved.read_text(encoding="utf-8"), filename=str(resolved))
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom) and node.module:
                if (
                    "policy_stack" in node.module
                    or node.module == "agent"
                    or node.module.startswith("agent.")
                ):
                    violations.append(
                        f"{resolved.relative_to(ROOT_DIR)}:{node.lineno} ({node.module})"
                    )
            elif isinstance(node, ast.Import):
                for alias in node.names:
                    if (
                        "policy_stack" in alias.name
                        or alias.name == "agent"
                        or alias.name.startswith("agent.")
                    ):
                        violations.append(
                            f"{resolved.relative_to(ROOT_DIR)}:{node.lineno} ({alias.name})"
                        )
    assert not violations, (
        f"Unauthorized imports from policy_stack/agent.*: {violations}"
    )
