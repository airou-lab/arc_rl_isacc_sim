# AGENTS.md — ARCPro RL (Isaac Sim / IsaacLab / SKRL)

> **Source-of-Truth Rule:** Executable code and `pytest -m cpu` contract tests override Markdown on any conflict. Do not duplicate live symbol tables or coordinate literals into prose.

## Core Commands

- **Fast pure-CPU invariant & contract suite (~6s, no Isaac Sim):**
  ```bash
  ./venv/bin/pytest -m cpu -q
  ```
- **CPU equivariant steering-bias & indoor sim-to-real probes (~0.1–2s):**
  ```bash
  ./venv/bin/python arcproLab/scripts/checkpoint_probe.py <ckpt.pt> --equivariant --json
  ./venv/bin/python arcproLab/scripts/m010_indoor_probe.py <ckpt_or_dir> --video logs/cosmos_demos/smoke_mp4s/demo_0_front_cam.mp4
  ```
- **Jetson Orin ONNX export & 10m depth-clipped Cosmos MP4 export (pure CPU via Isaac Sim Python):**
  ```bash
  /home/arika/IsaacLab/_isaac_sim/python.sh arcproLab/scripts/export_actor_onnx.py --checkpoint <ckpt.pt> --output logs/deploy/actor.onnx
  /home/arika/IsaacLab/_isaac_sim/python.sh arcproLab/scripts/cosmos_hdf5_to_mp4.py --input_file <demo.hdf5> --output_dir <out_dir> --max_depth 10.0
  ```
- **5-sector / MARL headless Isaac Sim regression gates (stop training first if VRAM > 9 GB):**
  ```bash
  /home/arika/IsaacLab/isaaclab.sh -p arcproLab/scripts/checkpoint_auditor.py --checkpoint <ckpt.pt> --steps 200
  /home/arika/IsaacLab/isaaclab.sh -p arcproLab/scripts/m008_marl_auditor.py --checkpoint <ckpt.pt> --steps 1500
  ```
- **Training & headed GUI playback:**
  - `./start_tmux_training.sh` (auto-resumes latest checkpoint on active branch in tmux `training`; `--fresh` for Step 0).
  - High-fidelity month-scale MARL training: `/home/arika/IsaacLab/isaaclab.sh -p arcproLab/scripts/train_marl.py --headless --enable_cameras --num_envs 16 --num_agents 3 --marl_stage 3 --unarbitrated_prob 0.35 --high_fidelity --resume <ckpt.pt>`
  - `./debug.sh --sector <1..5>` (headed GUI evaluation; needs ~2.3 GB free VRAM).
- **Mini-City 3DGUT lane/spawn extraction & DLSS/TAA-off GUI inspection:**
  ```bash
  logs/nurec_recon/.venv_recon/bin/python arcproLab/scripts/extract_minicity_lanes.py --work_dir <recon_dir> --use_3dgut --max_spawns 16
  /home/arika/IsaacLab/isaaclab.sh -p arcproLab/scripts/view_minicity_gui.py --usdz <twin.usdz> --lanes_json <lanes.json> --spawn_id S00
  ```
- **Fast code search:** Use `rg` (respects root `.ignore`, excluding `venv/`, `archive/`, `logs/`, `runs/`, `openStreetUSD/`, `arcpro-rl-course/`, `.cs/`, and binary assets).

## Canonical Context & State

- **Active state & next steps:** `RESUME HERE.md` + ClearSet SQLite DBs in `.cs/cs_turns.db` and `.cs/cs_codebase.db` (`cs`, `cs-sync`, `cs-gate`).
- **Roadmap & phase specs:** `.planning/ROADMAP.md`, `.planning/phases/M005.5-SPEC.md`, `.planning/phases/M006-01-SPEC.md`, `.planning/phases/M006-01B-SPEC.md`, `.planning/phases/M006-02-SPEC.md`, `.planning/phases/M006-03-SPEC.md`, `.planning/phases/M007-SPEC.md`, `.planning/phases/M008-SPEC.md`, `.planning/phases/M009-SPEC.md`, and `.planning/phases/M010-SPEC.md`.
- **RL failure-mode archaeology:** `.planning/reward_tuning_history.md` (consult before editing rewards, terminations, or curriculum spawns; verbatim Issues 1–120 archived in `archive/reward_tuning_history_full_issues_1_120.md`).
- **Deep RL debugging runbook:** `.agents/skills/rl-deep-audit/SKILL.md` (6-gate forensic audit; telemetry table contract-checked by `tests/test_agent_doc_contracts.py`).
- **Legacy directories (do not treat as active truth):** `archive/` (incl. `archive/legacy_gsd_202606_202609/` and `archive/legacy_planning_docs/`), `arcpro-rl-course/`, and `arcproLab/policy_stack/` (separate git submodule imported outside itself only by `arcproLab/mdp/go_signal_manager.py` and `arcproLab/mdp/intersection_adapter.py`).

## Non-Negotiable RL & Architecture Invariants

1. **RGB-only vision policy:** Never remove `--enable_cameras` from training or leak privileged map coordinates to `ARCProActor`. Populate all 12 slots in `arcproLab/mdp/observations.py` for the privileged Critic; mask `ACTOR_MASKED_TELEMETRY_INDICES` only on a `.clone()` inside `ARCProActor._mask_actor_telemetry()`.
2. **Single source of truth for track geometry & telemetry:** All corner/intersection predicates, `SECTOR_DEFS`, `TELEMETRY_NAMES`, and `ACTOR_MASKED_TELEMETRY_INDICES` live in `arcproLab/mdp/track_topology.py` with **zero** `isaaclab` or `omni` imports at top level. Never duplicate coordinate boxes in downstream modules.
3. **IsaacLab step execution order (`terminations -> rewards -> observations`):** `rewards.py` must never depend on `env.extras` keys written solely by `observations.py`. All shared road-state keys are computed once per step via `track_topology.compute_step_road_state()` during `terminations.white_line_contact()`.
4. **Replay-buffer non-aliasing:** `SKRLFlattenWrapper` must preserve its 2-slot ping-pong observation buffer (`s_t.data_ptr() != s_{t+1}.data_ptr()`).
5. **Sentinel vs. ClearSet separation:** `arcproLab/scripts/sentinel_utils.py` logs automated daemon events to `logs/sentinel_events.jsonl`—never into `.cs/cs_turns.db`.
6. **Grug simplicity & safety:** Prefer flat modules (`<500` LOC target) and `pytest -m cpu` gates over new daemons or heavy abstractions. Never kill live tmux `training` or modify git history without explicit user approval.
