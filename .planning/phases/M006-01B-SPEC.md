# Milestone M006 — Phase 01b Specification: Full 3-Loop Continuous Directed Road Graph & Warm-Start Multi-Branch Training

**Milestone:** `M006: Smart Intersection Signals, Multi-Branch Topology & Dynamic Traffic Coordination`  
**Phase:** `01b-three-loop-continuous-graph`  
**Supersedes / Extends:** `.planning/phases/M006-01-SPEC.md` (Gates 1–3 open-ended prototype corridors)

---

## 1. Objective & Architectural Motivation

While Phase 01 (Gates 1–3) validated multi-branch splines, token-gated permeability, and vectorized FSM infrastructure on open-ended synthetic corridors, live multi-branch RL on `openStreetUSD/no_graph_sim_clean_1x.usda` requires **continuous closed-graph driving** with zero dead ends or phantom off-road cliffs.

Geometric inspection of `arcproLab/mdp/track_boundaries_1x.npz` established two physical facts about the USD map:
1. Only **`junction_55`** and **`junction_18`** are true 4-way intersections (`in_four_way_junction` in `arcproLab/mdp/track_topology.py`). Corner `C2` is a hairpin bordered by off-road void East/South.
2. All 4 physical two-way corridors (`SPINE`, `EAST`, `WEST`, `OUTER`) are standard right-hand-drive (RHD) 2-lane roads (~0.407 m lane width, zero overpasses/self-intersections), including the 3D elevated Outer Grand Loop (`Z <= 2.50 m`).

Phase 01b replaces open-ended branch stubs during multi-branch training with a **strongly connected 8-edge, 24-route continuous directed road graph** (`arcproLab/mdp/track_graph.py`) so robots traverse `J55` and `J18` indefinitely under randomized `turn_token in {-1.0 (Left), 0.0 (Straight), +1.0 (Right)}` commands.

### Zero-Regression Guarantee
Default single-loop M005 mode (`ARCPRO_RANDOMIZE_TURN_TOKENS=0`, `ARCPRO_THREE_LOOP_GRAPH` unset) remains 100% bit-exact with M005 behavior (`RewardCfg.intersection_exit_bonus` returns strictly `0.0`; `TrackManager` runs the 5,000-WP single-loop path; `events.py` uses `SECTOR_DEFS`).

---

## 2. Core Components

### 2.1 Pure-CPU Directed Road Graph (`arcproLab/mdp/track_graph.py`)
- **Zero `isaaclab`/`omni` imports** at top level; auto-caches to `arcproLab/mdp/track_graph_3loop.npz` with source-mtime validation against both `track_boundaries_1x.npz` and `track_graph.py`.
- **8 Directed RHD Edges (`EDGE_NAMES`, `0..7`):** `SPINE_S`, `SPINE_N`, `EAST_CCW`, `EAST_CW`, `WEST_CW`, `WEST_CCW`, `OUTER_CW`, `OUTER_CCW` (uniform in-degree = 3, out-degree = 3 across `J55` & `J18`).
- **24 C1-Smooth Padded Routes (`route_id = edge_id * 3 + turn_branch`):**
  - Uniform `GRAPH_DS = 0.0102826 m` spacing matching M005 reward/progress/lookahead scaling.
  - Each route concatenates `[incoming_edge] + [C1_intersection_connector] + [3.0m next-edge lookahead tail]`, with `route_handoff_idx` placed `0.50 m` past connector exit.
  - Verified against `track_boundaries_1x.npz`: **0 yellow median violations (`>= 0.170 m`)**, **0 non-junction white violations (`>= 0.170 m`)**, bounded connector curvature (`|kappa| <= 1.70 m^-1`), and strict signed polarity (`Left > 0`, `Straight ~ 0`, `Right < 0`).
- **12 Verified 3D Curriculum Spawns (`MULTI_BRANCH_SPAWN_SPECS`):**
  - 80% across all 8 junction approach runways (`3.0 m` upstream of `J55`/`J18`).
  - 20% mid-loop spawns across `EAST_CCW` (flat Leg 2 runway), `EAST_CW`, `WEST_CW`, and `OUTER_CW` (3D hill section).

### 2.2 Vectorized Runtime Routing, Rewards & Safety
- **`TrackManager` (`arcproLab/mdp/track_manager.py`):** Lazy `ensure_graph_loaded()` plus `route_ids`-aware `reset_indices`, `compute_errors` (with O(1) clean intersection handoff `last_indices - prev_conn_end`), `get_forward_waypoints`, and `get_lookahead_curvature`.
- **`RoadManager` (`arcproLab/mdp/road_manager.py`):** Auto-activates `graph_mode` when `ARCPRO_RANDOMIZE_TURN_TOKENS=1` or `ARCPRO_THREE_LOOP_GRAPH=1`, respects `ARCPRO_ALLOWED_TOKENS`, detects clean handoff at `route_handoff_idx`, increments `junction_completions`, emits `just_exited`/`exit_correct`, advances `current_edge_ids -> route_next_edge`, re-samples a fresh next-junction mission token, and emits `turn_token = mission_tokens` using a **branch-aware pre-turn window**: `pre_turn_lead = 65` WPs (`~0.67 m` before connector entry for `Right / +1.0` or when held at `go_signal < 0.5`) vs `45` WPs (`~0.46 m` for `Left / -1.0` and `Straight / 0.0`, which already includes the `0.30 m` straight approach prefix inside Left/Straight connectors), while outputting `0.0` in upstream straight double-yellow chutes to prevent Issue 119 desensitization.
- **`track_topology.py` & `terminations.py`:** `compute_step_road_state()` publishes `graph_mode_active`, `active_route_ids`, `current_edge_ids`, `just_exited`, `exit_correct`, and `junction_completions` prior to RewardManager. In graph mode, `in_branch_permeable_gate()` strictly masks ONLY the legacy single-loop synthetic barriers (the `in_stop_bar` transverse line and the Sector 4 `C2` eastern loop barrier when `~in_four_way_junction(x, y)`), leaving all physical 4-way white corner curbs at `J55` and `J18` 100% active (`hit_white` fatal at `< 0.04 m` and `boundary_penalty` active at `< 0.170 m` so Right-turn inner-apex curb clipping is never unpunished).
- **`rewards.py` & `arcpro_env_cfg.py`:** `waypoint_progress_reward` tracks `active_route_ids` (catching same-token Left->Left handoffs) and uses non-wrapping linear index deltas (required for `> 17,000`-WP `OUTER` routes). `RewardCfg.intersection_exit_bonus` (`weight = 25.0`) delivers a one-shot `+25.0` impulse upon clean `J55`/`J18` exit in graph mode (`0.0` in M005 mode).
- **`events.py`:** `reset_robot_curriculum_spawn()` samples 3D graph spawns (`base_z + 0.12`), supports `ARCPRO_FORCE_EDGE=0..7`, and synchronizes `rm.reset(..., spawn_edge_ids=...)` + `tm.reset_indices(..., route_ids=...)`.

### 2.3 Warm-Start Policy Unfreeze, Critic Mirror Canonicalization & Ops Guardrails
- **Warm-Start Checkpoint Selection & `log_std` Unfreeze (`arcproLab/scripts/train_skrl.py`):** Forensic weight/gradient attribution showed that M005 checkpoints past `750k` progressively re-allocated `turn_token` (`col 64`) from steering into throttle pre-braking (cutting curved span `-69%` and inverting straight-road token polarity by `900k`). Therefore **`agent_750000.pt`** (`mu_neutral_steer = -0.0006`, curved span `+0.4725`, `6/64` dead ReLUs) is the canonical warm-start source. Because converged M005 checkpoints saturate `log_std_parameter ≈ -11.26` (`sigma = 0.1353`, vanishing `tanh` gradient), `--warm_start_policy` loads ONLY `policy` weights, initializes a fresh Critic, `RunningStandardScaler`, and decoupled optimizers, and defaults `--reset_log_std` to `-0.5` (`sigma ≈ 0.294`, active gradient `> 0.85`). When `--reset_log_std` is passed alongside `--resume` (e.g. Stage 1 -> Stage 2 promotion), `train_skrl.py` also zeroes Adam `exp_avg`/`exp_avg_sq` momentum buffers for `log_std_parameter`. `checkpoint_interval` is set to `25000` (~2.2 h) to halve max OOM loss and accelerate early probes.
- **`ARCProCritic` Right-Turn Mirror Canonicalization (`arcproLab/agents/skrl_models.py`):** While `ARCProActor` is strictly mirror-equivariant by construction, `ARCProCritic` is an unconstrained 3-layer MLP over 12D telemetry. During Stage 1 (`-1.0, 0.0`), the Critic never saw `turn_token = +1.0` or `kappa < 0`, causing an uncalibrated `+527.0` pt value spike upon Stage 2 promotion. `ARCProCritic._canonicalize_telemetry()` folds all Right-turn states (`turn_token > 0.0`) into the Left-turn mirror frame via `TELEMETRY_MIRROR_SIGNS` (`critic_lr_diff == 0.000000`) while enforcing per-slot minimum running-variance floors (`_min_obs_var`).
- **Log Isolation (`train_skrl.py`, `start_tmux_training.sh`):** Multi-branch launches default `--log_suffix m006_3loop`, isolating checkpoints to `logs/ppo_skrl_<branch>_m006_3loop/` so M005 checkpoints are never overwritten.
- **Sentinel Safety (`autonomous_sentinel.py`, `sentinel_utils.py`):** Preserves `--multi_branch --allowed_tokens <csv>` (plus `--enable_go_signal` and `--reset_log_std` when active), resolves `_m006_3loop` log subdirectories automatically, skips M005-only Sentinels 2 & 3 (`CORNER1_APEX_CLIFF`, `WALL_HUGGING`), and skips mutating `curriculum_sectors.json` during CPU probes or regression audits.

---

## 3. Staged Curriculum & Promotion Gates

| Stage | Launch Flag | Allowed Tokens | Promotion Gate |
| :--- | :--- | :--- | :--- |
| **Stage 1** | `./start_tmux_training.sh --stage1 --warm_start <agent_750000.pt>` | `-1.0,0.0` (Left + Straight) | Stable multi-junction handoffs (`junction_completions >= 3/ep`), low `|mu_neutral_steer| <= 0.03`, strong Straight vs Left separation *(COMPLETE at `agent_175000.pt`: `Ep_Len = 1,412`, `max = 1,850`)* |
| **Stage 2** | `./start_tmux_training.sh --stage2 --resume <stage1_ckpt.pt> --reset_log_std -0.5` | `-1.0,0.0,1.0` (Left + Straight + Right) | Reliable 3-way command obedience across `J55` & `J18` including `EAST`, `WEST`, and `OUTER` 3D hill loop |

---

## 4. Verification Gate

- Pure-CPU invariant & 3-loop graph suite:
  ```bash
  ./venv/bin/pytest -m cpu -q
  ```
- Shell launcher syntax check:
  ```bash
  bash -n start_tmux_training.sh
  ```
