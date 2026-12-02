# Milestone M008 Specification: Camera-Only Asymmetric MARL (`DirectMARLEnv` + Equivariant CTDE MAPPO)

**Milestone:** `M008: Camera-Only Asymmetric MARL`  
**Phases:** `01-marl-mdp-core-and-fault-credit`, `02-direct-marl-env-multi-camera`, `03-batch-ctde-mappo-and-warmstart`, `04-staged-curriculum-and-overtaking`  
**Status:** `SPECIFIED & APPROVED (User Decisions A1–A3 Confirmed; Sequenced Immediately After M007-05 Gate)`  
**Execution Mode Recommendation:** `[EXECUTION MODE: SWARM (scatter_gather + generator_auditor)]`

---

## 1. Objective & Non-Negotiable Architecture Contracts

Transition ARCPro RL from single-ego + kinematic background traffic (`M007`) to **decentralized multi-ego autonomous fleets (`N = 2..3` articulated F1Tenth vehicles per world)** trained with **Centralized Training, Decentralized Execution (CTDE) Asymmetric MAPPO** across the 3-loop RHD USD track (`junction_55`, `junction_18`, `SPINE`, `EAST`, `WEST`, and `OUTER` `±26.7°` 3D hills):

1. **Zero-Regression Single-Agent Parity:** Existing single-agent `ManagerBasedRLEnv` (`ARCProEnvCfg`), `train_skrl.py`, `play_skrl.py`, and all `pytest -m cpu` contracts remain **100% bit-exact**.
2. **Pure Onboard Deployment Policy (`108D` `ARCProActor`, Zero V2V/GPS Leakage):** Every agent shares the **exact same `108D` `ARCProActor`** (`[64 RGB SpatialSoftmax keypoints | 12 masked onboard telemetry | 32 range-scan proximity bins]`, `21k` params, `ACTOR_MASKED_TELEMETRY_INDICES = (5, 6, 8, 9, 11)`). A trained MARL `.pt` checkpoint deploys identically onto 1, 2, or `N` physical Jetson Orin F1Tenth cars with zero inter-vehicle coordinate communication.
3. **12 GB RTX 3060 Constant-Tile Budget (`E × N = 48`):**
   - IsaacLab `TiledCamera._initialize_impl()` enforces `view.count == num_envs` per sensor instance while natively supporting multiple `TiledCamera` instances (`test_multi_tiled_camera.py`).
   - Instantiate `tiled_camera_0 .. tiled_camera_{N-1}` (`{ENV_REGEX_NS}/Robot_{i}/Chassis/CameraSensor`, `["rgb", "distance_to_image_plane"]`) with `E = 24, N = 2` (`48` tiles) in Stage 1 and `E = 16, N = 3` (`48` tiles) in Stages 2–3, keeping steady-state VRAM within **`~6.0–7.2 GB` (`< 10.5 GB` ceiling)**.
4. **Bypass of `skrl 1.3.0` Stock `MAPPO` Bugs via Batch-Stacked CTDE `TelemetryPPO`:**
   - Stock `IsaacLab/scripts/reinforcement_learning/skrl/train.py` exits on `skrl == 1.3.0 < 1.4.3`, and stock `skrl.multi_agents.torch.mappo.MAPPO` suffers from `N×` shared-weight optimizer step collisions, coupled Actor/Critic learning rates (violating Issue 122), missing `"truncated"` GAE boundary masking (violating Issue 125), non-equivariant world-frame `shared_states` (violating Issue 123), and missing $L_{\text{sym}}$ mirror regularization.
   - `SKRLMARLFlattenWrapper` stacks `(E, N, ...)` along the batch dimension `B = E * N = 48` into `TelemetryPPO`, preserving the 2-slot ping-pong non-aliasing buffer (`s_t.data_ptr() != s_{t+1}.data_ptr()`), decoupled Actor/Critic optimizers, exact $L_{\text{sym}} = 0.5$, and `time_limit_bootstrap=True`.
5. **Confirmed Domain Decisions (`A1`–`A3`):**
   - **A1 (Milestone Order):** Execute `M008` immediately after closing `M007-05`, followed by `M005.5`.
   - **A2 (Staged Overtaking Law):** Keep double-yellow median **100% lethal** throughout `M008` Stages 1–2; unlock gated straightaway overtaking (`pass_allowed`) around stalled/ultra-slow (`< 0.12 m/s`) vehicles in **Stage 3**.
   - **A3 (Dual Intersection Modes):** Train and benchmark **both** V2I `IntersectionNodeServer` arbitration (`go_signal` active) and **Pure-Camera Unarbitrated visual yielding** (`go_signal = 1.0` always) as a core research ablation.
6. **Submodule Isolation:** Zero edits to `arcproLab/policy_stack/`.

---

## 2. Phase 01 — Multi-Agent Pure-CPU MDP Core & Kinematic Fault Credit Assignment

**Execution Mode:** `[EXECUTION MODE: SWARM (scatter_gather + generator_auditor)]`

### 2.1 `GoSignalManager(E, N)` Generalization (`arcproLab/mdp/go_signal_manager.py`)
- Add `num_agents: int = 1` (`N = 1` preserves 1D `(E,)` tensors for full M006/M007 compatibility; `N > 1` shapes `state`, `dwell_counter`, `target_dwell_steps`, `depart_clear_counter`, `go_signal`, and `_stopped_in_zone` as `(E, N)`).
- Evaluate `VisualStopLineDetector` strictly on `(e, i)` camera frames where `needs_vision[e, i]` is `True`.
- When `use_server=True` and `num_agents > 1`, invoke `IntersectionAdapter.step_multi_agent(env_id=e, ...)` (`virtual_traffic_enabled=False`) so all `N` ego vehicles arbitrate `junction_55` and `junction_18` conflict zones live.
- Support per-episode `unarbitrated_mask: Tensor(E,)` (`ARCPRO_UNARBITRATED_PROB` in `[0.0, 1.0]`) holding `go_signal[e, :] = 1.0` to train pure-camera visual negotiation alongside V2I server arbitration.

### 2.2 Pure-CPU Fleet Core (`arcproLab/mdp/marl_fleet_core.py`, `<450` LOC, Zero `isaaclab`/`omni` Imports)
Reuses `compute_obb_collision_2d`, `compute_rss_safe_distance`, and `compute_frenet_lead_metrics` from `arcproLab/mdp/traffic_manager.py`:

1. **Structured Conflict-Free Multi-Ego Spawner (`sample_conflict_free_marl_spawns`):**
   - Scenario mix: `35%` `platoon_same_edge` (`Δs ∈ [1.85, 3.80] m`), `40%` `four_way_conflict` (orthogonal/opposing `J55`/`J18` approach runways `3.0 m` out), `15%` `oncoming_pair` + `OUTER` 3D hill ramps, `10%` `stalled_lead_straight` (Stage 3 overtaking).
   - Enforces pairwise Euclidean distance `>= 0.85 m`, same-lane longitudinal `Δs >= 1.80 m`, and zero junction-interior spawns.
2. **All-Pairs `(E, N, N-1)` Safety & `24D` Ego-Centric Centralized Critic State:**
   - Slots `[0..11]`: Ego's standard `12D` telemetry (`TELEMETRY_MIRROR_SIGNS`).
   - Slots `[12..17]`: Nearest in-corridor peer metrics (`opp_in_lane`, `d_gap_lead_norm`, `v_rel_lead`, `ttc_inv`, `rss_violation_ratio`, `nearest_opp_lat_signed`) — **100% semantically identical to M007's `18D` Critic**.
   - Slots `[18..23]` (`MARL_CRITIC_EXTRA_DIM = 6`):
     | Slot | Name | Mirror Sign | Definition |
     | :---: | :--- | :---: | :--- |
     | `18` | `peer2_d_gap_norm` | `+1.0` | Normalized distance to 2nd-closest relevant peer (`clamp(d / 5.0, 0, 1)`) |
     | `19` | `peer2_v_rel` | `+1.0` | Closing speed w.r.t. 2nd peer (`m/s`) |
     | `20` | `peer2_lat_signed` | `-1.0` | Signed lateral offset of 2nd peer in ego frame (`m`) |
     | `21` | `jct_priority_rank_norm` | `+1.0` | Ego arrival/priority rank at active junction (`0.0` = clear/first, `1.0` = must yield) |
     | `22` | `jct_conflict_ttc_inv` | `+1.0` | Max inverse TTC (`1 / max(TTC, 0.2)`) against crossing trajectories inside `J55`/`J18` |
     | `23` | `pass_corridor_clear` | `+1.0` | `1.0` iff Stage 3 `pass_allowed` & oncoming lane clear `>= 4.5 m`, else `0.0` |
3. **Kinematic At-Fault Collision Credit Assignment (`attribute_collision_fault`):**
   - Solves `DirectMARLEnv`'s `math.prod(terminated)` trap (`direct_marl_env.py:403`) without punishing innocent victims:
     - **Rear-end (`same_edge`, `|lat_diff| < 0.22 m`):** Trailing car (`s_i < s_j`) is `at_fault = True`; lead car is `at_fault = False` (unless `v_j < -0.02 m/s`).
     - **Wrong-lane head-on (`~in_four_way_junction`):** Car with `lat_err > +0.20 m` (outside valid `pass_allowed` window, or colliding during pass) is `at_fault = True`.
     - **4-way junction collision:** Car violating `go_signal <= 0.5` or entering junction box later (`entry_step_i > entry_step_j + 5`) is `at_fault = True`; simultaneous/ambiguous assigns both `at_fault = True`.
   - Any crash in `env_e` triggers an atomic reset of `env_e`: `at_fault` agents receive `terminated = True` and `-400.0` `termination_penalty`; innocent surviving peers in `env_e` receive `terminated = False, truncated = True` and `0.0` crash penalty so GAE bootstraps $\gamma V(s_{t+1})$ cleanly.

**Verification Gate:** `./venv/bin/pytest tests/test_m008_marl_core.py -m cpu -q`

---

## 3. Phase 02 — IsaacLab `ARCProDirectMARLEnv` & Multi-`TiledCamera` Scene

**Execution Mode:** `[EXECUTION MODE: SEQUENTIAL (cs-executor)]`

- **Files:** `arcproLab/arcpro_marl_env_cfg.py` (`<240` LOC) and `arcproLab/arcpro_marl_env.py` (`<450` LOC).
- Subclasses `DirectMARLEnvCfg` / `DirectMARLEnv` with `possible_agents = [f"agent_{i}" for i in range(num_agents)]`.
- Registers `robot_0 .. robot_{N-1}` (`F1Tenth_Metric.usd`, distinct diffuse chassis tint per slot so cameras see realistic peer car colors), `contact_forces_0 .. contact_forces_{N-1}`, `ground_contact_0 .. ground_contact_{N-1}`, and `tiled_camera_0 .. tiled_camera_{N-1}`.
- Instantiates a dedicated `TrackManager` over flattened batch `B = E * N` so `compute_marker_distances()`, `compute_errors()`, and `get_lookahead_curvature()` execute in **one vectorized GPU call** for all `E * N` cars.
- Overrides step reset reduction so `self.reset_buf[:] = any_agent_terminated | episode_timeout`, storing per-agent `fault_terminated[e, i]` and `innocent_truncated[e, i]` for `SKRLMARLFlattenWrapper`.

**Verification Gate:** Headless 200-step `16 envs × 3 agents` (`48` cameras) smoke & VRAM leak gate (`peak VRAM < 9.5 GB`, drift `< 10 MB`).

---

## 4. Phase 03 — Batch-Stacked Equivariant CTDE MAPPO & `18D -> 24D` Warm-Start

**Execution Mode:** `[EXECUTION MODE: SWARM (generator_auditor)]`

- **`arcproLab/agents/skrl_models.py`:** Generalize `ARCProCritic._load_from_state_dict()` to zero-pad any narrower checkpoint `(256, C_old) -> (256, C_new)` (`12 -> 18`, `12 -> 24`, or `18 -> 24`) with `obs_running_mean[C_old:C_new] = 0.0`, `obs_running_var[C_old:C_new] = 1.0`, and `_min_obs_var[18:24] = 0.25` (`0.000000` Step-0 value shock, `critic_lr_diff == 0.0`).
- **`arcproLab/agents/skrl_marl_wrapper.py` (`<300` LOC):**
  - Stacks `obs_dict["agent_0".."agent_{N-1}"]`, `tiled_camera_0..{N-1}` RGB + Depth, `(E, N, 24)` ego-centric Critic states, rewards, `fault_terminated`, and `time_out | innocent_truncated` into `(B = E*N, ...)` with a **2-slot ping-pong observation buffer**.
- **`arcproLab/scripts/{train_marl.py,play_marl.py}` & `start_tmux_training.sh`:**
  - Adds `--marl`, `--num_agents <2|3>`, `--marl_stage <1|2|3>`, and `--unarbitrated_prob <0..1>`, warm-starting directly from the M007 Stage C champion checkpoint.

**Verification Gate:** `./venv/bin/pytest tests/test_m008_ctde_invariants.py -m cpu -q`

---

## 5. Phase 04 — Staged Fleet Curriculum, Gated Overtaking & MARL Compliance Gate

**Execution Mode:** `[EXECUTION MODE: SEQUENTIAL (cs-executor)]`

1. **Stage 1 (`--marl --num_agents 2 --marl_stage 1`, `24 × 2 = 48` tiles):**
   - `unarbitrated_prob = 0.0` (100% `IntersectionNodeServer` `go_signal`), double-yellow **100% lethal**.
   - Trains 2-ego adaptive headway following, emergency stop cascades, stop-bar queuing, and V2I 4-way crossing.
2. **Stage 2 (`--marl --num_agents 3 --marl_stage 2`, `16 × 3 = 48` tiles):**
   - `unarbitrated_prob = 0.50` (`50%` V2I Server / `50%` Pure-Camera `go_signal = 1.0`), double-yellow **100% lethal**.
   - Adds `unshielded_conflict_ttc_penalty` inside `J55`/`J18` approach (`dist_g <= 1.10 m`) when a higher-priority crossing peer has `TTC < 1.8 s`, teaching pure visual yielding from `115°` RGB + `32`-bin depth alongside `OUTER` 3D hill spacing.
3. **Stage 3 (`--marl --num_agents 3 --marl_stage 3`, Gated Straightaway Overtaking — Decision A2):**
   - Injects `15%` stalled/limping vehicle episodes (`v_stalled <= 0.10 m/s` on straightaway segments `|kappa| < 0.15`, `dist_to_junction > 3.5 m`).
   - Defines `pass_allowed = opp_in_lane & (d_gap <= 1.40) & (v_lead < 0.12) & (|kappa| < 0.15) & (~in_four_way_junction) & oncoming_clear_4p5m`.
   - Latches an `active_pass_window` (`<= 120` steps / `2.4 s`) that temporarily lifts `hit_yellow`, `wrong_lane`, and yellow `boundary_penalty`, shifts target lateral offset to `+0.41 m` (left passing lane) until longitudinally clear (`s_ego > s_stalled + 0.65 m`), then restores RHD lane centering (`0.0 m`) with a left-lane linger penalty (`-1.5 pts/step` once clear) so policies **never** camp in the oncoming lane.
4. **Closed-Loop Multi-Ego Gate (`arcproLab/scripts/m008_marl_auditor.py`):**
   - Evaluates `16 envs × 3 agents` (`1,500` steps) across both **V2I Server-ON** and **Pure-Camera Unarbitrated** passes (plus Stage 3 stalled-car pass), requiring `0%` inter-car OBB collisions, `0%` gridlock timeouts, and `>= 95%` multi-car junction completions.
