# Reward & Architecture Failure-Mode Ledger

> **Verbatim Historical Archive:** The complete chronological log of Issues 1–120 (177 KB, Jul–Nov 2026) is preserved verbatim in [`archive/reward_tuning_history_full_issues_1_120.md`](../archive/reward_tuning_history_full_issues_1_120.md).
> **Rule:** Code and `pytest -m cpu` contract tests override Markdown on conflict. Consult this ledger before changing rewards, terminations, observation masking, or curriculum spawns to avoid repeating known failure loops.

---

## 1. Distilled Anti-Regression Invariants (Issues 1–116)

| Failure Class | Issue Nos. | Root Cause That Repeatedly Broke Training | Mandatory Invariant / Fix |
| :--- | :--- | :--- | :--- |
| **Suicide / Endless-Runner Loophole** | 1–6, 11, 19, 40, 61, 69, 79, 82 | Unbounded linear speed/progress rewards or oversized step penalties (`boundary_penalty` covering center of 0.50m lane, or `stationary` > `termination`) made crashing faster mathematically optimal. | Keep `termination_penalty` (`-400.0`) substantial enough to wipe out short-sprint profits, keep a zero-penalty center corridor (`BOUNDARY_WARN_MARGIN = 0.170m`), and never let step penalties make living worse than crashing. |
| **Stationary / Donut / Spinning-Top Farming** | 8, 14, 27, 34, 35, 37, 38, 50, 52, 64, 66–68, 83–86 | Rewarding raw body velocity, survival existence, `abs(throttle)`, or positive `steer^2` allowed parking or spinning in circles with `WPs_cum = 0`. | Progress must use centerline waypoint advancement (`waypoint_progress_reward`), gate shaping rewards by velocity (`clamp(speed / 0.20, 0, 1)`), and pair with `stagnation_termination` (`25 WPs / 100 steps` while `go_signal > 0.5`). |
| **IsaacLab `dt` Scaling Illusion** | 7, 73, 75 | `RewTerm` multiplies outputs by `step_dt = 0.02`; blindly multiplying all weights by `50x` caused over-penalization collapse, while raw return scales (`-100`, `-50`) multiplied by large weights crushed positive rewards. | Always verify effective per-step AND per-second reward budgets (`weight * raw_return * step_dt`) before changing any single weight. |
| **F1Tenth Root `+X` Backwards / Yaw `+pi`** | 31, 54, 56–58, 70 | The F1Tenth USD physics root `+X` points toward the rear wing (`-X` is nose-forward). Missing `+pi` yaw offset or wrong velocity sign inverted heading reward and triggered instant gate kills. | Keep forward drive velocity sign and `+pi` yaw / `track_dir` alignment consistent across `observations.py`, `rewards.py`, and `terminations.py` via `track_topology.compute_step_road_state()`. |
| **Kinematics & Elevation Limits** | 15, 17, 32, 43, 47, 48, 104, 117 | Frictionless tires, 5 Nm wheelie torque, RWD front-wheel lockup, ±35° PhysX steer joint clamping, `max_height = 0.50m` on a `Z = 2.50m` 3D hill, or `ground_contact = 1.0N` killed cars during suspension sag. | Maintain AWD, tire friction (`1.2 / 0.8`), ±55° steer joints (`max_steering_angle = 0.68 rad`), `max_height = 3.50m`, 20-step spawn grace period, and `ground_contact` tolerance (`50.0N`). |
| **Spatial Pooling & Telemetry Cheating** | 25, 36, 91, 93, 96 | ResNet `AdaptiveAvgPool2d((1,1))` destroyed left/right geometry (0.9974 cosine similarity); leaking `lat_err`/`head_err`/`distance` to the Actor allowed open-loop memorization; `play_skrl.py` `* 0.30` cap hid steering capability. | Use `SpatialSoftmax2d` keypoints (`skrl_models.py`), populate all 12 telemetry slots in `observations.py` for the privileged Critic, and mask `ACTOR_MASKED_TELEMETRY_INDICES = (5, 6, 8, 9, 11)` inside `ARCProActor._mask_actor_telemetry()` on a `.clone()`. |
| **Curriculum Blind Spots & Apex Immersion** | 95, 99, 113 | 100% start-line spawning starved corner transitions; spawning mid-apex from standstill with 0 steer had 0% cold-start survival; fleet rolling averages hid per-sector failures. | Never spawn inside a curve apex; give every sector ≥1.5m straight runway (`SECTOR_DEFS` in `track_topology.py`), keep all 5 sectors active, and evaluate with deterministic per-sector audits (`checkpoint_auditor.py`). |
| **Permissive Boxes & Double-Yellow Masking** | 107, 112, 116 | Wide rectangular permissive boxes zeroed yellow-line penalties/resets, teaching the car to drive into oncoming lanes. | Double-yellow median is **never** permeable anywhere; restrict white-line permeability strictly to `in_branch_permeable_gate()` (stop bar + active multi-branch straight/right exits). |
| **VRAM Leak & Tmux Suicide** | 110 | `ObservationManager` cloning RGB images (`+5.56 MB/step`) caused 12 GB OOM; synchronous `tmux kill-session` inside sentinel killed the sentinel itself. | Read camera RGB directly from static sensor GPU buffer in `SKRLFlattenWrapper` using preallocated 2-slot ping-pong buffers; always restart via detached `start_new_session=True` + stripped `TMUX`. |

---

## 2. Active Modern-Era Ledger (21k Spatial Softmax / Equivariant / M006 Era)

### Issue 117: Spatial Softmax Keypoints, Fused YUV & 3D Elevation Unlock
- **Root Cause:** Dense spatial FC layers (`453k` params) were sample-inefficient and struggled to separate yellow median vs. white lines under glare; `max_height = 0.50m` falsely killed climbs on the `Z = 2.50m` USD hill.
- **Fix:** Deployed Levine et al. `SpatialSoftmax2d` (`32` continuous `(x, y)` keypoints, `21,476` params), BT.601 YUV option, `max_height = 3.50m`, and preserved `15°` forward-bumper camera mount `pos=(0.22, 0.0, 0.18)`.
- **Invariant:** Pre-Issue-117 `453k` checkpoints in `archive/landmark_checkpoints/` are state-dict incompatible with the `21k` model.

### Issue 118: Sentinel Destructive Pruning & Incompatible Landmark Rollback Loop
- **Root Cause:** Sentinel 2 executed `shutil.rmtree` on active runs and fell back to incompatible `453k` landmarks, triggering an infinite crash/restart loop.
- **Fix:** Disabled destructive checkpoint pruning permanently, cleared obsolete `453k` fallbacks, and lowered Sentinel 2 apex-cliff threshold to `300` steps.

### Issue 119: Ping-Pong Observation Non-Aliasing, True AAC Unmasking & Zero-Delay `kappa`
- **Root Cause (5 compounding bugs):**
  1. Single static `_flat_obs_buffer` overwritten in-place made `s_t == s_{t+1}` inside SKRL `RandomMemory` (assigning `-400` crash penalties to post-reset spawn states).
  2. `observations.py` zeroed slots `[8, 9, 11]` at the source, blinding `ARCProCritic`.
  3. `intersection_expert_reward` lacked Ackermann curvature feedforward (`delta_ff = atan(L * kappa) / delta_max`) and read 1-step stale `env.extras["kappa"]` from `observations.py`.
  4. Premature `turn_token = -1.0` inside straight double-yellow chutes trained `ARCProActor` to ignore `turn_token`.
  5. Single-point `+2.0m` lookahead overshot 1.1m 90° corners.
- **Fix:** 2-slot ping-pong ring buffer (`skrl_wrappers.py`), live 12-D `observations.py` + clone-and-mask inside `ARCProActor`, `compute_step_road_state()` called inside `terminations.py` before `RewardManager`, Ackermann feedforward, track-aligned turn boxes, and 5-point windowed max-magnitude `get_lookahead_curvature()`. Mandatory `--fresh` rule when buffer aliasing or blind Critic poisoned a lineage.

### Issue 120: Autoregressive `prev_drive` Lockup, Sector 4 Runway Spawn & Stagnation Reset Fix
- **Root Cause:** Unmasked `prev_drive` (slot 6) created an autoregressive braking lockup (`0.06–0.12 m/s`); gating `lookahead_kappa` on `|turn_token| > 0.1` blinded straightaway pre-braking; Sector 4 spawned at `(-6.000, -7.118)` already inside curve/turn-token; `intersection_expert_reward` lacked a velocity gate; `stagnation_termination` copied previous episode's `cum_wp` on `episode_length_buf == 1`.
- **Fix:** Canonical `ACTOR_MASKED_TELEMETRY_INDICES = (5, 6, 8, 9, 11)` in `track_topology.py`, continuous unmasked `lookahead_kappa` (slot 10), Sector 4 moved to `(-7.000, -7.100)` straight runway, velocity-gated `intersection_expert_reward`, `stagnation_termination` raised to `25 WPs / 100 steps` with zero-reset on `episode_length_buf <= 1`, and `SKRLFlattenWrapper.reset()` fix.

### Issue 121: Intersection Wrong-Lane Entry & Guidance Curvature Sign Inversion
- **Root Cause:** Multiplying `kappa` by `track_dir = -1.0` inverted Ackermann feedforward steering (`delta_ff < 0`, steering RIGHT into a LEFT turn); oversized `in_inter_box` (`Y <= -2.20`) and symmetric `|dist_y - dist_w|` centering rewarded driving centered inside the oncoming West lane (`>+400 pts/step`).
- **Fix:** Used `kappa` directly without `-1.0` flip in `intersection_expert_reward`, sharpened `steer_match` to `-12.0`, added explicit `in_wrong_lane_intersection()` fatal termination + negative centering penalty, and unified spatial predicates inside `track_topology.py`.

### Issue 122: Corner 1 Exit Turn-Token Cliff, 48-Env Lighting/Overlap & Eval Symmetry Bugs
- **Root Cause:**
  1. Abrupt `in_c1_turn` cutoff dropped `turn_token` mid-exit while centrifugal momentum remained.
  2. `env_spacing = 30.0m` overlapped the `44.74m x 42.90m` track across 48 envs (casting hover shadows) and cloned 48 `DistantLight`s inside the per-env Track prim (`Bot_L = 235–245` vs 1-env).
  3. `play_skrl.py` / `checkpoint_auditor.py` left `training=True` DR active during deterministic eval; `sentinel_utils.probe_checkpoint_bias` omitted `--equivariant`; `ARCProCritic` running stats used `persistent=False`.
- **Fix:** Unified single-source `track_topology.py` + repaired `track_boundaries_1x.npz` (`0` violations at `0.170m`), decoupled Actor/Critic optimizers + `RunningStandardScaler` + `asinh` Critic distance compression + smooth `tanh` `log_std`, equivariant frontend `G(I)` + parity head + `L_sym`, persistent Critic stats, `--equivariant` CPU probe, and `M006` Multi-Branch Gates 1–3 (`tests/test_multi_branch_gates.py`, `44/44` passing).

### Issue 123: Stage 2 Right-Turn Inner-Apex White-Curb Masking, Critic Mirror/Variance Spikes & Phase 02 Stop-Bar Calibration
- **Root Cause (4 multi-branch / stop-bar bugs):**
  1. `in_branch_permeable_gate()` masked `hit_white` and `boundary_penalty` across the entire `3.0m x 3.0m` 4-way junction boxes (`in_multi_branch_intersection`) whenever `turn_token > -0.5` (`Straight/0.0` or `Right/+1.0`). Because `track_boundaries_1x.npz` already contains zero transverse white barriers inside `J55`/`J18` (only real 90° corner curbs), masking `hit_white` inside `J55`/`J18` allowed Stage 2 Right-turn rollouts to clip the inner-right white corner curb (`dist_w < 0.04m`) penalty-free until exiting the junction box (`|lat_err| > 0.50m`).
  2. Right-turn connectors enter their `R ≈ 0.42m` curve immediately at `conn_start` (`0.46m` after `pre_turn_lead = 45`), whereas Left-turn connectors include a `0.30m` straight approach inside the junction (`0.76m` total pre-arc lead), giving Right turns `40%` less pre-braking lead time.
  3. While `ARCProActor` is strictly mirror-equivariant, `ARCProCritic` is an unconstrained MLP over 12D telemetry; after Stage 1 (`-1.0, 0.0`), unseen Right-turn states (`turn_token = +1.0, kappa < 0`) triggered a `+527.0` pt Critic value spike (`V_R = +360.7` vs `V_L = -166.3`), and constant `go_signal = 1.0` collapsed `obs_running_var[1] -> 1e-4` ($\sigma = 0.01$), causing a `100x` z-score explosion (`-100.0`) on untrained Kaiming weights when `go_signal = 0.0` activates.
  4. `StopLineDetectorConfig` defaulted to a 60° FOV / 80%-width ROI (`[0.10, 0.90]`) that ingested longitudinal outer white lane lines on the physical `115.17°` HFOV (`focal_length = 12.7, horizontal_aperture = 40.0`), `15°`-pitched front-bumper camera, and `AckermannAction.process_actions()` gated `wheel_vel_targets` without zeroing `self._processed_actions[:, 1]` (`prev_drive`).
- **Fix:**
  1. Restricted `in_branch_permeable_gate()` strictly to `in_stop_bar` and the legacy Sector 4 `C2` open-branch corridor (`~in_four_way_junction(x, y)`), keeping all `J55`/`J18` white corner curbs 100% lethal and penalized; extended branch-aware `pre_turn_lead = 65` (`~0.67m`) for Right turns and red-light holds.
  2. Added `ARCProCritic._canonicalize_telemetry()` (folding `turn_token > 0` into the Left-turn mirror frame via `TELEMETRY_MIRROR_SIGNS` for `0.000000` Left/Right Critic asymmetry), per-slot `_min_obs_var` floor (`[0.25, 1.0, 1.0, 1e-4, ...]`), and `_load_from_state_dict` auto-zeroing of collapsed (`var <= 1.5e-4`) curriculum slots (`go_signal`, `goal_dist`).
  3. Calibrated `StopLineDetectorConfig` to the `115°` HFOV / `15°` pitch pinhole geometry (`roi_top=0.45, roi_bottom=0.88, roi_left=0.30, roi_right=0.70`), gated `GoSignalManager` behind `ARCPRO_ENABLE_GO_SIGNAL` + 8-arm RHD `in_stop_bar` / `in_stop_bar_approach` pre-gates + `_stopped_in_zone` dwell latch, and zeroed `self._processed_actions[:, 1]` during red lights.

### Issue 124: Turn-Token Starvation Past 375k, Episode Over-Cruising & Red-Light Slope Creep
- **Root Cause (3 compounding bugs):**
  1. `episode_length_s = 3000.0` (150,000 steps) meant non-crashing vehicles spent >95% of their rollouts cruising long flat/outer loops where `turn_token = 0.0`. By Step 425k, straightaway vision gradients completely drowned out command tokens, collapsing `straight_token_span` from `+0.2040` (Step 250k) down to `+0.0104` (desensitization causing 8 connector drift failures in 36-env audit).
  2. Approach arm spawns were only 80% weighted, with 20% on mid-loop sections that produced zero intersection training.
  3. Red-light brake shaping in `curvature_speed_reward` and `intersection_expert_reward` targeted `raw_drive <= -0.80`, allowing gravity to produce `0.06–0.21 m/s` slope creep under Shield-OFF.
- **Fix:**
  1. Rebalanced `MULTI_BRANCH_SPAWN_SPECS` to 96% approach runways (12% per arm across all 8 approach arms) and 4% mid-loop.
  2. Configured `ARCPRO_EPISODE_LENGTH_S=180.0` for multi-branch training in `start_tmux_training.sh` and `arcpro_env_cfg.py`, increasing intersection encounters from ~40/hr to >900/hr.
  3. Tightened `red_throttle_excess` threshold from `-0.80` to `-0.95`, forcing full electrical brake holding to eliminate creep.
  4. Rolled back warm-start checkpoint to `agent_350000.pt` (`straight_token_span = +0.1222`, `mirror_equiv_err = 0.0`) with `--reset_log_std -0.5` to unfreeze policy exploration.

### Issue 125: Unwired `time_out=True` Horizon Truncation & Phase 03 `policy_stack` Arbitration Traps
- **Root Cause:**
  1. `ARCPRO_EPISODE_LENGTH_S=180.0` set `env.max_episode_length = 9000` in `ARCProEnvCfg.__post_init__()`, but `TerminationCfg` lacked a `DoneTerm(..., time_out=True)` entry. In IsaacLab `ManagerBasedRLEnv`, `reset_time_outs` (`truncated`) stays permanently `False` without an explicit `time_out=True` term, allowing surviving Phase 02 envs to run `>225k` uninterrupted steps without re-sampling 96% approach spawns.
  2. Bridging `arcproLab/policy_stack/` (`IntersectionNodeServer` / `SchedulerCore`) directly to `arcproLab/mdp/` hits 5 silent integration traps: inverted `TurnCommand` sign (`LEFT=+1` vs MDP `-1.0`), `state["yaw"]` `+pi` rear-wing offset, `v = 0.0 m/s` TTI inflation in `_time_gap_violated()` falsely granting `go_signal = 1.0` while cross-traffic is mid-junction, `LocalTransport.send_intent()` overwriting `registered_at`/`phase` on every poll, and zombie `_priority_order` queue entries on junction transitions without `clear_agent()`.
- **Fix:**
  1. Added `episode_timeout()` in `arcproLab/mdp/terminations.py` wired as `time_out = DoneTerm(func=mdp_done.episode_timeout, time_out=True)` in `TerminationCfg` (zero crash penalty since `termination_penalty` reads `reset_terminated`, and GAE bootstraps `next_val` on `truncated=True`).
  2. Hosted the pure-CPU dual-intersection (`J55` + `J18`, 8-edge RHD, 288-entry conflict matrix) arbiter, `effective_speed` `v = 0` clamp, zombie-free `clear_agent()` lifecycle, and optional `LoopbackTcpTransport` inside `arcproLab/mdp/intersection_adapter.py` with zero edits to the `arcproLab/policy_stack/` submodule.

### Issue 126: M007 96% Lead-Car Spawn Starvation, Inverted Depth-Obstacle Throttle & Unwired `_opp_go_signals`
- **Root Cause (3 compounding Stage A/B/C bugs caught by `m007_traffic_auditor.py` & `checkpoint_probe.py`):**
  1. `MULTI_BRANCH_SPAWN_SPECS` (`track_graph.py`) spawned Ego `3.00 m` before `edge_end_m` on `96%` of episodes, while `traffic_manager.py:_try_place()` clamped `s_clamped <= edge_end_m - 1.25` (`1.75 m` ahead) and rejected `< 1.80 m`, silently suppressing `slot 0` (Stage A static hazard & Stage B/C IDM lead car) on `96%` of all training episodes.
  2. Because `slot 0` almost never spawned, `32`-bin depth inputs only activated on adjacent-lane oncoming cars and distant track props during fast cruising, causing PPO to learn **positive throttle (`+0.28..+0.997`, `delta_depth_throt = +0.15..+1.04`)** on `0.35 m` frontal obstacles across every checkpoint from `200k` to `1.35M` (`7/24` rear-end OBB collisions in Pass 2).
  3. `traffic_manager.py:705` read `env.extras["_opp_go_signals"]`, but `track_topology.py` never invoked `IntersectionAdapter.step_multi_agent()` to populate it (and `step_multi_agent` only tracked `idx < num_agents`), allowing perpendicular `slot 1` cross-traffic to run red lights at `J55`/`J18` (`4` OBB T-bones in Pass 1).
- **Fix:**
  1. When `traffic_stage > 0`, `events.py` samples `55%` long traffic-corridor spawns (`8–28 m` runway on `EAST`/`WEST`/`OUTER`) alongside `45%` `3.0 m` approach runways; `traffic_manager.py` relaxes the clamp to `edge_end_m - 1.00` (keeping `>= 1.80 m` safe gap) and mixes `35%` `ROLE_STATIC` hazards + `65%` slow `ROLE_LEAD_IDM` cars in Stage 3.
  2. Added per-`agent_id` `_agent_active_junction` tracking in `IntersectionAdapter.step_multi_agent()`, `TrafficManager.build_opponent_intersection_states()`, and live `_opp_go_signals` arbitration in `track_topology.py:compute_step_road_state()`.
  3. Added one-shot `--reset_depth_weights` in `train_skrl.py` / `start_tmux_training.sh` (zero-reinitializing `policy_head.0.weight[:, 76:108]` cleanly on warm-start) and depth-obstacle telemetry in `checkpoint_probe.py`.



