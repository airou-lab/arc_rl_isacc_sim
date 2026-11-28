# Milestone M007 Specification: Multi-Robot Fleet Interaction, 32-Bin Depth Corridor Perception & Hardware-Ready TTC Safety

**Milestone:** `M007: Multi-Robot Fleet Interaction & Forward Obstacle Detection / Avoidance`  
**Phases:** `01-depth-corridor-equivariance`, `02-kinematic-traffic-opponents`, `03-rss-ttc-rewards-and-critic`, `04-sensor-agnostic-hardware-bridge`  
**Status:** `IMPLEMENTED & CPU-VERIFIED (Phases 01–04 Complete; GPU VRAM/Compliance Gate Pending Training Transition)`  
**Execution Mode Recommendation:** `[EXECUTION MODE: SWARM (scatter_gather + generator_auditor)]`

---

## 1. Objective & Non-Negotiable Architecture Contracts

Introduce dynamic multi-vehicle traffic across the 3-loop right-hand-drive (RHD) USD track (`junction_55`, `junction_18`, `SPINE`, `EAST`, `WEST`, and the `Z <= 2.50 m` `±26.7°` `OUTER` 3D hill loop) and equip `ARCProActor` with a low-latency, sensor-agnostic **32-bin 1D forward range scan** derived from `TiledCamera` `distance_to_image_plane` while preserving:

1. **Zero-Regression Opt-In Defaults:** With `ARCPRO_ENABLE_DEPTH=0` and `ARCPRO_TRAFFIC_STAGE=0` (defaults), all M005 single-loop and M006 Phases 01–03 multi-branch / traffic-signal behaviors, observation shapes (`25100`), parameter counts (`21,476`), and `pytest -m cpu` contracts remain **100% bit-exact**.
2. **RGB + Onboard Range-Only Vision Policy (No Privileged Leakage):** `ARCProActor` consumes ONLY `[64 RGB SpatialSoftmax keypoints | 12 masked onboard telemetry | 32 range-scan proximity bins]` (`108` dims). Privileged traffic kinematics (`opp_in_lane`, `d_gap`, `v_rel`, `ttc_inv`, `rss_ratio`, `nearest_opp_lat`) reside exclusively in `ARCProCritic` (`12D -> 18D`).
3. **Exact Bilateral Mirror Equivariance (`mirror_equiv_err < 1e-5`):** Both `ARCProActor._forward_equivariant_head()` and `telemetry_ppo.mirror_observation_batch()` flip the 32 range bins via `torch.flip(depth_bins, dims=[-1])` alongside `SpatialSoftmax` parity and `TELEMETRY_MIRROR_SIGNS`.
4. **IsaacLab Step Ordering (`terminations -> rewards -> observations`):** `TrafficManager` executes once per step inside `track_topology.compute_step_road_state()` alongside `GoSignalManager` and `IntersectionAdapter` so `terminations.py` and `rewards.py` consume zero-delay traffic state without reading `observations.py`.
5. **Submodule Isolation & 12 GB RTX 3060 Budget:** Zero edits to `arcproLab/policy_stack/`. Incremental GPU VRAM for depth + `K <= 3` kinematic opponents across 48 envs is bounded to **`~60–140 MB`** (with optional `--num_envs 32..40` fallback flag if host desktop + RTX AOV peaks near `11.0 GB`).
6. **Strict RHD Lane Geometry Reality:** RHD lane width is `0.407 m` (`track_graph.py:265`), F1Tenth outer wheel width is `0.285 m` (`2 × 0.285 = 0.570 m > 0.407 m`), and double-yellow medians are strictly lethal (`dist_y < 0.008 m`, `AGENTS.md` / Issue 116). Therefore M007 trains **obstacle detection, emergency stopping, adaptive headway following, stopped-vehicle queuing, and multi-car intersection yielding** inside RHD lanes (deferring multi-lane passing/overtaking to M008 MARL).

---

## 2. Phase 01 — 32-Bin Geometry-Aware Depth Corridor & Equivariant `76 -> 108` Policy

**Execution Mode:** `[EXECUTION MODE: SWARM (scatter_gather + generator_auditor)]`

### 2.1 Why Naive `rows 90–130` Min-Pooling Fails (Geometric Proof)
- Existing camera (`arcpro_env_cfg.py:154–169`): `224×224`, `f = 1.93`, `horizontal_aperture = 6.06` (`f_x = f_y = 71.3399 px`, `HFOV = 115.01°`), downward pitch $\theta_p = 15.0^\circ$, mounted at `pos = (0.22, 0.0, 0.18)` above Chassis origin (`z_origin = z_road + 0.077 m` from `F1Tenth_Metric.usd`, so **`h_cam_ground = 0.257 m`**; flat horizon `r_horizon = 92.89 px`).
- **Flat-Road Failure:** `row 130` hits empty flat asphalt at `~0.32–0.46 m`, turning empty road into an imminent obstacle across all 32 bins.
- **3D Hill Ramp Failure (`track_boundaries_1x.npz` audit):** `EAST` climbs to `0.625 m` (`±6.3°`), and `OUTER` climbs to `2.500 m` with **`±26.7°` ramps**. At concave ramp entry, empty asphalt rises **above the flat horizon** (`row 81.5` at `2.0 m`, `row 64.1` at `5.0 m`), defeating every possible static row band.

### 2.2 Geometry-Aware GPU Corridor Slicer (`arcproLab/mdp/depth_corridor.py`, `<200` LOC, pure CPU/PyTorch)
1. **Shared `TiledCamera` Depth Annotator (`arcpro_env_cfg.py`):**
   - When `ARCPRO_ENABLE_DEPTH=1`, set `tiled_camera.data_types = ["rgb", "distance_to_image_plane"]`, `clipping_range = (0.05, 10.0)`, `depth_clipping_behavior = "max"`.
   - Reuses the single `7×7` (`1568×1568`) tiled render product (`do_array_copy=False`, `~28–60 MB` incremental VRAM for 48 envs; zero `ObservationManager` cloning).
2. **Symmetric Hardware-Aligned ROI (`56 × 134` px):**
   - **Rows `[72, 128)`** (`56` rows): covers `0.04–0.25 m` F1Tenth chassis heights from `0.25 m` to `5.0 m`.
   - **Columns `[45, 179)`** (`134` cols, exact symmetry `45 + 179 = 224`): covers **`[-42.0°, +42.0°]` (`84°` total, `2.625°/bin`)**, guaranteeing 100% physical coverage on RealSense D435i (`87°`), D455 (`86°`), TI IWR6843 (`±60°`), and wide MIPI CSI-2 lenses without disturbing the `115°` RGB stream.
3. **Chassis-Frame Unprojection + Vertical Slope Filter (`~0.05 ms` GPU, zero RANSAC/IMU):**
   - Sanitize `d = nan_to_num(Z_c, nan=d_max, posinf=d_max, neginf=d_max)` and mark `valid = (d > 0.05) & (d < d_max)` (treats hardware RealSense `0`-depth dropouts identically to no-return, never `0 m` crash).
   - Unproject via precomputed 1D buffers `(a_x(r), a_z(r), alpha_x(c))`:
     $$x_{\text{fwd}} = d \cdot a_x(r), \qquad z_{\text{road}} = h_{\text{cam\_ground}} - d \cdot a_z(r), \qquad y_{\text{left}} = -d \cdot \alpha_x(c)$$
   - **Height Envelope:** `z_road >= 0.04 m` AND `z_road <= 0.30 + x_fwd * tan(28°)` (rejects flat asphalt & overhead signage while preserving opponent cars on `26.7°` ramps).
   - **Vertical Surface Slope Filter (`Δr = 2` px, offset-invariant in `h_cam`):**
     $$\Delta z = z_{\text{road}}[r] - z_{\text{road}}[r+2] > \tan(45^\circ)\, |x_{\text{fwd}}[r] - x_{\text{fwd}}[r+2]| + 0.008\text{ m}$$
     Rejects `0°` road and `26.7°` ramps (`slope <= 0.503`) with an **`18.3°` safety margin** while accepting vertical car bumpers/decks (`slope >= 2.0`).
4. **Uniform Angular Binning + Order-Statistic Pooling + Proximity Encoding:**
   - Assign pixels via static precomputed symmetric LUT `bin_idx[r, c] ∈ {0..31}` (`bin_idx[r, W-1-c] == 31 - bin_idx[r, c]` bit-for-bit).
   - Take the **2nd-smallest** (or 5th-percentile) valid `x_fwd` per bin (rejecting single-pixel stereo salt-and-pepper noise; empty bins → `d_max = 5.0 m`).
   - Encode bounded shifted-exponential proximity $p(d) \in [0, 1]$ (`d_min = 0.20 m`, `d_max = 5.0 m`, $\tau = 1.0\text{ m}$):
     $$p(d) = \operatorname{clip}\!\left(\frac{\exp(-d/\tau) - \exp(-d_{\max}/\tau)}{\exp(-d_{\min}/\tau) - \exp(-d_{\max}/\tau)},\; 0.0,\; 1.0\right)$$
     Guarantees **`p = 0.0` on clear road** (`d >= 5.0 m`) and **`p = 1.0` at bumper contact** (`d <= 0.20 m`).
   - **Training-Only RealSense DR (`training=True`):** Quadratic depth noise $\sigma_z = \alpha Z^2$ ($\alpha \sim \mathcal{U}(0.0015, 0.005)$), `2–6%` random invalid-zero dropouts + edge-discontinuity shadows, randomized `MinZ ~ U(0.18, 0.38) m`, and per-episode pitch jitter $\delta\theta_p \sim \mathcal{U}(-1.5^\circ, +1.5^\circ)$.

### 2.3 Exact Codebase Targets & Silent Traps Fixed in Phase 01
- **`arcproLab/mdp/track_topology.py`:** Add `DEPTH_BINS_DIM = 32` and depth ROI/bounds constants; keep `TELEMETRY_DIM = 12` untouched (preserves `test_agent_doc_contracts.py` & `SKILL.md` indices `64..75`).
- **`arcproLab/mdp/depth_corridor.py` (NEW):** `DepthCorridorSlicer(nn.Module)` + `extract_depth_corridor_bins()`.
- **`arcproLab/agents/skrl_wrappers.py`:** Pack `[visual(25088) | tel(12) | depth(32)]` (`25132` dims) into the 2-slot ping-pong buffer when `enable_depth=True`.
- **`arcproLab/agents/skrl_models.py`:**
  - Add `depth_bins: int = 0` to `ARCProActor` (`Linear(76 + depth_bins, 64)`), flip `depth` via `torch.flip(..., dims=[-1])` inside `_forward_equivariant_head()`.
  - Implement zero-shock `ARCProActor._load_from_state_dict()` expanding `(64, 76) -> (64, 108)` by zero-initializing columns `76..107` (`0.000000` Step-0 shock, immediate full-rank PPO gradients via existing active ReLUs).
  - **CRITICAL TRAP FIX (`skrl_models.py:856`):** Fix `ARCProCritic._extract_raw_telemetry()` to slice `state[:, VISUAL_FEATURE_DIM : VISUAL_FEATURE_DIM + TELEMETRY_DIM]` (NOT `state[:, -TELEMETRY_DIM:]`, which would silently ingest depth bins as telemetry!).
- **`arcproLab/agents/telemetry_ppo.py`:**
  - **CRITICAL TRAP FIX 1 (`telemetry_ppo.py:116–119`):** Flip trailing `32` depth bins via `torch.flip(..., dims=[-1])` inside `mirror_observation_batch()`.
  - **CRITICAL TRAP FIX 2 (`telemetry_ppo.py:493`):** Slice `all_states_view[:, VISUAL_FEATURE_DIM : VISUAL_FEATURE_DIM + TELEMETRY_DIM]` when updating Critic telemetry running stats.
- **`arcproLab/scripts/{train_skrl.py,checkpoint_probe.py,play_skrl.py}` & `start_tmux_training.sh`:** Add `--enable_depth` flag and auto-detect `depth_bins` from checkpoint `policy_head.0.weight.shape[1] - 76`.

---

## 3. Phase 02 — Multi-Vehicle Scene Instantiation, Kinematic Traffic Opponents & M008 Bridge

**Execution Mode:** `[EXECUTION MODE: SWARM (scatter_gather + generator_auditor)]`

### 3.1 USD Proxy Asset & Scene Architecture (`48` Envs on 12 GB RTX 3060)
- **Dedicated Single-Body Opponent Proxy (`arcproLab/assets/robot/F1Tenth_Opponent.usd`, ~2 KB):**
  - `F1Tenth_Metric.usd` contains `PhysicsArticulationRootAPI`, 7 rigid bodies, and 6 revolute joints, which violates `RigidObjectCfg` single-body rules; its chassis is only `0.102 m` tall and dark navy `(0.1, 0.1, 0.2)`.
  - Author a clean single-rigid-body compound USD proxy (`0.45 m L × 0.285 m W`, wheel bottom at `z = -0.077 m`, **`+X` nose-forward**, realistic **`0.17 m` total height** with upper electronics/camera deck so it spans `rows 95–127` across `0.5–3.0 m`, and high-contrast matte livery).
- **`K <= 3` Separate `RigidObjectCfg(kinematic_enabled=True)` Slots (`arcpro_env_cfg.py`):**
  - Conditionally spawn `traffic_0..traffic_2` only when `ARCPRO_TRAFFIC_STAGE > 0` (`~30–80 MB` VRAM, `-2% to -5%` FPS; avoids `RigidObjectCollectionCfg` IsaacLab issues `#4258`/`#2534` and avoids `ArticulationCfg` `+350–700 MB` / `-40%` FPS blowup).
  - Park unused slots at `env_origin + (0.0, 0.0, -5.0)`.
  - **Never call `write_root_velocity_to_sim()`** on kinematic bodies; drive them strictly with **`write_root_pose_to_sim()`** interpolated linearly across all `decimation = 10` physics substeps (`dt = 0.002 s`) to prevent 10× velocity impulse spikes on contact.

### 3.2 3D Elevation & Pitch Support in `arcproLab/mdp/track_graph.py`
- Bump `GRAPH_CACHE_VERSION = 2` (auto-rebuilds `track_graph_3loop.npz`): retain `route_z` `(24, MAX_LEN)` from `full_3d[:, 2]` and compute wheelbase-scale smoothed pitch `route_pitch` `(24, MAX_LEN)` (`k = 16` WPs ≈ `0.33 m` span, covering `EAST ±6.3°` and `OUTER ±26.7°`).
- Add `sample_route_pose_3d(graph, route_ids, s_m)` returning `(pos_local_3d, quat_wxyz, travel_yaw)` lifted by `h_origin = 0.077 m` along the local road surface normal.

### 3.3 Pure-CPU `TrafficManager` (`arcproLab/mdp/traffic_manager.py`, `<380` LOC) & Staged Curriculum
| Stage (`ARCPRO_TRAFFIC_STAGE`) | Active Cars (`K`) | Traffic Pattern |
| :---: | :---: | :--- |
| `0` (Default) | `0` | Disabled — bit-exact M006 parity |
| `1` (Stage A) | `1` | Temporary stopped hazard (`<= 5.0 s` dwell, then resumes) spawned `Δs ∈ [2.5, 5.5] m` ahead on Ego's edge (never inside `J55`/`J18` or within `1.2 m` of stop bars); `20%` clear-road episodes |
| `2` (Stage B) | `1` | Vectorized **IDM** lead car (`v_0 ∈ [0.18, 0.48] m/s`, curvature-capped) spawned `Δs ∈ [1.8, 4.5] m` ahead with intermittent `1.5–3.0 s` red-bar stops |
| `3` (Stage C) | `2–3` | IDM lead car + perpendicular `J55`/`J18` cross-traffic coordinated live via **`IntersectionAdapter.step_multi_agent()`** (`virtual_traffic_enabled=False`) + oncoming-lane vehicle on paired reverse edge |

- **Anti-Deadlock Invariants:** Guaranteed reset separation (`Δs >= 1.8 m` ahead / `>= 1.0 m` behind, pairwise Euclidean `>= 0.80 m`), junction exclusion on spawn, and a `200`-step (`4.0 s`) unblocked-stall watchdog.
- **M008 MARL Readiness (`arcproLab/mdp/road_manager.py`):** Promote the 9 remaining 1D `(num_envs,)` FSM tensors (`active_branch_ids`, `current_edge_ids`, `active_route_ids`, `junction_completions`, `fsm_state`, `exit_correct`, `just_exited`, `_in_inter_prev`, `_branch_latched`) to `(num_envs, num_agents)` with `update(env)` kept as a zero-overhead `num_agents=1` wrapper, aligning `RoadManager(N)`, `GoSignalManager(N)`, and `IntersectionAdapter.step_multi_agent()` for M008 `DirectMARLEnv` + `MAPPO`.

---

## 4. Phase 03 — Headway/RSS/TTC Reward Shaping, Anti-Regression Safety & `18D` Critic

**Execution Mode:** `[EXECUTION MODE: SWARM (generator_auditor)]`

### 4.1 Geometry & Collision Contracts (`track_topology.py` + `terminations.py`)
1. **Frenet Forward-Corridor Gating (Rejects Adjacent-Lane Oncoming Traffic at `Δn = 0.41 m`):**
   - Outside 4-way junctions (`~in_four_way_junction`):
     `opp_in_lane = (0 < Δs <= 3.0) & (|n_opp| < 0.22) & ((cos(ψ_opp - ψ_route) > 0.30) | (v_opp < 0.05))`
   - Inside 4-way junctions (`in_four_way_junction`): drop heading filter and test curved forward-swept corridor `(0 < Δs <= 2.5) & (|n_opp| < 0.32)` to catch perpendicular cross-traffic.
2. **2D OBB SAT + Contact Collision Termination (`inter_car_collision`, `-400.0` via `termination_penalty`):**
   - Replaces naive Euclidean `d < 0.35 m` (which falsely kills legal adjacent-lane passes at `0.33 m` while allowing `15 cm` nose-to-tail overlap!).
   - Uses exact 2D OBB Separating Axis Theorem overlap with half-extents `(0.240 m, 0.155 m)` (`0.48 m × 0.31 m` padded chassis envelope) OR unfiltered chassis contact spike `> 2.0 N`.

### 4.2 Calibrated Reward Budget (`step_dt = 0.02`, $\gamma = 0.99$, Bellman Suicide-Proof)
Compute `d_gap = max(Δs - L_veh, 0.0)` and 1:10 F1Tenth **RSS Safe Distance** ($d_0 = 0.25\text{ m}$, $\rho = 0.08\text{ s}$, $a_{\max,\text{acc}} = 1.5$, $a_{\min,\text{brk}} = 1.2$, $a_{\max,\text{brk}} = 2.0\text{ m/s}^2$):
$$d_{\text{RSS}}(v_e, v_l) = d_0 + \left[v_e \rho + \tfrac{1}{2}a_{\max,\text{acc}}\rho^2 + \frac{(v_e + \rho a_{\max,\text{acc}})^2}{2a_{\min,\text{brk}}} - \frac{v_l^2}{2a_{\max,\text{brk}}}\right]^+$$
*(Yields `0.554 m` approaching stopped lead at `0.65 m/s`, `0.448 m` cruising follow, `0.261 m` stopped queue.)*

1. **Lead-Adaptive Speed Target (`rewards.py` `curvature_speed_reward` & `intersection_expert_reward`):**
   - When `opp_in_lane`: $d_{\text{stop}}(v_l) = 0.30 + 0.50 v_l$, $v_{\text{lead\_cap}} = \sqrt{\max(0,\, v_l^2 + 0.90\max(d_{\text{gap}} - d_{\text{stop}}, 0))}$, $v_{\text{target}} = \min(v_{\text{road}}, v_{\text{lead\_cap}})$.
   - Unified yielding-hold mask `is_yielding_stop = (~is_go) | (opp_in_lane & (v_lead_cap < 0.15))` activates the Issue 124 `raw_drive <= -0.95` brake-hold shaping (`+9.60 pts/step` steady-state hold).
2. **`headway_rss_penalty` (`weight = 150.0`):** $-\mathbb{I}_{\text{in\_lane}} \cdot \text{clamp}((d_{\text{RSS}} - d_{\text{gap}})/\max(d_{\text{RSS}}, 0.1), 0, 1)^2$ (`0.0` in safe corridor; max `-3.00 pts/step`).
3. **`ttc_safety_penalty` (`weight = 200.0`):** $-\mathbb{I}_{\text{in\_lane}} \cdot \mathbb{I}_{v_{\text{close}} > 0.05} \cdot \max(0, 1 - \text{TTC}/1.50)^2$ (`0.0` for $\text{TTC} \ge 1.5\text{ s}$ or $v_{\text{close}} \le 0.05$; bounded max `-4.00 pts/step`).
4. **`headway_pbrs_shaping` (`weight = 1.0`, inverse-$\Delta t$):** $\Phi(s) = -20.0 \cdot \mathbb{I}_{\text{in\_lane}} \cdot \text{clamp}(1 - d_{\text{gap}}/d_{\text{RSS}}, 0, 1)$, $r_{\text{pbrs}} = (\gamma \Phi(s_{t+1}) - \Phi(s_t)) / \Delta t$ (zeroed at reset/terminal; immediate positive pull for braking without farming).
5. **Anti-Stagnation Exemption (`terminations.py` + `rewards.py`):**
   - Define `holding_legally = (~is_go) | (opp_in_lane & (d_gap <= 0.85) & (v_lead < 0.22))` in `compute_step_road_state()`.
   - Replace `holding_at_red` with `holding_legally` in BOTH `stationary_penalty` and `stagnation_termination` so legal queuing behind a stopped car freezes timers while camping `> 0.85 m` back stays penalized.
   - **Bellman Anti-Suicide Margin:** Even a hard 25-step emergency braking transient earns $V_{\text{brake\_yield}} \ge +762\text{ pts} \gg -400.0\text{ pts}$ ($V_{\text{suicide}}$).

### 4.3 `ARCProCritic` Privileged Traffic State (`12D -> 18D`, Critic-Only)
Extend `get_critic_state_vector()` (`observations.py`, opt-in when `ARCPRO_TRAFFIC_STAGE > 0`) with 6 bounded slots `[12..17]`:
`opp_in_lane (+1)`, `d_gap_lead_norm (+1)`, `v_rel_lead (+1)`, `ttc_inv (+1)`, `rss_violation_ratio (+1)`, `nearest_opp_lat_signed (-1 mirror sign)`.
Set `_min_obs_var[12:18] = 0.25` and extend `ARCProCritic._load_from_state_dict()` to zero-pad `(64, 12) -> (64, 18)` with zero value shock.

---

## 5. Phase 04 — Sensor-Agnostic ROS 2 / Jetson Orin Hardware Bridge

**Execution Mode:** `[EXECUTION MODE: SEQUENTIAL (cs-executor)]` (isolated package `arcpro_perception_bridge/`, zero edits to `arcproLab/policy_stack/`).

1. **Canonical Topic & Message Contract (`/arcpro/perception/range_scan_32`):**
   - QoS: `rclcpp::SensorDataQoS()` (`BEST_EFFORT`, `VOLATILE`, `KEEP_LAST`, `depth=1`) + `100 ms` staleness deceleration watchdog.
   - Custom fixed-size `arcpro_msgs/msg/RangeScan32.msg` (~296 B: `header`, `sensor_source`, `angle_min=-0.7330 rad (-42°)`, `angle_max=+0.7330 rad (+42°)`, `range_min=0.20 m`, `range_max=5.00 m`, `float32[32] ranges`, `float32[32] radial_vel`, `bool[32] valid_mask`, `bool has_doppler`) + RViz2 companion `sensor_msgs/LaserScan` on `/arcpro/perception/range_scan_32/scan`.
2. **Three Plug-and-Play Hardware Backends:**
   - **Intel RealSense D435i (`50 mm`, `MinZ ~0.18 m @ 848×480`) / D455 (`95 mm`, `MinZ ~0.18 m @ 424×240` or `~0.35 m @ 848×480`):** Run `realsense2_camera` (`align_depth:=False`, `16UC1` mm) + CUDA height/slope 32-bin slicer in one `rclcpp::ComposedNode` (~12–18 ms) with a **Temporal MinZ Latch** (if bin was `< MinZ + 0.10 m` at `t-1` and drops to `>80%` zero pixels at `t`, clamp to `range_min` instead of vanishing!).
   - **TI IWR6843 (`60–64 GHz` industrial band — NOT `77 GHz`; 77 GHz counterparts are `IWR1843/AWR1843`):** `~14.3°–15°` azimuth beamwidth (`5.4×` coarser than `2.625°/bin`) + sparse CFAR points (`10–64 pts/frame`, 10–30 Hz, 35–60 ms). Apply angular footprint splatting + elevation/SNR filtering + 100 ms tracklets; **recommended as late-fusion Doppler `radial_vel[32]` + close-range MinZ backup alongside RealSense `ranges[32]` (`SENSOR_FUSED`)**.
   - **Dual MIPI CSI-2 Global-Shutter Stereo/Mono (`isaac_ros_argus_camera`):** Raw VI/DMA transfer `<2–3 ms` to NVMM; full photon → Argus ISP → VPI/ESS stereo → CUDA 32-bin slicer end-to-end `~6–15 ms` at `60–120 FPS` with zero CPU copies (NITROS/NVMM directly into TensorRT `ARCProActor`).

---

## 6. Verification Gates

1. **Pure-CPU Contract Suite (after each Phase 01–03):**
   ```bash
   ./venv/bin/pytest -m cpu -q
   ```
   - `tests/test_m007_depth_corridor.py`: flat-road zero response, `26.7°` concave ramp rejection, F1Tenth box detection `[0.25..5.0 m]`, exact L/R equivariance `< 1e-6`, `76 -> 108` zero-shock warm-start & live depth gradients, Critic `25132`-D telemetry slice invariant.
   - `tests/test_m007_traffic_and_rewards.py`: `track_graph.py` 3D `route_z`/`route_pitch` continuity, `TrafficManager` spawn separation & IDM/cross-traffic handoffs, `RoadManager(N=3)` parity, Frenet adjacent-lane rejection (`Δn = 0.41 m`), OBB SAT collision accuracy, `holding_legally` stagnation freeze, RSS/TTC zero-safe-corridor & Bellman anti-suicide check, `12D -> 18D` Critic warm-start.
2. **VRAM Leak & Throughput Gate (48 Envs, 200 Steps, RTX 3060 12 GB):**
   - Verify peak VRAM `< 10.5 GB` and steady-state drift `< 10 MB` with `ARCPRO_ENABLE_DEPTH=1 ARCPRO_TRAFFIC_STAGE=3`.
3. **Closed-Loop Headless Traffic Compliance Gate:**
   - Stage A/B/C audit verifying `0%` inter-car collisions, full stop behind temporary stopped lead cars without stagnation resets, smooth IDM headway following, and clean `J55`/`J18` physical cross-traffic yielding.
