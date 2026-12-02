# ARCPro RL Development Roadmap

**ClearSet Project Roadmap**  
**Last Updated:** 2026-12-01  
**Active Baseline:** `rollback/clean-baseline` (canonical state tracked in `RESUME HERE.md` and `.cs/cs_turns.db`)

> **Strategic Rule:** Gate each major capability behind hard exit metrics so single-robot vision control, multi-agent coordination (MARL), scene rendering (3DGS), and generative weather augmentation (Cosmos) never compound debugging complexity simultaneously.

### Phased Master Plan Overview

| Phase | Milestone | Focus & Scope | Target Hardware / Stack | Exit Gate |
| :--- | :--- | :--- | :--- | :--- |
| **Phase 0** | `M005` | Single-robot RGB lap mastery on USD *(COMPLETE — 33+ consecutive zero-reset laps, `agent_750000.pt` 5-sector verified)* | RTX 3060 (12 GB) / Isaac Sim 5.1 | Full 50.72m lap (`>1,840 steps`, zero resets) |
| **Phase 1** | `M006` | Multi-branch 3-loop graph, stop-bar FSM (`GoSignalManager`) & `IntersectionNodeServer` adapter *(COMPLETE — Stage 2 + Phase 02/03 verified)* | RTX 3060 (12 GB) / Isaac Sim 5.1 | 24-route turn-token routing + compliant stop-bar dwell |
| **Phase 2** | `M007` | 32-bin depth corridor, kinematic fleet traffic (Stages A/B/C), RSS/TTC safety & ROS 2 hardware bridge *(ACTIVE — Phase 05 Gate Running)* | RTX 3060 (12 GB) / Isaac Sim 5.1 | 24-route + `OUTER` 3D hill + Stage C traffic compliance (`m007_traffic_auditor.py`) |
| **Phase 3** | `M008` | Camera-only Asymmetric MARL (`DirectMARLEnv` + batch-stacked CTDE `TelemetryPPO`, `E × N = 48`) *(NEXT — Spec: `.planning/phases/M008-SPEC.md`)* | RTX 3060 (`24×2` / `16×3`) → Workstation | V2I + Pure-Camera 4-way yielding, platooning & Stage 3 gated overtaking |
| **Phase 4** | `M005.5` | Visual/collision proxy split, light/exposure DR & single/MARL Cosmos HDF5 recorder *(Spec: `.planning/phases/M005.5-SPEC.md`)* | RTX 3060 (12 GB) / Isaac Sim 5.1 | Default PPO/MARL unchanged; valid single & MARL multimodal HDF5 export |
| **Phase 5** | `M009` | Real-world NuRec 3DGS `.usdz` track digital twin + KL-anchored RL fine-tuning | >24–48 GB GPU (e.g. RTX PRO 6000) + Isaac Sim 5.1 GA+/6.x | Full single & MARL laps in 3DGS scene |
| **Phase 6** | `M010` | Offline Cosmos Transfer weather/lighting augmentation + F1Tenth fleet sim-to-real | >=48–96 GB GPU / Cloud NIM + Jetson Orin | Zero-shot robustness across lighting/glare & physical track |

---

## Milestone M005: 48-Env Fleet Training & Full-Circuit Lap Mastery *(Phase 0 — COMPLETE)*
**Objective:** Achieve consistent, collision-free single-robot autonomous laps around the 50.72m simulated track using pure vision (RGB RealSense front-bumper mount, Equivariant ResNet-18 + Spatial Softmax 2D keypoints).

- [x] **Phase 1: RealSense Kinematic Alignment & Physical Steering Unlock**
  - Raised revolute joint limits to $\pm 55.0^\circ$ and max steering angle to $0.68\text{ rad}$.
  - Grounded camera to physical front bumper mount `pos=(0.22, 0.0, 0.18)` at $15^\circ$ downward pitch.
- [x] **Phase 2: Vision Architecture Modernization (Levine et al. 2016 Spatial Softmax + Equivariance)**
  - Implemented `SpatialSoftmax2d` + equivariant frontend $G(I)$ with parity policy head and $L_{\text{sym}}$, decoupled Actor/Critic optimizers, `asinh` odometer compression, and 2-slot ping-pong non-aliased wrapper buffers.
  - Verified with deterministic CPU invariant & architecture suites (`pytest -m cpu`).
- [x] **Phase 3: Autonomous Fleet Supervision & Baseline Baking** *(COMPLETE)*
  - **Task 3.1:** 48-camera fleet training ran cleanly through Step `959k` with zero resets across all 48 envs since Step `450k` (peak uninterrupted `180,213` steps ≈ `33` consecutive laps/car).
  - **Task 3.2:** Verified via CPU equivariant forensics (`agent_750000.pt`: `mu_neutral_steer = -0.0006`, curved `turn_token` span `+0.4725`, `mirror_equiv_err = 0.0`) and 5-sector headless Isaac Sim regression gate (`checkpoint_auditor.py`).

---

## Milestone M005.5: Scene Decoupling, Visual DR & Cosmos Capture Scaffolding *(Phase 4 — SPECIFIED; Sequenced Post-M008)*
**Objective:** Build zero-overhead abstractions for future NuRec 3DGS scenes, Replicator visual domain randomization, and single/MARL multi-modal rollout recording (`Spec: .planning/phases/M005.5-SPEC.md`).

- [ ] **Phase 01: Track Backend & Collision Decoupling (`openStreetUSD/track_collision_only_1x.usda`)**
  - Parameterize `ARCProSceneCfg` & `ARCProMARLSceneCfg` (`ARCPRO_TRACK_BACKEND={usd,nurec}` + `ARCPRO_TRACK_VISUAL_USD`) to isolate the invisible PhysX collision proxy from swappable visual assets.
- [ ] **Phase 02: Lightweight Visual Domain Randomization (`arcproLab/mdp/visual_dr.py`)**
  - Add gated `ARCPRO_ENABLE_LIGHT_DR=1` `DistantLight` azimuth/elevation/intensity/kelvin and camera exposure perturbation toggles (`0 MB` VRAM cost).
- [ ] **Phase 03: Single & MARL Multimodal Cosmos / HDF5 Recorder (`arcproLab/scripts/cosmos_recorder.py`)**
  - Export synchronized `rgb`, `distance_to_image_plane`, `normals`, `semantic_segmentation`, and `(obs, actions)` HDF5 demos + `arcpro_cosmos_templates.json` compatible with `hdf5_to_mp4.py` and `cosmos_prompt_gen.py`.

---

## Milestone M006: Smart Intersection Signals, Multi-Branch Topology & Dynamic Traffic Coordination *(Phase 1 — COMPLETE)*
**Objective:** Enable command-conditioned multi-branch navigation (`turn_token in {-1.0, 0.0, +1.0}`) across the 3-loop USD track (`junction_55`, `junction_18`, C2) and integrate active traffic light states, stop-bar compliance, and dynamic priority arbitration.

- [x] **Phase 01: Multi-Branch Intersection Gates (Gates 1, 2 & 3 — Spec: `.planning/phases/M006-01-SPEC.md`)**
  - Pre-materialized 3-branch `(3, 5000, 3)` waypoint & curvature bank, token-gated spatial permeability (`in_branch_permeable_gate`), and vectorized `RoadManager` mission-token FSM (`44/44` in `tests/test_multi_branch_gates.py`).
- [x] **Phase 01b: Full 3-Loop Continuous Directed Road Graph & Stage 1/2 Curriculum (`Spec: .planning/phases/M006-01B-SPEC.md`)**
  - Implemented 8-edge, 24-route continuous directed road graph (`track_graph.py`), O(1) intersection handoffs, branch-aware `pre_turn_lead = 65/45`, `ARCProCritic` mirror canonicalization, and 96% approach spawn rebalancing.
- [x] **Phase 02: Stop-Bar FSM & Visual Stop-Line Activation (`Spec: .planning/phases/M006-02-SPEC.md`)**
  - Connected 3-state `GoSignalManager` (`APPROACH -> STOP -> DEPART`, `_stopped_in_zone` latch) with pinhole-calibrated `VisualStopLineDetector` (`115°` HFOV, `15°` pitch), telemetry slot 1 `go_signal`, and `_processed_actions` brake gating.
- [x] **Phase 03: Networked Intersection Node Server & Closed-Loop Compliance Gates (`Spec: .planning/phases/M006-03-SPEC.md`)**
  - Integrated pure-CPU dual-intersection (`J55` + `J18`) `IntersectionAdapter` (`arcproLab/mdp/intersection_adapter.py`, `LoopbackTcpTransport`, zero `policy_stack/` submodule edits) and `phase03_compliance_auditor.py`.

---

## Milestone M007: Multi-Robot Fleet Interaction & Forward Obstacle Detection / Avoidance *(Phase 2 — ACTIVE CLOSING GATE)*
**Objective:** Introduce dynamic opponent vehicles into the simulation and equip the policy with low-latency obstacle avoidance and adaptive braking using a sensor-agnostic 32-bin forward corridor (`Spec: .planning/phases/M007-SPEC.md`). Defaults (`ARCPRO_ENABLE_DEPTH=0`, `ARCPRO_TRAFFIC_STAGE=0`) remain 100% bit-exact with M005/M006.

- [x] **Phase 1: 32-Bin Geometry-Aware Depth Corridor & Equivariant `76 -> 108` Policy (`tests/test_m007_depth_corridor.py`)**
  - Added opt-in `distance_to_image_plane` render buffer to `tiled_camera` in `ARCProSceneCfg` (`ARCPRO_ENABLE_DEPTH=1`, `do_array_copy=False`).
  - Implemented pure-CPU/PyTorch `arcproLab/mdp/depth_corridor.py` with symmetric `[-42°, +42°]` ROI `[72:128, 45:179]`, chassis-frame unprojection + vertical slope filter (`dz > tan(45°)|dx| + 0.008 m`, rejecting flat road & `±26.7°` `OUTER` ramps), 2nd-order-statistic pooling, shifted-exponential proximity `[0, 1]`, and training-only RealSense DR.
  - Expanded `ARCProActor` (`76 -> 108` zero-shock warm-start + exact `torch.flip` equivariance), fixed `ARCProCritic` & `telemetry_ppo.py` telemetry slicing (`25088:25100`), and wired `SKRLFlattenWrapper` 2-slot ping-pong (`25132` dims).
- [x] **Phase 2: Multi-Vehicle Kinematic Traffic, 3D Track Graph & `RoadManager(N)` MARL Bridge (`tests/test_m007_traffic_and_rewards.py`)**
  - Authored single-body kinematic USD proxy `arcproLab/assets/robot/F1Tenth_Opponent.usda` (`K <= 3` `RigidObjectCfg` slots, 500 Hz `decimation=10` substep pose interpolation via `actions.py`).
  - Upgraded `track_graph.py` (`GRAPH_CACHE_VERSION = 2`) with 3D `route_z`, smoothed `route_pitch`, and `sample_route_pose_3d()`.
  - Built pure-CPU `arcproLab/mdp/traffic_manager.py` (`ARCPRO_TRAFFIC_STAGE=0..3`: static hazard, IDM lead, perpendicular `J55`/`J18` cross-traffic via `IntersectionAdapter.step_multi_agent()`, oncoming-lane vehicle, stall watchdog) and `RoadManager.reset_multi_agent()` / `update_multi_agent()`.
- [x] **Phase 3: RSS/TTC/PBRS Reward Shaping, Stagnation Freeze & `18D` Critic (`tests/test_m007_traffic_and_rewards.py`)**
  - Added Frenet forward-corridor gating (rejecting adjacent-lane oncoming cars at `0.41 m`), exact 2D OBB SAT `inter_car_collision` termination, `holding_legally` stagnation freeze, lead-adaptive `v_lead_cap` / yielding-stop hold, and Bellman-safe `headway_rss_penalty`, `ttc_safety_penalty`, `headway_pbrs_shaping`.
  - Extended `get_critic_state_vector()` & `ARCProCritic` (`12D -> 18D` zero-shock warm-start) and wired `--enable_depth` / `--traffic_stage` across `start_tmux_training.sh`, `train_skrl.py`, `play_skrl.py`, `autonomous_sentinel.py`, and `checkpoint_probe.py`.
- [x] **Phase 4: Isolated Sensor-Agnostic Hardware Bridge (`arcpro_perception_bridge/`, `tests/test_m007_hardware_bridge.py`)**
  - Standardized `/arcpro/perception/range_scan_32` (`msg/RangeScan32.msg`, `SensorDataQoS`, `100 ms` staleness watchdog, RViz2 `LaserScan` companion) with zero edits to `arcproLab/policy_stack/`.
  - Implemented plug-and-play adapters for Intel RealSense D435i/D455 (with Temporal MinZ Latch), TI IWR6843 (`60–64 GHz`) / IWR1843 (`77 GHz`) mmWave Radar (angular splatting, `100 ms` tracklets, Doppler late-fusion `SENSOR_FUSED`), and Dual MIPI CSI-2 NVMM/NITROS stereo.
- [/] **Phase 5 (24-Route + 3D Hill + Stage C Headless Traffic Gate — `arcproLab/scripts/m007_traffic_auditor.py`):** Benchmark Stage C candidate checkpoints (`800k`, `1150k`, `1200k`+) across all 24 routes (Shield-OFF), Stage A/B lead queuing, and `OUTER` `±26.7°` 3D hill oncoming traffic (`< 10.5 GB` VRAM) to select the M007 champion.

---

## Milestone M008: Camera-Only Asymmetric MARL *(Phase 3 — SPECIFIED & NEXT; Spec: `.planning/phases/M008-SPEC.md`)*
**Objective:** Train decentralized, parameter-shared camera+depth multi-agent policies (`108D` `ARCProActor`) using batch-stacked Asymmetric CTDE MAPPO (`ARCProDirectMARLEnv` + `SKRLMARLFlattenWrapper` + `TelemetryPPO`, `E × N = 48` camera tiles on 12 GB RTX 3060) with zero V2V/GPS coordinate leakage at deployment.

- [ ] **Phase 01: Multi-Agent MDP Core & Kinematic Fault Credit Assignment (`arcproLab/mdp/marl_fleet_core.py`, `go_signal_manager.py`)**
  - Generalize `GoSignalManager` to `(E, N)` with per-episode V2I Server vs. Pure-Camera Unarbitrated (`go_signal=1.0`) ablation support.
  - Implement conflict-free `N`-ego 3-loop spawner, all-pairs `(E, N, N-1)` 2D OBB + Frenet RSS/TTC metrics, `24D` mirror-canonicalized ego-centric Fleet Critic vector, and kinematic fault attribution (`at_fault` `-400` crash vs. innocent peer `truncated=True` value bootstrap).
- [ ] **Phase 02: IsaacLab `ARCProDirectMARLEnv` & Multi-`TiledCamera` Scene (`arcproLab/arcpro_marl_env.py`)**
  - Spawn `N = 2..3` articulated `F1Tenth_Metric.usd` peers + `tiled_camera_0..{N-1}` (`24×2` / `16×3 = 48` total tiles, `< 9.5 GB` VRAM) backed by a flattened `E*N` `TrackManager` and atomic `any_agent_terminated | episode_timeout` resets.
- [ ] **Phase 03: Batch-Stacked Equivariant CTDE MAPPO & `18D -> 24D` Zero-Shock Warm-Start (`arcproLab/agents/skrl_marl_wrapper.py`)**
  - Bypass `skrl 1.3.0` stock `MAPPO` bugs by stacking `(E, N)` into `TelemetryPPO` (`2`-slot ping-pong non-aliasing, decoupled Actor/Critic Adam, $L_{\text{sym}} = 0.5$), warm-starting directly from the M007 Stage C champion.
- [ ] **Phase 04: 3-Stage Fleet Curriculum, V2I/Visual Ablation & Gated Straightaway Overtaking (`arcproLab/scripts/m008_marl_auditor.py`)**
  - **Stages 1–2 (Strict RHD Lethal Yellow):** `N=2` V2I platooning/queuing $\to$ `N=3` mixed V2I (`50%`) + Pure-Camera Unarbitrated (`50%`) 4-way yielding & `OUTER` 3D hill spacing.
  - **Stage 3 (Gated Overtaking):** Controlled `pass_allowed` straightaway overtaking around stalled (`< 0.12 m/s`) vehicles when oncoming sightlines are clear, verified via `m008_marl_auditor.py`.

---

## Milestone M009: Real-World 3DGS Track Twin via NVIDIA Omniverse NuRec *(Phase 4 — REAL-TO-SIM)*
**Objective:** Reconstruct the physical test track into a photorealistic 3D Gaussian Splatting (`.usdz`) digital twin and fine-tune converged USD policies inside it. *(Requires >24–48 GB GPU + Isaac Sim 5.1 GA+ / 6.x `omni.usd.schema.omni_nurec_types` / `isaacsim.replicator.nurec_utils`.)*

- [ ] **Phase 1: Real-World Track Capture & 3DGRUT Reconstruction**
  - Record multi-view track video -> reconstruct 3DGS checkpoint via `nv-tlabs/3dgrut` / NuRec pipeline -> export `.usdz` (`OmniNuRecVolume` / `ParticleField`).
- [ ] **Phase 2: Hybrid Collision Proxy Alignment & Pre-Hydra Setup**
  - Mount the reconstructed `.usdz` into `M005.5`'s visual track slot aligned to the metric PhysX collision proxy + `TrackManager` centerline/gates; verify clean RGB-only rendering (disabling unsupported splat annotators/frame-gen artifacts).
- [ ] **Phase 3: KL/BC-Anchored RL Fine-Tuning in 3DGS**
  - Warm-start from converged Phase 0/3 checkpoints and fine-tune inside 3DGS with policy regularization (RAD/OPTED pattern) to close visual appearance gaps without forgetting kinematics.

---

## Milestone M010: Cosmos Transfer Hardening & Physical F1Tenth Deployment *(Phase 5 — SIM-TO-REAL)*
**Objective:** Multiply rollout diversity across unseen weather, shadows, glare, and surface textures via NVIDIA Cosmos Transfer and deploy onto the physical F1Tenth / Jetson fleet. *(Requires >=48–96 GB GPU or cloud NIM for Cosmos Transfer inference.)*

- [ ] **Phase 1: Multi-Modal Capture & Prompt Suite Generation**
  - Run `M005.5` rollout capture (`CosmosWriter` or Isaac Lab HDF5 -> `hdf5_to_mp4.py`) on converged policies; generate domain-coherent ARCPro track prompts via `cosmos_prompt_gen.py`.
- [ ] **Phase 2: Offline Cosmos Transfer Augmentation & Encoder Distillation**
  - Generate lighting/weather/glare/asphalt variations (`rgb`, `depth`, `edges`, `shaded_seg` Multi-ControlNet) -> repackage via `mp4_to_hdf5.py` & `merge_hdf5_datasets.py` -> distill/fine-tune visual features.
- [ ] **Phase 3: Physical F1Tenth Fleet Sim-to-Real Validation**
  - Deploy quantized camera-only policy (`SpatialSoftmax2d` + RealSense D455) onto physical F1Tenth chassis; benchmark single-car lap consistency and multi-car visual coordination on track.

