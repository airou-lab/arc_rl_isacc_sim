# ARCPro RL Development Roadmap

**ClearSet Project Roadmap**  
**Last Updated:** 2026-12-29  
**Active Baseline:** `rollback/clean-baseline` (canonical state tracked in `RESUME HERE.md` and `.cs/cs_turns.db`)

> **Strategic Rule:** Gate each major capability behind hard exit metrics so single-robot vision control, multi-agent coordination (MARL), scene rendering (3DGS), and generative weather augmentation (Cosmos) never compound debugging complexity simultaneously.

### Phased Master Plan Overview

| Phase | Milestone | Focus & Scope | Target Hardware / Stack | Exit Gate |
| :--- | :--- | :--- | :--- | :--- |
| **Phase 0** | `M005` | Single-robot RGB lap mastery on USD *(COMPLETE — 33+ consecutive zero-reset laps, `agent_750000.pt` 5-sector verified)* | RTX 3060 (12 GB) / Isaac Sim 5.1 | Full 50.72m lap (`>1,840 steps`, zero resets) |
| **Phase 1** | `M006` | Multi-branch 3-loop graph, stop-bar FSM (`GoSignalManager`) & `IntersectionNodeServer` adapter *(COMPLETE — Stage 2 + Phase 02/03 verified)* | RTX 3060 (12 GB) / Isaac Sim 5.1 | 24-route turn-token routing + compliant stop-bar dwell |
| **Phase 2** | `M007` | 32-bin depth corridor, kinematic fleet traffic (Stages A/B/C), RSS/TTC safety & ROS 2 perception bridge *(COMPLETE — `0/72` crashes, `100%` 24/24 car-following, `95.8%` 3D hills)* | RTX 3060 (12 GB) / Isaac Sim 5.1 | 24-route + `OUTER` 3D hill + Stage C traffic compliance (`m007_traffic_auditor.py`) |
| **Phase 3** | `M008` | Camera-only Asymmetric MARL (`DirectMARLEnv` + CTDE `TelemetryPPO`, `16×3 = 48`) *(COMPLETE — Stage 3 `agent_1375000.pt`: `100%` 48/48 V2I 0 OBB + `100%` 24/24 hills; `agent_1275000.pt`: `45.8%` 22/48 Vision-Only)* | RTX 3060 (`24×2` / `16×3`) | V2I + Pure-Camera 4-way yielding, platooning & Stage 3 gated overtaking |
| **Phase 4** | `M005.5` | Visual/collision proxy split, light/exposure DR & single/MARL Cosmos HDF5 recorder *(COMPLETE — `7a7d370`, verified live 200-step MARL HDF5/MP4 export)* | RTX 3060 (12 GB) / Isaac Sim 5.1 | Default PPO/MARL unchanged; valid single & MARL multimodal HDF5 export |
| **Phase 5** | `M009` | Omniverse NuRec 3DGS `.usdz` track digital twin, SH-3/auto-level indoor ingestion & KL-anchored RL *(COMPLETE — `99201e5`/`d930d2e`; verified native `libnrend.so` `16×3` at `6.4 GB` VRAM + `7.5×` KL-RL jump)* | RTX 3060 (12 GB) / Isaac Sim 5.1 → RTX PRO 6000 | Native RTX 3DGS rendering + KL-anchored adaptation + real-camera SH-3/`auto_level` ready |
| **Phase 6** | `M010` | Indoor sim-to-real hardening, high-fidelity month-scale MARL, Cosmos 10m depth/distillation & Jetson ONNX/ROS 2 deploy *(ACTIVE — Spec: `.planning/phases/M010-SPEC.md`)* | RTX 3060 → RTX PRO 6000 (96 GB) + Jetson Orin | `0%` indoor ceiling collapse, `0.0` ONNX parity/leak, Cosmos distillation & physical F1Tenth track |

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

## Milestone M005.5: Scene Decoupling, Visual DR & Cosmos Capture Scaffolding *(Phase 4 — COMPLETE `7a7d370`)*
**Objective:** Build zero-overhead abstractions for NuRec 3DGS scenes, Replicator visual domain randomization, and single/MARL multi-modal rollout recording (`Spec: .planning/phases/M005.5-SPEC.md`).

- [x] **Phase 01: Track Backend & Collision Decoupling (`openStreetUSD/track_collision_only_1x.usda`, `track_collision_flat_indoor.usda`)**
  - Parameterized `ARCProSceneCfg` & `ARCProMARLEnvCfg` (`ARCPRO_TRACK_BACKEND={usd,nurec}`, `ARCPRO_TRACK_VISUAL_USD`, `ARCPRO_TRACK_COLLISION_USD=flat_indoor`) to isolate invisible PhysX collision proxies from swappable visual assets.
- [x] **Phase 02: Lightweight Visual Domain Randomization (`arcproLab/mdp/visual_dr.py`)**
  - Added gated `ARCPRO_ENABLE_LIGHT_DR=1` `DistantLight` azimuth/elevation/intensity/kelvin and camera exposure perturbation toggles (`0 MB` VRAM cost).
- [x] **Phase 03: Single & MARL Multimodal Cosmos / HDF5 Recorder (`arcproLab/scripts/cosmos_recorder.py`)**
  - Verified live 200-step MARL multimodal HDF5 export (`logs/cosmos_demos/m0055_smoke_marl.hdf5`) + `arcpro_cosmos_templates.json` + 10m clipped-depth MP4 exporter (`cosmos_hdf5_to_mp4.py`).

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

## Milestone M007: Multi-Robot Fleet Interaction & Forward Obstacle Detection / Avoidance *(Phase 2 — COMPLETE)*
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
  - Implemented plug-and-play adapters for Intel RealSense D435i/D455 (with Temporal MinZ Latch), TI IWR6843 (`60–64 GHz`) / IWR1843 (`77 GHz`) mmWave Radar, and Dual MIPI CSI-2 NVMM/NITROS stereo.
- [x] **Phase 5: 24-Route + 3D Hill + Stage C Headless Traffic Gate (`m007_traffic_auditor.py`):** Verified `0/72` collisions, `100%` (`24/24`) car-following, and `95.8%` `OUTER` 3D hill traversal.

---

## Milestone M008: Camera-Only Asymmetric MARL *(Phase 3 — COMPLETE `f13f61f`/`dd1fa96`)*
**Objective:** Train decentralized, parameter-shared camera+depth multi-agent policies (`108D` `ARCProActor`) using batch-stacked Asymmetric CTDE MAPPO (`ARCProDirectMARLEnv` + `SKRLMARLFlattenWrapper` + `TelemetryPPO`, `E × N = 48` camera tiles on 12 GB RTX 3060) with zero V2V/GPS coordinate leakage at deployment.

- [x] **Phase 01: Multi-Agent MDP Core & Kinematic Fault Credit Assignment (`arcproLab/mdp/marl_fleet_core.py`, `go_signal_manager.py`)**
- [x] **Phase 02: IsaacLab `ARCProDirectMARLEnv` & Multi-`TiledCamera` Scene (`arcproLab/arcpro_marl_env.py`)**
- [x] **Phase 03: Batch-Stacked Equivariant CTDE MAPPO & `18D -> 24D` Zero-Shock Warm-Start (`arcproLab/agents/skrl_marl_wrapper.py`)**
- [x] **Phase 04: 3-Stage Fleet Curriculum, Odd-Parity Overtaking & Calibrated 16×3 Bake-Off (`m008_marl_auditor.py`):**
  - `agent_1375000.pt`: **`100%` (`48/48`) V2I 4-way with `0` OBB collisions + `100%` (`24/24`) 3D hills**.
  - `agent_1275000.pt`: Best composite score `-0.1264` with **`45.8%` (`22/48`) Pure-Camera Vision-Only 4-way** & `6` total OBB.

---

## Milestone M009: Real-World 3DGS Track Twin via NVIDIA Omniverse NuRec *(Phase 5 — COMPLETE `99201e5`/`d930d2e` + Indoor Pre-Flight)*
**Objective:** Reconstruct/port the test track into a photorealistic 3D Gaussian Splatting (`.usdz`) digital twin and fine-tune converged USD policies inside native Isaac Sim 5.1 RTX NuRec (`Spec: .planning/phases/M009-SPEC.md`).

- [x] **Phase 1: Official 3DGRUT `.usdz` Packager, PLY/SH-3 Ingestion & RANSAC Auto-Level (`nurec_utils.py`, `nurec_indoor.py`, `nurec_track_builder.py`, `nurec_photoreal.py`)**
  - Verified real-camera NuRec rendering (`pondicherry_nurec.usdz` 2.35M SH-3 at `4.9 GB` / `+0 MB` drift / `18.87 FPS` and `room.ply` 1.09M via repo packager) plus SH-3 auto-detect & `--mode auto_level`.
- [x] **Phase 2: Hybrid Collision Proxy Alignment (`track_collision_only_1x.usda`, `track_collision_flat_indoor.usda`) & Pre-Hydra RTX Setup**
- [x] **Phase 3: Analytic Gaussian KL-Anchored RL Fine-Tuning in 3DGS (`TelemetryPPO` `--kl_coef`)**
  - Verified native `16×3` (`48` cameras) on RTX 3060 in `6.4 GB` VRAM (`+0 MB` drift): `7.5×` reward jump (`116 -> 867`), `2,377`-step max lap, `mirror_equiv_err = 0.0`.

---

## Milestone M010: Indoor Sim-to-Real Hardening, Cosmos Transfer & Physical F1Tenth Deployment *(Phase 6 — ACTIVE; Spec: `.planning/phases/M010-SPEC.md`)*
**Objective:** Harden policies against indoor ceilings/carpet/actuator latency, build the custom indoor 3DGUT NuRec + Cosmos 10m depth/distillation + Jetson Orin ONNX/ROS 2 stack, and deploy onto physical F1Tenth hardware.

- [x] **Phase 0: Opt-In Indoor Sim-to-Real DR (`ca991ab`), 3D Indoor Mimic Hall & Slot-2 `pass_cmd` (`02684af`), CPU Probe (`m010_indoor_probe.py`) & High-Fidelity Month-Scale Preset (`training_presets.py`)**
  - Cut indoor ceiling braking collapse **`56.2% -> 0.0%`** (`agent_150000.pt`), zeroed Actor map-telemetry slots 7 & 10 (`L2 = 0.00`), and replaced 2D sky noise with the physical 3D Indoor Mimic Hall (`indoor_mimic_env.py`) + odd-parity slot-2 `pass_cmd`.
- [x] **Phase 1: Cosmos 10m Depth-Clipped Exporter (`cosmos_hdf5_to_mp4.py`) & Offline Equivariant Visual Distillation Trainer (`cosmos_visual_distill.py`)**
- [x] **Phase 2: Jetson Orin ONNX/TensorRT Exporter (`export_actor_onnx.py`), ROS 2 `AckermannDriveStamped` Controller (`policy_controller.py`, `ros2_policy_node.py`) & F1Tenth System-ID Tools (`sysid_step_logger.py`, `fit_sysid_physics.py`, `586631d`)**
  - Live-verified `44.8 MB` opset-17 ONNX export on `agent_150000.pt` (`0.0` PyTorch parity, `0.0` equivariance err, `0.0` masked-slot leak) and pure-CPU synthetic plant recovery.
- [/] **Phase 3: High-Fidelity Month-Scale MARL Bake, Custom Filmed Indoor 3DGUT NuRec Twin, RTX PRO 6000 Cosmos-Transfer2.5 Distillation & Physical F1Tenth Track Validation**
  - Promoted generic pure-CPU Mini-City RHD lane & F1Tenth spawn extraction (`minicity_skeleton.py`, `minicity_lanes.py`, `extract_minicity_lanes.py`) and DLSS/TAA-off GUI viewer (`view_minicity_gui.py`, `cffdceb`); verified high-res `v1_hires_2560` twin (`2560px`, `1.11M` SH-3 splats, `29.78 dB` PSNR, `0.9219` SSIM, `124.65 MB` `.usdz`, `15` RHD lanes, `16` verified spawns `S00`–`S15`). Awaiting 3-height 1x `24mm` 4K video capture for max-quality `v2` rebuild & extended KL-anchored adaptation.
- [ ] **Phase 4 (RTX PRO 6000 96 GB — Future Upgrade): Hybrid `facebookresearch/memor` + COLMAP BA + 3DGUT Reconstruction & 3D PhysX Bridge/Building Colliders**
  - Use MeMoR `GeometryDecoder` (dense metric pointmaps aligned to COLMAP BA poses) to seed featureless walls/buildings/ramps in `3DGUT`, generate true 3D PhysX collision meshes for the eastern overpass bridge & miniature buildings (upgrading beyond flat `Z=0` `track_collision_flat_indoor.usda`), and cross-check 3D semantics/scale via `GroundingDecoder`.

