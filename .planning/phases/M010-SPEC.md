# Milestone M010 Specification — Indoor Sim-to-Real Hardening, Custom Indoor NuRec, Cosmos Transfer & Jetson Deployment

**Status:** ACTIVE  
**Branch:** `rollback/clean-baseline`  
**Prerequisites:** Milestone `M008` (`dd1fa96` — Stage 3 MARL champions `agent_1375000.pt` & `agent_1275000.pt`), Milestone `M005.5` (`7a7d370`), and Milestone `M009` (`99201e5`, `d930d2e`).

---

## 1. Objective & Real-to-Sim Findings

Close the remaining visual, kinematic, telemetry, and software deployment gaps between Isaac Sim USD training and a physical 1:10 F1Tenth fleet running indoors on Jetson Orin:

1. **Indoor Ceiling Braking Collapse & Map-Telemetry Dependence:** Probing USD champion `agent_1375000.pt` on indoor warehouse/carpet scenes showed realistic ceilings/trusses above horizon triggered `56.2%` braking collapse (`-0.86..-1.01` throttle) while `policy_head.0.weight` relied on unmapped `lat_vel_b` (slot 7, `L2=12.15`) and `lookahead_kappa` (slot 10, `L2=7.74`).
2. **Real-Camera NuRec Indoor Reflection & Alignment Gaps:** Real 3DGS `.ply` scans require `n_active_features=3` (SH-3 reflections) rather than `0`, automatic RANSAC floor leveling (`--mode auto_level`) for arbitrary/upside-down COLMAP frames, and a flat `Z=0` indoor collision proxy (`track_collision_flat_indoor.usda`).
3. **Cosmos 10m Depth Clipping & Offline Visual Distillation:** Stock IsaacLab `hdf5_to_mp4.py` hardcodes unclipped `MAX_DEPTH=1.5 m`, causing uint8 modulo-256 zebra stripes at ARCPro's `10 m` track depths.

---

## 2. Implemented Architecture & Modules

### Phase 00 — Indoor Sim-to-Real DR, 3D Indoor Mimic Hall & High-Fidelity Month-Scale Training
- **`arcproLab/mdp/indoor_sim2real_dr.py` (`ca991ab`):** Opt-in `--indoor_sim2real` bundle enabling above-horizon ceiling/wall/truss DR (sparing peer cars & lane tape), charcoal carpet/epoxy roadbed shift, RealSense FOV crop/pitch jitter, `IndoorActuatorDR` (steer gain/trim, carpet throttle drag, `0–40 ms` latency), carpet tire friction (`1.05 / 0.89`), and `ARCPRO_MASK_MAP_TELEMETRY=1` (zeroing Actor slots 7 & 10 + optimizer moments).
- **`arcproLab/mdp/indoor_mimic_env.py` & Odd-Parity Slot-2 `pass_cmd` (`02684af`):** Replaces 2D sky noise with a physical 3D Indoor Mimic Hall (`Z = -0.015 m` flush floor, `>= 5.50 m` clearance walls/columns, open ceiling trusses/lights, `70 m` far clip, 4K HDRI, O(1) material DR) and removes the `eff_turn_tokens` slot-0 hijack by decoupling passing onto odd-parity slot 2 (`TELEMETRY_MIRROR_SIGNS[2] = -1.0` + `--reset_pass_weights`).
- **`arcproLab/mdp/training_presets.py` (`--high_fidelity`):** Month-scale max-fidelity MARL preset combining RTX `8 spp` direct lighting / reflections / shadows / AO / AA (no DLSSG ghosting), PhysX `24 / 8` solver iterations, `rollouts = 128` (`6,144` transitions/update), `learning_epochs = 10`, `mini_batches = 32`, `lr = 1e-4`, `kl_threshold = 0.012`, `kl_coef = 0.015` KL anchor (preventing late-stage depth-braking & turn-token drift), and `8,000,000` timesteps.
- **`arcproLab/scripts/m010_indoor_probe.py`:** Pure-CPU auditor verifying slots `7`/`10` L2 norms (`0.00`), `mirror_equiv_err == 0.0`, 32-bin depth braking, and ceiling/carpet collapse rates across checkpoint sweeps. Verified `agent_100000.pt` & `agent_150000.pt` cut indoor collapse `56.2% -> 0.0%` while preserving strong depth braking (`dDepTh = -1.10..-1.22`) and turn authority (`+0.31..+0.35`).

### Phase 01 — Custom Indoor NuRec Pre-Flight, Mini-City 3DGUT Pipeline & Lane/Spawn Extraction
- **`arcproLab/mdp/nurec_indoor.py` & `arcproLab/scripts/nurec_track_builder.py`:**
  - `detect_sh_degree()` / `resolve_sh_degree()` auto-detect active SH degree `0..3` so `ply_to_usdz` preserves glossy SH-3 indoor floor reflections automatically (`--sh_degree` override optional).
  - `--mode auto_level` runs vectorized RANSAC + SVD floor plane fitting and proper `SO(3)` rotation aligning the scanned room floor to `Z = 0.0` with `+Z` into the room interior.
- **`openStreetUSD/track_collision_flat_indoor.usda`:** Invisible `120 m × 120 m` `Z = 0` PhysX floor selected via `ARCPRO_TRACK_COLLISION_USD=flat_indoor` in `ARCProEnvCfg` and `ARCProMARLEnvCfg`.
- **`arcproLab/mdp/minicity_skeleton.py`, `arcproLab/mdp/minicity_lanes.py`, `arcproLab/scripts/extract_minicity_lanes.py` & `arcproLab/scripts/view_minicity_gui.py` (`cffdceb`):**
  - Generic pure-CPU RHD lane extraction (Zhang-Suen skeletonization, bridge elevation isolation, obstacle-free F1Tenth spawn scoring) paired with a `gsplat` 3DGUT ortho/car-height verifier CLI and a DLSS/TAA-off Isaac Sim 5.1 `--spawn_id` GUI viewer.
  - Verified on both `v1` (`1600px` / `420k` splats) and `v1_hires_2560` (`2560px` / `1,107,579` native 3DGUT SH-3 splats, `29.78 dB` mean / `30.09 dB` median PSNR, `0.9219` SSIM, `0.009%` holes, `floor_RMSE = 1.08 cm`, `124.65 MB` float16 NuRec `.usdz`, `15` RHD lanes, `16` verified spawns `S00`–`S15`); ready to rebuild max-quality `v2` (`2160px–4K` / `1M+` splats) once the 3-height 1x (`24mm`, 4K landscape, locked AE/WB, shutter `>= 1/250s`) capture arrives.

### Phase 02 — Cosmos 10m Depth-Clipped Exporter & Offline Visual Distillation
- **`arcproLab/scripts/cosmos_hdf5_to_mp4.py`:** Replaces broken stock `hdf5_to_mp4.py` with strict `[0.05, 10.0] m` linear/log depth clipping (zero modulo-256 wrap-around) + 3-channel MP4 output + `manifest.json` stats.
- **`arcproLab/scripts/cosmos_visual_distill.py`:** Adapts `ARCProActor`'s `spatial_conv` keypoint projection (`16,416` params; `policy_head` frozen by default) on paired `(source_hdf5, cosmos_rgb_mp4)` rollouts via `keypoint_align + action_bc + L_sym + Gaussian KL anchor` while preserving exact `mirror_equiv_err == 0.0`.

### Phase 03 — Jetson Orin ONNX/TensorRT, ROS 2 Controller & Physical F1Tenth System-ID
- **`arcproLab/scripts/export_actor_onnx.py`:** Exports `ARCProDeployModule` (in-graph ImageNet/YUV normalization + ResNet-18 + equivariant `G(I)` + static telemetry mask + equivariant `108D` `policy_head`) to single-file ONNX opset 17 + `.meta.json` (`trtexec --fp16` command). Verified on `agent_150000.pt`: `44.8 MB`, `onnx_checker_passed=True`, `pytorch_parity_err=0.0`, `mirror_equiv_err=0.0`, `masked_slot_leak=0.0`.
- **`arcpro_perception_bridge/policy_controller.py` & `arcpro_perception_bridge/ros2_policy_node.py`:** Onboard `ARCProPolicyController` (`OnnxRuntimePolicyBackend` / `TorchPolicyBackend`), IsaacLab-matched Ackermann conversion (`max_steer=0.68 rad`, `wheel_radius=0.05 m`, slew-rate limit, indoor `max_speed` cap), multi-sensor watchdogs (`camera 150ms`, `depth 100ms`, `odom 200ms`), `e_stop` & red-light stops, and 50 Hz ROS 2 `AckermannDriveStamped` node (`ARCProPolicyRos2Node`).
- **`arcpro_perception_bridge/sysid_step_logger.py` & `arcproLab/scripts/fit_sysid_physics.py` (`586631d`):** Passive/step-test ROS 2 telemetry logger and pure-CPU offline physics fitter recovering real F1Tenth drive/steering gains, latency, and friction parameters for sim-to-real calibration.

### Phase 04 (RTX PRO 6000 96 GB — Future Upgrade) — Hybrid `facebookresearch/memor` + COLMAP BA + 3DGUT & 3D PhysX Colliders
- **Hardware & Scope Constraints:** Meta/CMU `facebookresearch/memor` (`DINOv3 ViT-7B/16`, `embed_dim=4096`, `30.8 GB` checkpoint, FAIR Noncommercial Research License) exceeds local RTX 3060 `12 GB` VRAM and does **not** replace `gsplat` native `3DGUT` SH-3 `.usdz` rendering, sub-pixel COLMAP bundle-adjusted poses, multi-height capture coverage, or our `21k`-param 50 Hz Jetson `ARCProActor`. Gate activation on the **RTX PRO 6000 (96 GB)** (or small-subset `exact_eager` CPU prototypes).
- **Planned Hybrid Integration Targets:**
  1. **Dense 3DGUT Initialization on Featureless Surfaces:** Run MeMoR `GeometryDecoder` to produce dense metric 3D pointmaps across matte black EVA foam, blank walls, miniature buildings, and the overpass bridge, align into COLMAP BA's exact pose frame, and seed `train_3dgs_sh3.py` (generalizing beyond flat floor-plane grid seeding).
  2. **True 3D PhysX Bridge & Building Colliders:** Mesh MeMoR's dense metric depth/pointmaps (TSDF/Poisson) into an invisible PhysX collision proxy capturing the eastern overpass ramp (`Z = 0 -> 0.64 m`) and solid miniature buildings/walls, upgrading beyond flat `Z = 0` `openStreetUSD/track_collision_flat_indoor.usda`.
  3. **3D Semantic Grounding & Scale Cross-Check:** Use MeMoR `GroundingDecoder` to segment `"overpass bridge"`, `"buildings"`, `"crosswalk"`, and lane markings directly in 3D as a complement/verification to HSV segmentation in `arcproLab/scripts/extract_minicity_lanes.py`, plus cross-check multi-cue metric scale.

---

## 3. Verification Gates
1. Pure-CPU contract suite: `./venv/bin/pytest -m cpu -q` (`tests/test_m010_indoor_sim2real_dr.py`, `tests/test_m010_indoor_mimic_scene.py`, `tests/test_m010_preflight_and_deploy.py`, `tests/test_m010_sysid_tools.py`, `tests/test_m010_minicity_lanes.py`).
2. Indoor checkpoint audit: `./venv/bin/python arcproLab/scripts/m010_indoor_probe.py <ckpt_or_dir> --video logs/cosmos_demos/smoke_mp4s/demo_0_front_cam.mp4`.
3. Hardware-pending gates (awaiting 3-height filmed indoor circuit & RTX PRO 6000 96 GB):
   - Reconstruct 3-height 1x `24mm` 4K `v2` indoor circuit -> native `3DGUT` SH-3 (`2160px–4K`, `1M+` splats) + Wigner-D leveling + `extract_minicity_lanes.py` -> extended KL-anchored MARL adaptation on flat `Z=0` proxy.
   - *(Phase 04, RTX PRO 6000)* Evaluate hybrid MeMoR dense-point init + 3D overpass/building PhysX collider mesh against COLMAP-only 3DGUT on held-out PSNR/SSIM and Isaac Sim 3D bridge traversal.
   - Batch-run Cosmos-Transfer2.5-2B on `10m`-clipped MP4s -> `cosmos_visual_distill.py`.
   - Compile `.onnx` via `trtexec --fp16` on Jetson Orin -> physical indoor F1Tenth track validation.
