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

### Phase 00 — Indoor Sim-to-Real DR & High-Fidelity Month-Scale Training
- **`arcproLab/mdp/indoor_sim2real_dr.py` (`ca991ab`):** Opt-in `--indoor_sim2real` bundle enabling above-horizon ceiling/wall/truss DR (sparing peer cars & lane tape), charcoal carpet/epoxy roadbed shift, RealSense FOV crop/pitch jitter, `IndoorActuatorDR` (steer gain/trim, carpet throttle drag, `0–40 ms` latency), carpet tire friction (`1.05 / 0.89`), and `ARCPRO_MASK_MAP_TELEMETRY=1` (zeroing Actor slots 7 & 10 + optimizer moments).
- **`arcproLab/mdp/training_presets.py` (`--high_fidelity`):** Month-scale max-fidelity MARL preset combining RTX `8 spp` direct lighting / reflections / shadows / AO / AA (no DLSSG ghosting), PhysX `24 / 8` solver iterations, `rollouts = 128` (`6,144` transitions/update), `learning_epochs = 10`, `mini_batches = 32`, `lr = 1e-4`, `kl_threshold = 0.012`, `kl_coef = 0.015` KL anchor (preventing late-stage depth-braking & turn-token drift), and `8,000,000` timesteps.
- **`arcproLab/scripts/m010_indoor_probe.py`:** Pure-CPU auditor verifying slots `7`/`10` L2 norms (`0.00`), `mirror_equiv_err == 0.0`, 32-bin depth braking, and ceiling/carpet collapse rates across checkpoint sweeps. Verified `agent_100000.pt` & `agent_150000.pt` cut indoor collapse `56.2% -> 0.0%` while preserving strong depth braking (`dDepTh = -1.10..-1.22`) and turn authority (`+0.31..+0.35`).

### Phase 01 — Custom Indoor NuRec Pre-Flight Fixes
- **`arcproLab/mdp/nurec_indoor.py` & `arcproLab/scripts/nurec_track_builder.py`:**
  - `detect_sh_degree()` / `resolve_sh_degree()` auto-detect active SH degree `0..3` so `ply_to_usdz` preserves glossy SH-3 indoor floor reflections automatically (`--sh_degree` override optional).
  - `--mode auto_level` runs vectorized RANSAC + SVD floor plane fitting and proper `SO(3)` rotation aligning the scanned room floor to `Z = 0.0` with `+Z` into the room interior.
- **`openStreetUSD/track_collision_flat_indoor.usda`:** Invisible `120 m × 120 m` `Z = 0` PhysX floor selected via `ARCPRO_TRACK_COLLISION_USD=flat_indoor` in `ARCProEnvCfg` and `ARCProMARLEnvCfg`.

### Phase 02 — Cosmos 10m Depth-Clipped Exporter & Offline Visual Distillation
- **`arcproLab/scripts/cosmos_hdf5_to_mp4.py`:** Replaces broken stock `hdf5_to_mp4.py` with strict `[0.05, 10.0] m` linear/log depth clipping (zero modulo-256 wrap-around) + 3-channel MP4 output + `manifest.json` stats.
- **`arcproLab/scripts/cosmos_visual_distill.py`:** Adapts `ARCProActor`'s `spatial_conv` keypoint projection (`16,416` params; `policy_head` frozen by default) on paired `(source_hdf5, cosmos_rgb_mp4)` rollouts via `keypoint_align + action_bc + L_sym + Gaussian KL anchor` while preserving exact `mirror_equiv_err == 0.0`.

### Phase 03 — Jetson Orin ONNX/TensorRT & ROS 2 Deployment Stack
- **`arcproLab/scripts/export_actor_onnx.py`:** Exports `ARCProDeployModule` (in-graph ImageNet/YUV normalization + ResNet-18 + equivariant `G(I)` + static telemetry mask + equivariant `108D` `policy_head`) to single-file ONNX opset 17 + `.meta.json` (`trtexec --fp16` command). Verified on `agent_150000.pt`: `44.8 MB`, `onnx_checker_passed=True`, `pytorch_parity_err=0.0`, `mirror_equiv_err=0.0`, `masked_slot_leak=0.0`.
- **`arcpro_perception_bridge/policy_controller.py` & `arcpro_perception_bridge/ros2_policy_node.py`:** Onboard `ARCProPolicyController` (`OnnxRuntimePolicyBackend` / `TorchPolicyBackend`), IsaacLab-matched Ackermann conversion (`max_steer=0.68 rad`, `wheel_radius=0.05 m`, slew-rate limit, indoor `max_speed` cap), multi-sensor watchdogs (`camera 150ms`, `depth 100ms`, `odom 200ms`), `e_stop` & red-light stops, and 50 Hz ROS 2 `AckermannDriveStamped` node (`ARCProPolicyRos2Node`).

---

## 3. Verification Gates
1. Pure-CPU contract suite: `./venv/bin/pytest -m cpu -q` (`tests/test_m010_indoor_sim2real_dr.py`, `tests/test_m010_preflight_and_deploy.py`).
2. Indoor checkpoint audit: `./venv/bin/python arcproLab/scripts/m010_indoor_probe.py <ckpt_or_dir> --video logs/cosmos_demos/smoke_mp4s/demo_0_front_cam.mp4`.
3. Hardware-pending gates (awaiting filmed custom indoor circuit & RTX PRO 6000 96 GB):
   - Reconstruct filmed indoor circuit -> `auto_level` + `ply_to_usdz` (SH-3) -> KL-anchored fine-tuning on flat `Z=0` proxy.
   - Batch-run Cosmos-Transfer2.5-2B on `10m`-clipped MP4s -> `cosmos_visual_distill.py`.
   - Compile `.onnx` via `trtexec --fp16` on Jetson Orin -> physical indoor F1Tenth track validation.
