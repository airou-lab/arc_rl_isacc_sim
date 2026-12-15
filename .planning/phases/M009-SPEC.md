# Milestone M009 Specification — NVIDIA NuRec 3DGS Track Port & KL-Anchored RL Fine-Tuning

**Status:** ACTIVE  
**Branch:** `rollback/clean-baseline`  
**Prerequisite:** Milestone `M005.5` (`7a7d370` — collision/visual track decoupling, lighting DR, Cosmos HDF5 recorder) and Milestone `M008` (`dd1fa96` — converged MARL champions `agent_1375000.pt` & `agent_1275000.pt`).

---

## 1. Objective & Hardware Grounding

Port the existing ARCPro 3-loop track directly into a native **NVIDIA Omniverse NuRec (`OmniNuRecVolume` / `3dgut-nrend`) `.usdz`** digital twin so converged USD policies (`agent_1375000.pt`, `agent_1275000.pt`) can be evaluated and fine-tuned live inside Isaac Sim 5.1.0 RTX 3DGS rendering on the local **RTX 3060 (12 GB)** — while establishing the exact plug-and-play ingestion pipeline for a future real-world track video (`mp4 -> COLMAP -> 3DGRUT -> .usdz -> 6-DoF alignment -> KL-anchored fine-tuning`).

### Verified Local Runtime Capabilities (Isaac Sim `5.1.0-rc.19`)
- Native NuRec Hydra & CUDA 3DGUT binaries are bundled in `/home/arika/isaac-sim-5.1.0/`:
  - `omni.hydra.rtx-1.0.0/bin/deps/{librtx.hydra.so, librtx.raytracing.plugin.so, librtx.scenedb.plugin.so}` (`createNuRecRenderer`, `NuRecVolume::Sync`, `NuRecFieldAsset::loadAssetData`)
  - `omni.kit.usd.mdl-1.1.5/bin/libnrend.so` (`3dgut-nrend`, `nre_data`, `gaussians_nodes.`, `kbuffer`, `gutRenderer_cu`)
- Official `nv-tlabs/3dgrut` `.usdz` container format:
  - Uncompressed `ZIP_STORED` archive with 64-byte aligned entry payloads (`0x1986` extra padding header).
  - Entry order: `default.usda` (root entry referencing `@./gauss.usda@`), `gauss.nurec` (`gzip(..., compresslevel=0)` over `msgpack`-encoded `nre_data` v`0.2.576`), `gauss.usda` (`UsdVol.Volume` with `omni:nurec:isNuRecVolume = 1`, `OmniNuRecFieldAsset` `density_field` + `emissive_color_field`).
- VRAM envelope on RTX 3060 (12 GB):
  - 1-env MARL (`3` cars + `3` cameras) + ~60k–100k Gaussian track splat fits comfortably `< 10.5 GB` VRAM once any other viewer/training process is stopped.
  - Training heavy multi-million-Gaussian 3DGRUT models from raw real-world video requires either reduced Gaussian budget / downscaled frames on RTX 3060 or a `>= 24 GB` GPU (`3dgrut` Docker workflow provided).

---

## 2. Architecture & Disjoint Phases

### Phase 01 — Core NuRec Serialization, 6-DoF Alignment & Track Port Builder
- **`arcproLab/mdp/nurec_utils.py` (`< 450` LOC, zero top-level `isaaclab`/`omni`/`pxr`/`msgpack` imports):**
  - Dual-aliased as `mdp.nurec_utils` and `arcproLab.mdp.nurec_utils`.
  - Color/SH helpers: `SH_C0`, `rgb_to_sh_dc()`, `sh_dc_to_rgb()`.
  - `NuRecAlignment` dataclass (`pos`, `rot_wxyz`, `scale`, `rmse_m`, `landmarks`, `source_path`), JSON load/save, and `fit_rigid_alignment_3d(src_pts, dst_pts, allow_scale=True)` (Umeyama 1991 SVD similarity/rigid solver with proper rotation $\det(R)=+1$ and Shepperd WXYZ quaternion conversion).
  - Official 3DGRUT NuRec `.usdz` serializer: `build_3dgut_nurec_template()`, `format_gauss_usda()`, `format_default_usda()`, `write_nurec_usdz()` (64-byte aligned `ZIP_STORED`, lazy `msgpack` or injectable packer for pure-CPU tests), `validate_nurec_usdz()`.
  - Standard 3DGS `.ply` reader `read_ply_gaussians(ply_path)` supporting binary little-endian and ASCII `.ply` files with exact `[N, 3, 15] -> [N, 15, 3]` `f_rest` channel transpose.
  - Pre-Hydra RTX configuration helper `configure_rtx_nurec_settings(carb_settings=None)` and shared CLI helpers `add_nurec_cli_args()` / `apply_nurec_cli_env()`.
- **`arcproLab/scripts/nurec_track_builder.py` (`< 340` LOC, zero top-level `isaaclab`/`omni`/`pxr`/`msgpack` imports):**
  - `--mode port_track`: Synthesizes a metric 3DGS `OmniNuRecVolume` `.usdz` (`openStreetUSD/arcpro_track_nurec_3dgs.usdz`) directly from `arcproLab/mdp/track_boundaries_1x.npz` + `ThreeLoopGraph` (dark charcoal asphalt roadbed across all 8 directed lanes + `J55`/`J18` intersections + muted concrete shoulder + double-yellow median + outer white lines + stop bars, preserving the full `2.50 m` `OUTER` 3D hill with slope-aligned flat surfels).
  - `--mode ply_to_usdz`: Converts any external 3DGS/COLMAP/3DGRUT `.ply` (e.g., from a scanned physical track) into a valid Isaac Sim 5.1 `.usdz`, with optional alignment baking or sidecar JSON.
  - `--mode fit_alignment`: Computes and saves a `NuRecAlignment` JSON from matched 3D landmarks (`src` 3DGS frame -> `dst` ARCPro metric frame, supporting named presets `J55`, `J18`).
  - `--mode video_pipeline`: Generates (or executes when not `--dry_run`) the end-to-end real-world video workflow: `ffmpeg` keyframe extraction -> COLMAP SfM -> `nv-tlabs/3dgrut` Docker training/export -> `.usdz` validation.

### Phase 02 — Aligned NuRec Mounting & Pre-Hydra Scene Integration
- **`arcproLab/arcpro_env_cfg.py` & `arcproLab/arcpro_marl_env_cfg.py`:**
  - Add `track_nurec_align_json: str = ""` (`ARCPRO_NUREC_ALIGN_JSON`).
  - Strictly zero-diff when `track_backend == "usd"` and `track_visual_usd == ""`.
  - When `track_visual_usd` is set and `track_nurec_align_json` is provided, mount `VisualTrack` with calibrated `(pos, rot_wxyz, scale)` on top of the invisible PhysX `track_collision_only_1x.usda` proxy.
  - Preserve `arcproLab/arcpro_marl_env.py` untouched (`448 < 450` LOC).
- **`arcproLab/scripts/play_marl.py` (`< 260` LOC) & `arcproLab/scripts/train_marl.py` (`< 360` LOC):**
  - Wire `add_nurec_cli_args()` + `apply_nurec_cli_env()` + `configure_rtx_nurec_settings()` after `AppLauncher` whenever NuRec mode is active.

### Phase 03 — KL-Anchored RL Fine-Tuning in 3DGS & Live RTX 3060 Verification Gate
- **`arcproLab/agents/telemetry_ppo.py` & `arcproLab/scripts/train_marl.py`:**
  - Add pure-PyTorch `compute_gaussian_kl_anchor_loss(mu, log_std, ref_mu, ref_log_std)` computing analytic diagonal Gaussian $D_{\text{KL}}(\pi_\theta \,\|\, \pi_{\text{ref}})$ with stable `log_std` clamping `[-5.0, 2.0]`.
  - Add `kl_anchor_coef: float = 0.0` to `PPO_DEFAULT_CONFIG` and `TelemetryPPO.set_kl_anchor_policy(anchor_policy, coef)`.
  - When `kl_anchor_coef > 0` and `kl_anchor_policy` is set, add `kl_anchor_coef * kl_anchor` to Actor loss (`(policy_loss + entropy_loss + sym_loss + kl_anchor_loss).backward()`) and log `"Loss / KL anchor"`. When `kl_anchor_coef == 0.0`, incur zero extra forward passes and bit-exact baseline PPO.
  - Expose `--kl_anchor_ckpt` and `--kl_coef` in `train_marl.py`.
- **Verification Gates:**
  1. Pure-CPU contract suite: `tests/test_m009_nurec_pipeline.py` passing `./venv/bin/pytest -m cpu -q`.
  2. Build real `openStreetUSD/arcpro_track_nurec_3dgs.usdz` via `/home/arika/IsaacLab/_isaac_sim/python.sh arcproLab/scripts/nurec_track_builder.py --mode port_track`.
  3. Live RTX 3060 Isaac Sim `5.1.0` run driving `agent_1375000.pt` in `ARCPRO_TRACK_BACKEND=nurec` (`openStreetUSD/arcpro_track_nurec_3dgs.usdz`), confirming clean `OmniNuRecVolume` loading, non-black RGB frames, healthy VRAM `< 10.5 GB`, and zero `NuRecFieldAsset` errors.

---

## 3. Non-Negotiable Invariants
1. **Zero regressions in default USD mode:** All existing `M005..M008` and `M005.5` tests stay 100% green; `ARCPRO_TRACK_BACKEND=usd` and `kl_anchor_coef=0.0` execute bit-exact legacy paths.
2. **RGB-only vision & equivariance:** Never leak map coordinates to `ARCProActor`; KL anchor operates strictly on Actor's masked equivariant outputs.
3. **Pure-CPU hygiene & LOC caps:** `nurec_utils.py < 450`, `nurec_track_builder.py < 350`, `play_marl.py < 260`, `train_marl.py < 360`, `arcpro_marl_env.py < 450`. Zero top-level `isaaclab`/`omni`/`pxr`/`msgpack` imports in CPU modules.
