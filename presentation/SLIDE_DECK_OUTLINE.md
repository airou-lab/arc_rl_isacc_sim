# ARCPro Multi-Agent Autonomous Driving — 10-Slide Visual-First Deck

**Style:** Minimal bullets (3 per slide), anchored by high-DPI graphs and embedded H.264 videos  
**HTML Deck:** `presentation/index.html` (offline Reveal.js, 1280×720)  
**Figure Builders:** `arcproLab/scripts/generate_presentation_figures.py`, `arcproLab/scripts/generate_m010_figures.py`  
**Sim-to-Real Clip Builder:** `arcproLab/scripts/build_sim2real_clip.py`

---

## Slide 1 — Title & Onboard Convoy Preview
- **Visual:** Autoplay looping `clips/convoy_pip.mp4` (3-car convoy + live RGB & 32-bin depth PiP) + 4-KPI strip
- **Bullets:** Shared `21k`-param zero-GPS/V2V policy · `48` live cameras (`16×3`) on 1× RTX 3060 · `0%` indoor collapse + `44.8 MB` Jetson ONNX

## Slide 2 — Live Fleet Showcase (Interactive Video)
- **Visual:** `arcpro_marl_showcase.mp4`, `arcpro_marl_full_lap.mp4`, `arcpro_marl_grand_loop.mp4` + 5 clickable clips (`convoy_pip`, `v2i_four_way`, `visual_yield`, `platoon_queue`, `hill_3d`)

## Slide 3 — System Architecture
- **Visual:** `figures/fig1_system_architecture.png`
- **Bullets:** Frozen ResNet-18 (`32` RGB keypoints) + slope-filtered `32`-bin depth · Exact mirror fusion (`0.000` L/R bias) · Training-only Critic stripped at deployment

## Slide 4 — Milestone Capability Ladder (`M005 → M010`)
- **Visual:** `figures/fig2_milestone_progression.png`
- **Bullets:** `33`-lap vision base → `24`-route signals → `0/72` depth traffic → `100%` Stage 3 V2I · `5.8–6.7 GB` VRAM (`+0 MB` drift) · `7.5×` NuRec RL + `44.8 MB` ONNX

## Slide 5 — Safety & 3D Terrain (Video + Graph)
- **Visuals:** Toggle video (`clips/hill_3d.mp4` / `clips/platoon_queue.mp4`) + `figures/fig4_safety_compact.png`
- **Bullets:** Car-following collisions `9 → 5 → 0` (`24/24`) · Slope-aware depth hits `100%` `±26.7°` hills (`0` false stops) · Zero V2V broadcasts for tight platoons

## Slide 6 — V2I vs. Vision-Only Yielding (Video + Graph)
- **Visuals:** Toggle video (`clips/v2i_four_way.mp4` / `clips/visual_yield.mp4`) + `figures/fig5_v2i_vs_vision_only.png`
- **Bullets:** Stage 3 hits `100%` (`48/48`, `0` OBB) V2I (`1375k`) · Vision-only doubles `22.9% → 45.8%` (`22/48`, `1275k`) · Front `±57.5°` RGB / `±42°` depth geometric blind spot

## Slide 7 — Learning Dynamics & 312-Checkpoint Symmetry
- **Visual:** `figures/fig3_training_curves.png`
- **Bullets:** `33`-lap base → live M010 `--high_fidelity` (`273k+` steps) · All `232+` equivariant checkpoints hold `0.000` L/R error · Eliminated left-drift bias across `80` legacy runs

## Slide 8 — NVIDIA NuRec 3DGS Digital Twin (`M009`)
- **Visual:** `figures/fig6_nurec_adaptation.png`
- **Bullets:** `48` live `libnrend.so` 3DGS cameras in `6.45 GB` VRAM (`+0 MB` drift) · `7.5×` reward jump (`116 → 867`) & `2.7×` P1 max in 36 min · SH-3 + `--mode auto_level` + flat `Z=0` proxy ready

## Slide 9 — Indoor Sim-to-Real & Cosmos Multimodal (`M010`, Video + Graph)
- **Visuals:** Looping 2×2 `clips/sim2real_multimodal.mp4` (USD RGB | Indoor Ceiling+Carpet DR | 1.5 m Zebra Bug vs Fixed 10 m Depth | Cosmos Seg) + `figures/fig7_indoor_hardening.png`
- **Bullets:** Ceiling collapse cut `56.2% → 0.0%` (`s7 & s10 = 0.00`) · KL anchor (`0.015`) preserves `-1.11` depth braking at `250k` (vs `-0.105` unanchored) · `10 m` clipped depth fixes `1.5 m` wrap bug

## Slide 10 — Jetson Orin Deployment & Closure (Video + Visual Pipeline)
- **Visuals:** Toggle video (`arcpro_marl_grand_loop.mp4` / `arcpro_marl_full_lap.mp4`) + `figures/fig8_deployment_pipeline.png`
- **Bullets:** `44.8 MB` ONNX opset-17 (`0.0` parity/equiv/leak) + 50 Hz ROS 2 node ready · Live `--high_fidelity` bake past `273k / 8M` · Pending physical track video (3DGS) & RTX PRO 6000 (Cosmos)
