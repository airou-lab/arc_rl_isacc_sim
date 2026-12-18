# ARCPro Multi-Agent Autonomous Driving — Metropolis Beamer Deck (10 Frames)

**Theme:** Faithful port of [`matze/mtheme`](https://github.com/matze/mtheme) (Metropolis LaTeX Beamer, `#23373B` / `#EB811B` / `#FAFAFA`)  
**Files:** `presentation/index.html` (live Reveal.js with embedded H.264 video) + `presentation/arcpro_marl.tex` (compilable LaTeX Beamer source)

---

1. **Title Page (`\maketitle`)** — Camera-Only Multi-Agent Autonomous Driving / Decentralized F1Tenth Fleet in Isaac Sim (`Arika Khor`, `AIROU Lab, University of Oklahoma`)
2. **Fleet Rollouts in Isaac Sim** — Interactive showcase + 5 scenario videos (right sidebar bullets: `21k shared policy parameters` · `Zero GPS or V2V radio` · `48 cameras, single RTX 3060`)
3. **System Architecture** — Left bullets + `fig1_metropolis.png` (`RGB keypoints + 32-bin depth` · `Exact left-right mirror symmetry` · `Privileged critic removed at deploy`)
4. **Safety and 3D Terrain** — Left `hill_3d.mp4` / `platoon_queue.mp4` + bullets | Right `fig4_metropolis.png` (`Car-following crashes: 9 → 0` · `100% pass on 26.7° hills` · `Zero false ramp stops`)
5. **V2I vs. Vision-Only Yielding** — Left `v2i_four_way.mp4` / `visual_yield.mp4` + bullets | Right `fig5_metropolis.png` (`100% V2I crossings (48/48)` · `Vision-only doubled: 22.9% → 45.8%` · `Front ±57.5° FOV blind spot`)
6. **Training Curves and Symmetry** — Left bullets + `fig3_metropolis.png` (`33 consecutive zero-reset laps` · `0.000 error across 232 checkpoints` · `High-fidelity run past 282k steps`)
7. **Synthetic NuRec 3DGS Prototype** — Left bullets + `fig6_metropolis.png` (`Synthetic USD track in 3DGS` · `7.5× reward via KL-anchored RL` · `Real digital twin: future work`)
8. **Indoor Sim-to-Real Adaptation** — Left `sim2real_multimodal.mp4` + bullets | Right `fig7_metropolis.png` (`Ceiling collapse: 56.2% → 0.0%` · `KL anchor prevents depth drift` · `Fixed 10 m depth clipping`)
9. **ARCPro and Future Alpamayo** — Left bullets + `fig8_alpamayo_metropolis.png` (`ARCPro: 50 Hz reactive control` · `Alpamayo: 2B–34B semantic reasoning` · `Meta-actions drive our command tokens`)
10. **Deployment and Next Steps** — Left `arcpro_marl_grand_loop.mp4` / `full_lap.mp4` | Right `booktabs` status table + bullets (`50 Hz ROS 2 controller` · `Film physical indoor track next` · `Distill on RTX PRO 6000`)
