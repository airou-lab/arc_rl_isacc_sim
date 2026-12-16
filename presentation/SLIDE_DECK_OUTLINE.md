# ARCPro Multi-Agent Autonomous Driving — 9-Slide Presentation Outline

**Target Audience:** General roboticists (intuitive, system-level narrative; zero dense RL math)  
**Visual Assets:** `presentation/figures/fig1..fig5` (300 dpi PNG/SVG) & `presentation/arcpro_marl_showcase.mp4`

---

## Slide 1: Title & Hook
**Title:** Teaching a Fleet of Miniature Race Cars to Share the Road Using Only Onboard Cameras  
**Subtitle:** Decentralized Multi-Robot Traffic Coordination Trained on a Single Consumer GPU

- **One shared brain, zero radio chatter:** Three autonomous F1Tenth-scale cars navigate 4-way intersections, platoons, and steep 3D hills using only front cameras and depth—no GPS, HD maps, or vehicle-to-vehicle (V2V) communication.
- **Consumer-grade compute:** All 48 parallel robot cameras train simultaneously inside Isaac Sim on a single 12 GB NVIDIA RTX 3060 GPU (`6.0–6.6 GB` VRAM, `+0 MB` memory drift).
- **Mathematically symmetric control:** Mirror-fusion architecture guarantees exact `0.000` left/right steering bias from single-car laps through 3-car multi-agent fleets.
- **Automated physics gates:** Every capability milestone is locked behind headless multi-scenario compliance audits before promotion.

**Speaker Notes:**  
Most multi-robot traffic demonstrations rely on overhead motion capture, GPS, or constant vehicle-to-vehicle radio broadcasts to keep robots from colliding. We asked a harder question: can multiple cars share intersections, merge into platoons, and climb steep hills using only what each car sees through its own front bumper camera? Even better, we trained the entire multi-robot fleet on a single 12 GB consumer desktop GPU, and built strict automated physics tests so no behavior is claimed until it passes repeatably in simulation.

---

## Slide 2: Problem & Motivation
**Title:** Why Decentralized Camera-Only Traffic Is Hard

- **No global localization or V2V radio:** At deployment, each robot sees only its own `224 × 224` front RGB image, a 32-bin forward depth corridor, its wheel speed, and a high-level turn intent (left, straight, or right).
- **Partial observability at intersections:** Cross-traffic enters from perpendicular arms with blind spots and shifting perspectives, while oncoming cars share narrow two-lane roads.
- **3D terrain breaks naive obstacle detectors:** Steep `±26.7°` ramps (`2.5 m` climb) fill a forward depth sensor with asphalt, causing naive braking systems to freeze at the base of hills.
- **Multi-agent credit assignment:** When three robots interact and one causes a crash, naive fleet resets punish innocent robots alongside the offender and stall learning.

**Speaker Notes:**  
In real indoor and urban environments, GPS drops out and V2V links aren't always available—each vehicle still has to react safely to what is directly in front of it. That creates tough perception and control challenges: a robot must distinguish a steep upward road ramp from a stopped car ahead, and yield at an intersection without knowing the exact coordinates of nearby traffic. During training, we also have to make sure that if one car makes a mistake, the other two cars don't get wrongly penalized for a crash they didn't cause.

---

## Slide 3: System Architecture
**Visual:** `presentation/figures/fig1_system_architecture.png`

- **Lightweight onboard perception:** A frozen ResNet-18 backbone extracts 32 spatial visual keypoints from RGB (`115°` FOV), paired with a slope-filtered 32-bin forward depth scan (`[-42°, +42°]`).
- **Compact 21k-parameter policy:** The shared decision network runs independently on every robot, outputting continuous steering and throttle/brake commands with zero GPS or V2V state.
- **Exact left/right mirror fusion:** Evaluating both the scene and its horizontal mirror enforces symmetric steering and lane keeping by construction (`0.000` L/R error).
- **Training-only safety coach (Asymmetric Critic):** Privileged lane error, headway, and time-to-collision guide learning on the workstation, then are completely stripped away before deployment.

**Speaker Notes:**  
This diagram separates what runs on each robot at deployment from what only exists during training. On the car, everything flows through a tiny 21,000-parameter controller that reads only onboard camera keypoints, a 32-bin depth corridor, wheel speed, and turn intent—with no map coordinates or radio links. During training, a separate "coach" network gets to see exact distances and identifies which car was actually at fault in a collision, giving clean learning signals to innocent peers before being discarded at deployment.

---

## Slide 4: Training on a Single Consumer GPU
**Title:** Scaling 48 Live Cameras on a 12 GB RTX 3060

- **48 parallel simulated cameras:** 16 independent 3-loop track worlds each host 3 live articulated robots (`16 × 3 = 48` camera+depth streams) in `6.0–6.6 GB` VRAM with zero memory leak.
- **At-fault collision attribution:** Only the robot responsible for an inter-vehicle collision receives the terminal fault penalty; innocent peers terminate cleanly without corrupting their value estimates.
- **Staged curriculum progression:** Robots first master single-car laps (`M005`), then traffic lights and 24-route turns (`M006`), dynamic traffic and 3D hills (`M007`), and finally 3-car fleets (`M008`).
- **Mixed V2I + Vision-Only training (Stage 2):** Half of training episodes provide intersection signal cues (`V2I`), while the other half remove signals entirely so robots learn to yield from sight alone.

**Speaker Notes:**  
You don't need a server rack to train vision-based multi-robot fleets if you keep the policy compact and engineer the simulation budget carefully. By running 16 three-car worlds in parallel, we collect 48 synchronized camera streams inside roughly 6.4 GB of GPU memory on an ordinary RTX 3060. Just as importantly, we build skills in stages—locking down lane keeping, traffic-light stops, and 3D hill depth filtering before asking three live policies to negotiate intersections without signals.

---

## Slide 5: Milestone Progression
**Visual:** `presentation/figures/fig2_milestone_progression.png`

- **M005 (Single-Car Vision):** `33` consecutive zero-reset laps (`180k` steps/car) and `5/5` (`100%`) track sectors passed using pure RGB vision and zero map coordinates.
- **M006 (Signals & Routing):** Continuous 3-loop, 24-route directed road graph with stop-bar traffic signal compliance and `75.0%` (`9/12` segments) initial 3D hill climbs.
- **M007 (Traffic & 3D Depth):** 32-bin slope-filtered depth eliminates rear-end crashes (`0/72` collisions at `375k` steps), reaching `100%` (`24/24`) car-following and `91.7%–95.8%` steep 3D hill success.
- **M008 (3-Car MARL Fleet):** Calibrated `16×3` audit confirms **`100%` (`24/24`) 3-car platooning**, **`100%` (`48/48`) steep 3D hills (`2.58 m`)**, and **`83.3%` (`20/24` strict, `22/24` completed) unshielded V2I 4-way intersections** with **`0` gridlocks** at **`6.76 GB` VRAM (`+0 MB` drift)**.

**Speaker Notes:**  
Rather than jumping straight to multi-agent driving, every milestone had to pass an automated headless physics audit before we moved forward. In M005 a single car learned to run 33 consecutive laps without a single reset; M006 added multi-branch turns and traffic lights; and M007 introduced forward depth sensing that dropped inter-car collisions to zero. That strong single-car foundation allowed M008 to scale to three live interacting robots with 100% success on platooning and steep 3D hills, and 83.3% strict pass rate (91.7% completions) on unshielded V2I 4-way crossings.

---

## Slide 6: Live Showcase Video
**Visual:** `presentation/arcpro_marl_showcase.mp4` (`~25 s` @ 30 fps, 720p — compressing **`>3 minutes` / `183 s` of multi-car driving** across 5 scenarios at `6.0×–9.6×` speed)

- **Clip 1 — Decentralized 3-Car Driving (`convoy_pip`, `36 s` @ `7.2×` → `5.0 s`):** Three independent robots share one 21k-parameter policy with live picture-in-picture onboard camera and 32-bin depth overlays.
- **Clip 2 — Coordinated 4-Way Intersection (`v2i_four_way`, `36 s` @ `6.0×` → `6.0 s`):** Robots obey intersection signals with unshielded neural braking at stop bars and smooth sequential turn-taking.
- **Clip 3 — Vision-Only Yielding (`visual_yield`, `32 s` @ `6.0×` → `5.4 s`):** With intersection signals disabled, approaching robots interact purely from onboard camera and depth cues.
- **Clip 4 — Adaptive Headway & Platooning (`platoon_queue`, `31 s` @ `6.6×` → `4.7 s`):** The 32-bin depth corridor regulates spacing in a tight 3-car queue without V2V distance broadcasts.
- **Clip 5 — 3D Hill Climb + Oncoming Traffic (`hill_3d`, `48 s` @ `9.6×` → `5.0 s`):** Surface-slope filtering lets robots climb the full `±26.7°` (`2.5 m`) ramp, pass an oncoming peer at the crest, and descend with zero false stops.

**Speaker Notes:**  
This 25-second showcase compresses over three minutes of continuous Isaac Sim physics rollouts across five different start points and traffic regimes. Notice the picture-in-picture overlay showing what the robot actually sees—no bounding boxes or ground-truth map lines, just the raw front camera and 32 depth bins. You can see the fleet handle coordinated 4-way intersections, tight platooning, and the full 2.5-meter 3D hill climb with oncoming traffic.

---

## Slide 7: Safety, 3D Terrain & Learning Curves
**Visuals:** `presentation/figures/fig4_safety_and_3d_terrain.png` & `presentation/figures/fig3_training_curves.png`

- **Collisions drop to zero (`fig4`, left):** In M007 car-following audits, pass rate climbs from `62.5%` (`15/24`, `9` crashes) at `100k` steps to `100.0%` (`24/24`, `0` crashes) at `375k` steps.
- **Slope-invariant 3D hill climbing (`fig4`, right):** Rejecting asphalt ramp slopes pushes `±26.7°` hill traversal from `75.0%` (`M006`) to `95.8%` (`M007`) and `100.0%` (`48/48` cars, `0` false stops at `2.58 m` in `M008`).
- **Sustained fleet survival (`fig3`, left & top-right):** Multi-agent episode survival approaches the `9,000`-step (`3 min`) horizon cap in Stage 1 while Stage 2 adapts to signal-free intersections.
- **Verified symmetry across history (`fig3`, bottom-right):** Across `252` probed checkpoints, `80` legacy policies showed left-drift bias while all `172` equivariant checkpoints (`M005→M008`) maintain exact `0.000` L/R error.

**Speaker Notes:**  
These plots verify that safety and geometric invariance hold quantitatively, not just in cherry-picked video clips. On the safety chart, dynamic car-following rises steadily to 24 out of 24 passes with zero crashes, and our slope-aware depth filter eliminates false stops on 2.5-meter hills even with three live cars sharing the ramp. On the learning curves, you can also see a sharp architectural turning point: every single one of our 172 equivariant checkpoints holds an exact 0.000 left-right steering error.

---

## Slide 8: V2I Coordination vs. Vision-Only Yielding
**Visual:** `presentation/figures/fig5_v2i_vs_vision_only.png` *(Calibrated `16×3` Headless Bake-Off, Shield-OFF, `0` Gridlocks)*

- **Platoon & 3D hill mastery holds across both policies:** Both Stage 1 Champion (`375k`) and Stage 2 Mixed (`250k`) achieve **`100.0%` (`24/24`) platooning** and **`100.0%` (`48/48`) 3D hills** with **`0` crashes**.
- **Quantifying the value of V2I (`+60.4 pts`):** On unshielded 4-way intersections, Stage 1 Champion achieves **`83.3%` (`20/24` strict, `22/24` completions)** with V2I signals vs. **`22.9%` (`11/48`)** when signals are removed.
- **Stage 3 odd-parity breakthrough:** The final `16×3` bake-off pushed `agent_1375000.pt` to **`100.0%` (`48/48`) V2I 4-way with `0` OBB collisions** and `100%` (`24/24`) 3D hills, while `agent_1275000.pt` doubled pure vision-only yielding to **`45.8%` (`22/48`)**.
- **Clear engineering takeaway:** Lightweight stop-bar signals deliver `100%` collision-free 4-way arbitration today, while pure-camera yielding has already climbed from `22.9%` to `45.8%`.

**Speaker Notes:**  
This calibrated comparison isolates our central scientific question: how much does lightweight intersection coordination help compared to driving purely by sight? Both policies ace platooning and steep 3D hills at 100%, and in our completed Stage 3 odd-parity 16x3 bake-off our champion (`1375k`) reached 100% (48/48) V2I 4-way compliance with zero collisions while `1275k` doubled pure vision-only yielding to 45.8% (22/48).

---

## Slide 10: Verified Sim-to-Real Baseline (M005.5 → M010)
**Title:** Sim-to-Real Stack Built & Verified (`156` Pure-CPU Contract Tests, Live RTX & ONNX Verified)

- **M009 Native RTX NuRec 3DGS:** Official 3DGRUT `.usdz` packager verified at `16×3` (`48` cameras, `6.4 GB` VRAM, `+0 MB` drift) + 2.35M-splat real camera scans; KL-anchored RL delivered a `7.5×` reward jump; auto SH-3 specular detection, RANSAC `--mode auto_level`, and flat `Z=0` indoor collision proxy ready.
- **M010 Indoor Domain Hardening:** Added indoor ceiling/wall/truss DR, dark carpet/epoxy shifts, RealSense FOV crop, carpet tire friction (`1.05/0.89`), `0–40 ms` actuator lag DR, and masked map telemetry (`slots 7 & 10 L2 = 0.00`), cutting indoor ceiling braking collapse **`56.2% → 0.0%`** (`agent_150000.pt`).
- **M010 Jetson Orin Deployment:** Exported self-contained **`44.8 MB` opset-17 ONNX** (`0.0` PyTorch parity, `0.0` mirror error, `0.0` masked-slot leak) + `trtexec --fp16` metadata and 50 Hz ROS 2 `AckermannDriveStamped` controller with camera/depth/odom watchdogs & E-stop.
- **M005.5 + M010 Cosmos Transfer Prep:** Multimodal MARL HDF5 recorder + `10 m` depth-clipped MP4 exporter (eliminating IsaacLab's `1.5 m` uint8 zebra-stripe wrap) + equivariant offline visual distillation trainer (`0.0` mirror error, frozen kinematic head).

---

## Slide 11: Long-Horizon High-Fidelity Training & Hardware Closure
**Title:** Active Month-Scale Run & Remaining Physical Milestones

- **Active now — Ultra-High-Fidelity Month-Scale MARL (`--high_fidelity`):** Stage 3 `16×3` (`48` cameras) with **RTX `8 spp`** lighting/shadows/AO/AA, **PhysX `24/8`** solver iterations, `rollouts = 128`, `lr = 1e-4`, **KL anchor (`0.015`)** to `agent_150000.pt`, and full indoor DR over **`8M` steps**.
- **Awaiting track video — Custom Indoor NuRec Twin:** Film physical indoor track (including `25–35 cm` car-height pass) → COLMAP + 3DGRUT → `--mode auto_level` + SH-3 `.usdz` on flat `Z=0` PhysX floor → KL-anchored RL fine-tuning.
- **Awaiting RTX PRO 6000 (96 GB) — Cosmos-Transfer2.5-2B Batch Distillation:** Translate `10 m` depth-clipped MARL rollouts across unseen indoor lighting/glare/carpet/epoxy (`~65 GB` VRAM) → `cosmos_visual_distill.py`.
- **Physical F1Tenth Fleet — Jetson Orin Track Validation:** Compile `arcpro_m010_agent_150k.onnx` via `trtexec --fp16` on Jetson Orin and run `ros2_policy_node.py` closed-loop on the indoor circuit.

