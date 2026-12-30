# MDP (Markov Decision Process)

This folder contains the core logic for the reinforcement learning environment's MDP components. Following Grug Brain principles, each file is kept flat, readable, and focused on one aspect of the MDP without unnecessary abstraction layers.

- `actions.py`, `observations.py`, `rewards.py`, `terminations.py`, `events.py`: Core IsaacLab MDP action, observation, reward, termination, and curriculum spawn terms.
- `track_topology.py`, `track_manager.py`, `track_graph.py`: Single-source track geometry, 3-loop continuous directed road graph, and pre-reward step road-state orchestration.
- `go_signal_manager.py`, `road_manager.py`, `intersection_adapter.py`: Turn-token FSM, stop-bar signal manager, and dual-intersection (`J55`/`J18`) server adapter.
- `depth_corridor.py`, `traffic_manager.py`, `marl_fleet_core.py`, `marl_rewards.py`: 32-bin forward range corridor, kinematic fleet traffic, and M008 CTDE MARL fleet credit/rewards.
- `visual_dr.py`, `indoor_sim2real_dr.py`, `indoor_mimic_env.py`, `training_presets.py`: Visual/lighting DR, indoor ceiling/carpet/actuator DR, 3D Indoor Mimic Hall, and `--high_fidelity` presets.
- `nurec_utils.py`, `nurec_indoor.py`, `nurec_photoreal.py`, `minicity_skeleton.py`, `minicity_lanes.py`: NVIDIA NuRec `.usdz` packaging, SH-3/auto-level indoor ingestion, and pure-CPU Mini-City RHD lane/spawn extraction.
