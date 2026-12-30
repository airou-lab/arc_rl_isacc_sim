# Scripts

Executable entry points for training, evaluation, autonomous supervision, and CPU diagnostics:

- `train_skrl.py` / `play_skrl.py` & `train_marl.py` / `play_marl.py`: Single-agent PPO and multi-agent CTDE MAPPO (`--high_fidelity`, `--indoor_sim2real`, `--kl_coef`) training and GUI playback entry points.
- `autonomous_sentinel.py` & `sentinel_utils.py`: Live supervision daemon, VRAM/hang recovery, and JSONL event logging (`logs/sentinel_events.jsonl`).
- `checkpoint_probe.py`, `m010_indoor_probe.py` & `debias_checkpoint.py`: Fast pure-CPU equivariant steering-bias probes, indoor ceiling-collapse probes, and straightaway debiasing.
- `checkpoint_auditor.py`, `phase03_compliance_auditor.py`, `m007_traffic_auditor.py` & `m008_marl_auditor.py`: Headless Isaac Sim regression gates across single-loop, stop-bar, traffic, and MARL scenarios.
- `nurec_track_builder.py`, `extract_minicity_lanes.py` & `view_minicity_gui.py`: NuRec 3DGS `.usdz` packaging/auto-leveling, 3DGUT Mini-City RHD lane/spawn extraction, and DLSS/TAA-off Isaac Sim GUI inspection.
- `cosmos_recorder.py`, `cosmos_hdf5_to_mp4.py` & `cosmos_visual_distill.py`: Multimodal HDF5 rollout capture, 10m clipped-depth MP4 export, and offline equivariant visual distillation.
- `export_actor_onnx.py` & `fit_sysid_physics.py`: Jetson Orin ONNX/TensorRT policy export and offline F1Tenth step-test physics fitting.
