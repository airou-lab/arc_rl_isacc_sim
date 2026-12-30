# Agents

Contains the SKRL-based Asymmetric Actor-Critic reinforcement learning definitions:

- `skrl_models.py`: Equivariant ResNet-18 + `SpatialSoftmax2d` `ARCProActor` (actor-masked telemetry + 32-bin depth) and privileged `ARCProCritic` (mirror canonicalization, `asinh` odometer compression, running normalization).
- `skrl_wrappers.py` & `skrl_marl_wrapper.py`: Single-agent and batch-stacked CTDE MAPPO IsaacLab-to-SKRL wrappers with 2-slot ping-pong observation buffers (`s_t` / `s_{t+1}` non-aliasing) and direct static camera reads.
- `telemetry_ppo.py`: `TelemetryPPO` trainer with decoupled Actor/Critic optimizers, symmetry regularization (`L_sym`), analytic Gaussian KL anchor (`--kl_coef`), and TensorBoard telemetry logging.
