# `arcpro_perception_bridge` — Sensor-Agnostic 32-Bin Range Corridor Bridge (M007 Phase 04)

Isolated ROS 2 / Jetson Orin perception bridge mapping onboard depth, mmWave radar, or dual MIPI CSI-2 stereo streams onto the canonical 32-bin forward obstacle corridor consumed by `ARCProActor` (`108`-dim policy head: `64 RGB SpatialSoftmax + 12 masked telemetry + 32 range proximity bins`).

- **Zero edits** to `arcproLab/policy_stack/`.
- **Canonical Topic:** `/arcpro/perception/range_scan_32` (`msg/RangeScan32.msg`, `SensorDataQoS`: `BEST_EFFORT`, `VOLATILE`, `KEEP_LAST`, `depth=1`).
- **RViz2 Companion:** `/arcpro/perception/range_scan_32/scan` (`sensor_msgs/LaserScan`, REP-103 reversed order).
- **Angular Corridor:** `[-42.0°, +42.0°]` (`32` uniform bins, `2.625°/bin`, `bin 0 = far-left`, `bin 31 = far-right`, matching `arcproLab/mdp/depth_corridor.py` bit-for-bit).
- **Safety Watchdog:** `100 ms` staleness timeout forces immediate zero throttle scale and saturated proximity (`ones(32)`).

## Supported Sensor Backends

| Backend | Hardware Target | Key Properties |
| :--- | :--- | :--- |
| `RealSenseCorridorAdapter` | Intel RealSense D435i (`50 mm`, `MinZ ~0.18 m @ 848×480`) & D455 (`95 mm`, `MinZ ~0.18 m @ 424×240`) | `16UC1` mm depth, vertical slope filter (`dz > tan(45°)|dx| + 0.008 m`), 2nd-order speckle filter, **Temporal MinZ Latch** |
| `MmWaveRadarAdapter` + `fuse_realsense_and_radar` | TI **IWR6843** (`60–64 GHz` industrial band, `~15°` azimuth beamwidth) & **IWR1843/AWR1843** (`77 GHz`) | Elevation + SNR (`>= 10 dB`) clutter gating, angular footprint splatting, `100 ms` tracklets, Doppler `radial_vel[32]` late-fusion (`SENSOR_FUSED`) |
| `CsiStereoAdapter` | Dual MIPI CSI-2 global-shutter cameras on Jetson Orin (`isaac_ros_argus_camera` / VPI / ESS) | Disparity `Z = f_x B / d` or direct metric depth (`~6–15 ms` NVMM/NITROS latency budget) |

## M010 Deployment & System-ID Modules

- `policy_controller.py`: Onboard `ARCProPolicyController` (`OnnxRuntimePolicyBackend` / `TorchPolicyBackend`), IsaacLab-matched Ackermann conversion, slew-rate limiting, and multi-sensor watchdogs (`camera 150 ms`, `depth 100 ms`, `odom 200 ms`).
- `ros2_policy_node.py`: 50 Hz ROS 2 `AckermannDriveStamped` deployment node (`ARCProPolicyRos2Node`) consuming RGB, `/arcpro/perception/range_scan_32`, and odometry.
- `sysid_step_logger.py`: Passive and step-test ROS 2 telemetry logger paired with `arcproLab/scripts/fit_sysid_physics.py` for offline F1Tenth drive/steer/latency calibration.
