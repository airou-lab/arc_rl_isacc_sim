"""Isolated Sensor-Agnostic Hardware Perception Bridge for ARCPro RL (Milestone M007 Phase 04)."""

from .csi_stereo_adapter import CsiStereoAdapter, CsiStereoConfig
from .mmwave_radar_adapter import (
    MmWaveRadarAdapter,
    MmWaveRadarConfig,
    fuse_realsense_and_radar,
)
from .range_scan import (
    ANGLE_MAX_RAD,
    ANGLE_MIN_RAD,
    CANONICAL_TOPIC,
    COMPANION_SCAN_TOPIC,
    HFOV_HALF_DEG,
    NUM_BINS,
    PROXIMITY_TAU_M,
    RANGE_MAX_M,
    RANGE_MIN_M,
    SENSOR_CSI_STEREO,
    SENSOR_FUSED,
    SENSOR_MMWAVE_RADAR,
    SENSOR_REALSENSE_DEPTH,
    STALENESS_WATCHDOG_S,
    RangeScan32Frame,
    StalenessWatchdog,
    bin_centers_right_rad,
    encode_range_proximity_np,
)
from .realsense_adapter import RealSenseCorridorAdapter, RealSenseDepthConfig
from .ros2_node import ROS2_AVAILABLE, SENSOR_DATA_QOS_SPEC, PerceptionBridgePipeline

__all__ = [
    "ANGLE_MAX_RAD",
    "ANGLE_MIN_RAD",
    "CANONICAL_TOPIC",
    "COMPANION_SCAN_TOPIC",
    "HFOV_HALF_DEG",
    "NUM_BINS",
    "PROXIMITY_TAU_M",
    "RANGE_MAX_M",
    "RANGE_MIN_M",
    "SENSOR_CSI_STEREO",
    "SENSOR_FUSED",
    "SENSOR_MMWAVE_RADAR",
    "SENSOR_REALSENSE_DEPTH",
    "STALENESS_WATCHDOG_S",
    "ROS2_AVAILABLE",
    "SENSOR_DATA_QOS_SPEC",
    "RangeScan32Frame",
    "StalenessWatchdog",
    "bin_centers_right_rad",
    "encode_range_proximity_np",
    "RealSenseDepthConfig",
    "RealSenseCorridorAdapter",
    "MmWaveRadarConfig",
    "MmWaveRadarAdapter",
    "fuse_realsense_and_radar",
    "CsiStereoConfig",
    "CsiStereoAdapter",
    "PerceptionBridgePipeline",
]
