# Canonical 32-bin forward obstacle corridor message for ARCPro RL (Milestone M007 Phase 04)
# Published on /arcpro/perception/range_scan_32 with SensorDataQoS (BEST_EFFORT, VOLATILE, KEEP_LAST, depth=1).
# Bin convention matches arcproLab/mdp/depth_corridor.py bit-for-bit:
#   bin 0  = far-left  (image-right angle -42.0 deg / REP-103 +42.0 deg)
#   bin 31 = far-right (image-right angle +42.0 deg / REP-103 -42.0 deg)

std_msgs/Header header

uint8 SENSOR_REALSENSE_DEPTH = 0
uint8 SENSOR_MMWAVE_RADAR    = 1
uint8 SENSOR_CSI_STEREO      = 2
uint8 SENSOR_FUSED           = 3
uint8 sensor_source

float32 angle_min    # -0.7330382858 rad (-42.0 deg image-right azimuth)
float32 angle_max    # +0.7330382858 rad (+42.0 deg image-right azimuth)
float32 range_min    # 0.20 m
float32 range_max    # 5.00 m

float32[32] ranges      # Minimum forward obstacle range x_fwd [m] per bin (range_max when clear)
float32[32] radial_vel  # Closing radial velocity [m/s] (+ = closing toward ego); 0.0 if !has_doppler
bool[32] valid_mask     # True when bin has an active obstacle detection (or MinZ latch)
bool has_doppler        # True when radial_vel is populated (mmWave radar / fused)
