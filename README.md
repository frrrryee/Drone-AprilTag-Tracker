# Drone AprilTag Tracking Module

A ROS-based task module for autonomous drone target tracking using AprilTag vision. The drone detects AprilTag markers on a moving ground target and follows it at a fixed distance and height.

## Features

- **Dual-mode gimbal control**: Fixed angle mode or Kalman filter + dynamic PID control
- **Multi-sensor fusion**: TF2 coordinate transforms (camera → body → world)
- **Noise filtering**: 3-axis Kalman filter + EMA smoothing + jump detection
- **3D→2D camera projection**: Pinhole model for accurate image-space tag centering
- **PID gimbal controller**: Keeps detected tag centered in the camera field of view
- **Boundary protection**: Prevents drone from leaving designated flight zone
- **Automatic camera calibration**: Reads intrinsic parameters from `camera_info` topic
- **Target lost recovery**: Hover mode when tag detection is temporarily lost
- **Runtime configuration**: JSON parameter file for all tuning knobs

## Architecture

```
AprilTag Detection
    → Camera Pose (TF)
    → World Pose (TF + Kalman Filter + Jump Detection + EMA)
    → Desired Position (behind target, fixed distance/height)
    → Velocity Limiting + Boundary Check
    → Flat Setpoint (flight controller)
    └── (parallel) Gimbal PID → Camera Centering
```

## Quick Start

### 1. Setup ROS Workspace

```bash
cd ~/drone_ws
catkin build drone_tracking
source devel/setup.bash
```

### 2. Configure TF Tree

Add static transforms to your launch file:

```xml
<node pkg="tf2_ros" type="static_transform_publisher" name="world_to_base"
      args="0 0 0 0 0 0 world base_link" />
<node pkg="tf2_ros" type="static_transform_publisher" name="base_to_camera"
      args="0.1 0 0.1 0 0 0 base_link camera_link" />
```

### 3. Run

```bash
roslaunch drone_launch drone_tracking.launch
```

## Configuration

Edit `trackingTask.hpp` to switch modes:

```cpp
#define FIXED_GIMBAL_MODE  0   // Set to 1 for fixed gimbal
#define KALMAN_FILTER_MODE 1   // Set to 1 for Kalman filter mode (default)
```

### Key Parameters

| Parameter | Description | Default |
|---|---|---|
| `target_height` | Drone hover height (m) | 1.0 |
| `target_distance` | Follow distance behind target (m) | 1.414 |
| `gimbal_pitch` | Initial gimbal pitch angle (deg) | 45.0 |
| `alpha_ema` | EMA smoothing coefficient | 0.3 |
| `max_vel` | Maximum velocity (m/s) | 0.6 |
| `boundary_x/y_min/max` | Flight boundary limits | ±5.0m |
| `camera_name` | Camera topic namespace | `/gimbal_camera` |

### Kalman Filter Parameters (KALMAN_FILTER_MODE)

| Parameter | Description | Effect |
|---|---|---|
| `KALMAN_PROCESS_NOISE` | Process noise Q | Lower = smoother, higher = responsive |
| `KALMAN_MEASUREMENT_NOISE` | Measurement noise R | Higher = more smoothing |
| `MAX_JUMP_DISTANCE` | Jump detection threshold (m) | Lower = more sensitive |

Example for indoor agile tracking:
```cpp
#define KALMAN_PROCESS_NOISE 0.05
#define KALMAN_MEASUREMENT_NOISE 0.2
#define MAX_JUMP_DISTANCE 0.3
```

## Module Components

### Core Classes

| Class | Purpose |
|---|---|
| `PIDController` | Gimbal PID control with anti-windup and output limiting |
| `KalmanFilter1D` | 1D Kalman filter with constant-velocity motion model |
| `JumpDetector` | Detects and filters sudden TF coordinate jumps |
| `ExtTrackingTask` | Main task executor — ROS subscriptions, control loop, state machine |

### Control Loop (20 Hz)

1. Receive AprilTag detection → extract 3D pose in camera frame
2. Project 3D position to 2D image coordinates (pinhole model)
3. Transform pose to world frame via TF2 (with Kalman + jump filtering)
4. Compute desired drone position (fixed distance behind target)
5. Apply velocity limiting and boundary check
6. Send flat setpoint to flight controller
7. (parallel) Run PID gimbal control to center tag in image

## System Requirements

- ROS Noetic
- `apriltag_ros` package (`/tag_detections` topic)
- TF tree: `world` → `base_link` → `camera_link`
- Camera publishing to `/<camera_name>/camera_info` and `/<camera_name>/image_raw`

## File Structure

```
Drone-AprilTag-Tracker/
├── trackingTask.hpp          # Header: classes, config macros, declarations
├── trackingTask.cpp         # Implementation: callbacks, control loop
├── README.md
├── .gitignore
└── LICENSE
```

## License

MIT License