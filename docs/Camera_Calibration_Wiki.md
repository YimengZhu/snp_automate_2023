# Camera Hand-Eye Calibration System - Technical Wiki

## Table of Contents
1. [Overview](#overview)
2. [System Architecture](#system-architecture)
3. [Calibration Theory](#calibration-theory)
4. [Docker Setup](#docker-setup)
5. [Calibration Target Configuration](#calibration-target-configuration)
6. [Data Collection Workflow](#data-collection-workflow)
7. [Calibration Computation](#calibration-computation)
8. [Result Integration](#result-integration)
9. [Validation and Troubleshooting](#validation-and-troubleshooting)
10. [Code Reference](#code-reference)

---

## Overview

The SNP Automate 2023 system uses **extrinsic hand-eye calibration** to determine the precise 6-DOF transformation between the robot's tool flange (`tool0`) and the camera's optical frame (`camera_color_optical_frame`). This calibration is critical for:

- **Scan-to-plan registration**: Aligning 3D reconstructions with robot workspace
- **Motion planning accuracy**: Ensuring collision-free trajectories
- **TCP positioning**: Accurate tool placement on reconstructed surfaces

**Configuration Type**: Eye-in-hand (camera mounted on robot end-effector)

**Calibration Method**: Multi-pose hand-eye calibration using ChArUco targets

**Software Stack**:
- `industrial_calibration` library (optimization backend)
- `rct_ros_tools_rclcpp` (ROS 2 interface and GUI)
- OpenCV ArUco/ChArUco (target detection)

---

## System Architecture

### Container Architecture

The calibration system runs three Docker containers simultaneously:

```
┌─────────────────────────────────────────────────────────────────┐
│                         Docker Network (host)                    │
├─────────────────────────────────────────────────────────────────┤
│                                                                   │
│  ┌─────────────────────────┐  ┌──────────────────────────────┐ │
│  │   snp-automate_2023     │  │  industrial_calibration_ros2 │ │
│  ├─────────────────────────┤  ├──────────────────────────────┤ │
│  │ - Robot URDF/TF        │  │ - Calibration GUI (RViz)     │ │
│  │ - RealSense driver     │  │ - Data collection panel      │ │
│  │ - Image rectification  │  │ - Optimization solver        │ │
│  │ - Joint state publisher│  │ - Result export              │ │
│  └─────────────────────────┘  └──────────────────────────────┘ │
│              │                              ▲                    │
│              │  TF tree + camera images     │                    │
│              └──────────────────────────────┘                    │
│                                                                   │
│  ┌─────────────────────────┐                                    │
│  │   micro-ros-agent       │                                    │
│  ├─────────────────────────┤                                    │
│  │ - Robot controller comm │                                    │
│  │ - UDP bridge (port 8888)│                                    │
│  └─────────────────────────┘                                    │
│                                                                   │
└─────────────────────────────────────────────────────────────────┘
```

**Reference**: `docker/calibration.docker-compose.yml`

### Data Flow

```
Robot Controller (MotoROS2)
    │
    ├─> Joint States ──────────────> TF tree (tool0 → base_link)
    │                                     │
    │                                     ▼
RealSense Camera ───> Raw Images ──> Rectification ──> Rectified Images
                                          │                      │
                                          └──────────────────────┘
                                                     │
                                                     ▼
                                          Calibration Container
                                                     │
                                    ┌────────────────┴────────────────┐
                                    │                                 │
                                    ▼                                 ▼
                          Target Detection                    TF Lookup
                       (ArUco/ChArUco PnP)              (tool0 pose in base_link)
                                    │                                 │
                                    └────────────────┬────────────────┘
                                                     │
                                                     ▼
                                           Observation Storage
                                             (data.yaml)
                                                     │
                                                     ▼
                                        Non-Linear Optimization
                                          (AX = XB solver)
                                                     │
                                                     ▼
                                           Calibration Results
                                           (calibration.yaml)
```

---

## Calibration Theory

### Hand-Eye Calibration Problem (AX = XB)

For eye-in-hand configuration, we solve for two unknown transforms:

**Equation**:
```
T_camera_mount_to_camera × T_camera_to_target = T_camera_mount_to_base × T_target_mount_to_target
            (X₁)                    (A)                  (B)                      (X₂)
```

Where:
- **A**: Observed transform from camera to calibration target (from image processing)
- **B**: Observed transform from camera mount (tool0) to target mount (base_link) via robot FK
- **X₁**: Unknown camera mount to camera transform (what we want!)
- **X₂**: Unknown target mount to target transform

**Key Insight**: By collecting multiple observations with the robot in different poses, we create an overdetermined system. Each pose i gives us:

```
X₁ · Aᵢ = Bᵢ · X₂
```

With N observations (N ≥ 3), we solve for X₁ and X₂ using non-linear least squares optimization.

### Static Camera Configuration

In `calibration_config.yaml:61`, `static_camera: false` indicates eye-in-hand mode. For static external cameras, this would be `true` and the problem formulation changes.

### Reprojection Error

The optimization minimizes **reprojection error**: the pixel distance between:
1. Detected target corners in image
2. Projected target corners using estimated transforms

**Good calibration**: `final_cost_per_obs < 1.0` pixels

**Reference**: `config/calibration.yaml:2-3`

---

## Docker Setup

### Launch Command

```bash
cd /home/yimzh/ws/src/snp_automate_2023/docker
docker compose -f calibration.docker-compose.yml up
```

**Reference**: `README.md:64-66`

### SNP Container Configuration

**Entry Point**: `docker/calibration.entrypoint.sh`

```bash
#!/bin/bash
source /opt/snp_automate_2023/install/setup.bash
ros2 launch snp_automate_2023 calibration.launch.xml
```

**Launch File**: `launch/calibration.launch.xml`

```xml
<launch>
  <!-- Robot model, TF publishers, joint states -->
  <include file="$(find-pkg-share snp_automate_2023)/launch/test.launch.xml">
    <arg name="use_gui" value="false"/>
    <arg name="rviz" value="false"/>
  </include>

  <!-- RealSense camera driver -->
  <include file="$(find-pkg-share realsense2_camera)/launch/rs_launch.py">
    <arg name="publish_tf" value="false"/>  <!-- TF handled by URDF -->
  </include>

  <!-- Image rectification node -->
  <node_container pkg="rclcpp_components" exec="component_container"
                  name="image_proc_container" namespace="">
    <composable_node pkg="image_proc" plugin="image_proc::RectifyNode"
                     name="rectify_node" namespace="/camera/camera">
      <remap from="image" to="color/image_raw"/>
      <remap from="image_rect" to="color/image_rect"/>
      <remap from="camera_info" to="color/camera_info"/>
    </composable_node>
  </node_container>
</launch>
```

**Key Points**:
- Line 11: `publish_tf: false` prevents camera driver TF conflicts with URDF
- Lines 15-21: Rectification removes lens distortion for accurate measurements

### Calibration Container Configuration

**Image**: `ghcr.io/ros-industrial/industrial_calibration_ros2:humble-1.1`

**Environment Variables** (`docker/calibration.docker-compose.yml:47-52`):

| Variable | Value | Purpose |
|----------|-------|---------|
| `IC_CAMERA_MOUNT_FRAME` | `tool0` | Robot flange frame |
| `IC_CAMERA_FRAME` | `camera_color_optical_frame` | Camera optical center |
| `IC_TARGET_MOUNT_FRAME` | `base_link` | Robot base frame |
| `IC_TARGET_FRAME` | `cal_target_frame` | Calibration target frame |
| `IC_SAVE_PATH` | `$HOME/snp/calibration` | Data persistence directory |
| `IC_CONFIG_FILE` | `$HOME/snp/calibration/config/calibration_config.yaml` | Calibration parameters |
| `IC_SYNC_TIME` | `1.0` | Maximum time sync tolerance (seconds) |
| `IC_IMAGE_TOPIC` | `/camera/camera/color/image_rect` | Rectified image topic |

**Volume Mount** (line 72):
```yaml
- $HOME/snp/calibration:$HOME/snp/calibration
```
Persists collected data and results on host filesystem.

**Config Mount** (line 73):
```yaml
- ../config/:$HOME/snp/calibration/config:ro
```
Provides read-only access to calibration configuration.

---

## Calibration Target Configuration

### ChArUco Board Specification

**File**: `config/calibration_config.yaml:44-52`

```yaml
charuco: &charuco_10x6
  type: CharucoGridTargetFinder
  rows: 10          # Number of chessboard squares vertically
  cols: 6           # Number of chessboard squares horizontally
  chessboard_dim: 0.040    # Square size in meters (40mm)
  aruco_marker_dim: 0.031  # ArUco marker size in meters (31mm)
  dictionary: 0            # DICT_4X4_250

target_finder: *charuco_10x6  # Active target configuration
```

### Why ChArUco?

**Advantages over pure checkerboards**:
1. **Robust detection**: ArUco markers provide reliable fiducials even with partial occlusion
2. **Pose estimation**: Each marker gives independent pose estimate
3. **Sub-pixel accuracy**: Checkerboard corners refined to sub-pixel precision
4. **Partial visibility**: Can detect target even if some markers are occluded

**Alternative: Modified Circle Grid** (`config/calibration_config.yaml:1-34`)
```yaml
mcg: &mcg
  type: ModifiedCircleGridTargetFinder
  rows: 3
  cols: 4
  spacing: 0.050  # 50mm between circle centers
  circle_detector_params:
    minThreshold: 20
    maxThreshold: 220
    # ... blob detection parameters
```

### Camera Intrinsics

**File**: `config/calibration_config.yaml:54-58`

```yaml
intrinsics:
  fx: 640.4694213867188   # Focal length X (pixels)
  fy: 638.9653930664062   # Focal length Y (pixels)
  cx: 650.2816162109375   # Principal point X (pixels)
  cy: 360.88458251953125  # Principal point Y (pixels)
```

**Source**: Obtained from prior intrinsic calibration (RealSense factory calibration or custom calibration).

**Note**: Extrinsic calibration assumes intrinsics are known and accurate.

### Initial Transform Guesses

**File**: `config/calibration_config.yaml:63-79`

```yaml
camera_mount_to_camera_guess:
  x: 0.071   # meters
  y: 0.095
  z: 0.030
  qx: 0.0    # quaternion (0, 0, 1, 0) = 180° rotation around Z
  qy: 0.0
  qz: 1.0
  qw: 0.0

target_mount_to_target_guess:
  x: 0.6     # Target roughly 60cm in front of robot
  y: 0.1
  z: 0.025   # Target height above base
  qx: 0.0    # Identity rotation
  qy: 0.0
  qz: 0.0
  qw: 1.0
```

**Purpose**: These guesses seed the non-linear optimizer. Closer guesses → faster convergence, but optimizer is fairly robust.

### Detection Parameters

```yaml
homography_threshold: 2.0  # Max reprojection error for valid detection (pixels)
static_camera: false       # Eye-in-hand configuration
```

---

## Data Collection Workflow

### SNP Blending Approach

For Franka FR3 or other robots, use the SNP Blending calibration launch files:

**File**: `snp_blending/calibration/cal_data_collection.launch.xml`

```xml
<launch>
  <arg name="target_file" default="$(find-pkg-share snp_blending)/calibration/charuco_target_7x5.yaml" />
  <arg name="save_dir" default="$(env HOME)/snp/2023/calibration_data"/>

  <include file="$(find-pkg-share rct_ros_tools_rclcpp)/launch/command_line_data_collection.launch.xml">
    <arg name="target_file" value="$(var target_file)"/>
    <arg name="save_dir" value="$(var save_dir)"/>
    <arg name="image_topic" value="camera/color/image_raw"/>
    <arg name="base_frame" value="base_link"/>
    <arg name="tool_frame" value="tool0" />
  </include>
</launch>
```

**Launch Command**:
```bash
ros2 launch snp_blending cal_data_collection.launch.xml \
    save_dir:=$HOME/snp_fr3_calibration
```

**Reference**: `FRANKA_FR3_DEPLOYMENT_GUIDE.md:162-169`

### Data Collection Process

#### 1. Setup
- Print ChArUco target on rigid, flat surface (foam board recommended)
- Verify target dimensions with calipers (accuracy critical)
- Mount target in robot workspace (table, wall, or fixture)
- Ensure good, diffuse lighting (avoid shadows and glare)

#### 2. Collect Observations

**GUI Workflow**:
1. Launch calibration system
2. Open RViz calibration panel
3. Move robot to view target from different angles
4. For each pose:
   - Verify target fully visible in camera view
   - Verify no motion blur
   - Click "Collect Observation" in GUI
5. Repeat 15-20 times with diverse poses

**Pose Diversity Guidelines**:
- **Distance**: Vary 0.3m to 0.8m from target
- **Orientation**: Pan ±30°, tilt ±30°
- **Coverage**: Include extreme viewing angles
- **Overlap**: Ensure target always fully visible

**Data Storage**: `$HOME/snp/calibration/data.yaml`

#### 3. Observation Data Format

Each observation contains:
```yaml
observations:
  - camera_to_target:      # Detected pose of target in camera frame
      translation: [x, y, z]
      rotation: [qx, qy, qz, qw]
    camera_mount_to_base:  # Robot FK: tool0 in base_link frame
      translation: [x, y, z]
      rotation: [qx, qy, qz, qw]
    image_observations:    # Detected 2D points in image
      - [u1, v1]
      - [u2, v2]
      # ... one per ChArUco corner
    world_observations:    # 3D points in target frame
      - [x1, y1, z1]
      - [x2, y2, z2]
      # ... corresponding to image_observations
```

### Time Synchronization

The system uses `IC_SYNC_TIME: 1.0` to match:
- TF transforms (robot joint states → FK → tool0 pose)
- Camera images (timestamp from RealSense)

**Requirement**: Data must be synchronized within 1.0 second. If robot moves too fast or system is slow, increase sync tolerance.

---

## Calibration Computation

### Launch Calibration Solver

**File**: `snp_blending/calibration/calibrate.launch.xml`

```xml
<launch>
  <arg name="target_file" default="$(find-pkg-share snp_blending)/calibration/charuco_target_7x5.yaml" />
  <arg name="path" default="$(env HOME)/snp/2023/calibration_data"/>
  <arg name="homography_threshold" default="1.0" />

  <include file="$(find-pkg-share rct_ros_tools_rclcpp)/launch/hand_eye_calibration.launch.xml">
    <arg name="data_path" value="$(var path)/data.yaml"/>
    <arg name="target_file" value="$(var target_file)"/>
    <arg name="homography_threshold" value="$(var homography_threshold)"/>
    <arg name="intrinsics" value="$(find-pkg-share snp_blending)/calibration/intrinsics.yaml"/>
    <arg name="output_file" value="$(var path)/calibration.yaml"/>

    <!-- Transform guess TF frames -->
    <arg name="target_mount_frame" value="base_link"/>
    <arg name="target_frame" value="cal_target_frame"/>
    <arg name="camera_mount_frame" value="tool0"/>
    <arg name="camera_frame" value="camera_color_optical_frame"/>
  </include>
</launch>
```

**Command**:
```bash
ros2 launch snp_blending calibrate.launch.xml \
    data_dir:=$HOME/snp_fr3_calibration \
    output_file:=$HOME/snp_fr3_calibration/calibration_result.yaml
```

**Reference**: `FRANKA_FR3_DEPLOYMENT_GUIDE.md:180-188`

### Optimization Algorithm

The `industrial_calibration` library performs:

#### 1. Target Detection Refinement
- Re-detect ChArUco board in all collected images
- Sub-pixel corner refinement
- Outlier rejection based on `homography_threshold`

#### 2. Initial Pose Estimation
- Solve PnP (Perspective-n-Point) for each observation
- Compute `camera_to_target` transform using intrinsics and detected corners

#### 3. Constraint Graph Construction
For each observation i:
```
X₁ · Aᵢ = Bᵢ · X₂
```
Where:
- Aᵢ: camera_to_target (from PnP)
- Bᵢ: camera_mount_to_base (from TF tree)

#### 4. Non-Linear Least Squares Optimization

**Objective Function**: Minimize reprojection error across all observations
```
minimize: Σᵢ Σⱼ ||pᵢⱼ - π(X₁, X₂, Aᵢ, Bᵢ, Pⱼ)||²
```
Where:
- pᵢⱼ: Detected 2D point j in image i
- Pⱼ: 3D point j in target coordinate system
- π(): Projection function using estimated transforms

**Solver**: Levenberg-Marquardt or similar trust-region method

#### 5. Convergence Check

**Outputs**:
- `converged: true/false`
- `initial_cost_per_obs`: Mean reprojection error before optimization
- `final_cost_per_obs`: Mean reprojection error after optimization

### Calibration Result Format

**File**: `config/calibration.yaml`

```yaml
converged: true
initial_cost_per_obs: 255.2085547197272
final_cost_per_obs: 0.4828644887160265

target_mount_to_target_pos:
  x: 0.5972996444863343
  y: 0.09384235166946356
  z: 0.02495192479449366

camera_mount_to_camera_pos:
  x: 0.07070908210065628    # 70.7mm in X
  y: 0.09510962350066852    # 95.1mm in Y
  z: 0.0304208864456519     # 30.4mm in Z

target_mount_to_target_rpy:
  x: 3.135111807838606      # Roll (radians)
  y: 3.139489571258484      # Pitch
  z: 1.545282731943181      # Yaw

camera_mount_to_camera_rpy:
  x: 0.002338284509077746   # ~0.13° roll
  y: -0.009534126464953795  # ~-0.55° pitch
  z: 2.365805049299259      # ~135.5° yaw
```

**Interpretation**:
- **Converged**: Optimization reached local minimum
- **Cost reduction**: 255.2 → 0.48 pixels (excellent!)
- **Camera transform**: Camera is ~7cm in X, ~9.5cm in Y, ~3cm in Z from tool0
- **Camera rotation**: ~135° yaw indicates camera rotated relative to tool flange

---

## Result Integration

### URDF Update

The calibration result must be manually copied into the robot URDF.

**File**: `urdf/workcell_fr3.xacro` (line 72) or `urdf/workcell.xacro` for HC10

**Before Calibration** (example):
```xml
<joint name="tool0_to_camera_link" type="fixed">
  <parent link="tool0"/>
  <child link="camera_link"/>
  <origin xyz="0.0 0.0 0.0" rpy="0.0 0.0 0.0"/>  <!-- Identity guess -->
</joint>
```

**After Calibration**:
```xml
<joint name="tool0_to_camera_link" type="fixed">
  <parent link="tool0"/>
  <child link="camera_link"/>
  <origin xyz="0.07070908 0.09510962 0.03042089"
          rpy="0.00233828 -0.00953413 2.36580505"/>
</joint>
```

**Values Mapping**:
- `xyz`: From `camera_mount_to_camera_pos` (meters)
- `rpy`: From `camera_mount_to_camera_rpy` (radians)

**Reference**: `FRANKA_FR3_DEPLOYMENT_GUIDE.md:195-204`

### Rebuild and Test

```bash
cd /home/a/ws
colcon build --packages-select snp_automate_2023 --symlink-install

# Verify TF tree
source install/setup.bash
ros2 launch snp_automate_2023 start_fr3.launch.xml sim_robot:=true sim_vision:=true &
ros2 run tf2_tools view_frames  # Generates frames.pdf
```

**Validation**:
1. Check `tool0 → camera_link → camera_color_optical_frame` chain exists
2. Transform values match calibration results
3. No TF errors in console

---

## Validation and Troubleshooting

### Quality Metrics

**Excellent Calibration**:
- `converged: true`
- `final_cost_per_obs < 0.5` pixels
- Reprojection error reduction > 90%

**Acceptable Calibration**:
- `converged: true`
- `final_cost_per_obs < 1.0` pixels
- Reprojection error reduction > 80%

**Poor Calibration** (requires re-collection):
- `converged: false`
- `final_cost_per_obs > 2.0` pixels
- Minimal error reduction

### Common Issues and Solutions

#### Issue: High Final Reprojection Error

**Symptoms**: `final_cost_per_obs > 2.0`

**Causes and Solutions**:
1. **Inaccurate target printing**
   - Measure squares with calipers
   - Ensure printer scaling is 100% (no "fit to page")
   - Use high-quality, rigid substrate

2. **Poor camera intrinsics**
   - Re-run intrinsic calibration
   - Verify distortion coefficients
   - Check camera info topic matches actual camera

3. **Insufficient pose diversity**
   - Add more observations (20-30)
   - Include extreme viewing angles
   - Vary distance more (0.2m to 1.0m range)

4. **Motion blur in images**
   - Move robot more slowly during collection
   - Ensure robot is stationary when collecting
   - Reduce camera exposure time

5. **Target not flat/rigid**
   - Mount target on foam board or aluminum
   - Check for warping or bending
   - Secure target firmly to prevent vibration

**Reference**: `FRANKA_FR3_DEPLOYMENT_GUIDE.md:463-468`

#### Issue: Calibration Doesn't Converge

**Symptoms**: `converged: false`

**Solutions**:
1. Check initial guesses are reasonable (within ~10cm and ~30° of true values)
2. Verify all observations have valid target detections
3. Ensure TF tree is publishing correctly (check `ros2 topic echo /tf`)
4. Verify image topic contains rectified images
5. Check for duplicate or corrupted observations in `data.yaml`

#### Issue: Calibration Results Seem Wrong

**Symptoms**: Unrealistic transforms (e.g., camera 1m from tool0, or upside-down)

**Debugging Steps**:
1. **Verify frame definitions**:
   ```bash
   ros2 run tf2_ros tf2_echo base_link tool0
   ros2 run tf2_ros tf2_echo camera_link camera_color_optical_frame
   ```

2. **Check target detection**:
   - Enable visualization in calibration GUI
   - Verify detected corners align with image
   - Ensure ChArUco board is right-handed coordinate system

3. **Validate robot kinematics**:
   - Compare FK solution with measured robot pose
   - Check for URDF errors in joint definitions

4. **Re-measure physical setup**:
   - Measure camera position on tool flange with calipers
   - Verify orientation (which direction is camera X/Y/Z?)

#### Issue: Poor Scan Alignment After Calibration

**Symptoms**: Scanned point cloud doesn't align with robot base frame

**Causes**:
1. **Calibration performed with wrong target_mount_frame**
   - Should be `base_link` for static targets
   - Verify in `IC_TARGET_MOUNT_FRAME` environment variable

2. **URDF joint reversal**:
   - Ensure parent link is `tool0`, child link is `camera_link`
   - Swapping parent/child inverts the transform!

3. **RPY vs quaternion conversion error**:
   - Double-check conversion from calibration output
   - Use `ros2 run tf2_ros static_transform_publisher` to test

### Validation Procedure

After integrating calibration into URDF:

```bash
# 1. Launch system in simulation
ros2 launch snp_automate_2023 start_fr3.launch.xml sim_robot:=true sim_vision:=true

# 2. Check TF tree
ros2 run tf2_tools view_frames
# Verify: base_link → tool0 → camera_link → camera_color_optical_frame

# 3. Verify transform values
ros2 run tf2_ros tf2_echo tool0 camera_color_optical_frame
# Should match calibration results

# 4. Test with real hardware (if available)
ros2 launch snp_automate_2023 start_fr3.launch.xml sim_robot:=false sim_vision:=false

# 5. Capture scan and verify alignment
# - Scan should align with robot workspace
# - Check in RViz: point cloud relative to base_link
```

**Reference**: `FRANKA_FR3_DEPLOYMENT_GUIDE.md:414-428`

---

## Code Reference

### Key Files

| File | Purpose |
|------|---------|
| `docker/calibration.docker-compose.yml` | Docker container orchestration |
| `docker/calibration.entrypoint.sh` | SNP container startup script |
| `launch/calibration.launch.xml` | Robot, camera, and rectification launch |
| `config/calibration_config.yaml` | Target spec, intrinsics, initial guesses |
| `config/calibration.yaml` | Calibration results (output) |
| `urdf/workcell_fr3.xacro:72` | Camera TF joint definition (Franka) |
| `urdf/workcell.xacro` | Camera TF joint definition (HC10) |
| `snp_blending/calibration/cal_data_collection.launch.xml` | Alternative data collection |
| `snp_blending/calibration/calibrate.launch.xml` | Alternative calibration solver |
| `snp_blending/calibration/charuco_target_7x5.yaml` | ChArUco target definition |
| `snp_blending/calibration/intrinsics.yaml` | Camera intrinsics |

### External Dependencies

**industrial_calibration** (C++ library):
- Repository: https://github.com/ros-industrial/industrial_calibration
- Provides optimization algorithms and target finders
- Header-only and compiled library components

**rct_ros_tools_rclcpp** (ROS 2 wrapper):
- Repository: https://github.com/Jmeyer1292/robot_cal_tools (ROS 2 port)
- Launch files: `command_line_data_collection.launch.xml`, `hand_eye_calibration.launch.xml`
- GUI panels for RViz interaction

**Docker Image**:
- Image: `ghcr.io/ros-industrial/industrial_calibration_ros2:humble-1.1`
- Contains pre-built industrial_calibration + rct_ros_tools
- Version pinned to match ROS 2 Humble

### Environment Variable Reference

| Variable | Default | Description |
|----------|---------|-------------|
| `IC_CAMERA_MOUNT_FRAME` | `tool0` | TF frame where camera is mounted |
| `IC_CAMERA_FRAME` | `camera_color_optical_frame` | Camera optical center frame |
| `IC_TARGET_MOUNT_FRAME` | `base_link` | TF frame where target is mounted |
| `IC_TARGET_FRAME` | `cal_target_frame` | Calibration target frame |
| `IC_SAVE_PATH` | `$HOME/snp/calibration` | Directory for data persistence |
| `IC_CONFIG_FILE` | `.../calibration_config.yaml` | Configuration file path |
| `IC_SYNC_TIME` | `1.0` | Max time sync tolerance (seconds) |
| `IC_IMAGE_TOPIC` | `/camera/camera/color/image_rect` | Rectified image topic |

**Source**: `docker/calibration.docker-compose.yml:47-54`

---

## Best Practices

### Data Collection

1. **Observation Count**: Collect 15-20 observations minimum, 20-30 for high accuracy
2. **Pose Diversity**: Cover full range of orientations and distances
3. **Static Observations**: Ensure robot is completely stationary when collecting
4. **Target Visibility**: Keep entire target visible in all images
5. **Lighting**: Use diffuse, consistent lighting (avoid direct sunlight or shadows)

### Target Preparation

1. **Printing**: Use high-quality printer with 100% scaling (no fit-to-page)
2. **Substrate**: Mount on rigid, flat surface (foam board, aluminum, acrylic)
3. **Verification**: Measure actual square sizes with calipers (±0.5mm accuracy)
4. **Mounting**: Secure firmly to prevent vibration or deformation

### Hardware Setup

1. **Camera Mount**: Rigidly attach camera to tool flange (no flex or play)
2. **Target Fixture**: Mount target securely in workspace (table, wall mount, or tripod)
3. **Lighting**: Add external lighting if needed for consistent exposure
4. **Robot Speed**: Reduce speed during calibration to avoid motion blur

### Post-Calibration

1. **Backup**: Save calibration results and data to version control
2. **Documentation**: Record calibration date, conditions, and quality metrics
3. **Validation**: Test scan alignment before running production tasks
4. **Re-calibration**: If camera mount changes or accuracy degrades, re-calibrate

---

## Additional Resources

### Documentation
- **Deployment Guide**: `FRANKA_FR3_DEPLOYMENT_GUIDE.md:143-204` (complete workflow)
- **ROS 2 Industrial Calibration**: https://industrial-training-master.readthedocs.io/en/melodic/_source/session7/ros2/Building-a-Perception-Pipeline.html
- **OpenCV ChArUco**: https://docs.opencv.org/4.x/df/d4a/tutorial_charuco_detection.html

### Theory
- **Hand-Eye Calibration Survey**: R. Tsai and R. Lenz, "A New Technique for Fully Autonomous and Efficient 3D Robotics Hand/Eye Calibration"
- **AX=XB Problem**: F. Park and B. Martin, "Robot Sensor Calibration: Solving AX=XB on the Euclidean Group"

### Tools
- **Calibration Target Generator**: https://calib.io/pages/camera-calibration-pattern-generator
- **TF Debugging**: `ros2 run tf2_tools view_frames`, `ros2 run tf2_ros tf2_echo`
- **Image Verification**: RViz image display, `rqt_image_view`

---

**Document Version**: 1.0
**Last Updated**: 2026-01-14
**Maintainer**: SNP Automate 2023 Team
