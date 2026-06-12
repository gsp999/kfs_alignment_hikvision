# CLAUDE.md — KFS Alignment

## Project Overview

KFS 视觉对齐系统：通过海康威视工业相机 + YOLO 级联检测 + PnP 位姿估计，实现对 KFS 立方体的 6-DOF 位姿识别，并通过 PID 控制器驱动底盘 X/Y/Z/Yaw 四轴闭环对准。

## Architecture

```
海康相机 (MVS SDK)
    ↓
hikvision_camera.py → numpy grayscale frame
    ↓
cube_pose_node.py (_process_frame)
    ↓
yolo_detector.py (OBB + Pose cascade) → 4 face corners
    ↓
pnp_solver.py (IPPE_SQUARE + LM refine) → 6-DOF pose
    ↓
/cube_pose/pose (PoseStamped)
    ↓
kfs_align_controller_node.py (PID: X/Y/Z/Yaw)
    ↓
t0x0101_action (chassis velocity) / t0x0102_ (lift height)
```

## Key Files

| File | Purpose |
|------|---------|
| `kfs_alignment/hikvision_camera.py` | MVS SDK wrapper — enumerate, open, grab frames |
| `kfs_alignment/cube_pose_node.py` | Main ROS2 node — input routing, YOLO+PnP pipeline, visualization |
| `kfs_alignment/yolo_detector.py` | Two-stage YOLO: OBB (localize) → Pose (corner regression) |
| `kfs_alignment/pnp_solver.py` | PnP solver with LM refinement and multi-frame BA |
| `kfs_alignment/kfs_align_controller_node.py` | PID chassis controller — subscribes `/cube_pose/pose` |
| `kfs_alignment/geometry_utils.py` | Geometric utilities shared by detector and solver |
| `config/cube_pose_estimator.yaml` | All parameters: camera, YOLO, PnP, PID, frames |
| `launch/kfs_align.launch.py` | Launch file — starts vision + controller + RViz |

## Input Modes

`cube_pose_node` supports three input modes via `input.mode`:

| Mode | Description | Required Config |
|------|-------------|-----------------|
| `topic` | Subscribe ROS `sensor_msgs/Image` | `image_topic` |
| `usb` | OpenCV `cv2.VideoCapture` | `usb.*` section |
| `hikvision` | Hikvision MVS SDK (industrial cameras) | `hikvision.*` section |

## Critical Configurations When Cloning

### 1. YOLO Model Paths
In `config/cube_pose_estimator.yaml`, the paths under `yolo.obb_model_path` and `yolo.pose_model_path` are **absolute paths**. Each user MUST change these to match their own filesystem.

### 2. Camera Intrinsics
The `camera.intrinsics` and `camera.distortion` values are camera-specific. Calibrate your camera before use. For Hikvision 1440×1080 mono cameras, a rough initial guess:
- `cx ≈ width/2 = 720`, `cy ≈ height/2 = 540`
- `fx ≈ fy ≈ 1400–1600` (depends on lens focal length)

### 3. Hikvision MVS SDK
If using `input.mode: hikvision`:
- MVS SDK must be installed at `/opt/MVS/`
- `MVCAM_COMMON_RUNENV` is auto-set to `/opt/MVS/lib` by `hikvision_camera.py`
- Close the MVS GUI client before launching (it holds the camera exclusively)
- The camera must be connected (GigE or USB3) and not held by another process

### 4. GPU / CUDA
`yolo.device` defaults to `"cpu"`. Change to `"cuda"` if you have NVIDIA drivers + CUDA toolkit installed. Check with `nvidia-smi`.

### 5. Grayscale Mode
For mono cameras, `use_grayscale` should be `true` (set in the launch file). The code auto-detects single-channel frames and skips unnecessary BGR→GRAY conversion.

## Build & Run

```bash
# Build
cd ~/kfs_alignment
colcon build --packages-select kfs_alignment

# Source
source install/setup.bash

# Launch (starts vision + controller + RViz)
ros2 launch kfs_alignment kfs_align.launch.py
```

## Important Notes

- **Do NOT run `colcon build` without `--packages-select`** — the workspace contains an unused `hikvision_ros2_driver` (C++) package in `src/` that will fail to build. Only build `kfs_alignment`.
- **The MVS GUI client** (`/opt/MVS/bin/MVS`) must be closed before launching, otherwise the camera returns `MV_E_ACCESS_DENIED` (0x80000203).
- **The `src/hikvision_ros2_driver/`** directory is an abandoned attempt to use the C++ ROS2 driver — it is NOT used. Only `hikvision_camera.py` is used.
- **PID parameters** are in the same YAML file — `pid.x`, `pid.y`, `pid.z`, `pid.yaw` as `[kp, ki, kd]` triples.
- **Safety limits**: `limit.lift_max_mm`, `limit.lift_min_mm`, velocity limits under `limit.*`.
