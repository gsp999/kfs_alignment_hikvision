# KFS Alignment — 视觉对齐系统

基于 ROS 2 Jazzy 的 KFS 立方体视觉识别与底盘对齐控制系统。

- **相机**: 海康威视工业相机 (MVS SDK) / USB 相机 / ROS Topic
- **检测**: YOLO OBB + Pose 级联检测 → 立方体四角点
- **位姿**: PnP (IPPE_SQUARE) + LM 优化 + 多帧 BA
- **控制**: PID 四轴闭环 (X/Y/Z/Yaw)，支持积分高度抬升
- **可视化**: RViz2 实时显示

---

## 目录

- [环境要求](#环境要求)
- [克隆后必改项](#克隆后必改项)
- [快速开始](#快速开始)
- [相机配置](#相机配置)
- [参数说明](#参数说明)
- [常见问题](#常见问题)

---

## 环境要求

| 依赖 | 说明 |
|------|------|
| Ubuntu 24.04 | 其他版本未测试 |
| ROS 2 Jazzy | `apt install ros-jazzy-desktop` |
| Python 3.12 | 系统自带 |
| OpenCV | `pip install opencv-python` |
| PyTorch | `pip install torch` (CPU) 或 CUDA 版本 |
| Ultralytics | `pip install ultralytics` |
| SciPy | `pip install scipy` |
| **海康 MVS SDK** | 仅 `input.mode: hikvision` 时需要，见下方 |

### 海康 MVS SDK 安装（可选）

如果你使用海康工业相机：
1. 从 [海康机器人官网](https://www.hikrobotics.com/cn/machinevision/service/download/?module=0) 下载 Linux 版 MVS
2. 解压安装到 `/opt/MVS/`
3. 无需额外配置环境变量，代码会自动处理

> **注意**: 不装 MVS SDK 也可以使用 USB 相机模式或 ROS Topic 模式。

---

## 克隆后必改项

别人克隆你的仓库后，**必须修改以下内容**才能运行：

### 1. YOLO 模型路径

编辑 `src/kfs_alignment/config/cube_pose_estimator.yaml`：

```yaml
yolo:
  obb_model_path: "/home/<用户名>/kfs_alignment/src/kfs_alignment/models/obb/best.pt"
  pose_model_path: "/home/<用户名>/kfs_alignment/src/kfs_alignment/models/pose/best.pt"
```

> 路径是**绝对路径**，必须改成克隆者自己的 home 目录。

### 2. 相机内参（重要！）

同样是 `cube_pose_estimator.yaml`，两个参数必须根据实际相机标定：

```yaml
camera:
  intrinsics:
    fx: 833.6   # ← 用你的标定结果替换
    fy: 832.9
    cx: 637.7
    cy: 350.0
  distortion: [-0.053, 0.240, -0.001, 0.002, -0.307]  # ← 用你的标定结果替换
```

> **不校准直接跑会导致 PnP 位姿严重偏差**。建议用棋盘格标定板 + OpenCV `cv2.calibrateCamera()` 获取内参。

### 3. 立方体尺寸

```yaml
target:
  cube_size_mm: 350.0   # ← 改成你实际 KFS 立方体的边长 (mm)
```

### 4. CUDA / CPU 推理

```yaml
yolo:
  device: "cpu"    # 有 NVIDIA GPU + CUDA 则改成 "cuda"
```

### 5. 输入模式

```yaml
input:
  mode: "hikvision"   # hikvision | usb | topic
```

---

## 快速开始

```bash
# 1. 进入工作空间
cd ~/kfs_alignment

# 2. 编译（只编译 kfs_alignment，不要全编）
colcon build --packages-select kfs_alignment

# 3. 加载环境
source install/setup.bash

# 4. 关闭 MVS 客户端（如果开着的话）
pkill MVS

# 5. 启动
ros2 launch kfs_alignment kfs_align.launch.py
```

启动后会自动打开 RViz2 窗口，可以看到：
- 立方体角点（红/绿/蓝/黄圆点）
- 立方体中心位姿（坐标轴）
- 实时 FPS

---

## 相机配置

### 海康相机 (`hikvision`)

```yaml
input:
  mode: "hikvision"
hikvision:
  camera_index: 0         # 第几个海康相机（0 开始）
  exposure_time: 15000.0  # 曝光时间 (微秒)，越大越亮
  gain: 0.0               # 模拟增益，加噪点换亮度
  frame_rate: 30.0        # 目标帧率
  timeout_ms: 1000        # 取帧超时
```

调亮度优先调 `exposure_time`，不够再加 `gain`。

### USB 相机 (`usb`)

```yaml
input:
  mode: "usb"
usb:
  camera_id: 0
  width: 1280
  height: 720
  fps: 30.0
```

### ROS Topic (`topic`)

```yaml
input:
  mode: "topic"
image_topic: "/camera/color/image_raw"
```

---

## 参数说明

### PID 控制参数

在 `cube_pose_estimator.yaml` 中配置（`[kp, ki, kd]` 格式）：

```yaml
pid:
  x: [1.0, 0.0, 0.1]      # 前后 (X)
  y: [1.0, 0.0, 0.15]     # 左右 (Y)
  z: [0.5, 0.0, 0.1]      # 高度 (Z)，建议用小 P
  yaw: [1.0, 0.0, 0.1]    # 偏航 (Yaw)
```

### 安全限幅

```yaml
limit:
  lift_max_mm: 150.0       # 抬升机构最大伸出高度
  lift_min_mm: 0.0         # 最小高度
  linear_x: 0.5            # X 轴最大速度 (m/s)
  linear_y: 0.5
  linear_z: 0.1            # Z 轴速度要小
  angular_z: 1.0           # 最大角速度 (rad/s)
```

### 目标位姿

```yaml
target:
  distance: 0.8            # 目标停止距离 (米)
  yaw: 0.0                 # 目标偏航角 (弧度)
  y_offset: 0.0            # Y 轴物理偏置 (米)
  z_offset: 0.0            # Z 轴物理偏置 (米)
```

### PnP 求解

```yaml
pnp:
  method: "IPPE_SQUARE"    # IPPE_SQUARE | ITERATIVE | SQPNP
  min_face_size_px: 30.0   # 面太小时跳过 (像素)
  reproj_error_max_px: 100.0  # 重投影误差阈值
  refine: "LM"             # NONE | LM (Levenberg-Marquardt)
  ba_window_size: 1        # 多帧 BA 窗口 (>1 引入滞后)
```

---

## 话题接口

| 话题 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `/cube_pose/pose` | `PoseStamped` | 发布 | 立方体中心位姿 |
| `/cube_pose/face_corners_3d` | `PolygonStamped` | 发布 | 立方体面四角点 (3D) |
| `/cube_pose/visualization` | `Image` | 发布 | 可视化图像 |
| `/cube_pose/markers` | `MarkerArray` | 发布 | RViz 标记 |
| `t0x0101_action` | `Float32MultiArray` | 发布 | 底盘速度指令 `[vx, vy, wz]` |
| `t0x0102_` | `Float32MultiArray` | 发布 | 抬升高度 `[h, h, h, h]` (mm) |

---

## 常见问题

### Q: 启动报 `FileNotFoundError: OBB model not found`
**A**: YOLO 模型路径是绝对路径，改成你自己的 home 目录。

### Q: 启动报 `No CUDA GPUs are available`
**A**: 把 `yolo.device` 从 `"cuda"` 改成 `"cpu"`。

### Q: 海康相机报 `MV_E_ACCESS_DENIED (0x80000203)`
**A**: MVS 客户端还开着，关掉它：`pkill MVS`。

### Q: 图像很暗
**A**: 增大 `hikvision.exposure_time`（单位微秒），30fps 下最大约 30000。

### Q: 编译报 `hikvision_ros2_driver` 相关的错误
**A**: 用 `colcon build --packages-select kfs_alignment`，不要全编。`src/hikvision_ros2_driver/` 是废弃的 C++ 驱动目录。

### Q: RViz 没有显示
**A**: 确认 `rviz` 启动参数是 `true`，检查 `config/cube_pose_estimator.rviz` 是否存在。

---

## 项目结构

```
kfs_alignment/
├── src/kfs_alignment/
│   ├── kfs_alignment/
│   │   ├── __init__.py
│   │   ├── cube_pose_node.py              # 主视觉节点
│   │   ├── hikvision_camera.py            # 海康 MVS SDK 封装
│   │   ├── yolo_detector.py               # YOLO 级联检测
│   │   ├── yolo_detector_grey.py          # 灰度版 YOLO 检测（备选）
│   │   ├── pnp_solver.py                  # PnP 位姿求解
│   │   ├── kfs_align_controller_node.py   # PID 底盘控制
│   │   ├── pose_fusion_node.py            # 多源位姿融合
│   │   └── geometry_utils.py              # 几何工具
│   ├── config/
│   │   ├── cube_pose_estimator.yaml       # 主参数文件
│   │   ├── cube_pose_estimator.rviz       # RViz 配置
│   │   └── cube_pose_fusion.yaml          # 融合参数
│   ├── launch/
│   │   ├── kfs_align.launch.py            # 主启动文件
│   │   └── cube_pose_estimator_with_fusion.launch.py
│   ├── models/
│   │   ├── obb/best.pt                    # YOLO OBB 模型
│   │   └── pose/best.pt                   # YOLO Pose 模型
│   ├── setup.py
│   └── package.xml
├── src/hikvision_ros2_driver/             # 废弃的 C++ 驱动（忽略）
├── CLAUDE.md
└── README.md
```
